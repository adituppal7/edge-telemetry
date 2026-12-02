#include "tlm/tlm_launch.h"
#include <string.h>
#include <math.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846   /* not defined by strict C99 */
#endif

#define G_MS2 9.80665

void tlm_launch_reset(tlm_launch_t *l)
{
    memset(l, 0, sizeof *l);
    l->state = KLS_IDLE;
}

/* Pitch from the accelerometer, valid ONLY at standstill.
 *
 * During acceleration an accelerometer cannot tell "nose up" from "pushing
 * forward" — that is the classic tilt/accel ambiguity and it is why we latch
 * pitch BEFORE the launch starts, while the bike is provably stationary, and
 * then hold it. Getting this backwards would make every uphill launch report
 * an overloaded bike. */
static int16_t pitch_cdeg_from_accel(const tlm_sample_t *s)
{
    double ax = s->ax_mg / 1000.0, az = s->az_mg / 1000.0;
    double den = sqrt(az * az + (s->ay_mg / 1000.0) * (s->ay_mg / 1000.0));
    if (den < 1e-6) return 9000;
    return (int16_t)(atan2(-ax, den) * (18000.0 / M_PI));
}

static void discard(tlm_launch_t *l)
{
    l->state = KLS_IDLE;
    l->n = 0;
    l->capture_ms = 0;
    l->src = KL_SRC_NONE;
}

/* Ordinary least squares with an intercept, plus R^2. Done in double once per
 * launch (a few dozen points, a handful of times per trip) — even on a
 * soft-float STM32G0 that is microseconds, and the numerical headroom is worth
 * far more than the cycles. */
static bool fit(const int32_t *x_e3, const int32_t *y_e3, int n,
                double *slope, double *intercept, double *r2)
{
    if (n < 3) return false;
    double sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0;
    for (int i = 0; i < n; i++) {
        double x = x_e3[i] / 1000.0, y = y_e3[i] / 1000.0;
        sx += x; sy += y; sxx += x * x; sxy += x * y; syy += y * y;
    }
    double dn = (double)n;
    double den = dn * sxx - sx * sx;
    if (fabs(den) < 1e-9) return false;          /* no spread in a -> no leverage */
    *slope = (dn * sxy - sx * sy) / den;
    *intercept = (sy - *slope * sx) / dn;

    double sst = syy - sy * sy / dn;
    if (sst <= 1e-9) { *r2 = 0.0; return false; }
    double ssr = *slope * (sxy - sx * sy / dn);
    *r2 = ssr / sst;
    if (*r2 < 0) *r2 = 0;
    if (*r2 > 1) *r2 = 1;
    return true;
}

bool tlm_launch_push(tlm_launch_t *l, const tlm_config_t *cfg,
                       const tlm_sample_t *s, uint32_t dt_ms,
                       tlm_launch_est_t *out)
{
    const uint16_t v = kv_has(s, KV_GPS_SPEED) ? s->gps_speed_cms : 0;
    const bool stationary = kv_has(s, KV_GPS_SPEED) && v < 30;   /* < 1.1 km/h */

    switch (l->state) {
    case KLS_IDLE:
        if (!kv_has(s, KV_IMU)) { l->still_ms = 0; break; }
        if (stationary) {
            l->still_ms += dt_ms;
            if (l->still_ms >= 2000) {
                int16_t p = pitch_cdeg_from_accel(s);
                int16_t pa = p < 0 ? -p : p;
                if (pa <= cfg->launch_max_pitch_cdeg) {
                    l->pitch_cdeg = p;
                    l->state = KLS_ARMED;      /* flat, still, ready */
                }
            }
        } else {
            l->still_ms = 0;
        }
        break;

    case KLS_ARMED:
        if (!stationary && kv_has(s, KV_THROTTLE) &&
            s->throttle_pct >= cfg->launch_throttle_pct && !s->regen) {
            l->state = KLS_CAPTURING;
            l->n = 0;
            l->capture_ms = 0;
            l->src = KL_SRC_NONE;
            l->have_prev_speed = false;
            /* fall through into capture on the next sample */
        } else if (!stationary) {
            /* moved off without a hard launch — nothing to measure */
            discard(l);
        } else {
            l->still_ms += dt_ms;
        }
        break;

    case KLS_CAPTURING: {
        l->capture_ms += dt_ms;

        /* Abort conditions. Each one means the window no longer satisfies the
         * assumptions the fit is built on. */
        if (s->regen || (kv_has(s, KV_THROTTLE) && s->throttle_pct < 40) ||
            v > cfg->launch_v_hi_cms || l->capture_ms > 8000) {
            goto finish;
        }
        if (v < cfg->launch_v_lo_cms) break;      /* not in the window yet */
        if (l->n >= TLM_LAUNCH_MAX_PTS) goto finish;

        /* --- longitudinal acceleration ---------------------------------- */
        double a;
        if (kv_has(s, KV_IMU)) {
            /* Remove the gravity component the latched pitch implies. */
            a = (s->ax_mg / 1000.0) * G_MS2
                - G_MS2 * sin(l->pitch_cdeg * (M_PI / 18000.0));
        } else if (l->have_prev_speed && dt_ms > 0) {
            a = ((double)v - l->prev_speed_cms) / 100.0 / (dt_ms / 1000.0);
        } else {
            l->prev_speed_cms = v; l->have_prev_speed = true;
            break;
        }
        l->prev_speed_cms = v; l->have_prev_speed = true;
        if (a < 0.2) break;                       /* not actually accelerating */

        /* --- tractive force --------------------------------------------- */
        double vms = v / 100.0;
        double F; uint8_t src;
        if (kv_has(s, KV_TORQUE) && s->torque_nm_e2 > 0) {
            F = (s->torque_nm_e2 / 100.0) * (cfg->gear_ratio_e3 / 1000.0)
                / (cfg->wheel_radius_mm / 1000.0);
            src = KL_SRC_TORQUE;
        } else if (kv_has(s, KV_PACK_V) && kv_has(s, KV_PACK_I) &&
                   s->pack_ma > 0 && vms > 1.0) {
            double P = (s->pack_mv / 1000.0) * (s->pack_ma / 1000.0);
            F = (cfg->drivetrain_eff_e3 / 1000.0) * P / vms;
            src = KL_SRC_POWER;
        } else {
            break;
        }
        /* Never mix the two sources inside one window: their biases differ, and
         * a mixed fit would be a slope through two different physical scales. */
        if (l->src == KL_SRC_NONE) l->src = src;
        else if (l->src != src)    break;

        /* --- assemble the regression pair -------------------------------- */
        double aero = 0.5 * (cfg->air_density_e4 / 10000.0)
                          * (cfg->cda_e4 / 10000.0) * vms * vms;
        double x = a + G_MS2 * (cfg->crr_e5 / 100000.0);
        double y = F - aero;
        if (y <= 0) break;

        l->x_e3[l->n]  = (int32_t)(x * 1000.0);
        l->y_e3[l->n]  = (int32_t)(y * 1000.0);
        l->v_cms[l->n] = v;
        l->n++;
        break;
    }
    }
    return false;

finish: {
        uint8_t n = l->n;
        uint8_t src = l->src;
        int16_t pitch = l->pitch_cdeg;
        uint16_t vlo = n ? l->v_cms[0] : 0, vhi = n ? l->v_cms[n - 1] : 0;
        discard(l);           /* arrays survive; only the state machine resets */

        if (n < cfg->launch_min_samples) return false;

        /* --- estimator A: median of the per-sample ratio ----------------- */
        /* Always defined, needs no spread in x, and the median throws out the
         * one or two samples where a gear change or a throttle blip broke the
         * model. n <= 64, so an insertion sort is cheaper than being clever. */
        double r[TLM_LAUNCH_MAX_PTS];
        int nr = 0;
        double xmin = 1e30, xmax = -1e30;
        for (int i = 0; i < n; i++) {
            double x = l->x_e3[i] / 1000.0, y = l->y_e3[i] / 1000.0;
            if (x < xmin) xmin = x;
            if (x > xmax) xmax = x;
            if (x > 0.1 && y > 0) r[nr++] = y / x;
        }
        if (nr < cfg->launch_min_samples) return false;
        for (int i = 1; i < nr; i++) {
            double v = r[i]; int j = i - 1;
            while (j >= 0 && r[j] > v) { r[j + 1] = r[j]; j--; }
            r[j + 1] = v;
        }
        double m_med = (nr & 1) ? r[nr / 2] : 0.5 * (r[nr / 2 - 1] + r[nr / 2]);

        /* --- estimator B: OLS, when x actually has spread ----------------- */
        double m_ols = 0, c = 0, r2 = 0;
        bool ols_ok = (xmax - xmin) >= 0.30      /* m/s^2 of leverage */
                   && fit(l->x_e3, l->y_e3, n, &m_ols, &c, &r2)
                   && (uint16_t)(r2 * 10000.0) >= cfg->launch_min_r2_e4
                   && m_ols > 60.0 && m_ols < 500.0;

        /* Prefer OLS — it estimates residual grade into the intercept instead
         * of into the mass. Fall back to the median rather than reporting
         * nothing. */
        double m = ols_ok ? m_ols : m_med;
        uint8_t method = ols_ok ? KL_M_OLS : KL_M_MEDIAN;

        /* A scooter plus rider plus load is 100-350 kg. Anything outside that
         * is a fit artefact, not a payload; emitting it would poison the
         * baseline the overload detector is built on. */
        if (m < 60.0 || m > 500.0) return false;

        memset(out, 0, sizeof *out);
        out->mass_kg_e3        = (int32_t)(m * 1000.0);
        out->mass_median_kg_e3 = (int32_t)(m_med * 1000.0);
        out->mass_ols_kg_e3    = ols_ok ? (int32_t)(m_ols * 1000.0) : 0;
        out->payload_kg_e3     = (int32_t)((m - cfg->kerb_mass_kg) * 1000.0);
        out->intercept_n_e3    = ols_ok ? (int32_t)(c * 1000.0) : 0;
        out->x_spread_e3       = (int32_t)((xmax - xmin) * 1000.0);
        out->r2_e4             = (uint16_t)(r2 * 10000.0);
        out->n_points          = n;
        out->src               = src;
        out->method            = method;
        out->pitch_cdeg        = pitch;
        out->v_lo_cms          = vlo;
        out->v_hi_cms          = vhi;
        return true;
    }
}
