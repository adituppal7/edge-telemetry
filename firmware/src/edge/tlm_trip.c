#include "tlm/tlm_trip.h"
#include <string.h>

/* Ratio histogram range. Nominal is 0.023 (km/h per RPM) = 23000e-6; the range
 * 0.005 .. 0.045 covers a badly deflated tyre through a mis-specified gear
 * ratio. Samples outside it are counted, not silently folded in — a high clip
 * fraction means the CONFIG is wrong, which is a different problem from a soft
 * tyre and must not be reported as one. */
#define RATIO_LO_E6    5000
#define RATIO_W_E6     160          /* 250 bins -> 0.005 .. 0.045 */
#define SPEED_LO_CMS   0
#define SPEED_W_CMS    10           /* 250 bins -> 0 .. 25 m/s = 90 km/h */

static void open_trip(tlm_tripper_t *tp, const tlm_sample_t *s)
{
    memset(&tp->t, 0, sizeof tp->t);
    tp->t.trip_id = ++tp->next_id;
    tp->t.t_start_utc_ms = s->t_utc_ms;
    tp->t.pack_mv_min = 0xFFFFu;
    tp->t.motor_temp_max_c = -32768;
    tp->t.ctrl_temp_max_c  = -32768;

    tlm_geo_reset(&tp->geo);
    tlm_energy_reset(&tp->nrg);
    tlm_hist_init(&tp->h_ratio, RATIO_LO_E6, RATIO_W_E6);
    tlm_hist_init(&tp->h_speed, SPEED_LO_CMS, SPEED_W_CMS);

    tp->speed_sum_cms = 0;
    tp->speed_n = 0;
    tp->idle_run_s = 0;
    tp->was_moving = false;
    tp->saw_gps = false;
    tp->saw_clock = false;
    tp->open = true;
}

void tlm_trip_reset(tlm_tripper_t *tp)
{
    uint32_t keep = tp->next_id;
    memset(tp, 0, sizeof *tp);
    tp->next_id = keep;
}

/* Assemble the record and apply the minimum-length filters. */
static bool close_trip(tlm_tripper_t *tp, const tlm_config_t *cfg,
                       tlm_trip_t *out)
{
    if (!tp->open) return false;
    tp->open = false;

    tlm_trip_t *t = &tp->t;

    t->dist_gps_m      = (uint32_t)(tp->geo.dist_gps_mm / 1000u);
    t->dist_wheel_m    = (uint32_t)(tp->geo.dist_wheel_mm / 1000u);
    t->dist_rejected_m = tp->geo.dist_rejected_mm / 1000u;

    bool nrg_ok = tlm_energy_trustworthy(&tp->nrg);
    t->energy_n    = tp->nrg.n_valid;
    t->wh_out_mwh  = nrg_ok ? tlm_energy_mwh_out(&tp->nrg)   : 0;
    t->wh_regen_mwh= nrg_ok ? tlm_energy_mwh_regen(&tp->nrg) : 0;
    if (!nrg_ok) t->quality |= KQ_NO_ENERGY;

    t->pack_mv_start = tp->nrg.pack_mv_first;
    t->pack_mv_end   = tp->nrg.pack_mv_last;
    t->pack_mv_min   = tp->nrg.pack_mv_min == 0xFFFFu ? 0 : tp->nrg.pack_mv_min;

    t->v_p95_cms = (uint16_t)tlm_hist_quantile(&tp->h_speed, 9500, 0);
    t->v_mean_moving_cms = tp->speed_n
        ? (uint16_t)(tp->speed_sum_cms / tp->speed_n) : 0;

    t->ratio_n = tp->h_ratio.n;
    t->ratio_med_e6 = tp->h_ratio.n >= 60
        ? tlm_hist_quantile(&tp->h_ratio, 5000, 0) : 0;
    if (tlm_hist_clip_frac_e4(&tp->h_ratio) > 2000) t->quality |= KQ_RATIO_CLIPPED;

    if (!tp->saw_gps)   t->quality |= KQ_NO_GPS | KQ_WHEEL_ONLY;
    if (!tp->saw_clock) t->quality |= KQ_NO_CLOCK;
    if (tp->geo.n_rejected * 5u > (tp->geo.n_accepted + tp->geo.n_rejected))
        t->quality |= KQ_GPS_SPARSE;     /* > 20% gated */

    /* Minimum-length filter. Use whichever distance we actually trust: with no
     * GPS the wheel figure is all there is, and discarding the trip because the
     * GPS number is zero would lose a real ride. */
    uint32_t dist_m = (t->quality & KQ_NO_GPS) ? t->dist_wheel_m : t->dist_gps_m;
    if (t->moving_s < cfg->trip_min_moving_s && dist_m < cfg->trip_min_dist_m)
        return false;

    *out = *t;
    return true;
}

bool tlm_trip_push(tlm_tripper_t *tp, const tlm_config_t *cfg,
                     const tlm_sample_t *s, uint32_t dt_ms,
                     tlm_trip_t *out)
{
    const bool has_speed = kv_has(s, KV_GPS_SPEED);
    /* Moving detection falls back to motor RPM when GPS is unavailable —
     * a tunnel or a canyon must not end a trip. */
    const bool moving = has_speed
        ? (s->gps_speed_cms > cfg->moving_speed_cms)
        : (kv_has(s, KV_MOTOR_RPM) &&
           (uint64_t)(s->motor_rpm < 0 ? -s->motor_rpm : s->motor_rpm)
               * (uint64_t)cfg->kmph_per_rpm_e6 > (uint64_t)cfg->moving_speed_cms * 36000u);

    uint32_t dt_s = dt_ms / 1000u;

    if (!tp->open) {
        if (!moving) return false;          /* nothing starts a trip but motion */
        open_trip(tp, s);
    } else if (!moving) {
        tp->idle_run_s += dt_s;
        if (tp->idle_run_s >= cfg->trip_gap_s) {
            /* t_end_utc_ms was last written by the final MOVING sample, so the
             * trip ends when motion did, not five minutes later. Without that
             * every trip would carry a 5-minute tail of standing still and
             * report a mean speed that is wrong by construction. */
            return close_trip(tp, cfg, out);
        }
    } else {
        tp->idle_run_s = 0;
    }

    tlm_trip_t *t = &tp->t;
    t->total_s += dt_s;
    if (moving) {
        t->moving_s += dt_s;
        tp->last_move_mono_ms = s->t_mono_ms;
        t->t_end_utc_ms = s->t_utc_ms;
    } else {
        t->idle_s += dt_s;
        /* A stop is a moving -> stopped transition inside the trip. Counted
         * here rather than derived later because stops-per-km is one of the
         * few honest duty-cycle measures we have. */
        if (tp->was_moving) t->stops++;
    }
    tp->was_moving = moving;

    if (kv_has(s, KV_CLOCK_UTC)) tp->saw_clock = true;
    if (kv_has(s, KV_GPS_POS))   tp->saw_gps = true;

    tlm_geo_push(&tp->geo, cfg, s, dt_ms);
    tlm_energy_push(&tp->nrg, s, dt_ms);

    if (has_speed) {
        if (s->gps_speed_cms > t->v_max_cms) t->v_max_cms = s->gps_speed_cms;
        if (moving) {
            tlm_hist_add(&tp->h_speed, s->gps_speed_cms);
            tp->speed_sum_cms += s->gps_speed_cms;
            tp->speed_n++;
        }
    }

    /* Tyre signal: (km/h per RPM) * 1e6, moving samples only, and only where
     * both signals are strong enough for the quotient to mean anything. A
     * ratio taken at 200 RPM is dominated by quantisation. */
    if (moving && has_speed && kv_has(s, KV_MOTOR_RPM)) {
        int32_t rpm = s->motor_rpm < 0 ? -s->motor_rpm : s->motor_rpm;
        if (rpm >= 300 && s->gps_speed_cms >= 280) {     /* >= ~10 km/h */
            /* km/h = cm/s * 0.036 ; ratio_e6 = kmph/rpm * 1e6 */
            uint64_t kmph_e3 = (uint64_t)s->gps_speed_cms * 36u;   /* 1e-3 km/h */
            int32_t ratio_e6 = (int32_t)((kmph_e3 * 1000u) / (uint32_t)rpm);
            tlm_hist_add(&tp->h_ratio, ratio_e6);
        }
    }

    if (kv_has(s, KV_TEMPS)) {
        if (s->motor_temp_c > t->motor_temp_max_c) t->motor_temp_max_c = s->motor_temp_c;
        if (s->ctrl_temp_c  > t->ctrl_temp_max_c)  t->ctrl_temp_max_c  = s->ctrl_temp_c;
    }
    t->fault_bits_seen |= s->fault_bits;

    return false;
}

bool tlm_trip_flush(tlm_tripper_t *tp, const tlm_config_t *cfg,
                      tlm_trip_t *out)
{
    return close_trip(tp, cfg, out);
}
