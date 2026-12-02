#include "tlm/tlm_geo.h"
#include <math.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846   /* not defined by strict C99 */
#endif
#include <string.h>

#define EARTH_R_MM 6371008800.0   /* mean radius, mm */
#define DEG_E7     1e-7

void tlm_geo_reset(tlm_geo_t *g) { memset(g, 0, sizeof *g); }

uint32_t tlm_geo_step_mm(int32_t lat1_e7, int32_t lon1_e7,
                           int32_t lat2_e7, int32_t lon2_e7)
{
    double lat1 = lat1_e7 * DEG_E7 * (M_PI / 180.0);
    double dlat = (lat2_e7 - lat1_e7) * DEG_E7 * (M_PI / 180.0);
    double dlon = (lon2_e7 - lon1_e7) * DEG_E7 * (M_PI / 180.0);
    double x = dlon * cos(lat1);
    double d = sqrt(x * x + dlat * dlat) * EARTH_R_MM;
    if (d < 0) d = 0;
    if (d > 4.0e9) d = 4.0e9;
    return (uint32_t)d;
}

uint32_t tlm_geo_push(tlm_geo_t *g, const tlm_config_t *cfg,
                        const tlm_sample_t *s, uint32_t dt_ms)
{
    /* ---- wheel distance: independent of GPS entirely ------------------- */
    if (kv_has(s, KV_MOTOR_RPM) && dt_ms > 0) {
        int32_t rpm = s->motor_rpm < 0 ? -s->motor_rpm : s->motor_rpm;
        /* km/h = rpm * kmph_per_rpm;  mm = km/h * 1e6/3600 * (dt_ms/1000) */
        uint64_t mm = ((uint64_t)rpm * (uint64_t)cfg->kmph_per_rpm_e6
                       * (uint64_t)dt_ms) / 3600000ull;
        g->dist_wheel_mm += mm;
    }

    /* ---- GPS distance: gated ------------------------------------------- */
    /* NO position in this sample is NOT the same as a BAD position.
     *
     * A sample that simply carries no GNSS data — a CAN-only tick, a sample
     * taken between fixes — must leave the anchor alone and let the outage
     * gate below decide whether the next fix is still connectable. Dropping
     * the anchor here instead loses most of the distance on real telemetry,
     * because every CAN row between two fixes silently resets it. */
    if (!kv_has(s, KV_GPS_POS)) return 0;

    /* A BAD fix, on the other hand, is an unknown, and an unknown breaks the
     * track: re-anchor so we never draw a straight line through it. */
    if (s->fix < 2 || s->sats < cfg->gps_min_sats ||
        s->hdop_e2 > cfg->gps_max_hdop_e2) {
        g->have_prev = false;
        return 0;
    }

    if (!g->have_prev) {
        g->have_prev = true;
        g->prev_lat_e7 = s->lat_e7;
        g->prev_lon_e7 = s->lon_e7;
        g->prev_t_mono_ms = s->t_mono_ms;
        return 0;
    }

    uint32_t gap_ms = s->t_mono_ms - g->prev_t_mono_ms;

    /* Gate 0 — outage length. Two fixes either side of a long gap say nothing
     * about the path between them, and the implied-speed gate cannot help: a
     * 5 km jump across a 13-hour outage is 0.4 km/h and sails through. Re-anchor
     * and count nothing. */
    if (gap_ms > cfg->gps_max_gap_ms) {
        g->have_prev = true;
        g->prev_lat_e7 = s->lat_e7;
        g->prev_lon_e7 = s->lon_e7;
        g->prev_t_mono_ms = s->t_mono_ms;
        return 0;
    }

    uint32_t step = tlm_geo_step_mm(g->prev_lat_e7, g->prev_lon_e7,
                                      s->lat_e7, s->lon_e7);

    bool ok = true;
    if (gap_ms == 0) {
        ok = false;
    } else {
        /* Gate 1 — implied speed. A 150 km/h step on a 45 km/h scooter is a
         * fix jump, not travel. */
        uint64_t implied_cms = ((uint64_t)step * 100ull) / gap_ms;   /* mm/ms = m/s -> cm/s */
        if (implied_cms > cfg->gps_max_step_cms) ok = false;

        /* Gate 2 — corroboration. The receiver's own Doppler speed is an
         * independent measurement of the same motion. If the fix says we moved
         * 40 m and Doppler says we were parked, the fix is wrong. */
        if (ok && kv_has(s, KV_GPS_SPEED) && s->gps_speed_cms < cfg->moving_speed_cms) {
            uint32_t plausible_mm = (cfg->moving_speed_cms * gap_ms) / 100u;
            if (step > plausible_mm * 3u + 10000u) ok = false;   /* +10 m slack for drift */
        }
    }

    if (ok) {
        g->dist_gps_mm += step;
        g->n_accepted++;
    } else {
        if (g->dist_rejected_mm < 0xF0000000u) g->dist_rejected_mm += step;
        g->n_rejected++;
        step = 0;
    }

    g->prev_lat_e7 = s->lat_e7;
    g->prev_lon_e7 = s->lon_e7;
    g->prev_t_mono_ms = s->t_mono_ms;
    return step;
}
