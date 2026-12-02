#include "tlm/tlm_overspeed.h"
#include <string.h>

void tlm_overspeed_reset(tlm_overspeed_t *o) { memset(o, 0, sizeof *o); }

bool tlm_overspeed_push(tlm_overspeed_t *o, const tlm_config_t *cfg,
                          const tlm_sample_t *s, uint32_t dt_ms,
                          tlm_overspeed_evt_t *out)
{
    if (!kv_has(s, KV_GPS_SPEED)) return false;
    uint16_t v = s->gps_speed_cms;
    uint32_t dt_s = dt_ms / 1000u;

    if (!o->active) {
        if (v > cfg->overspeed_on_cms) {
            o->active = true;
            o->t_start_utc_ms = s->t_utc_ms;
            o->dur_s = dt_s;
            o->peak_cms = v;
            o->sum_cms = v;
            o->n = 1;
            o->peak_lat_e7 = s->lat_e7;
            o->peak_lon_e7 = s->lon_e7;
        }
        return false;
    }

    if (v >= cfg->overspeed_off_cms) {
        o->dur_s += dt_s;
        o->sum_cms += v;
        o->n++;
        if (v > o->peak_cms) {
            o->peak_cms = v;
            o->peak_lat_e7 = s->lat_e7;
            o->peak_lon_e7 = s->lon_e7;
        }
        return false;
    }

    /* Dropped below the exit threshold — the run is over. */
    bool emit = o->dur_s >= cfg->overspeed_min_s;
    if (emit) {
        memset(out, 0, sizeof *out);
        out->t_start_utc_ms = o->t_start_utc_ms;
        out->duration_s = o->dur_s;
        out->peak_cms   = o->peak_cms;
        out->mean_cms   = o->n ? (uint16_t)(o->sum_cms / o->n) : 0;
        out->lat_e7     = o->peak_lat_e7;
        out->lon_e7     = o->peak_lon_e7;
    }
    tlm_overspeed_reset(o);
    return emit;
}
