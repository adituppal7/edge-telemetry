/* tlm_trip.h — trip segmentation and the per-trip record.
 *
 * The segmentation rule (5-minute gap, drop trips under 2 km or 5 minutes
 * moving) is deliberately IDENTICAL to the server-side rule.
 * Not because it is the only defensible rule, but because the parity check
 * compares device output against server output on the same bike on the same
 * day, and a different segmentation would make every comparison fail for a
 * reason that has nothing to do with the hardware.
 *
 * A looser 45-minute rule chains an entire working day into one giant
 * "ride". That is the failure this replaces.
 */
#ifndef TLM_TRIP_H
#define TLM_TRIP_H

#include <stdint.h>
#include <stdbool.h>
#include "tlm/tlm_sample.h"
#include "tlm/tlm_config.h"
#include "tlm/tlm_geo.h"
#include "tlm/tlm_energy.h"
#include "tlm/tlm_hist.h"

/* Why a trip's numbers may be less than they appear. Uploaded with the trip so
 * the server never has to infer degradation from a suspicious value. */
enum {
    KQ_NO_ENERGY    = 1u << 0,   /* pack current absent or too sparse */
    KQ_NO_GPS       = 1u << 1,   /* distance is wheel-only            */
    KQ_GPS_SPARSE   = 1u << 2,   /* > 20% of fixes gated out          */
    KQ_NO_CLOCK     = 1u << 3,   /* never got a PPS lock — times are device-relative */
    KQ_WHEEL_ONLY   = 1u << 4,
    KQ_RATIO_CLIPPED= 1u << 5    /* speed/RPM ratio outside the expected range */
};

typedef struct {
    uint32_t trip_id;
    int64_t  t_start_utc_ms, t_end_utc_ms;
    uint32_t total_s, moving_s, idle_s;

    uint32_t dist_gps_m, dist_wheel_m, dist_rejected_m;

    int64_t  wh_out_mwh, wh_regen_mwh;
    uint32_t energy_n;

    uint16_t v_max_cms, v_p95_cms, v_mean_moving_cms;
    uint16_t stops;                 /* moving -> stopped transitions inside the trip */

    int32_t  ratio_med_e6;          /* median (km/h)/RPM * 1e6 — the tyre signal */
    uint32_t ratio_n;

    int16_t  motor_temp_max_c, ctrl_temp_max_c;
    uint16_t pack_mv_start, pack_mv_end, pack_mv_min;
    uint32_t fault_bits_seen;

    uint32_t quality;               /* KQ_* */
} tlm_trip_t;

typedef struct {
    bool      open;
    uint32_t  next_id;
    tlm_trip_t t;

    tlm_geo_t    geo;
    tlm_energy_t nrg;
    tlm_hist_t   h_ratio;         /* (km/h)/RPM in 1e-6 units */
    tlm_hist_t   h_speed;         /* cm/s                      */

    uint64_t  speed_sum_cms;
    uint32_t  speed_n;
    uint32_t  idle_run_s;           /* consecutive stopped seconds */
    bool      was_moving;
    bool      saw_gps, saw_clock;
    uint32_t  last_move_mono_ms;
} tlm_tripper_t;

void tlm_trip_reset(tlm_tripper_t *tp);

/* Feed one sample. Returns true and fills `out` when a trip closed AND passed
 * the minimum-length filters. */
bool tlm_trip_push(tlm_tripper_t *tp, const tlm_config_t *cfg,
                     const tlm_sample_t *s, uint32_t dt_ms,
                     tlm_trip_t *out);

/* Force-close at shutdown / ignition off. Same return contract. */
bool tlm_trip_flush(tlm_tripper_t *tp, const tlm_config_t *cfg,
                      tlm_trip_t *out);

#endif /* TLM_TRIP_H */
