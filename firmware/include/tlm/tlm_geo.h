/* tlm_geo.h — distance accumulation with a sanity gate.
 *
 * This module exists because of a specific, expensive bug class: a third-party
 * distance feed can report an impossible day for one bike, or a start odometer
 * below the previous day's end. Clamping on the server is a guard, not a cure.
 * Owning the hardware means the number is produced HERE, so the gate belongs
 * here.
 *
 * Two independent distances are kept and both are uploaded:
 *   dist_gps    — integrated ground track, every segment gated
 *   dist_wheel  — integrated motor RPM x the drivetrain constant
 *
 * They are independent failure modes: GPS fails in urban canyons and tunnels,
 * wheel distance fails when the tyre is soft or the ratio drifts. Their
 * DIVERGENCE is not an error to hide, it is the tyre-pressure signal.
 */
#ifndef TLM_GEO_H
#define TLM_GEO_H

#include <stdint.h>
#include <stdbool.h>
#include "tlm/tlm_sample.h"
#include "tlm/tlm_config.h"

typedef struct {
    bool     have_prev;
    int32_t  prev_lat_e7, prev_lon_e7;
    uint32_t prev_t_mono_ms;

    uint64_t dist_gps_mm;
    uint64_t dist_wheel_mm;
    uint32_t dist_rejected_mm;   /* what the gate threw away — reported, not hidden */
    uint32_t n_accepted;
    uint32_t n_rejected;
} tlm_geo_t;

void tlm_geo_reset(tlm_geo_t *g);

/* Feed one 1 Hz sample. dt_ms is the interval since the previous sample.
 * Returns the accepted GPS displacement in mm (0 if gated or unavailable). */
uint32_t tlm_geo_push(tlm_geo_t *g, const tlm_config_t *cfg,
                        const tlm_sample_t *s, uint32_t dt_ms);

/* Equirectangular approximation, in mm. At 1 Hz consecutive fixes are metres
 * apart, where the approximation's error is far below GNSS noise, and it costs
 * one cosine instead of a full haversine. */
uint32_t tlm_geo_step_mm(int32_t lat1_e7, int32_t lon1_e7,
                           int32_t lat2_e7, int32_t lon2_e7);

#endif /* TLM_GEO_H */
