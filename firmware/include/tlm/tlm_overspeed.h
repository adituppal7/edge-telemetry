/* tlm_overspeed.h — overspeed runs with hysteresis.
 *
 * A bare "speed > 60" test on a 1 Hz GNSS stream generates an event every time
 * the receiver's speed estimate dithers across the line, which at a steady
 * 60 km/h is dozens of events per minute. Hysteresis plus a minimum duration
 * turns that into one event per actual incident, which is the only form ops
 * can act on.
 */
#ifndef TLM_OVERSPEED_H
#define TLM_OVERSPEED_H

#include <stdint.h>
#include <stdbool.h>
#include "tlm/tlm_sample.h"
#include "tlm/tlm_config.h"

typedef struct {
    int64_t  t_start_utc_ms;
    uint32_t duration_s;
    uint16_t peak_cms;
    uint16_t mean_cms;
    int32_t  lat_e7, lon_e7;     /* where it peaked */
} tlm_overspeed_evt_t;

typedef struct {
    bool     active;
    int64_t  t_start_utc_ms;
    uint32_t dur_s;
    uint16_t peak_cms;
    uint64_t sum_cms;
    uint32_t n;
    int32_t  peak_lat_e7, peak_lon_e7;
} tlm_overspeed_t;

void tlm_overspeed_reset(tlm_overspeed_t *o);
bool tlm_overspeed_push(tlm_overspeed_t *o, const tlm_config_t *cfg,
                          const tlm_sample_t *s, uint32_t dt_ms,
                          tlm_overspeed_evt_t *out);

#endif /* TLM_OVERSPEED_H */
