/* tlm_energy.h — Wh integration from measured pack V x I.
 *
 * Accumulates in millijoules (int64). At 1 Hz, 10 kW peak, a 12-hour shift is
 * ~4.3e11 mJ — three orders of magnitude inside int64, and exact. A float
 * accumulator at this rate would start dropping small terms after a few hours,
 * which is the silent kind of wrong.
 *
 * Discharge and regen are accumulated SEPARATELY and never netted. The server
 * computes gross discharge Wh with regen samples excluded; netting here would
 * make the device's number incomparable to the server's.
 */
#ifndef TLM_ENERGY_H
#define TLM_ENERGY_H

#include <stdint.h>
#include <stdbool.h>
#include "tlm/tlm_sample.h"

typedef struct {
    int64_t  mj_out;        /* discharge, millijoules */
    int64_t  mj_regen;      /* regen, millijoules, positive magnitude */
    uint32_t n_valid;       /* samples with BOTH V and I present */
    uint32_t n_total;       /* samples offered */
    uint16_t pack_mv_min, pack_mv_max, pack_mv_first, pack_mv_last;
    int32_t  peak_ma;
} tlm_energy_t;

void tlm_energy_reset(tlm_energy_t *e);
void tlm_energy_push(tlm_energy_t *e, const tlm_sample_t *s, uint32_t dt_ms);

/* Milliwatt-hours. mJ / 3600. */
static inline int64_t tlm_energy_mwh_out(const tlm_energy_t *e)   { return e->mj_out / 3600; }
static inline int64_t tlm_energy_mwh_regen(const tlm_energy_t *e) { return e->mj_regen / 3600; }

/* Is there enough measured current to report energy at all?
 *
 * A device that silently reports zero pack current (for example because the
 * value arrives under a field name nothing reads) would otherwise produce a
 * confident fabrication for anything divided by its "energy".
 * Rule: at least 30 samples AND at least 5% coverage. */
bool tlm_energy_trustworthy(const tlm_energy_t *e);

#endif /* TLM_ENERGY_H */
