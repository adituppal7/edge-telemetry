#include "tlm/tlm_energy.h"
#include <string.h>

void tlm_energy_reset(tlm_energy_t *e)
{
    memset(e, 0, sizeof *e);
    e->pack_mv_min = 0xFFFFu;
}

void tlm_energy_push(tlm_energy_t *e, const tlm_sample_t *s, uint32_t dt_ms)
{
    e->n_total++;
    if (!kv_has(s, KV_PACK_V) || !kv_has(s, KV_PACK_I) || dt_ms == 0) return;

    e->n_valid++;

    if (s->pack_mv < e->pack_mv_min) e->pack_mv_min = s->pack_mv;
    if (s->pack_mv > e->pack_mv_max) e->pack_mv_max = s->pack_mv;
    if (e->n_valid == 1) e->pack_mv_first = s->pack_mv;
    e->pack_mv_last = s->pack_mv;

    int32_t ma = s->pack_ma;
    if ((ma < 0 ? -ma : ma) > (e->peak_ma < 0 ? -e->peak_ma : e->peak_ma)) e->peak_ma = ma;

    /* mV * mA = microwatts; * dt_ms / 1000 = microjoules; / 1000 = millijoules.
     * Done as one 64-bit expression so there is no intermediate overflow and
     * no repeated rounding. */
    int64_t uw = (int64_t)s->pack_mv * (int64_t)ma;      /* microwatts */
    int64_t mj = (uw * (int64_t)dt_ms) / 1000000ll;       /* millijoules */

    /* The controller's own regen flag wins over the current sign: during regen
     * onset the two can disagree for a sample or two, and the flag is what the
     * server-side detector keys on. */
    if (s->regen || mj < 0) {
        e->mj_regen += (mj < 0 ? -mj : mj);
    } else {
        e->mj_out += mj;
    }
}

bool tlm_energy_trustworthy(const tlm_energy_t *e)
{
    if (e->n_valid < 30) return false;
    return (uint64_t)e->n_valid * 20u >= (uint64_t)e->n_total;   /* >= 5% */
}
