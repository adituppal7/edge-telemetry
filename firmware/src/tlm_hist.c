#include "tlm/tlm_hist.h"
#include <string.h>

void tlm_hist_init(tlm_hist_t *h, int32_t lo, int32_t width)
{
    memset(h, 0, sizeof *h);
    h->lo = lo;
    h->width = width > 0 ? width : 1;
}

void tlm_hist_add(tlm_hist_t *h, int32_t v)
{
    if (v < h->lo) { h->under++; h->n++; return; }
    int64_t idx = ((int64_t)v - h->lo) / h->width;
    if (idx >= TLM_HIST_BINS) { h->over++; h->n++; return; }
    /* Saturate rather than wrap. A 16-bit bin holds 65,535 samples = 18 hours
     * at 1 Hz in a single bin; saturating biases a pathological case slightly,
     * wrapping would corrupt it completely. */
    if (h->bin[idx] < 0xFFFFu) h->bin[idx]++;
    h->n++;
}

int32_t tlm_hist_quantile(const tlm_hist_t *h, uint16_t q_e4, int32_t def)
{
    if (h->n == 0) return def;

    /* Target rank, counting the clipped samples so the quantile stays honest
     * about where it sits in the FULL distribution. */
    uint64_t target = ((uint64_t)h->n * q_e4) / 10000u;
    if (target == 0) target = 1;

    uint64_t cum = h->under;
    if (cum >= target) return h->lo;            /* below the range */

    for (int i = 0; i < TLM_HIST_BINS; i++) {
        uint64_t next = cum + h->bin[i];
        if (next >= target && h->bin[i] > 0) {
            /* Linear interpolation within the bin: assume the bin's samples
             * are spread evenly across it. */
            uint64_t into = target - cum;               /* 1..bin[i] */
            int64_t  off  = ((int64_t)h->width * (int64_t)(into * 2 - 1))
                            / (int64_t)(h->bin[i] * 2);
            return h->lo + (int32_t)i * h->width + (int32_t)off;
        }
        cum = next;
    }
    return h->lo + (int32_t)TLM_HIST_BINS * h->width;  /* above the range */
}

uint16_t tlm_hist_clip_frac_e4(const tlm_hist_t *h)
{
    if (h->n == 0) return 0;
    return (uint16_t)(((uint64_t)(h->under + h->over) * 10000u) / h->n);
}
