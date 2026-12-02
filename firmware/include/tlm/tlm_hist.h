/* tlm_hist.h — fixed-bin streaming histogram for on-device quantiles.
 *
 * WHY NOT just keep the samples and sort: a 10-hour shift at 1 Hz is 36,000
 * samples. We need a median (tyre ratio) and a 95th percentile (speed) per
 * trip, on a part with ~144 KB of RAM, with no dynamic allocation and a
 * bounded worst case. A fixed histogram gives both in constant memory and
 * constant time per sample, and the quantisation error is a known, chosen
 * number rather than an emergent one.
 *
 * Accuracy: with 250 bins over the ratio range the bin width is 1.6e-4, about
 * 0.7% of a nominal 0.023 ratio. The tyre detector is looking for multi-percent
 * drift over days, so the quantiser is an order of magnitude finer than the
 * signal. Linear interpolation inside the median bin halves that again.
 */
#ifndef TLM_HIST_H
#define TLM_HIST_H

#include <stdint.h>

#define TLM_HIST_BINS 250

typedef struct {
    int32_t  lo;                        /* value of bin 0's left edge */
    int32_t  width;                     /* bin width, same units as lo */
    uint32_t n;                         /* total accepted */
    uint32_t under, over;               /* clipped counts — a large count here
                                         * means the range is wrong, and the
                                         * quantile should not be trusted */
    uint16_t bin[TLM_HIST_BINS];
} tlm_hist_t;

void    tlm_hist_init(tlm_hist_t *h, int32_t lo, int32_t width);
void    tlm_hist_add(tlm_hist_t *h, int32_t v);
/* q in 1e-4 units: 5000 = median, 9500 = p95. Returns the interpolated value
 * in the same units as `lo`. Returns `def` when there is nothing to report. */
int32_t tlm_hist_quantile(const tlm_hist_t *h, uint16_t q_e4, int32_t def);
/* Fraction of samples that fell outside the range, 1e-4 units. */
uint16_t tlm_hist_clip_frac_e4(const tlm_hist_t *h);

#endif /* TLM_HIST_H */
