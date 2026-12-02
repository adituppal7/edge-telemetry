/* tlm_codec.h — how a 1 Hz sample is stored in 10-odd bytes instead of 72.
 *
 * At 1 Hz a bike produces 86,400 samples a day. Stored raw, tlm_sample_t is
 * 72 bytes, so 6.2 MB/day, 187 MB/month — more than the whole flash part, and
 * far more than an IoT SIM plan tolerates. The target is a few MB per bike
 * per month after edge compute. This module is where that target is either
 * earned or missed, so it is written to be MEASURED, not asserted.
 *
 * Two observations do all the work:
 *
 *   1. At 1 Hz almost nothing changes. Temperature moves a degree a minute.
 *      Voltage sags slowly. Position moves a few metres. Encode the DIFFERENCE
 *      from the previous sample, not the value.
 *   2. Most fields do not change at all in a given second. Send a bitmask of
 *      which ones did, then only those.
 *
 * Deltas are zigzag-encoded (so -1 costs one byte, not ten) and then LEB128
 * varint-encoded (so a small number costs one byte). A parked bike costs
 * ~3 bytes a second; a bike accelerating hard costs ~15.
 *
 * KEYFRAMES every TLM_KEY_EVERY samples. Without them a single corrupt
 * record would make every later delta meaningless, and replay could only ever
 * start from the beginning of time. With them, the blast radius of corruption
 * is one keyframe interval, and the backend can ask for an arbitrary window.
 */
#ifndef TLM_CODEC_H
#define TLM_CODEC_H

#include <stdint.h>
#include <stdbool.h>
#include "tlm/tlm_sample.h"

#define TLM_REC_KEYFRAME 0x01
#define TLM_REC_DELTA    0x02
#define TLM_REC_TRIP     0x10
#define TLM_REC_OVERSPD  0x11
#define TLM_REC_LAUNCH   0x12
#define TLM_REC_FAULT    0x13
#define TLM_REC_HEALTH   0x14

#define TLM_KEY_EVERY    300      /* one keyframe every 5 minutes at 1 Hz */

typedef struct {
    tlm_sample_t prev;
    bool     have_prev;
    uint32_t since_key;
    /* measurement, not bookkeeping: these are what the SIM bill is made of */
    uint64_t bytes_key, bytes_delta;
    uint32_t n_key, n_delta;
} tlm_codec_t;

void tlm_codec_reset(tlm_codec_t *c);

/* Encode one sample into `out`. Returns the number of bytes written, or 0 if
 * it would not fit. `*rec_type` says which record type was produced. */
uint16_t tlm_codec_encode(tlm_codec_t *c, const tlm_sample_t *s,
                            uint8_t *out, uint16_t cap, uint8_t *rec_type);

/* Decode. `prev` must hold the previously decoded sample for a delta record;
 * for a keyframe it is ignored and overwritten. */
bool tlm_codec_decode(uint8_t rec_type, const uint8_t *in, uint16_t len,
                        tlm_sample_t *prev, tlm_sample_t *out);

#endif /* TLM_CODEC_H */
