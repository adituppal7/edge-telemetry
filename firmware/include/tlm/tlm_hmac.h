/* tlm_hmac.h — SHA-256 and HMAC-SHA256.
 *
 * Needed for two things, and the second one is free:
 *
 *  1. PER-DEVICE SIGNING. With one shared fleet secret, dumping one unit lets
 *     you forge telemetry for every vehicle. Per-device keys (derived from a
 *     server-held master) make a compromised unit one revocation instead of a
 *     fleet re-key.
 *
 *  2. BODY HASH FOR IDEMPOTENCY. The server keeps a UNIQUE index on the
 *     sha256 of each batch body, so an identical retry is rejected as a
 *     duplicate rather than double-counted. That is what lets the device retry
 *     freely on a flaky link: delivery is at-least-once on the wire and
 *     exactly-once in the database. Distance feeds usage limits, so the
 *     distinction matters.
 *
 * Self-contained, no allocation, ~3 KB of code.
 */
#ifndef TLM_HMAC_H
#define TLM_HMAC_H

#include <stdint.h>
#include <stddef.h>

typedef struct {
    uint32_t h[8];
    uint64_t len;
    uint8_t  buf[64];
    size_t   n;
} tlm_sha256_t;

void tlm_sha256_init(tlm_sha256_t *c);
void tlm_sha256_update(tlm_sha256_t *c, const void *data, size_t len);
void tlm_sha256_final(tlm_sha256_t *c, uint8_t out[32]);
void tlm_sha256(const void *data, size_t len, uint8_t out[32]);
void tlm_hmac_sha256(const uint8_t *key, size_t keylen,
                       const void *data, size_t len, uint8_t out[32]);
void tlm_hex(const uint8_t *in, size_t n, char *out);   /* out: 2n+1 bytes */

#endif /* TLM_HMAC_H */
