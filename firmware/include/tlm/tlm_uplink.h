/* tlm_uplink.h — batching, signing, backoff, and the ack cursor.
 *
 * Closes the store-and-forward loop: the edge engine produces conclusions, the
 * ring buffer keeps them safe across outages, and this decides what leaves the
 * device and when.
 *
 * Four properties, each one there because of a real failure mode:
 *
 *  1. AT-LEAST-ONCE ON THE WIRE, EXACTLY-ONCE IN THE DATABASE. A batch is
 *     retried verbatim until acknowledged. That is safe only because the
 *     server keeps a UNIQUE index on the sha256 of the body, so an identical
 *     retry is rejected as a duplicate instead of being double-counted.
 *
 *  2. THE CURSOR SURVIVES A REBOOT. It is appended to its own tiny flash ring,
 *     not held in RAM. Without that, a brownout would re-send everything the
 *     device still holds, which can be months of data.
 *
 *  3. BACKOFF IS JITTERED. This is a scaling property, not a politeness one:
 *     20,000 devices that all lost signal in the same storm and all retry on
 *     the same doubling schedule arrive as one synchronised wave. Jitter
 *     spreads them. At a few dozen devices it is invisible; at 20,000 it is
 *     the difference between a busy minute and an outage.
 *
 *  4. THE UPLINK NEVER BLOCKS SAMPLING. It is a state machine ticked by the
 *     caller, never a blocking send. The one thing the device must never stop
 *     doing is recording.
 *
 * Events are stored in flash as BINARY structs and rendered to JSON here, at
 * send time — so the wire format can change without a flash format migration,
 * and flash holds ~90 bytes per trip instead of ~480.
 */
#ifndef TLM_UPLINK_H
#define TLM_UPLINK_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "tlm/tlm_ringbuf.h"
#include "tlm/tlm_edge.h"

typedef enum {
    KUP_IDLE = 0,      /* nothing to send                      */
    KUP_READY,         /* a batch is built and awaiting a send */
    KUP_BACKOFF        /* a send failed; waiting to retry      */
} tlm_uplink_state_t;

typedef struct {
    tlm_ringbuf_t *ring;       /* the event ring                       */
    tlm_ringbuf_t *cursor;     /* tiny ring holding acknowledged marks */
    const char *device_id;
    const uint8_t *key;
    size_t key_len;

    char   *body;                /* caller-owned batch buffer */
    size_t  body_cap;
    size_t  body_len;

    tlm_rb_pos_t acked;        /* everything before this is delivered  */
    tlm_rb_pos_t pending;      /* end of the batch currently built     */
    uint32_t batch_seq;

    tlm_uplink_state_t state;
    uint32_t backoff_ms, waited_ms;
    uint8_t  attempts;
    uint16_t records;            /* in the built batch */

    char sig_hex[65];            /* HMAC-SHA256 of the body, per-device key */
    char hash_hex[65];           /* sha256 of the body — the dedupe key     */

    uint32_t n_batches_ok, n_batches_failed;
    uint64_t bytes_sent;
} tlm_uplink_t;

void tlm_uplink_init(tlm_uplink_t *u, tlm_ringbuf_t *ring,
                       tlm_ringbuf_t *cursor, const char *device_id,
                       const uint8_t *key, size_t key_len,
                       char *body, size_t body_cap);

/* Store one edge event into the ring as a binary record. */
bool tlm_uplink_record(tlm_ringbuf_t *ring, const tlm_event_t *ev);

/* Build the next batch, up to max_bytes. Returns records packed (0 = nothing
 * to send). Idempotent: calling it again before ack/nack rebuilds the same
 * window, so the body hash is stable and the server's dedupe works. */
uint16_t tlm_uplink_build(tlm_uplink_t *u, size_t max_bytes);

void tlm_uplink_ack(tlm_uplink_t *u);          /* 2xx — commit the cursor */
void tlm_uplink_nack(tlm_uplink_t *u);         /* anything else — back off */
void tlm_uplink_tick(tlm_uplink_t *u, uint32_t dt_ms);
bool tlm_uplink_may_send(const tlm_uplink_t *u);

/* Unsent bytes still on flash — the health record's buffer_depth. */
uint64_t tlm_uplink_depth(const tlm_uplink_t *u);

#endif /* TLM_UPLINK_H */
