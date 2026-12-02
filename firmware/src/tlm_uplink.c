#include "tlm/tlm_uplink.h"
#include "tlm/tlm_envelope.h"
#include "tlm/tlm_hmac.h"
#include "tlm/tlm_codec.h"
#include <string.h>

#define KUP_REC_CURSOR   0x7E
#define KUP_BACKOFF_MIN  1000u
#define KUP_BACKOFF_MAX  900000u      /* 15 min */

/* ---- cursor persistence -------------------------------------------------- */

static void cursor_save(tlm_uplink_t *u)
{
    if (!u->cursor) return;
    uint8_t p[8];
    p[0]=(uint8_t)u->acked.seq; p[1]=(uint8_t)(u->acked.seq>>8);
    p[2]=(uint8_t)(u->acked.seq>>16); p[3]=(uint8_t)(u->acked.seq>>24);
    p[4]=(uint8_t)u->acked.off; p[5]=(uint8_t)(u->acked.off>>8);
    p[6]=(uint8_t)(u->acked.off>>16); p[7]=(uint8_t)(u->acked.off>>24);
    tlm_rb_append(u->cursor, KUP_REC_CURSOR, 0, p, sizeof p);
}

static bool cursor_load(tlm_uplink_t *u)
{
    if (!u->cursor) return false;
    tlm_rb_pos_t pos = tlm_rb_begin(u->cursor);
    uint8_t buf[16], ty, fl; uint16_t len;
    bool found = false;
    /* The last cursor record wins — they are appended, never overwritten. */
    while (tlm_rb_next(u->cursor, &pos, &ty, &fl, buf, sizeof buf, &len)) {
        if (ty == KUP_REC_CURSOR && len == 8) {
            u->acked.seq = (uint32_t)buf[0] | ((uint32_t)buf[1]<<8) |
                           ((uint32_t)buf[2]<<16) | ((uint32_t)buf[3]<<24);
            u->acked.off = (uint32_t)buf[4] | ((uint32_t)buf[5]<<8) |
                           ((uint32_t)buf[6]<<16) | ((uint32_t)buf[7]<<24);
            found = true;
        }
    }
    return found;
}

void tlm_uplink_init(tlm_uplink_t *u, tlm_ringbuf_t *ring,
                       tlm_ringbuf_t *cursor, const char *device_id,
                       const uint8_t *key, size_t key_len,
                       char *body, size_t body_cap)
{
    memset(u, 0, sizeof *u);
    u->ring = ring; u->cursor = cursor; u->device_id = device_id;
    u->key = key; u->key_len = key_len;
    u->body = body; u->body_cap = body_cap;
    u->state = KUP_IDLE;
    if (!cursor_load(u)) u->acked = tlm_rb_begin(ring);
    u->pending = u->acked;
}

/* ---- storing events ------------------------------------------------------ */

bool tlm_uplink_record(tlm_ringbuf_t *ring, const tlm_event_t *ev)
{
    switch (ev->kind) {
    case KE_TRIP:
        return tlm_rb_append(ring, TLM_REC_TRIP, 0, &ev->u.trip, sizeof ev->u.trip);
    case KE_OVERSPEED:
        return tlm_rb_append(ring, TLM_REC_OVERSPD, 0, &ev->u.overspeed,
                               sizeof ev->u.overspeed);
    case KE_LAUNCH:
        return tlm_rb_append(ring, TLM_REC_LAUNCH, 0, &ev->u.launch,
                               sizeof ev->u.launch);
    case KE_FAULT:
        return tlm_rb_append(ring, TLM_REC_FAULT, 0, &ev->u.fault,
                               sizeof ev->u.fault);
    default:
        return true;    /* interlock transitions go out of band, not in the batch */
    }
}

/* ---- batch building ------------------------------------------------------ */

uint16_t tlm_uplink_build(tlm_uplink_t *u, size_t max_bytes)
{
    if (max_bytes > u->body_cap) max_bytes = u->body_cap;

    tlm_env_t w;
    tlm_env_begin(&w, u->body, u->body_cap, u->device_id);

    tlm_rb_pos_t pos = u->acked;     /* always rebuild from the ack point, so
                                        * a retry produces a byte-identical body
                                        * and the server's sha256 dedupe fires */
    uint8_t rec[512], ty, fl; uint16_t len;
    uint16_t n = 0;

    while (tlm_rb_next(u->ring, &pos, &ty, &fl, rec, sizeof rec, &len)) {
        size_t before = w.len;
        switch (ty) {
        case TLM_REC_TRIP:
            if (len == sizeof(tlm_trip_t)) {
                tlm_trip_t t; memcpy(&t, rec, sizeof t);
                tlm_env_add_trip(&w, &t);
            }
            break;
        case TLM_REC_OVERSPD:
            if (len == sizeof(tlm_overspeed_evt_t)) {
                tlm_overspeed_evt_t o; memcpy(&o, rec, sizeof o);
                tlm_env_add_overspeed(&w, &o);
            }
            break;
        case TLM_REC_LAUNCH:
            if (len == sizeof(tlm_launch_est_t)) {
                tlm_launch_est_t l; memcpy(&l, rec, sizeof l);
                tlm_env_add_launch(&w, &l);
            }
            break;
        default:
            continue;        /* unknown record type: skip, do not abort */
        }
        if (w.overflow || w.len + 2 > max_bytes) {
            /* Undo the partial record and stop here. A truncated batch is a
             * corrupt batch; better a smaller one. */
            u->body[before] = '\0';
            w.len = before;
            w.overflow = false;
            break;
        }
        n++;
        u->pending = pos;
    }

    if (n == 0) { u->state = KUP_IDLE; u->records = 0; return 0; }

    tlm_env_end(&w);
    u->body_len = w.len;
    u->records = n;

    uint8_t h[32];
    tlm_sha256(u->body, u->body_len, h);
    tlm_hex(h, 32, u->hash_hex);
    if (u->key && u->key_len) {
        tlm_hmac_sha256(u->key, u->key_len, u->body, u->body_len, h);
        tlm_hex(h, 32, u->sig_hex);
    } else {
        u->sig_hex[0] = '\0';
    }
    if (u->state != KUP_BACKOFF) u->state = KUP_READY;
    return n;
}

void tlm_uplink_ack(tlm_uplink_t *u)
{
    u->acked = u->pending;
    cursor_save(u);
    u->batch_seq++;
    u->n_batches_ok++;
    u->bytes_sent += u->body_len;
    u->attempts = 0;
    u->backoff_ms = 0;
    u->waited_ms = 0;
    u->state = KUP_IDLE;
}

/* A deterministic per-device jitter. Not cryptographic — it only has to
 * decorrelate 20,000 devices that lost signal at the same moment.
 *
 * The obvious `x = x*31 + c` string hash is NOT good enough here, and the
 * fleet test caught it: device ids are provisioned SEQUENTIALLY, so
 * TLM-0001 and TLM-0002 differ by 1 in the low bits, and a weak hash maps
 * them to backoffs 1 ms apart. Across 200 devices the spread collapsed to
 * 1.2 s out of a 16 s wait — jitter in name only. FNV-1a plus an avalanche
 * finaliser so one changed character moves every output bit. */
static uint32_t jitter(const tlm_uplink_t *u, uint32_t span)
{
    uint32_t x = 2166136261u;
    for (const char *p = u->device_id; p && *p; p++) { x ^= (uint8_t)*p; x *= 16777619u; }
    x ^= u->batch_seq * 2654435761u;
    x ^= (uint32_t)u->attempts * 0x9e3779b9u;   /* and vary across retries */
    x ^= x >> 16; x *= 0x7feb352du;
    x ^= x >> 15; x *= 0x846ca68bu;
    x ^= x >> 16;
    return span ? (x % span) : 0;
}

void tlm_uplink_nack(tlm_uplink_t *u)
{
    u->n_batches_failed++;
    if (u->attempts < 20) u->attempts++;
    uint32_t base = KUP_BACKOFF_MIN;
    for (uint8_t i = 1; i < u->attempts && base < KUP_BACKOFF_MAX; i++) base <<= 1;
    if (base > KUP_BACKOFF_MAX) base = KUP_BACKOFF_MAX;
    /* +/- 25% jitter so a fleet-wide outage does not become a fleet-wide
     * reconnect spike. */
    u->backoff_ms = base - base / 4 + jitter(u, base / 2);
    u->waited_ms = 0;
    u->state = KUP_BACKOFF;
}

void tlm_uplink_tick(tlm_uplink_t *u, uint32_t dt_ms)
{
    if (u->state != KUP_BACKOFF) return;
    u->waited_ms += dt_ms;
    if (u->waited_ms >= u->backoff_ms) {
        u->state = u->records ? KUP_READY : KUP_IDLE;
        u->waited_ms = 0;
    }
}

bool tlm_uplink_may_send(const tlm_uplink_t *u)
{
    return u->state == KUP_READY && u->records > 0;
}

uint64_t tlm_uplink_depth(const tlm_uplink_t *u)
{
    return tlm_rb_depth(u->ring, u->acked);
}
