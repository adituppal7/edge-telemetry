#include "tlm/tlm_codec.h"
#include <string.h>

/* ---- varint + zigzag ---------------------------------------------------- */

static uint16_t put_uv(uint8_t *p, uint64_t v)
{
    uint16_t n = 0;
    do { uint8_t b = v & 0x7F; v >>= 7; if (v) b |= 0x80; p[n++] = b; } while (v);
    return n;
}
static uint16_t get_uv(const uint8_t *p, uint16_t len, uint64_t *out)
{
    uint64_t v = 0; uint16_t n = 0; int sh = 0;
    while (n < len) {
        uint8_t b = p[n++];
        v |= (uint64_t)(b & 0x7F) << sh;
        if (!(b & 0x80)) { *out = v; return n; }
        sh += 7;
        if (sh > 63) break;
    }
    return 0;
}
static uint64_t zig(int64_t v)   { return ((uint64_t)v << 1) ^ (uint64_t)(v >> 63); }
static int64_t  unzig(uint64_t v){ return (int64_t)(v >> 1) ^ -(int64_t)(v & 1); }

static uint16_t put_sv(uint8_t *p, int64_t v) { return put_uv(p, zig(v)); }

/* ---- field table -------------------------------------------------------- */
/* One bit per field. Order is fixed and versioned by the record type; adding a
 * field means a new bit at the end, which old decoders ignore. */
enum {
    F_TIME = 0, F_LAT, F_LON, F_SPD, F_HDG, F_ALT,
    F_V, F_I, F_RPM, F_TQ, F_THR, F_MT, F_CT,
    F_FLAGS, F_FAULT, F_VALID
};

/* Flags byte: the handful of one-bit / small fields, sent as a unit because
 * they change together and a bitmask bit each would cost more than they do. */
static uint8_t pack_flags(const tlm_sample_t *s)
{
    return (uint8_t)((s->ignition ? 1 : 0) | (s->regen ? 2 : 0) |
                     ((s->gear & 3) << 2) | ((s->fix & 3) << 4) |
                     ((s->sats > 15 ? 15 : s->sats) << 6 & 0xC0));
}

void tlm_codec_reset(tlm_codec_t *c) { memset(c, 0, sizeof *c); }

static uint16_t encode_key(const tlm_sample_t *s, uint8_t *o, uint16_t cap)
{
    if (cap < 64) return 0;
    uint16_t n = 0;
    n += put_uv(o + n, (uint64_t)s->t_utc_ms);
    n += put_sv(o + n, s->lat_e7);
    n += put_sv(o + n, s->lon_e7);
    n += put_uv(o + n, s->gps_speed_cms);
    n += put_uv(o + n, s->heading_cdeg);
    n += put_sv(o + n, s->alt_dm);
    n += put_uv(o + n, s->pack_mv);
    n += put_sv(o + n, s->pack_ma);
    n += put_sv(o + n, s->motor_rpm);
    n += put_sv(o + n, s->torque_nm_e2);
    n += put_uv(o + n, s->throttle_pct);
    n += put_sv(o + n, s->motor_temp_c);
    n += put_sv(o + n, s->ctrl_temp_c);
    o[n++] = pack_flags(s);
    o[n++] = s->sats;
    n += put_uv(o + n, s->hdop_e2);
    n += put_uv(o + n, s->fault_bits);
    n += put_uv(o + n, s->valid);
    return n;
}

uint16_t tlm_codec_encode(tlm_codec_t *c, const tlm_sample_t *s,
                            uint8_t *out, uint16_t cap, uint8_t *rec_type)
{
    if (!c->have_prev || c->since_key >= TLM_KEY_EVERY) {
        uint16_t n = encode_key(s, out, cap);
        if (!n) return 0;
        c->prev = *s; c->have_prev = true; c->since_key = 0;
        c->bytes_key += n; c->n_key++;
        *rec_type = TLM_REC_KEYFRAME;
        return n;
    }

    const tlm_sample_t *p = &c->prev;
    uint8_t body[96];
    uint16_t n = 0;
    uint32_t mask = 0;

    /* Time is always present — it is the one field guaranteed to change, and a
     * conditional on it would cost a mask bit to save nothing. */
    mask |= 1u << F_TIME;
    n += put_sv(body + n, (int64_t)(s->t_utc_ms - p->t_utc_ms));

    #define DIFF(bit, field, putter) \
        if (s->field != p->field) { mask |= 1u << (bit); \
            n += putter(body + n, (int64_t)s->field - (int64_t)p->field); }

    DIFF(F_LAT, lat_e7, put_sv)
    DIFF(F_LON, lon_e7, put_sv)
    DIFF(F_SPD, gps_speed_cms, put_sv)
    DIFF(F_HDG, heading_cdeg, put_sv)
    DIFF(F_ALT, alt_dm, put_sv)
    DIFF(F_V,   pack_mv, put_sv)
    DIFF(F_I,   pack_ma, put_sv)
    DIFF(F_RPM, motor_rpm, put_sv)
    DIFF(F_TQ,  torque_nm_e2, put_sv)
    DIFF(F_THR, throttle_pct, put_sv)
    DIFF(F_MT,  motor_temp_c, put_sv)
    DIFF(F_CT,  ctrl_temp_c, put_sv)
    #undef DIFF

    uint8_t fl = pack_flags(s), pfl = pack_flags(p);
    if (fl != pfl)                 { mask |= 1u << F_FLAGS; body[n++] = fl; }
    if (s->fault_bits != p->fault_bits) { mask |= 1u << F_FAULT;
                                     n += put_uv(body + n, s->fault_bits); }
    if (s->valid != p->valid)      { mask |= 1u << F_VALID;
                                     n += put_uv(body + n, s->valid); }

    uint8_t hdr[4];
    uint16_t hn = put_uv(hdr, mask);
    if ((uint32_t)hn + n > cap) return 0;
    memcpy(out, hdr, hn);
    memcpy(out + hn, body, n);

    c->prev = *s; c->since_key++;
    c->bytes_delta += hn + n; c->n_delta++;
    *rec_type = TLM_REC_DELTA;
    return (uint16_t)(hn + n);
}

bool tlm_codec_decode(uint8_t rec_type, const uint8_t *in, uint16_t len,
                        tlm_sample_t *prev, tlm_sample_t *out)
{
    uint16_t n = 0; uint64_t u; uint16_t k;
    if (rec_type == TLM_REC_KEYFRAME) {
        tlm_sample_t s; memset(&s, 0, sizeof s);
        #define RDU(f)  k = get_uv(in + n, len - n, &u); if (!k) return false; n += k; s.f = (__typeof__(s.f))u;
        #define RDS(f)  k = get_uv(in + n, len - n, &u); if (!k) return false; n += k; s.f = (__typeof__(s.f))unzig(u);
        RDU(t_utc_ms) RDS(lat_e7) RDS(lon_e7) RDU(gps_speed_cms) RDU(heading_cdeg)
        RDS(alt_dm) RDU(pack_mv) RDS(pack_ma) RDS(motor_rpm) RDS(torque_nm_e2)
        RDU(throttle_pct) RDS(motor_temp_c) RDS(ctrl_temp_c)
        #undef RDU
        #undef RDS
        if (n + 2 > len) return false;
        uint8_t fl = in[n++];
        s.ignition = fl & 1; s.regen = (fl >> 1) & 1;
        s.gear = (fl >> 2) & 3; s.fix = (fl >> 4) & 3;
        s.sats = in[n++];
        k = get_uv(in + n, len - n, &u); if (!k) return false; n += k; s.hdop_e2 = (uint16_t)u;
        k = get_uv(in + n, len - n, &u); if (!k) return false; n += k; s.fault_bits = (uint32_t)u;
        k = get_uv(in + n, len - n, &u); if (!k) return false; n += k; s.valid = (uint32_t)u;
        *out = s; *prev = s;
        return true;
    }
    if (rec_type != TLM_REC_DELTA) return false;

    uint64_t mask;
    k = get_uv(in, len, &mask); if (!k) return false; n = k;
    tlm_sample_t s = *prev;

    #define APPLY(bit, field) \
        if (mask & (1u << (bit))) { k = get_uv(in + n, len - n, &u); if (!k) return false; \
            n += k; s.field = (__typeof__(s.field))((int64_t)s.field + unzig(u)); }

    if (mask & (1u << F_TIME)) { k = get_uv(in + n, len - n, &u); if (!k) return false;
        n += k; s.t_utc_ms = prev->t_utc_ms + unzig(u); }
    APPLY(F_LAT, lat_e7) APPLY(F_LON, lon_e7) APPLY(F_SPD, gps_speed_cms)
    APPLY(F_HDG, heading_cdeg) APPLY(F_ALT, alt_dm) APPLY(F_V, pack_mv)
    APPLY(F_I, pack_ma) APPLY(F_RPM, motor_rpm) APPLY(F_TQ, torque_nm_e2)
    APPLY(F_THR, throttle_pct) APPLY(F_MT, motor_temp_c) APPLY(F_CT, ctrl_temp_c)
    #undef APPLY

    if (mask & (1u << F_FLAGS)) { if (n >= len) return false; uint8_t fl = in[n++];
        s.ignition = fl & 1; s.regen = (fl >> 1) & 1;
        s.gear = (fl >> 2) & 3; s.fix = (fl >> 4) & 3; }
    if (mask & (1u << F_FAULT)) { k = get_uv(in + n, len - n, &u); if (!k) return false;
        n += k; s.fault_bits = (uint32_t)u; }
    if (mask & (1u << F_VALID)) { k = get_uv(in + n, len - n, &u); if (!k) return false;
        n += k; s.valid = (uint32_t)u; }

    *out = s; *prev = s;
    return true;
}
