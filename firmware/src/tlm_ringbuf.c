#include "tlm/tlm_ringbuf.h"
#include <string.h>

/* CRC-16/CCITT-FALSE. Nibble table: 32 bytes of ROM, ~4x faster than bitwise,
 * and at our record rate either would do. */
static const uint16_t CRC_NIB[16] = {
    0x0000,0x1021,0x2042,0x3063,0x4084,0x50A5,0x60C6,0x70E7,
    0x8108,0x9129,0xA14A,0xB16B,0xC18C,0xD1AD,0xE1CE,0xF1EF
};

uint16_t tlm_crc16(const void *data, uint32_t len, uint16_t seed)
{
    const uint8_t *p = (const uint8_t *)data;
    uint16_t crc = seed;
    while (len--) {
        crc = (uint16_t)((crc << 4) ^ CRC_NIB[((crc >> 12) ^ (*p >> 4)) & 0x0F]);
        crc = (uint16_t)((crc << 4) ^ CRC_NIB[((crc >> 12) ^ (*p & 0x0F)) & 0x0F]);
        p++;
    }
    return crc;
}

/* ---- block headers ------------------------------------------------------ */

static void hdr_pack(uint8_t *b, uint32_t seq)
{
    memset(b, 0, KRB_HDR_SZ);
    b[0] = (uint8_t)(KRB_MAGIC); b[1] = (uint8_t)(KRB_MAGIC >> 8);
    b[2] = (uint8_t)(KRB_MAGIC >> 16); b[3] = (uint8_t)(KRB_MAGIC >> 24);
    b[4] = (uint8_t)seq; b[5] = (uint8_t)(seq >> 8);
    b[6] = (uint8_t)(seq >> 16); b[7] = (uint8_t)(seq >> 24);
    b[8] = KRB_VERSION;
    uint16_t c = tlm_crc16(b, 12, 0xFFFF);
    b[12] = (uint8_t)c; b[13] = (uint8_t)(c >> 8);
}

static bool hdr_parse(const uint8_t *b, uint32_t *seq)
{
    uint32_t magic = (uint32_t)b[0] | ((uint32_t)b[1] << 8) |
                     ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
    if (magic != KRB_MAGIC || b[8] != KRB_VERSION) return false;
    uint16_t want = (uint16_t)b[12] | ((uint16_t)b[13] << 8);
    if (tlm_crc16(b, 12, 0xFFFF) != want) return false;
    *seq = (uint32_t)b[4] | ((uint32_t)b[5] << 8) |
           ((uint32_t)b[6] << 16) | ((uint32_t)b[7] << 24);
    return true;
}

static uint32_t block_off(const tlm_ringbuf_t *rb, uint32_t idx)
{ return idx * rb->f->block_size; }

/* Open a block for appending: erase it, stamp the header. */
static bool open_block(tlm_ringbuf_t *rb, uint32_t idx, uint32_t seq)
{
    uint8_t h[KRB_HDR_SZ];
    if (rb->f->erase(rb->f->ctx, block_off(rb, idx)) != 0) return false;
    hdr_pack(h, seq);
    if (rb->f->write(rb->f->ctx, block_off(rb, idx), h, KRB_HDR_SZ) != 0) return false;
    rb->wr_block = idx;
    rb->seq = seq;
    rb->wr_off = block_off(rb, idx) + KRB_HDR_SZ;
    return true;
}

bool tlm_rb_format(tlm_ringbuf_t *rb, const tlm_flash_t *f)
{
    memset(rb, 0, sizeof *rb);
    rb->f = f;
    rb->blocks = f->size / f->block_size;
    if (rb->blocks < 2) return false;     /* a ring of one cannot rotate */
    for (uint32_t i = 0; i < rb->blocks; i++)
        if (f->erase(f->ctx, i * f->block_size) != 0) return false;
    rb->oldest_block = 0; rb->oldest_seq = 1;
    return open_block(rb, 0, 1);
}

/* Find the append point inside the write block: the first record slot whose
 * length field is still erased (0xFFFF). */
static uint32_t scan_append_point(tlm_ringbuf_t *rb, uint32_t idx)
{
    uint32_t base = block_off(rb, idx);
    uint32_t end  = base + rb->f->block_size;
    uint32_t off  = base + KRB_HDR_SZ;
    while (off + KRB_REC_HDR <= end) {
        uint8_t h[KRB_REC_HDR];
        if (rb->f->read(rb->f->ctx, off, h, KRB_REC_HDR) != 0) break;
        uint16_t len = (uint16_t)h[0] | ((uint16_t)h[1] << 8);
        if (len == 0xFFFF) break;                       /* erased => free */
        uint32_t adv = KRB_REC_HDR + len + KRB_REC_CRC;
        if (off + adv > end) break;
        off += adv;
    }
    return off;
}

bool tlm_rb_mount(tlm_ringbuf_t *rb, const tlm_flash_t *f)
{
    memset(rb, 0, sizeof *rb);
    rb->f = f;
    rb->blocks = f->size / f->block_size;
    if (rb->blocks < 2) return false;

    uint32_t best_seq = 0, best_idx = 0xFFFFFFFFu;
    uint32_t old_seq = 0xFFFFFFFFu, old_idx = 0xFFFFFFFFu;
    uint32_t valid = 0;

    for (uint32_t i = 0; i < rb->blocks; i++) {
        uint8_t h[KRB_HDR_SZ];
        uint32_t seq;
        if (f->read(f->ctx, i * f->block_size, h, KRB_HDR_SZ) != 0) continue;
        if (!hdr_parse(h, &seq)) continue;
        valid++;
        if (seq > best_seq) { best_seq = seq; best_idx = i; }
        if (seq < old_seq)  { old_seq = seq;  old_idx = i; }
    }

    if (valid == 0) return tlm_rb_format(rb, f);   /* virgin or wiped */

    rb->wr_block = best_idx;
    rb->seq = best_seq;
    rb->oldest_block = old_idx;
    rb->oldest_seq = old_seq;
    rb->wrapped = (valid == rb->blocks) && (best_seq > rb->blocks);
    rb->wr_off = scan_append_point(rb, best_idx);
    return true;
}

bool tlm_rb_append(tlm_ringbuf_t *rb, uint8_t type, uint8_t flags,
                     const void *payload, uint16_t len)
{
    if (len > KRB_MAX_REC) return false;
    uint32_t need = KRB_REC_HDR + len + KRB_REC_CRC;
    uint32_t end  = block_off(rb, rb->wr_block) + rb->f->block_size;

    /* Not enough room, or not enough room left to hold an end marker: rotate.
     * The +KRB_REC_HDR keeps a readable 0xFFFF terminator in the old block. */
    if (rb->wr_off + need + KRB_REC_HDR > end) {
        uint32_t next = (rb->wr_block + 1) % rb->blocks;
        if (next == rb->oldest_block) {
            /* The ring is full. Forget the oldest block — see the header. */
            rb->oldest_block = (rb->oldest_block + 1) % rb->blocks;
            rb->oldest_seq++;
            rb->wrapped = true;
        }
        if (!open_block(rb, next, rb->seq + 1)) return false;
    }

    uint8_t hdr[KRB_REC_HDR];
    hdr[0] = (uint8_t)len; hdr[1] = (uint8_t)(len >> 8);
    hdr[2] = type; hdr[3] = flags;

    uint16_t crc = tlm_crc16(hdr + 2, 2, 0xFFFF);
    crc = tlm_crc16(payload, len, crc);
    uint8_t crcb[2] = { (uint8_t)crc, (uint8_t)(crc >> 8) };

    if (rb->f->write(rb->f->ctx, rb->wr_off, hdr, KRB_REC_HDR) != 0) return false;
    if (len && rb->f->write(rb->f->ctx, rb->wr_off + KRB_REC_HDR, payload, len) != 0) return false;
    if (rb->f->write(rb->f->ctx, rb->wr_off + KRB_REC_HDR + len, crcb, 2) != 0) return false;

    rb->wr_off += need;
    rb->bytes_written += need;
    rb->records_written++;
    return true;
}

tlm_rb_pos_t tlm_rb_begin(const tlm_ringbuf_t *rb)
{
    tlm_rb_pos_t p = { rb->oldest_seq, block_off(rb, rb->oldest_block) + KRB_HDR_SZ };
    return p;
}

tlm_rb_pos_t tlm_rb_end(const tlm_ringbuf_t *rb)
{
    tlm_rb_pos_t p = { rb->seq, rb->wr_off };
    return p;
}

/* Map a sequence number to the block currently holding it, or blocks if the
 * data has since been recycled. */
static uint32_t block_of_seq(const tlm_ringbuf_t *rb, uint32_t seq)
{
    for (uint32_t i = 0; i < rb->blocks; i++) {
        uint8_t h[KRB_HDR_SZ]; uint32_t s;
        if (rb->f->read(rb->f->ctx, i * rb->f->block_size, h, KRB_HDR_SZ) != 0) continue;
        if (hdr_parse(h, &s) && s == seq) return i;
    }
    return rb->blocks;
}

bool tlm_rb_next(tlm_ringbuf_t *rb, tlm_rb_pos_t *pos,
                   uint8_t *type, uint8_t *flags, void *buf, uint16_t cap,
                   uint16_t *len)
{
    for (;;) {
        uint32_t idx = block_of_seq(rb, pos->seq);
        if (idx >= rb->blocks) {
            /* That sequence has been recycled. Resume from the oldest block we
             * still hold — data was lost, but the reader must not stall. */
            if (pos->seq >= rb->oldest_seq) return false;
            *pos = tlm_rb_begin(rb);
            continue;
        }
        uint32_t base = idx * rb->f->block_size;
        uint32_t end  = base + rb->f->block_size;
        if (pos->off < base + KRB_HDR_SZ) pos->off = base + KRB_HDR_SZ;

        if (pos->off + KRB_REC_HDR > end) goto next_block;

        uint8_t h[KRB_REC_HDR];
        if (rb->f->read(rb->f->ctx, pos->off, h, KRB_REC_HDR) != 0) return false;
        uint16_t l = (uint16_t)h[0] | ((uint16_t)h[1] << 8);
        if (l == 0xFFFF) goto next_block;                 /* end of this block */
        if (pos->off + KRB_REC_HDR + l + KRB_REC_CRC > end) goto next_block;
        if (l > cap) return false;

        uint8_t crcb[2];
        if (rb->f->read(rb->f->ctx, pos->off + KRB_REC_HDR, buf, l) != 0) return false;
        if (rb->f->read(rb->f->ctx, pos->off + KRB_REC_HDR + l, crcb, 2) != 0) return false;

        uint16_t want = (uint16_t)crcb[0] | ((uint16_t)crcb[1] << 8);
        uint16_t got = tlm_crc16(h + 2, 2, 0xFFFF);
        got = tlm_crc16(buf, l, got);
        if (got != want) {
            /* Framing is derived from the length field, which we can no longer
             * trust. Everything after this point in the block is unreadable;
             * skip to the next block rather than returning garbage. */
            rb->bad_records++;
            goto next_block;
        }

        *type = h[2]; *flags = h[3]; *len = l;
        pos->off += KRB_REC_HDR + l + KRB_REC_CRC;
        return true;

    next_block:
        if (pos->seq >= rb->seq) return false;            /* caught up */
        pos->seq++;
        pos->off = 0;                                      /* fixed up on entry */
    }
}

uint64_t tlm_rb_depth(const tlm_ringbuf_t *rb, tlm_rb_pos_t from)
{
    if (from.seq > rb->seq) return 0;
    uint64_t whole = (uint64_t)(rb->seq - from.seq);
    if (whole == 0) return rb->wr_off > from.off ? rb->wr_off - from.off : 0;
    uint32_t first_end = ((from.off / rb->f->block_size) + 1) * rb->f->block_size;
    uint64_t d = (first_end > from.off) ? (first_end - from.off) : 0;
    if (whole > 1) d += (whole - 1) * (uint64_t)(rb->f->block_size - KRB_HDR_SZ);
    d += rb->wr_off % rb->f->block_size;
    return d;
}
