/* tlm_ringbuf.h — append-only record ring over raw NAND.
 *
 * Local storage is what makes store-and-forward work. The device must survive
 * a dead SIM, a coverage hole, a backend outage or a credential rotation
 * without losing a sample. Without it, a server-side stall of a few days
 * means the data for those days is simply gone.
 *
 * Structure. The region is a circle of erase blocks. Each block carries a
 * header with a monotonically increasing sequence number; records are appended
 * after it until the block is full, then the next block is erased and opened.
 *
 *   [block hdr][rec][rec][rec]...[0xFFFF marks the end][unwritten 0xFF...]
 *
 * Why block-sequential rather than a byte-offset ring:
 *   - Erase granularity IS the block, so the unit of forgetting should be too.
 *   - Wear levelling is then free: the write head rotates, so every block sees
 *     the same number of erases. No separate wear-levelling layer to get wrong.
 *   - A corrupted block costs one block, not the whole ring.
 *   - Mounting is a scan of N block headers, not a search over the region.
 *
 * When the ring wraps it ERASES THE OLDEST BLOCK and keeps going. Losing the
 * oldest data under pressure is correct for telemetry: a device that stops
 * recording because its buffer is full has failed, while one that drops
 * last month's samples to keep this minute's has merely aged.
 */
#ifndef TLM_RINGBUF_H
#define TLM_RINGBUF_H

#include <stdint.h>
#include <stdbool.h>
#include "tlm/tlm_flash.h"

#define KRB_MAGIC   0x424E524Bu    /* "KRNB" */
#define KRB_VERSION 1
#define KRB_HDR_SZ  16
#define KRB_REC_HDR 4              /* len:u16, type:u8, flags:u8 */
#define KRB_REC_CRC 2
#define KRB_MAX_REC 1024

typedef struct {
    const tlm_flash_t *f;
    uint32_t blocks;
    uint32_t wr_block;        /* block index currently being appended to */
    uint32_t wr_off;          /* absolute byte offset of the next record   */
    uint32_t seq;             /* sequence of wr_block                      */
    uint32_t oldest_block;
    uint32_t oldest_seq;
    bool     wrapped;         /* has the ring ever overwritten a block?    */
    uint32_t bad_records;     /* CRC failures seen during replay           */
    uint64_t bytes_written;
    uint32_t records_written;
} tlm_ringbuf_t;

/* A position in the ring, stable across reboots. */
typedef struct { uint32_t seq; uint32_t off; } tlm_rb_pos_t;

bool tlm_rb_mount(tlm_ringbuf_t *rb, const tlm_flash_t *f);
bool tlm_rb_format(tlm_ringbuf_t *rb, const tlm_flash_t *f);

/* Append one record. Returns false only on a hardware error or an oversized
 * record — a full ring is not an error, it recycles. */
bool tlm_rb_append(tlm_ringbuf_t *rb, uint8_t type, uint8_t flags,
                     const void *payload, uint16_t len);

/* Oldest readable position. */
tlm_rb_pos_t tlm_rb_begin(const tlm_ringbuf_t *rb);
/* Current append point — everything before it is readable. */
tlm_rb_pos_t tlm_rb_end(const tlm_ringbuf_t *rb);

/* Read the record at `pos` and advance it. Returns false at the end of the
 * written data. A CRC failure skips the REST OF THAT BLOCK (the framing can no
 * longer be trusted) and counts it, rather than returning garbage. */
bool tlm_rb_next(tlm_ringbuf_t *rb, tlm_rb_pos_t *pos,
                   uint8_t *type, uint8_t *flags, void *buf, uint16_t cap,
                   uint16_t *len);

/* How many bytes are readable between two positions (approximate; counts whole
 * blocks plus the partial ends). Used for buffer-depth health reporting. */
uint64_t tlm_rb_depth(const tlm_ringbuf_t *rb, tlm_rb_pos_t from);

uint16_t tlm_crc16(const void *data, uint32_t len, uint16_t seed);

#endif /* TLM_RINGBUF_H */
