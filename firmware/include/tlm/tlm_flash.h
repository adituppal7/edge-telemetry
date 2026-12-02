/* tlm_flash.h — the only thing the storage layer knows about hardware.
 *
 * Three operations, because that is what NAND actually offers: read anywhere,
 * write once per erased region, erase a whole block. Everything above this
 * interface is portable C and runs in the host tests against a simulator that
 * enforces the same rules — including the one that bites everybody:
 *
 *   A WRITE CAN ONLY CLEAR BITS. Writing over un-erased flash does not replace
 *   the old value, it ANDs with it.
 *
 * The simulator enforces exactly that, so a write-without-erase bug fails on a
 * laptop instead of corrupting a month of telemetry on a bike in the field.
 */
#ifndef TLM_FLASH_H
#define TLM_FLASH_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef struct tlm_flash {
    int (*read)(void *ctx, uint32_t off, void *dst, uint32_t len);
    int (*write)(void *ctx, uint32_t off, const void *src, uint32_t len);
    int (*erase)(void *ctx, uint32_t block_off);     /* one block */
    void    *ctx;
    uint32_t size;          /* total region, a whole number of blocks */
    uint32_t block_size;    /* erase unit — 128 KB on W25N01GV */
} tlm_flash_t;

/* Host simulator. Also the wear-levelling oracle: erase_count per block lets a
 * test assert that the ring really does spread erases evenly instead of
 * grinding one block to death. */
typedef struct {
    uint8_t  *mem;
    uint32_t *erase_count;
    uint32_t  blocks;
    uint32_t  block_size;
    uint32_t  violations;   /* writes that tried to set a cleared bit back to 1 */
} tlm_flash_sim_t;

bool tlm_flash_sim_init(tlm_flash_t *f, tlm_flash_sim_t *sim,
                          uint32_t size, uint32_t block_size);
void tlm_flash_sim_free(tlm_flash_sim_t *sim);
/* Spread of erase counts across blocks; 0 means perfectly level. */
uint32_t tlm_flash_sim_wear_spread(const tlm_flash_sim_t *sim);

#endif /* TLM_FLASH_H */
