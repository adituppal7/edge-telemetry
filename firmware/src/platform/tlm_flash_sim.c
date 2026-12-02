#include "tlm/tlm_flash.h"
#include <stdlib.h>
#include <string.h>

static int sim_read(void *ctx, uint32_t off, void *dst, uint32_t len)
{
    tlm_flash_sim_t *s = (tlm_flash_sim_t *)ctx;
    if (off + len > s->blocks * s->block_size) return -1;
    memcpy(dst, s->mem + off, len);
    return 0;
}

static int sim_write(void *ctx, uint32_t off, const void *src, uint32_t len)
{
    tlm_flash_sim_t *s = (tlm_flash_sim_t *)ctx;
    if (off + len > s->blocks * s->block_size) return -1;
    const uint8_t *p = (const uint8_t *)src;
    for (uint32_t i = 0; i < len; i++) {
        /* Real NAND ANDs with what is already there. If the caller believed it
         * was replacing a value, that belief is the bug — record it. */
        uint8_t after = s->mem[off + i] & p[i];
        if (after != p[i]) s->violations++;
        s->mem[off + i] = after;
    }
    return 0;
}

static int sim_erase(void *ctx, uint32_t block_off)
{
    tlm_flash_sim_t *s = (tlm_flash_sim_t *)ctx;
    if (block_off % s->block_size) return -1;
    if (block_off / s->block_size >= s->blocks) return -1;
    memset(s->mem + block_off, 0xFF, s->block_size);
    s->erase_count[block_off / s->block_size]++;
    return 0;
}

bool tlm_flash_sim_init(tlm_flash_t *f, tlm_flash_sim_t *sim,
                          uint32_t size, uint32_t block_size)
{
    memset(sim, 0, sizeof *sim);
    sim->blocks = size / block_size;
    sim->block_size = block_size;
    sim->mem = (uint8_t *)malloc(size);
    sim->erase_count = (uint32_t *)calloc(sim->blocks, sizeof(uint32_t));
    if (!sim->mem || !sim->erase_count) return false;
    memset(sim->mem, 0xFF, size);              /* virgin flash is all ones */

    f->read = sim_read; f->write = sim_write; f->erase = sim_erase;
    f->ctx = sim; f->size = size; f->block_size = block_size;
    return true;
}

void tlm_flash_sim_free(tlm_flash_sim_t *sim)
{
    free(sim->mem); free(sim->erase_count);
    sim->mem = NULL; sim->erase_count = NULL;
}

uint32_t tlm_flash_sim_wear_spread(const tlm_flash_sim_t *sim)
{
    uint32_t lo = 0xFFFFFFFFu, hi = 0;
    for (uint32_t i = 0; i < sim->blocks; i++) {
        if (sim->erase_count[i] < lo) lo = sim->erase_count[i];
        if (sim->erase_count[i] > hi) hi = sim->erase_count[i];
    }
    return sim->blocks ? hi - lo : 0;
}
