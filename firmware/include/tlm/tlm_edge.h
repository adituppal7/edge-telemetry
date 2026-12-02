/* tlm_edge.h — the edge engine. One entry point, one sample at a time.
 *
 * This is the whole reason for local memory and on-device compute: the device
 * consumes 86,400 samples a day and emits a few dozen conclusions. At 1 Hz,
 * raw is ~26 MB/vehicle/day; conclusions are ~50 kB/day. That 500x is not an
 * optimisation, it is the difference between an IoT SIM plan that exists and
 * one that does not.
 *
 * Deliberately free of: malloc, file I/O, sockets, RTOS calls, and time().
 * It is a pure function of the sample stream, which is what lets the exact
 * same object code run on the bench, on the bike, and against recorded
 * telemetry on a laptop.
 */
#ifndef TLM_EDGE_H
#define TLM_EDGE_H

#include "tlm/tlm_sample.h"
#include "tlm/tlm_config.h"
#include "tlm/tlm_trip.h"
#include "tlm/tlm_overspeed.h"
#include "tlm/tlm_launch.h"
#include "tlm/tlm_interlock.h"

typedef enum {
    KE_TRIP = 1,
    KE_OVERSPEED,
    KE_LAUNCH,
    KE_FAULT,
    KE_INTERLOCK
} tlm_event_kind_t;

typedef struct {
    int64_t t_utc_ms;
    uint32_t bits_set;      /* newly asserted fault bits */
    uint32_t bits_cleared;
} tlm_fault_evt_t;

typedef struct {
    tlm_event_kind_t kind;
    union {
        tlm_trip_t          trip;
        tlm_overspeed_evt_t overspeed;
        tlm_launch_est_t    launch;
        tlm_fault_evt_t     fault;
        tlm_interlock_t     interlock;
    } u;
} tlm_event_t;

typedef void (*tlm_emit_fn)(const tlm_event_t *ev, void *user);

typedef struct {
    const tlm_config_t *cfg;
    tlm_emit_fn emit;
    void *user;

    tlm_tripper_t   trip;
    tlm_overspeed_t osp;
    tlm_launch_t    launch;
    tlm_interlock_t interlock;

    uint32_t last_fault_bits;
    uint32_t prev_mono_ms;
    bool     have_prev;

    /* counters for the health record */
    uint64_t n_samples;
    uint32_t n_trips, n_overspeed, n_launch, n_fault;
    uint32_t n_dt_anomalies;   /* clock went backwards or jumped */
} tlm_edge_t;

void tlm_edge_init(tlm_edge_t *e, const tlm_config_t *cfg,
                     tlm_emit_fn emit, void *user);

/* Feed one sample. dt is derived from the sample's own monotonic clock, so a
 * gap in the stream (coverage hole, sleep, replay of stored data) is handled
 * identically to live data. */
void tlm_edge_push(tlm_edge_t *e, const tlm_sample_t *s);

/* Close everything out — ignition off, shutdown, or end of a replay file. */
void tlm_edge_flush(tlm_edge_t *e);

/* True when the sampler should burst to 10 Hz. The edge engine, not the
 * sampler, decides when the extra resolution is worth the flash write. */
static inline bool tlm_edge_wants_burst(const tlm_edge_t *e) {
    return tlm_launch_wants_burst(&e->launch);
}

#endif /* TLM_EDGE_H */
