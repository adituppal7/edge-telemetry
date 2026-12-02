#include "tlm/tlm_edge.h"
#include <string.h>

/* A sample's dt comes from the monotonic clock, but the stream is not always
 * well behaved: flash replay, sleep/wake, a firmware restart. Clamp rather
 * than trust, and count what we clamped so a unit with a sick clock is
 * visible in the health record instead of quietly producing nonsense trips. */
#define DT_MAX_MS 120000u

void tlm_edge_init(tlm_edge_t *e, const tlm_config_t *cfg,
                     tlm_emit_fn emit, void *user)
{
    memset(e, 0, sizeof *e);
    e->cfg = cfg;
    e->emit = emit;
    e->user = user;
    tlm_trip_reset(&e->trip);
    tlm_overspeed_reset(&e->osp);
    tlm_launch_reset(&e->launch);
    tlm_interlock_init(&e->interlock, KI_RELEASED);
}

static void emit(tlm_edge_t *e, const tlm_event_t *ev)
{
    if (e->emit) e->emit(ev, e->user);
}

void tlm_edge_push(tlm_edge_t *e, const tlm_sample_t *s)
{
    uint32_t dt_ms = 1000;
    if (e->have_prev) {
        uint32_t d = s->t_mono_ms - e->prev_mono_ms;     /* wraps correctly */
        if (d == 0 || d > DT_MAX_MS) {
            e->n_dt_anomalies++;
            d = d == 0 ? 1000 : DT_MAX_MS;
        }
        dt_ms = d;
    }
    e->prev_mono_ms = s->t_mono_ms;
    e->have_prev = true;
    e->n_samples++;

    tlm_event_t ev;

    /* --- safety first, literally. The interlock runs before anything that
     * could take a long time, every tick, unconditionally. --------------- */
    if (tlm_interlock_tick(&e->interlock, e->cfg, s, dt_ms) || e->interlock.changed) {
        e->interlock.changed = false;
        ev.kind = KE_INTERLOCK;
        ev.u.interlock = e->interlock;
        emit(e, &ev);
    }

    /* --- fault edges. Report TRANSITIONS, not levels: a stuck over-temp bit
     * at 1 Hz would otherwise emit 86,400 identical events a day. -------- */
    if (s->fault_bits != e->last_fault_bits) {
        ev.kind = KE_FAULT;
        ev.u.fault.t_utc_ms     = s->t_utc_ms;
        ev.u.fault.bits_set     =  s->fault_bits & ~e->last_fault_bits;
        ev.u.fault.bits_cleared = ~s->fault_bits &  e->last_fault_bits;
        e->last_fault_bits = s->fault_bits;
        e->n_fault++;
        emit(e, &ev);
    }

    if (tlm_overspeed_push(&e->osp, e->cfg, s, dt_ms, &ev.u.overspeed)) {
        ev.kind = KE_OVERSPEED;
        e->n_overspeed++;
        emit(e, &ev);
    }

    if (tlm_launch_push(&e->launch, e->cfg, s, dt_ms, &ev.u.launch)) {
        ev.kind = KE_LAUNCH;
        e->n_launch++;
        emit(e, &ev);
    }

    if (tlm_trip_push(&e->trip, e->cfg, s, dt_ms, &ev.u.trip)) {
        ev.kind = KE_TRIP;
        e->n_trips++;
        emit(e, &ev);
    }
}

void tlm_edge_flush(tlm_edge_t *e)
{
    tlm_event_t ev;
    if (tlm_trip_flush(&e->trip, e->cfg, &ev.u.trip)) {
        ev.kind = KE_TRIP;
        e->n_trips++;
        emit(e, &ev);
    }
}
