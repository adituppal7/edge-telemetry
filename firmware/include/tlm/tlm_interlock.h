/* tlm_interlock.h — the immobilise interlock. Read this whole comment.
 *
 * This is the one module in the codebase that can injure a person. Everything
 * else produces a wrong number; this produces a scooter that stops moving.
 *
 * DESIGN RULES, in priority order:
 *
 *  1. The interlock lives in FIRMWARE, not in the cloud. A cutoff command
 *     arrives over a network that drops, reorders and delays. The decision
 *     "is it safe to cut power right now" must be made by the thing that can
 *     see the speedometer, at the instant of actuation — not by a server that
 *     saw a 30-second-old position.
 *
 *  2. Cut the CRANK / ENABLE line, never the main contactor under load.
 *     Opening a contactor at 40 A into an inductive motor both arcs the
 *     contacts and can lock the rear wheel through regen braking. The crank
 *     line lets the vehicle coast.
 *
 *  3. A cutoff is a LATCH, not a pulse, and it must survive a reboot. If the
 *     unit browns out mid-immobilise and comes back released, a stolen bike
 *     rides away. The latch is persisted.
 *
 *  4. Release is unconditional and immediate. Every ambiguity resolves toward
 *     the vehicle being drivable. If the interlock state machine is ever in
 *     doubt, it releases.
 *
 *  5. Arming expires. A pending immobilise that never found a safe moment
 *     must not fire six hours later in traffic. It times out and reports back
 *     that it did not act.
 *
 * A command channel that reports success without acting is worse than one
 * that fails, because the operator believes it. Every state here is
 * observable and every transition is reported.
 */
#ifndef TLM_INTERLOCK_H
#define TLM_INTERLOCK_H

#include <stdint.h>
#include <stdbool.h>
#include "tlm/tlm_sample.h"
#include "tlm/tlm_config.h"

typedef enum {
    KI_RELEASED = 0,   /* vehicle drivable, nothing pending          */
    KI_PENDING  = 1,   /* cutoff requested, waiting for a safe moment */
    KI_ENGAGED  = 2,   /* crank line held open                        */
    KI_EXPIRED  = 3    /* request timed out without ever being safe   */
} tlm_interlock_state_t;

typedef enum {
    KI_R_NONE = 0,
    KI_R_MOVING,          /* above the speed gate            */
    KI_R_UNSTABLE,        /* below the gate but not for long enough */
    KI_R_NO_SPEED,        /* no trustworthy speed source — refuse   */
    KI_R_TIMEOUT
} tlm_interlock_reason_t;

typedef struct {
    tlm_interlock_state_t state;
    tlm_interlock_reason_t reason;
    uint32_t request_id;          /* echoed back so ops can match command to outcome */
    uint32_t safe_ms;             /* how long the safe condition has held */
    uint32_t pending_ms;
    uint32_t timeout_ms;
    bool     output_open;         /* the actual pin state we are driving */
    bool     changed;             /* set on any transition, for the uplink */
} tlm_interlock_t;

void tlm_interlock_init(tlm_interlock_t *k, tlm_interlock_state_t restored);

/* Ops asks for a cutoff. Does NOT actuate; it only arms. */
void tlm_interlock_request(tlm_interlock_t *k, uint32_t request_id,
                             uint32_t timeout_ms);

/* Release. Always succeeds, always immediate, never gated on anything. */
void tlm_interlock_release(tlm_interlock_t *k, uint32_t request_id);

/* Run at 1 Hz with the current sample. Returns true if the output pin state
 * changed and the caller must drive the relay. */
bool tlm_interlock_tick(tlm_interlock_t *k, const tlm_config_t *cfg,
                          const tlm_sample_t *s, uint32_t dt_ms);

const char *tlm_interlock_state_str(tlm_interlock_state_t st);
const char *tlm_interlock_reason_str(tlm_interlock_reason_t r);

#endif /* TLM_INTERLOCK_H */
