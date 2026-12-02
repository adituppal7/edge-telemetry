#include "tlm/tlm_interlock.h"
#include <string.h>

void tlm_interlock_init(tlm_interlock_t *k, tlm_interlock_state_t restored)
{
    memset(k, 0, sizeof *k);
    /* Rule 3: a persisted ENGAGED latch comes back ENGAGED. Any other persisted
     * value — including a PENDING that was interrupted by the reboot — comes
     * back RELEASED. A pending request did not survive; ops can re-issue it.
     * Resuming a pending cutoff across a reboot would mean actuating on a
     * decision nobody is watching. */
    if (restored == KI_ENGAGED) {
        k->state = KI_ENGAGED;
        k->output_open = true;
    } else {
        k->state = KI_RELEASED;
        k->output_open = false;
    }
}

void tlm_interlock_request(tlm_interlock_t *k, uint32_t request_id,
                             uint32_t timeout_ms)
{
    if (k->state == KI_ENGAGED) { k->request_id = request_id; return; }
    k->state      = KI_PENDING;
    k->reason     = KI_R_NONE;
    k->request_id = request_id;
    k->timeout_ms = timeout_ms ? timeout_ms : 3600000u;   /* 1 h default */
    k->pending_ms = 0;
    k->safe_ms    = 0;
    k->changed    = true;
}

void tlm_interlock_release(tlm_interlock_t *k, uint32_t request_id)
{
    /* Rule 4. No speed check, no state check, no timeout. */
    bool was = k->output_open || k->state != KI_RELEASED;
    k->state       = KI_RELEASED;
    k->reason      = KI_R_NONE;
    k->request_id  = request_id;
    k->output_open = false;
    k->safe_ms     = 0;
    k->pending_ms  = 0;
    if (was) k->changed = true;
}

bool tlm_interlock_tick(tlm_interlock_t *k, const tlm_config_t *cfg,
                          const tlm_sample_t *s, uint32_t dt_ms)
{
    bool before = k->output_open;

    if (k->state != KI_PENDING) return false;

    k->pending_ms += dt_ms;
    if (k->pending_ms >= k->timeout_ms) {
        /* Rule 5. Never fire a stale request. */
        k->state  = KI_EXPIRED;
        k->reason = KI_R_TIMEOUT;
        k->changed = true;
        return false;
    }

    /* The speed gate. We require a POSITIVE measurement of low speed, not the
     * absence of a measurement of high speed. No GNSS fix means we do not know
     * whether the bike is moving, and "do not know" must never authorise a
     * cutoff. This is the difference between a safe default and a convenient
     * one. */
    bool slow;
    if (kv_has(s, KV_GPS_SPEED) && s->fix >= 2) {
        slow = s->gps_speed_cms <= cfg->immob_max_speed_cms;
        /* Corroborate with the motor when we have it: a stationary GNSS fix
         * with 900 RPM on the motor means the fix is stale, not that the bike
         * is parked. */
        if (slow && kv_has(s, KV_MOTOR_RPM)) {
            int32_t rpm = s->motor_rpm < 0 ? -s->motor_rpm : s->motor_rpm;
            uint64_t cms = ((uint64_t)rpm * (uint64_t)cfg->kmph_per_rpm_e6) / 36000u;
            if (cms > cfg->immob_max_speed_cms) slow = false;
        }
        if (!slow) k->reason = KI_R_MOVING;
    } else if (kv_has(s, KV_MOTOR_RPM)) {
        /* GNSS-denied (basement, parking garage). The motor is a real speed
         * source; allow it, but it is the only fallback. */
        int32_t rpm = s->motor_rpm < 0 ? -s->motor_rpm : s->motor_rpm;
        uint64_t cms = ((uint64_t)rpm * (uint64_t)cfg->kmph_per_rpm_e6) / 36000u;
        slow = cms <= cfg->immob_max_speed_cms;
        if (!slow) k->reason = KI_R_MOVING;
    } else {
        k->safe_ms = 0;
        k->reason  = KI_R_NO_SPEED;
        return false;
    }

    if (!slow) { k->safe_ms = 0; return false; }

    k->safe_ms += dt_ms;
    if (k->safe_ms < cfg->immob_stable_ms) {
        k->reason = KI_R_UNSTABLE;
        return false;
    }

    k->state       = KI_ENGAGED;
    k->reason      = KI_R_NONE;
    k->output_open = true;
    k->changed     = true;
    return k->output_open != before;
}

const char *tlm_interlock_state_str(tlm_interlock_state_t st)
{
    switch (st) {
    case KI_RELEASED: return "released";
    case KI_PENDING:  return "pending";
    case KI_ENGAGED:  return "engaged";
    case KI_EXPIRED:  return "expired";
    }
    return "?";
}

const char *tlm_interlock_reason_str(tlm_interlock_reason_t r)
{
    switch (r) {
    case KI_R_NONE:     return "";
    case KI_R_MOVING:   return "vehicle_moving";
    case KI_R_UNSTABLE: return "not_stable_yet";
    case KI_R_NO_SPEED: return "no_speed_source";
    case KI_R_TIMEOUT:  return "timed_out";
    }
    return "?";
}
