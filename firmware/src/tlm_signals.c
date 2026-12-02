#include "tlm/tlm_signals.h"
#include <string.h>

/* Max age per signal, in milliseconds.
 *
 * Rule of thumb: about 5x the expected frame interval. Tight enough that a
 * dead source is caught within a sample or two, loose enough that ordinary
 * bus jitter and our own 1 Hz sampling phase do not cause flapping.
 *
 * Set against the real frame periods. An early guess for the BMS was out by
 * a factor of thirty: 3000 ms for frames that arrive every 100 ms, so a dead
 * pack would have read healthy through thirty missed frames.
 *
 *   controller frames ....  50 ms  -> 300-500 ms
 *   BMS frames ........... 100 ms  -> 500-1000 ms
 *   cluster frames ....... 250 ms  -> 1500 ms
 *   charger frames ...... 1000 ms  -> 5000 ms
 *
 * State signals (gear, PRND, side stand, brake) get a longer budget than
 * their frame rate implies. They change slowly and a single dropped frame
 * should not make the interlock think the side stand has moved. */
const uint16_t TLM_SIG_MAX_AGE[KSIG__COUNT] = {
    [KSIG_PACK_MV]         = 500,
    [KSIG_PACK_MA]         = 500,
    [KSIG_PACK_MV_CTRL]    = 500,
    [KSIG_PACK_MA_CTRL]    = 500,
    [KSIG_MOTOR_RPM]       = 300,
    [KSIG_TORQUE_E2]       = 500,   /* not in the confirmed set; reserved     */
    [KSIG_THROTTLE]        = 300,   /* the tightest: it feeds the VCU limit   */
    [KSIG_THROTTLE_B]      = 300,
    [KSIG_MOTOR_TEMP]      = 500,
    [KSIG_CTRL_TEMP]       = 500,
    [KSIG_GEAR]            = 1000,
    [KSIG_REGEN]           = 300,
    [KSIG_IGNITION]        = 5000,  /* no confirmed frame carries it yet      */
    [KSIG_FAULTS]          = 500,
    [KSIG_SOC_PCT]         = 1000,
    [KSIG_ODO_RAW]         = 1500,
    [KSIG_SPEED_KPH]       = 1500,
    [KSIG_CELL_MV_MAX]     = 1000,
    [KSIG_CELL_MV_MIN]     = 1000,
    [KSIG_CELL_TEMP_MAX]   = 1000,
    [KSIG_CELL_TEMP_MIN]   = 1000,
    [KSIG_DISCHG_LIMIT_MA] = 1000,
    [KSIG_BMS_FAULT_LVL]   = 1000,
    [KSIG_BMS_ERR_CODE]    = 1000,
    [KSIG_SIDE_STAND]      = 1000,
    [KSIG_BRAKE]           = 1000,
    [KSIG_PRND]            = 1000,
    [KSIG_CHARGING]        = 1000,
    [KSIG_CHG_OUT_MV]      = 5000,
    [KSIG_CHG_OUT_MA]      = 5000
};

void tlm_sig_init(tlm_signals_t *t)
{
    memset(t, 0, sizeof *t);
    t->max_age_ms = TLM_SIG_MAX_AGE;
    t->bus_silent_ms = 3000;
    /* Bus A is a finding, not an expectation: the vehicle bus is CAN at
     * 250 kbps. Bus B is still an expectation, so both its transport and its
     * rate stay overwritable from config. */
    tlm_sig_set_transport(t, KBUS_A, KTRANSPORT_CAN, 250000);
    tlm_sig_set_transport(t, KBUS_B, KTRANSPORT_CAN, 500000);
}

void tlm_sig_set_transport(tlm_signals_t *t, tlm_bus_t bus,
                             tlm_transport_t transport, uint32_t baud)
{
    if (bus >= KBUS_COUNT) return;
    t->bus[bus].transport = (uint8_t)transport;
    t->bus[bus].baud = baud;
}

void tlm_sig_set(tlm_signals_t *t, tlm_sig_t s, int32_t value,
                   tlm_bus_t bus, uint32_t now_ms)
{
    if (s >= KSIG__COUNT || bus >= KBUS_COUNT) return;
    tlm_sig_slot_t *sl = &t->sig[s];
    sl->value = value;
    sl->last_ms = now_ms;
    sl->bus = (uint8_t)bus;
    sl->updates++;
    sl->ever_seen = true;
}

void tlm_sig_bus_frame(tlm_signals_t *t, tlm_bus_t bus, uint32_t now_ms)
{
    if (bus >= KBUS_COUNT) return;
    t->bus[bus].last_rx_ms = now_ms;
    t->bus[bus].frames++;
    t->bus[bus].ever_seen = true;
}

void tlm_sig_bus_error(tlm_signals_t *t, tlm_bus_t bus, bool overrun)
{
    if (bus >= KBUS_COUNT) return;
    if (overrun) t->bus[bus].overruns++;
    else         t->bus[bus].errors++;
}

bool tlm_bus_up(const tlm_signals_t *t, tlm_bus_t bus, uint32_t now_ms)
{
    if (bus >= KBUS_COUNT) return false;
    const tlm_bus_health_t *b = &t->bus[bus];
    if (!b->ever_seen) return false;
    return (uint32_t)(now_ms - b->last_rx_ms) <= t->bus_silent_ms;
}

bool tlm_sig_fresh(const tlm_signals_t *t, tlm_sig_t s, uint32_t now_ms)
{
    if (s >= KSIG__COUNT) return false;
    const tlm_sig_slot_t *sl = &t->sig[s];
    if (!sl->ever_seen) return false;
    /* A signal cannot be fresher than the bus that carries it. If the wire has
     * gone quiet, every value on it is stale regardless of its own timer —
     * otherwise a slow signal keeps reading valid for seconds after the bus
     * it lives on has died. */
    if (!tlm_bus_up(t, (tlm_bus_t)sl->bus, now_ms)) return false;
    return (uint32_t)(now_ms - sl->last_ms) <= t->max_age_ms[s];
}

bool tlm_sig_get(const tlm_signals_t *t, tlm_sig_t s, uint32_t now_ms,
                   int32_t *out)
{
    if (!tlm_sig_fresh(t, s, now_ms)) return false;
    if (out) *out = t->sig[s].value;
    return true;
}

static int32_t val(const tlm_signals_t *t, tlm_sig_t s) { return t->sig[s].value; }

void tlm_sig_build(const tlm_signals_t *t, uint32_t now_ms,
                     int64_t t_utc_ms, bool clock_locked, tlm_sample_t *out)
{
    out->t_mono_ms = now_ms;
    out->t_utc_ms  = t_utc_ms;
    if (clock_locked) out->valid |= KV_CLOCK_UTC;

    if (tlm_sig_fresh(t, KSIG_PACK_MV, now_ms)) {
        out->pack_mv = (uint16_t)val(t, KSIG_PACK_MV); out->valid |= KV_PACK_V;
    }
    if (tlm_sig_fresh(t, KSIG_PACK_MA, now_ms)) {
        out->pack_ma = val(t, KSIG_PACK_MA); out->valid |= KV_PACK_I;
    }
    if (tlm_sig_fresh(t, KSIG_MOTOR_RPM, now_ms)) {
        out->motor_rpm = val(t, KSIG_MOTOR_RPM); out->valid |= KV_MOTOR_RPM;
    }
    if (tlm_sig_fresh(t, KSIG_TORQUE_E2, now_ms)) {
        out->torque_nm_e2 = (int16_t)val(t, KSIG_TORQUE_E2); out->valid |= KV_TORQUE;
    }
    if (tlm_sig_fresh(t, KSIG_THROTTLE, now_ms)) {
        out->throttle_pct = (uint8_t)val(t, KSIG_THROTTLE); out->valid |= KV_THROTTLE;
    }
    /* Temperatures travel together: reporting one without the other gives the
     * thermal derate a half-picture, which is worse than no picture. */
    if (tlm_sig_fresh(t, KSIG_MOTOR_TEMP, now_ms) &&
        tlm_sig_fresh(t, KSIG_CTRL_TEMP, now_ms)) {
        out->motor_temp_c = (int16_t)val(t, KSIG_MOTOR_TEMP);
        out->ctrl_temp_c  = (int16_t)val(t, KSIG_CTRL_TEMP);
        out->valid |= KV_TEMPS;
    }
    if (tlm_sig_fresh(t, KSIG_IGNITION, now_ms)) {
        out->ignition = val(t, KSIG_IGNITION) ? 1 : 0; out->valid |= KV_IGNITION;
    }
    if (tlm_sig_fresh(t, KSIG_REGEN, now_ms)) out->regen = val(t, KSIG_REGEN) ? 1 : 0;
    if (tlm_sig_fresh(t, KSIG_GEAR, now_ms))  out->gear  = (uint8_t)val(t, KSIG_GEAR);
    if (tlm_sig_fresh(t, KSIG_FAULTS, now_ms)) out->fault_bits = (uint32_t)val(t, KSIG_FAULTS);
}
