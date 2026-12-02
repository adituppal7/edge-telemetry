/* tlm_signals.h — the dual-bus signal table. Two buses, one truth.
 *
 * This is the software half of dual-bus support. The peripheral driver (FDCAN
 * init at 500 and 250 kbps, filters, FIFO drain) needs silicon; everything
 * above it is here, and everything above it is where the bugs live.
 *
 * The problem it solves. A CAN decoder naturally keeps "last known value per
 * signal". That is correct until a bus goes quiet, at which point the last
 * known value is a LIE that never expires — the pack voltage from four minutes
 * ago still reads like a measurement. tlm_sample.h has always promised that
 * a signal "stale beyond its max-age must read as INVALID rather than as
 * zero". Until now nothing implemented that promise. This does.
 *
 * WHY "BUS" AND NOT "CAN". The second bus is assumed to be the BMS at
 * 250 kbps, but that assumption is the single biggest open risk in the
 * design: many e-scooter battery packs speak RS485 or plain UART rather
 * than CAN. If this one does, only the transport changes — the staleness
 * rules, the fusion and everything above it are identical. So the transport is
 * a property recorded per bus, not baked into the type names, and finding out
 * on the bench costs a config line instead of a rewrite.
 *
 * Why per-signal ages rather than one global timeout: the two buses run at
 * different rates by design. Motor-controller frames arrive every ~10-100 ms
 * on CAN-A at 500 kbps; BMS frames every ~1 s on CAN-B at 250 kbps. One
 * timeout would either declare the BMS dead constantly or let a dead motor
 * controller look alive for a second.
 *
 * Why this matters. A decoder that does not read the field a particular
 * firmware variant publishes reports "no pack current" while the data is
 * there all along. With this table that whole class of failure is structural:
 * a signal nothing writes is never fresh, so KV_PACK_I is never set, so
 * tlm_energy refuses to produce a number instead of producing a zero.
 * Without it, "0 A forever" looks exactly like "a bike that used no energy",
 * and the difference is invisible until someone goes looking.
 *
 * Bus-level health is tracked separately from signal-level freshness because
 * the two failures are different and the fix is different: a silent BUS is a
 * wiring or termination fault, a silent SIGNAL on a live bus is a
 * configuration fault. The daily report should be able to tell them apart.
 */
#ifndef TLM_SIGNALS_H
#define TLM_SIGNALS_H

#include <stdint.h>
#include <stdbool.h>
#include "tlm/tlm_sample.h"

typedef enum {
    /* An early assumption put the motor controller and the pack on SEPARATE
     * buses. On the target vehicle the controller, the cluster, the BMS and
     * the charger all share ONE 250 kbps bus; the second bus is an auxiliary
     * battery interface at 500 kbps.
     *
     * The old assumption was wrong in a way that mattered — it set the BMS
     * staleness budget at 3 s for frames that actually arrive every 100 ms,
     * so a pack that fell silent would have read as healthy for thirty missed
     * frames. */
    KBUS_A = 0,      /* vehicle bus: controller + cluster + BMS + charger,
                      * CAN 250 kbps                                          */
    KBUS_B = 1,      /* auxiliary battery interface, CAN 500 kbps.
                      * May turn out to be RS485/UART; see below.            */
    KBUS_COUNT = 2
} tlm_bus_t;

/* What physically carries a bus. Recorded so the health record says which
 * link went quiet in terms the person holding the multimeter recognises, and
 * so a fleet running mixed pack vendors can be told apart in one query. */
typedef enum {
    KTRANSPORT_UNKNOWN = 0,
    KTRANSPORT_CAN     = 1,
    KTRANSPORT_RS485   = 2,
    KTRANSPORT_UART    = 3
} tlm_transport_t;

typedef enum {
    KSIG_PACK_MV = 0,
    KSIG_PACK_MA,
    KSIG_MOTOR_RPM,
    KSIG_TORQUE_E2,
    KSIG_THROTTLE,
    KSIG_THROTTLE_B,      /* redundant channel — reserved for the VCU phase */
    KSIG_MOTOR_TEMP,
    KSIG_CTRL_TEMP,
    KSIG_GEAR,
    KSIG_REGEN,
    KSIG_IGNITION,
    KSIG_FAULTS,
    KSIG_SOC_PCT,

    /* ---- added with the confirmed signal mapping ------------------------
     * Appended, never inserted: the enum's numeric values are written into
     * stored diagnostics, so reordering would silently rewrite history. */

    /* The pack's voltage and current are reported TWICE, by two different
     * nodes: the BMS measures at the cells, the controller at its own
     * terminals. KSIG_PACK_MV / _MA carry the preferred value (BMS when it is
     * fresh, controller otherwise); these two keep the controller's own
     * reading so the pair can be compared. A persistent divergence is a
     * failing sensor or a bad cable, and is invisible if you only keep one. */
    KSIG_PACK_MV_CTRL,
    KSIG_PACK_MA_CTRL,

    KSIG_ODO_RAW,         /* raw odometer count; scale is configuration      */
    KSIG_SPEED_KPH,
    KSIG_CELL_MV_MAX,
    KSIG_CELL_MV_MIN,     /* the spread between these two is the real early
                           * warning that a pack is going bad               */
    KSIG_CELL_TEMP_MAX,
    KSIG_CELL_TEMP_MIN,
    KSIG_DISCHG_LIMIT_MA,
    KSIG_BMS_FAULT_LVL,   /* 0 none, 1 stop, 2 limp at 50 %, 3 alarm        */
    KSIG_BMS_ERR_CODE,
    KSIG_SIDE_STAND,
    KSIG_BRAKE,
    KSIG_PRND,            /* 0 P, 1 R, 2 N, 3 D                             */
    KSIG_CHARGING,
    KSIG_CHG_OUT_MV,
    KSIG_CHG_OUT_MA,
    KSIG__COUNT
} tlm_sig_t;

typedef struct {
    int32_t  value;
    uint32_t last_ms;
    uint32_t updates;
    uint8_t  bus;
    bool     ever_seen;
} tlm_sig_slot_t;

typedef struct {
    uint32_t last_rx_ms;
    uint32_t frames;
    uint32_t errors;          /* bus-off / error-passive / CRC on CAN;
                               * framing + parity on RS485 and UART           */
    uint32_t overruns;        /* FIFO or DMA drained too slowly               */
    uint8_t  transport;       /* tlm_transport_t                            */
    uint32_t baud;            /* 500000, 250000, 9600 … 0 until configured    */
    bool     ever_seen;
} tlm_bus_health_t;

typedef struct {
    tlm_sig_slot_t sig[KSIG__COUNT];
    tlm_bus_health_t bus[KBUS_COUNT];
    const uint16_t *max_age_ms;    /* per signal; TLM_SIG_MAX_AGE by default */
    uint32_t bus_silent_ms;        /* a bus quiet this long is declared down   */
} tlm_signals_t;

extern const uint16_t TLM_SIG_MAX_AGE[KSIG__COUNT];

void tlm_sig_init(tlm_signals_t *t);

/* Declare what each bus physically is. Called once at boot from config; the
 * transport is device configuration, not a compile-time constant, so one
 * firmware image covers a fleet with mixed pack vendors. */
void tlm_sig_set_transport(tlm_signals_t *t, tlm_bus_t bus,
                             tlm_transport_t transport, uint32_t baud);

/* Called by the decode layer when a frame — CAN, RS485 or UART — yields a
 * signal. */
void tlm_sig_set(tlm_signals_t *t, tlm_sig_t s, int32_t value,
                   tlm_bus_t bus, uint32_t now_ms);

/* Called per received frame, decoded or not — bus liveness is about the wire,
 * not about whether we understood what came over it. */
void tlm_sig_bus_frame(tlm_signals_t *t, tlm_bus_t bus, uint32_t now_ms);
void tlm_sig_bus_error(tlm_signals_t *t, tlm_bus_t bus, bool overrun);

bool tlm_sig_fresh(const tlm_signals_t *t, tlm_sig_t s, uint32_t now_ms);

/* Read a signal, but only if it is fresh. Returns false and leaves *out
 * untouched otherwise — the caller cannot accidentally use a stale value,
 * which is the same guarantee the validity bitmask gives the fused sample.
 * Signals decoded but not yet carried in tlm_sample_t (odometer, cell
 * voltages, cell temperatures) are reachable only through this. */
bool tlm_sig_get(const tlm_signals_t *t, tlm_sig_t s, uint32_t now_ms,
                   int32_t *out);
bool tlm_bus_up(const tlm_signals_t *t, tlm_bus_t bus, uint32_t now_ms);

/* Build the 1 Hz fused sample. Only signals that are FRESH set their validity
 * bit; GNSS and IMU fields are left untouched for the caller to fill. */
void tlm_sig_build(const tlm_signals_t *t, uint32_t now_ms,
                     int64_t t_utc_ms, bool clock_locked, tlm_sample_t *out);

#endif /* TLM_SIGNALS_H */
