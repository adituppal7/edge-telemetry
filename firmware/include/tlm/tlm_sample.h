/* tlm_sample.h — the one fused sample the whole edge engine consumes.
 *
 * Everything above the uplink works on this struct and nothing else. CAN
 * decoding, GNSS parsing and IMU reads all converge here, stamped with ONE
 * clock. That is deliberate: when CAN and GPS come from different clocks they
 * almost never share a timestamp, which forces coarse time-bucketing and
 * smears every derived signal.
 *
 * Units are integer and explicit. No floats in the sample path: on STM32G0
 * there is no FPU, and more importantly integer units make the accumulators
 * exact — a float Wh accumulator ticking at 1 Hz for a 10-hour shift loses
 * real precision, an int64 mJ accumulator cannot.
 */
#ifndef TLM_SAMPLE_H
#define TLM_SAMPLE_H

#include <stdint.h>
#include <stdbool.h>

/* Which fields in this sample are fresh. A signal absent from the bus, or
 * stale beyond its max-age, must read as INVALID rather than as zero.
 *
 * This is not defensive decoration. If pack values arrive under a field name
 * the decoder does not read, every layer above it dutifully reports zero, and
 * code that treats "0 A" as a measurement cannot tell an idle bike from an
 * unread one. Carrying validity answers that question at the source. */
enum {
    KV_GPS_POS   = 1u << 0,   /* lat/lon/fix           */
    KV_GPS_SPEED = 1u << 1,   /* gps_speed_cms         */
    KV_GPS_ALT   = 1u << 2,
    KV_PACK_V    = 1u << 3,   /* pack_mv               */
    KV_PACK_I    = 1u << 4,   /* pack_ma               */
    KV_MOTOR_RPM = 1u << 5,
    KV_TORQUE    = 1u << 6,   /* torque_nm_e2          */
    KV_THROTTLE  = 1u << 7,
    KV_TEMPS     = 1u << 8,
    KV_IMU       = 1u << 9,
    KV_IGNITION  = 1u << 10,
    KV_CLOCK_UTC = 1u << 11   /* t_utc_ms is PPS-disciplined, not a guess */
};

typedef struct {
    /* --- time ----------------------------------------------------------- */
    uint32_t t_mono_ms;      /* device monotonic, never jumps, never wraps in a trip */
    int64_t  t_utc_ms;       /* PPS-disciplined UTC; only meaningful with KV_CLOCK_UTC */

    /* --- GNSS ----------------------------------------------------------- */
    int32_t  lat_e7;         /* 1e-7 deg */
    int32_t  lon_e7;         /* 1e-7 deg */
    uint16_t gps_speed_cms;  /* cm/s  (41.2 km/h -> 1144) */
    int16_t  alt_dm;         /* decimetres */
    uint16_t heading_cdeg;   /* 0.01 deg */
    uint8_t  fix;            /* 0 none, 2 = 2D, 3 = 3D */
    uint8_t  sats;
    uint16_t hdop_e2;        /* 0.01 */

    /* --- pack (CAN-B, 250 kbps) ----------------------------------------- */
    uint16_t pack_mv;        /* mV */
    int32_t  pack_ma;        /* mA. SIGNED: + discharge, - regen.
                              * Some feeds send current unsigned and put the
                              * sign elsewhere; we do not repeat that. */

    /* --- motor / controller (CAN-A, 500 kbps) --------------------------- */
    int32_t  motor_rpm;
    int16_t  torque_nm_e2;   /* 0.01 Nm, controller-reported */
    uint8_t  throttle_pct;   /* 0..100 */
    uint8_t  gear;
    int16_t  motor_temp_c;
    int16_t  ctrl_temp_c;

    /* --- IMU ------------------------------------------------------------ */
    int16_t  ax_mg, ay_mg, az_mg;  /* milli-g, x = forward */
    int16_t  gz_cdps;              /* 0.01 deg/s yaw */

    /* --- status --------------------------------------------------------- */
    uint8_t  ignition;
    uint8_t  regen;          /* controller says it is regenerating */
    uint32_t fault_bits;     /* see KF_* */
    uint32_t valid;          /* KV_* bitmask */
} tlm_sample_t;

/* Fault bits, one per error signal the current CAN contract already carries.
 * A server may sum these into a single fault count; we keep them separate so
 * a report can say WHICH fault, not just that there was one. */
enum {
    KF_MOTOR_ERR      = 1u << 0,
    KF_CONTROLLER_ERR = 1u << 1,
    KF_THROTTLE_ERR   = 1u << 2,
    KF_BRAKE_ERR      = 1u << 3,
    KF_HALL_ERR       = 1u << 4,
    KF_OVER_CURRENT   = 1u << 5,
    KF_OVER_VOLTAGE   = 1u << 6,
    KF_UNDER_VOLTAGE  = 1u << 7,
    KF_MOTOR_OVERTEMP = 1u << 8,
    KF_CTRL_OVERTEMP  = 1u << 9
};

static inline bool kv_has(const tlm_sample_t *s, uint32_t m) {
    return (s->valid & m) == m;
}

#endif /* TLM_SAMPLE_H */
