/* tlm_config.h — per-vehicle calibration and edge thresholds.
 *
 * Every number a physicist would call a "constant" lives here, not inline in
 * the algorithms, because these are per-model and will be wrong on the first
 * bike we fit. Shipped in the device config blob, updatable over the air
 * WITHOUT a firmware build.
 */
#ifndef TLM_CONFIG_H
#define TLM_CONFIG_H

#include <stdint.h>

typedef struct {
    /* --- drivetrain ----------------------------------------------------- */
    /* km/h per motor RPM, used as the GPS-less distance fallback. Stored in
     * 1e-6 units so it is an integer: 0.023 -> 23000. */
    int32_t  kmph_per_rpm_e6;
    int32_t  wheel_radius_mm;      /* loaded radius, for the torque path  */
    int32_t  gear_ratio_e3;        /* motor:wheel, 1e-3 units             */
    int32_t  drivetrain_eff_e3;    /* electrical -> tractive, 1e-3 (850 = 0.85) */

    /* --- road load ------------------------------------------------------ */
    int32_t  crr_e5;               /* rolling resistance coeff, 1e-5 (1200 = 0.012) */
    int32_t  cda_e4;               /* Cd*A in m^2, 1e-4 (6000 = 0.60 m^2) */
    int32_t  air_density_e4;       /* kg/m^3, 1e-4 (11840 = 1.184)        */
    int32_t  kerb_mass_kg;         /* bike + battery, no rider            */

    /* --- trip segmentation ---------------------------------------------- */
    /* 5-minute gap, the same rule the server-side trip detector uses. Keeping
     * the device and the server on the SAME segmentation rule is what makes
     * the parity check meaningful. */
    uint32_t trip_gap_s;
    uint16_t moving_speed_cms;     /* > this = moving. SQL uses speed > 3 km/h -> 83 cm/s */
    uint32_t trip_min_moving_s;    /* drop trips shorter than this   (SQL: 5 min) */
    uint32_t trip_min_dist_m;      /* drop trips shorter than this   (SQL: 2 km) */

    /* --- overspeed ------------------------------------------------------ */
    uint16_t overspeed_on_cms;     /* enter above this   */
    uint16_t overspeed_off_cms;    /* leave below this — hysteresis, or GPS noise
                                    * at the threshold emits a hundred events */
    uint32_t overspeed_min_s;

    /* --- GPS sanity ----------------------------------------------------- */
    /* Third-party odometer feeds can report impossible days (hundreds of km,
     * or a start reading below the previous day's end). We never trust a
     * displacement we cannot corroborate. */
    uint16_t gps_max_step_cms;     /* implied speed above this -> reject segment */
    uint16_t gps_max_hdop_e2;
    uint16_t gps_min_sats;
    /* Longest outage we will still bridge. Beyond this the straight line
     * between two fixes is a guess, not a measurement: the implied-speed gate
     * cannot catch it because a 5 km jump across a 13-hour modem outage works
     * out to 0.4 km/h and looks perfectly reasonable. Found by replaying real
     * telemetry, where GPS gaps of up to 46,770 s occur. */
    uint32_t gps_max_gap_ms;

    /* --- launch-dynamics estimator -------------------------------------- */
    uint8_t  launch_throttle_pct;  /* arm above this throttle      */
    uint16_t launch_v_lo_cms;      /* window opens at this speed   */
    uint16_t launch_v_hi_cms;      /* window closes at this speed  */
    int16_t  launch_max_pitch_cdeg;/* measured while STATIONARY before the launch */
    uint8_t  launch_min_samples;
    uint16_t launch_min_r2_e4;     /* fit quality gate, 1e-4 (8500 = 0.85) */

    /* --- immobilise interlock (the dangerous one) ----------------------- */
    uint16_t immob_max_speed_cms;  /* refuse cutoff above this  (3 km/h -> 83) */
    uint32_t immob_stable_ms;      /* ...and it must hold this long */
} tlm_config_t;

/* Defaults: measured values where a measurement exists, and clearly labelled
 * where they do not. */
extern const tlm_config_t TLM_CFG_DEFAULT;

#endif /* TLM_CONFIG_H */
