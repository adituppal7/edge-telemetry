#include "tlm/tlm_config.h"

const tlm_config_t TLM_CFG_DEFAULT = {
    /* Measured on the target vehicle (km/h = rpm * 0.023). */
    .kmph_per_rpm_e6     = 23000,

    /* ESTIMATED — 90/90-10 tyre, must be confirmed on the bench. */
    .wheel_radius_mm     = 230,
    .gear_ratio_e3       = 1000,     /* hub motor, direct drive */
    .drivetrain_eff_e3   = 850,

    /* LITERATURE values. Crr and CdA are the two knobs the launch estimator is
     * least sensitive to (inertia dominates during a hard launch) which is
     * precisely why the launch method is worth having. */
    .crr_e5              = 1200,
    .cda_e4              = 6000,
    .air_density_e4      = 11840,
    .kerb_mass_kg        = 95,

    /* Same thresholds as the server-side detector, on purpose. */
    .trip_gap_s          = 300,
    .moving_speed_cms    = 83,       /* 3 km/h */
    .trip_min_moving_s   = 300,
    .trip_min_dist_m     = 2000,

    .overspeed_on_cms    = 1667,     /* 60 km/h */
    .overspeed_off_cms   = 1528,     /* 55 km/h */
    .overspeed_min_s     = 5,

    .gps_max_step_cms    = 4167,     /* 150 km/h — physically impossible here */
    .gps_max_hdop_e2     = 500,      /* HDOP 5.0 */
    .gps_min_sats        = 5,
    .gps_max_gap_ms      = 120000,   /* 2 min */

    .launch_throttle_pct = 80,
    .launch_v_lo_cms     = 139,      /* 5 km/h  */
    .launch_v_hi_cms     = 694,      /* 25 km/h */
    .launch_max_pitch_cdeg = 200,    /* 2.00 deg */
    .launch_min_samples  = 12,
    .launch_min_r2_e4    = 8500,

    .immob_max_speed_cms = 83,       /* 3 km/h */
    .immob_stable_ms     = 5000
};
