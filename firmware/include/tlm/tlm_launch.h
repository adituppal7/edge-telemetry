/* tlm_launch.h — payload mass from launch dynamics.
 *
 * THIS IS THE FEATURE 1 Hz EXISTS FOR.
 *
 * At 30 s, per-shift overload is not detectable: a single sample averages a
 * stop and an acceleration together, the speed-bin model comes out at
 * R^2 = 0.012, and the discriminator that was supposed to separate "heavy
 * load" from "soft tyre" (cost-per-stop) lands at -0.08 Wh/km per stop/km —
 * the wrong sign, i.e. pure noise. You cannot fix that with a better model.
 * The information is not in the data.
 *
 * The physics. Steady-state road load conflates mass with rolling resistance,
 * so a soft tyre and a heavy pillion look identical. During a hard launch the
 * inertial term m*a dominates everything else, so mass separates out:
 *
 *     F_traction = m*a  +  m*g*Crr  +  m*g*sin(theta)  +  0.5*rho*Cd*A*v^2
 *
 * Take the aero term to the left (it is small and known at 5-25 km/h), hold
 * the launch to flat ground so sin(theta) ~ 0, and what remains is linear:
 *
 *     y_i = F_i - 0.5*rho*Cd*A*v_i^2      (N)
 *     x_i = a_i + g*Crr                   (m/s^2)
 *     y   = m*x + c
 *
 * Least-squares slope over the window IS the mass. The intercept c absorbs
 * residual grade and Crr error and is reported as a diagnostic, not discarded.
 *
 * HONEST LIMITATION — read this before quoting a number in kg.
 * F_traction has two possible sources and they are not equally good:
 *
 *   (a) controller torque, F = T * gear / r_wheel. Clean, no efficiency term.
 *       Only usable once the controller's torque signal is confirmed to be
 *       real Nm and not a percentage.
 *   (b) electrical power, F = eff * V * I / v. Always available, but carries
 *       the drivetrain efficiency, which we do not know precisely and which
 *       varies with speed and temperature.
 *
 * Via (b) the slope is really m/eff, not m. It is a CONSISTENT bias: the same
 * bike on the same day with the same rider gives the same wrong number. So it
 * is a valid RELATIVE index — "this shift is 30% heavier than this bike's
 * baseline" is true; "this rider is carrying 47 kg" is not, until a known-mass
 * calibration ride fixes eff. The estimate carries its own source tag so the
 * server never has to guess which it is looking at.
 *
 * What makes it worth the trouble anyway: a is measured by the IMU and v by
 * GNSS Doppler. NEITHER depends on tyre pressure. That is exactly the
 * ambiguity the 30 s energy data cannot resolve.
 */
#ifndef TLM_LAUNCH_H
#define TLM_LAUNCH_H

#include <stdint.h>
#include <stdbool.h>
#include "tlm/tlm_sample.h"
#include "tlm/tlm_config.h"

#define TLM_LAUNCH_MAX_PTS 64      /* 6.4 s at 10 Hz — a launch is ~2-3 s */

typedef enum {
    KL_SRC_NONE = 0,
    KL_SRC_TORQUE = 1,               /* (a) — absolute, trustworthy */
    KL_SRC_POWER  = 2                /* (b) — relative index, biased by 1/eff */
} tlm_launch_src_t;

/* Which estimator produced the number.
 *
 * OLS is preferred: fitting y = m*x + c estimates the residual grade and Crr
 * error into the intercept instead of into the mass. But OLS needs SPREAD in
 * x, and x is (a + g*Crr) — so a launch held at constant acceleration gives
 * the regression exactly zero leverage and no slope exists at all. That is not
 * a hypothetical: a rider pinning the throttle on a torque-limited controller
 * produces very nearly constant a, and the estimator would silently return
 * nothing for the hardest launches — the very ones worth measuring.
 *
 * So the per-sample ratio m_i = y_i / x_i, medianed, is always computed as the
 * fallback. Its weakness is the mirror of the OLS's strength: a residual grade
 * theta biases it by m*g*sin(theta)/x, roughly 18% at the 2 deg pitch gate and
 * proportionally less on flatter ground. Both numbers are uploaded; their
 * agreement is itself a quality signal. */
typedef enum {
    KL_M_OLS    = 1,                 /* slope of y = m*x + c   */
    KL_M_MEDIAN = 2                  /* median of y_i / x_i    */
} tlm_launch_method_t;

typedef struct {
    int64_t  t_utc_ms;
    int32_t  mass_kg_e3;             /* reported TOTAL mass (bike+rider+load), 1e-3 kg */
    int32_t  mass_median_kg_e3;      /* the ratio estimate, always computed */
    int32_t  mass_ols_kg_e3;         /* the OLS estimate, 0 when there was no leverage */
    int32_t  payload_kg_e3;          /* mass - kerb; can be negative if eff is off */
    int32_t  intercept_n_e3;         /* OLS intercept, N — grade/Crr residual */
    int32_t  x_spread_e3;            /* max(x) - min(x); this is the leverage */
    uint16_t r2_e4;
    uint8_t  n_points;
    uint8_t  src;                    /* tlm_launch_src_t    */
    uint8_t  method;                 /* tlm_launch_method_t */
    int16_t  pitch_cdeg;             /* measured at standstill, before the launch */
    uint16_t v_lo_cms, v_hi_cms;
} tlm_launch_est_t;

typedef enum { KLS_IDLE, KLS_ARMED, KLS_CAPTURING } tlm_launch_state_t;

typedef struct {
    tlm_launch_state_t state;
    int16_t  pitch_cdeg;             /* latched while stationary */
    uint32_t still_ms;
    uint32_t capture_ms;
    uint8_t  n;
    uint8_t  src;
    /* Captured window. Kept as raw pairs rather than running sums so the fit
     * can reject outliers and so the window itself can be uploaded for
     * offline refitting — the first hundred of these are how we learn what
     * eff actually is. */
    int32_t  x_e3[TLM_LAUNCH_MAX_PTS];   /* (a + g*Crr), 1e-3 m/s^2 */
    int32_t  y_e3[TLM_LAUNCH_MAX_PTS];   /* F - aero,    1e-3 N     */
    uint16_t v_cms[TLM_LAUNCH_MAX_PTS];
    uint16_t prev_speed_cms;
    bool     have_prev_speed;
} tlm_launch_t;

void tlm_launch_reset(tlm_launch_t *l);

/* Feed a sample. Returns true and fills `out` when a launch completes and the
 * fit passes its gates. dt_ms is the interval since the previous sample —
 * the detector runs on the 1 Hz stream and asks the sampler to burst to 10 Hz
 * while capturing (see tlm_launch_wants_burst). */
bool tlm_launch_push(tlm_launch_t *l, const tlm_config_t *cfg,
                       const tlm_sample_t *s, uint32_t dt_ms,
                       tlm_launch_est_t *out);

static inline bool tlm_launch_wants_burst(const tlm_launch_t *l) {
    return l->state == KLS_ARMED || l->state == KLS_CAPTURING;
}

#endif /* TLM_LAUNCH_H */
