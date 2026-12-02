#include "ktest.h"
#include <string.h>
#include <math.h>
#include "tlm/tlm_edge.h"

#define G 9.80665

static tlm_sample_t mk(uint32_t t_ms)
{
    tlm_sample_t s; memset(&s, 0, sizeof s);
    s.t_mono_ms = t_ms;
    s.t_utc_ms  = 1788000000000ll + t_ms;
    s.fix = 3; s.sats = 10; s.hdop_e2 = 100; s.ignition = 1;
    s.valid = KV_GPS_POS | KV_GPS_SPEED | KV_CLOCK_UTC | KV_IGNITION;
    return s;
}

struct cap { int trips; int launches; tlm_trip_t last_trip; tlm_launch_est_t last_launch; };
static void on_event(const tlm_event_t *ev, void *u)
{
    struct cap *c = (struct cap *)u;
    if (ev->kind == KE_TRIP)   { c->trips++;   c->last_trip = ev->u.trip; }
    if (ev->kind == KE_LAUNCH) { c->launches++; c->last_launch = ev->u.launch; }
}

void test_trip(void)
{
    SUITE("trip segmentation");
    tlm_config_t cfg = TLM_CFG_DEFAULT;
    struct cap c; tlm_edge_t e;

    /* Two 20-minute rides separated by a 10-minute stop. The 5-minute gap rule
     * must cut them in two. A looser 45-minute rule would chain a whole day
     * into a single giant "ride". */
    memset(&c, 0, sizeof c);
    tlm_edge_init(&e, &cfg, on_event, &c);
    uint32_t t = 0; int32_t lat = 486000000;
    for (int leg = 0; leg < 2; leg++) {
        for (int i = 0; i < 1200; i++) {            /* 20 min moving at 30 km/h */
            tlm_sample_t s = mk(t); t += 1000;
            s.gps_speed_cms = 833; s.lat_e7 = lat; lat += 749;   /* ~8.33 m/s */
            s.valid |= KV_MOTOR_RPM; s.motor_rpm = 1304;
            tlm_edge_push(&e, &s);
        }
        if (leg == 0) for (int i = 0; i < 600; i++) {  /* 10 min parked */
            tlm_sample_t s = mk(t); t += 1000;
            s.gps_speed_cms = 0; s.lat_e7 = lat;
            s.valid |= KV_MOTOR_RPM; s.motor_rpm = 0;
            tlm_edge_push(&e, &s);
        }
    }
    tlm_edge_flush(&e);
    CHECK(c.trips == 2, "5-min gap splits the day, got %d trips", c.trips);
    CHECK_NEAR(c.last_trip.dist_gps_m / 1000.0, 10.0, 0.4, "leg distance km");
    CHECK_NEAR(c.last_trip.moving_s, 1200, 5, "moving seconds");
    /* The trip must NOT absorb the 5 minutes of standing still that triggered
     * the close. */
    CHECK(c.last_trip.idle_s < 10, "gap trimmed off the end, idle=%u", c.last_trip.idle_s);

    /* A 200 m shuffle around the yard is not a trip. */
    memset(&c, 0, sizeof c);
    tlm_edge_init(&e, &cfg, on_event, &c);
    t = 0; lat = 486000000;
    for (int i = 0; i < 60; i++) {
        tlm_sample_t s = mk(t); t += 1000;
        s.gps_speed_cms = 400; s.lat_e7 = lat; lat += 360;
        tlm_edge_push(&e, &s);
    }
    tlm_edge_flush(&e);
    CHECK(c.trips == 0, "sub-threshold shuffle dropped, got %d", c.trips);

    /* GPS-denied ride: no fix at all, motor turning. The trip must still exist
     * and be flagged wheel-only rather than silently reporting 0 km. */
    memset(&c, 0, sizeof c);
    tlm_edge_init(&e, &cfg, on_event, &c);
    t = 0;
    for (int i = 0; i < 1800; i++) {
        tlm_sample_t s = mk(t); t += 1000;
        s.valid = KV_CLOCK_UTC | KV_IGNITION | KV_MOTOR_RPM;
        s.motor_rpm = 1304;
        tlm_edge_push(&e, &s);
    }
    tlm_edge_flush(&e);
    CHECK(c.trips == 1, "GPS-denied ride still a trip");
    CHECK(c.last_trip.quality & KQ_NO_GPS, "flagged NO_GPS");
    CHECK(c.last_trip.quality & KQ_WHEEL_ONLY, "flagged WHEEL_ONLY");
    CHECK_NEAR(c.last_trip.dist_wheel_m / 1000.0, 15.0, 0.2, "wheel km");

    /* Tyre ratio: a bike running at the nominal 0.023 must report it. */
    memset(&c, 0, sizeof c);
    tlm_edge_init(&e, &cfg, on_event, &c);
    t = 0; lat = 486000000;
    for (int i = 0; i < 1200; i++) {
        tlm_sample_t s = mk(t); t += 1000;
        s.gps_speed_cms = 833; s.lat_e7 = lat; lat += 749;
        s.valid |= KV_MOTOR_RPM;
        s.motor_rpm = 1304;                    /* 833 cm/s = 29.99 km/h -> /1304 = 0.023 */
        tlm_edge_push(&e, &s);
    }
    tlm_edge_flush(&e);
    CHECK(c.trips == 1, "ratio trip closed");
    CHECK_NEAR(c.last_trip.ratio_med_e6, 23000, 300, "median speed/RPM ratio");

    /* ...and a 12% deflated tyre (smaller rolling radius -> more RPM for the
     * same ground speed) must move the ratio DOWN by about 12%. This is the
     * whole tyre-pressure signal, measured per trip instead of over 6 days. */
    memset(&c, 0, sizeof c);
    tlm_edge_init(&e, &cfg, on_event, &c);
    t = 0; lat = 486000000;
    for (int i = 0; i < 1200; i++) {
        tlm_sample_t s = mk(t); t += 1000;
        s.gps_speed_cms = 833; s.lat_e7 = lat; lat += 749;
        s.valid |= KV_MOTOR_RPM;
        s.motor_rpm = 1482;                    /* +12% RPM for the same speed */
        tlm_edge_push(&e, &s);
    }
    tlm_edge_flush(&e);
    CHECK_NEAR(c.last_trip.ratio_med_e6, 20236, 300, "deflated tyre ratio");
}

/* ------------------------------------------------------------------------ */
/* Synthesise a physically consistent launch and check the fit recovers the
 * mass we put in. This is the only honest way to test an estimator: generate
 * from the forward model, solve with the inverse, compare.
 *
 * taper_v models a real controller: torque falls off as speed rises, so
 *   a(v) = a0 * (1 - v/taper_v)
 * A real launch is never at constant acceleration, and that varying a is
 * exactly the leverage the OLS needs. Pass taper_v = 0 for the degenerate
 * constant-a case, which is what the median fallback exists for.           */
static void synth_launch(tlm_edge_t *e, const tlm_config_t *cfg,
                         uint32_t *t, double mass_kg, double a0,
                         double taper_v, double eff_actual)
{
    /* 2 s stationary and level, so the estimator can latch pitch. */
    for (int i = 0; i < 30; i++) {
        tlm_sample_t s = mk(*t); *t += 100;
        s.valid |= KV_IMU | KV_THROTTLE | KV_PACK_V | KV_PACK_I | KV_MOTOR_RPM;
        s.gps_speed_cms = 0; s.az_mg = 1000; s.ax_mg = 0;
        s.throttle_pct = 0; s.pack_mv = 50000; s.pack_ma = 0;
        tlm_edge_push(e, &s);
    }

    double v = 0.0;
    for (int i = 0; i < 120; i++) {
        double dt = 0.1;
        double a = taper_v > 0 ? a0 * (1.0 - v / taper_v) : a0;
        if (a < 0.05) a = 0.05;
        v += a * dt;

        double aero = 0.5 * 1.184 * 0.60 * v * v;
        double roll = mass_kg * G * 0.012;
        double F    = mass_kg * a + roll + aero;      /* forward model */
        double P    = F * v / eff_actual;             /* electrical watts */

        tlm_sample_t s = mk(*t); *t += 100;
        s.valid |= KV_IMU | KV_THROTTLE | KV_PACK_V | KV_PACK_I | KV_MOTOR_RPM;
        s.gps_speed_cms = (uint16_t)(v * 100.0);
        s.ax_mg = (int16_t)((a / G) * 1000.0);
        s.az_mg = 1000;
        s.throttle_pct = 95;
        s.pack_mv = 50000;
        s.pack_ma = (int32_t)((P / 50.0) * 1000.0);   /* at 50 V */
        s.motor_rpm = (int32_t)(v * 3.6 / 0.023);
        tlm_edge_push(e, &s);
        if (v * 3.6 > 32.0) break;
    }
    /* Off the throttle to close the window. */
    for (int i = 0; i < 10; i++) {
        tlm_sample_t s = mk(*t); *t += 100;
        s.valid |= KV_IMU | KV_THROTTLE;
        s.gps_speed_cms = (uint16_t)(v * 100.0);
        s.throttle_pct = 10; s.az_mg = 1000;
        tlm_edge_push(e, &s);
    }
}

void test_launch(void)
{
    SUITE("launch-dynamics mass estimate");
    tlm_config_t cfg = TLM_CFG_DEFAULT;
    struct cap c; tlm_edge_t e; uint32_t t;

    /* Case 1 — a realistic torque-tapered launch with the efficiency
     * assumption exactly right. Varying a gives the regression leverage, so
     * the OLS path should win and recover the true mass. */
    memset(&c, 0, sizeof c); t = 0;
    tlm_edge_init(&e, &cfg, on_event, &c);
    synth_launch(&e, &cfg, &t, 170.0, 2.6, 22.0, 0.85);
    CHECK(c.launches == 1, "launch detected, got %d", c.launches);
    if (c.launches) {
        CHECK_NEAR(c.last_launch.mass_kg_e3 / 1000.0, 170.0, 12.0, "rider + bike mass");
        CHECK(c.last_launch.src == KL_SRC_POWER, "source = electrical power");
        CHECK(c.last_launch.method == KL_M_OLS, "OLS path used when a varies");
        CHECK(c.last_launch.r2_e4 > 8500, "fit quality r2=%u", c.last_launch.r2_e4);
        CHECK(c.last_launch.x_spread_e3 > 300, "leverage %d me-3", c.last_launch.x_spread_e3);
    }

    /* Case 2 — the degenerate launch: constant acceleration, zero leverage.
     * The OLS denominator is exactly zero here. Before the median fallback
     * existed this returned NOTHING, which would have silently discarded the
     * hardest, most informative launches. */
    memset(&c, 0, sizeof c); t = 0;
    tlm_edge_init(&e, &cfg, on_event, &c);
    synth_launch(&e, &cfg, &t, 170.0, 1.8, 0.0, 0.85);
    CHECK(c.launches == 1, "constant-a launch still produces an estimate");
    if (c.launches) {
        CHECK(c.last_launch.method == KL_M_MEDIAN, "median fallback used");
        CHECK_NEAR(c.last_launch.mass_kg_e3 / 1000.0, 170.0, 12.0, "median recovers mass");
    }

    /* Case 3 — the honest limitation, stated as a test. If the real drivetrain
     * efficiency is 0.75 and we assume 0.85, the estimate is biased by the
     * ratio (~13% high) and is NOT absolute. What matters is that the bias is
     * CONSISTENT, so the number remains a valid relative index. */
    memset(&c, 0, sizeof c); t = 0;
    tlm_edge_init(&e, &cfg, on_event, &c);
    synth_launch(&e, &cfg, &t, 170.0, 2.6, 22.0, 0.75);
    CHECK(c.launches == 1, "launch detected under efficiency error");
    if (c.launches)
        CHECK_NEAR(c.last_launch.mass_kg_e3 / 1000.0, 170.0 * 0.85 / 0.75, 16.0,
                   "bias is the efficiency ratio, and it is consistent");

    /* Case 4 — 60 kg of extra load must show up as extra mass. This is the
     * entire point of the feature. At 30 s it is undetectable: the speed-bin
     * model lands at R^2 = 0.012 and cost-per-stop comes out the wrong sign. */
    memset(&c, 0, sizeof c); t = 0;
    tlm_edge_init(&e, &cfg, on_event, &c);
    synth_launch(&e, &cfg, &t, 170.0, 2.6, 22.0, 0.85);
    double light = c.launches ? c.last_launch.mass_kg_e3 / 1000.0 : 0;
    memset(&c, 0, sizeof c); t = 0;
    tlm_edge_init(&e, &cfg, on_event, &c);
    synth_launch(&e, &cfg, &t, 230.0, 2.2, 22.0, 0.85);
    double heavy = c.launches ? c.last_launch.mass_kg_e3 / 1000.0 : 0;
    CHECK(c.launches == 1, "loaded launch detected");
    CHECK(heavy - light > 40.0, "60 kg load separates: %.1f -> %.1f kg", light, heavy);

    /* Case 5 — a gentle roll-away is not a launch. Measuring mass from a
     * 0.15 m/s^2 creep would be a garbage slope with enormous leverage on the
     * baseline the overload detector is built from. */
    memset(&c, 0, sizeof c); t = 0;
    tlm_edge_init(&e, &cfg, on_event, &c);
    synth_launch(&e, &cfg, &t, 170.0, 0.15, 0.0, 0.85);
    CHECK(c.launches == 0, "creep is not a launch, got %d", c.launches);
}
