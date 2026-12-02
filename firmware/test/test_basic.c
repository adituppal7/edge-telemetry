#include "ktest.h"
#include <string.h>
#include "tlm/tlm_hist.h"
#include "tlm/tlm_energy.h"
#include "tlm/tlm_geo.h"
#include "tlm/tlm_overspeed.h"
#include "tlm/tlm_envelope.h"
#include "tlm/tlm_edge.h"

void test_hist(void)
{
    SUITE("histogram / streaming quantiles");
    tlm_hist_t h;

    /* Uniform 0..999 -> median ~500, p95 ~950. */
    tlm_hist_init(&h, 0, 4);
    for (int i = 0; i < 1000; i++) tlm_hist_add(&h, i);
    CHECK_NEAR(tlm_hist_quantile(&h, 5000, -1), 500, 6, "median");
    CHECK_NEAR(tlm_hist_quantile(&h, 9500, -1), 950, 6, "p95");

    /* Empty histogram must return the default, not zero. Zero is a value; a
     * missing median is not. */
    tlm_hist_init(&h, 0, 4);
    CHECK(tlm_hist_quantile(&h, 5000, -7) == -7, "empty -> default");

    /* Out-of-range samples are counted and reported, never folded in. */
    tlm_hist_init(&h, 100, 1);
    for (int i = 0; i < 50; i++)  tlm_hist_add(&h, 0);     /* under */
    for (int i = 0; i < 50; i++)  tlm_hist_add(&h, 9999);  /* over  */
    for (int i = 0; i < 100; i++) tlm_hist_add(&h, 150);
    CHECK(h.under == 50 && h.over == 50, "clip counted");
    CHECK(tlm_hist_clip_frac_e4(&h) == 5000, "clip frac 50%% (got %u)",
          tlm_hist_clip_frac_e4(&h));

    /* A single value repeated: median must be that value. */
    tlm_hist_init(&h, 0, 10);
    for (int i = 0; i < 500; i++) tlm_hist_add(&h, 230);
    CHECK_NEAR(tlm_hist_quantile(&h, 5000, -1), 230, 10, "degenerate median");
}

static tlm_sample_t base_sample(void)
{
    tlm_sample_t s;
    memset(&s, 0, sizeof s);
    s.fix = 3; s.sats = 10; s.hdop_e2 = 100;
    s.valid = KV_GPS_POS | KV_GPS_SPEED | KV_CLOCK_UTC | KV_IGNITION;
    s.ignition = 1;
    return s;
}

void test_energy(void)
{
    SUITE("energy integration");
    tlm_energy_t e;
    tlm_sample_t s = base_sample();
    s.valid |= KV_PACK_V | KV_PACK_I;
    s.pack_mv = 50000;          /* 50.0 V */
    s.pack_ma = 20000;          /* 20.0 A -> 1000 W */

    tlm_energy_reset(&e);
    for (int i = 0; i < 3600; i++) tlm_energy_push(&e, &s, 1000);
    /* 1000 W for one hour = 1000 Wh = 1,000,000 mWh. */
    CHECK_NEAR(tlm_energy_mwh_out(&e), 1000000, 100, "1 kW for 1 h");

    /* Regen is accumulated separately and NEVER netted against discharge —
     * the server detector computes gross discharge and netting here would
     * make the two numbers incomparable. */
    tlm_energy_reset(&e);
    s.pack_ma = 20000; for (int i = 0; i < 1800; i++) tlm_energy_push(&e, &s, 1000);
    s.pack_ma = -20000; s.regen = 1;
    for (int i = 0; i < 1800; i++) tlm_energy_push(&e, &s, 1000);
    CHECK_NEAR(tlm_energy_mwh_out(&e), 500000, 100, "gross discharge");
    CHECK_NEAR(tlm_energy_mwh_regen(&e), 500000, 100, "gross regen");

    /* THE BIG ONE: a bike that reports no pack current must report NO energy,
     * not zero energy. */
    tlm_energy_reset(&e);
    tlm_sample_t n = base_sample();          /* no KV_PACK_I */
    for (int i = 0; i < 5000; i++) tlm_energy_push(&e, &n, 1000);
    CHECK(!tlm_energy_trustworthy(&e), "no current -> untrustworthy");
    CHECK(e.n_valid == 0 && e.n_total == 5000, "coverage counted");

    /* Sparse coverage (< 5%) is also untrustworthy. */
    tlm_energy_reset(&e);
    for (int i = 0; i < 5000; i++) tlm_energy_push(&e, i < 100 ? &s : &n, 1000);
    CHECK(!tlm_energy_trustworthy(&e), "2%% coverage -> untrustworthy");
    tlm_energy_reset(&e);
    for (int i = 0; i < 5000; i++) tlm_energy_push(&e, i < 1000 ? &s : &n, 1000);
    CHECK(tlm_energy_trustworthy(&e), "20%% coverage -> ok");
}

void test_geo(void)
{
    SUITE("distance + GPS sanity gate");
    tlm_config_t cfg = TLM_CFG_DEFAULT;
    tlm_geo_t g;

    /* One degree of latitude is ~111.3 km. */
    uint32_t mm = tlm_geo_step_mm(480000000, 70000000, 490000000, 70000000);
    CHECK_NEAR(mm / 1000.0, 111195, 300, "1 deg lat in m");

    /* A straight 1 Hz run at ~36 km/h: 10 m per second, 100 s -> ~1 km. */
    tlm_geo_reset(&g);
    tlm_sample_t s = base_sample();
    s.lat_e7 = 486000000; s.lon_e7 = 73000000;
    s.gps_speed_cms = 1000;
    for (int i = 0; i < 101; i++) {
        s.t_mono_ms = i * 1000;
        s.lat_e7 = 486000000 + i * 899;     /* ~10 m per step */
        tlm_geo_push(&g, &cfg, &s, 1000);
    }
    CHECK_NEAR(g.dist_gps_mm / 1000000.0, 1.0, 0.05, "1 km straight run (km)");

    /* THE FIX-JUMP BUG. A single fix jumps 40 km while the receiver's own
     * Doppler speed says 36 km/h. A server can only clamp this after the fact;
     * here it never enters the total. */
    tlm_geo_reset(&g);
    s.lat_e7 = 486000000; s.t_mono_ms = 0;
    tlm_geo_push(&g, &cfg, &s, 1000);
    s.t_mono_ms = 1000; s.lat_e7 = 489600000;      /* ~40 km north in 1 s */
    tlm_geo_push(&g, &cfg, &s, 1000);
    CHECK(g.dist_gps_mm == 0, "impossible jump rejected");
    CHECK(g.n_rejected == 1 && g.dist_rejected_mm > 39000000u,
          "rejection is reported, not hidden");

    /* Parked bike, fix wandering 30 m. Doppler says stationary -> reject. */
    tlm_geo_reset(&g);
    s.gps_speed_cms = 0;
    s.t_mono_ms = 0; s.lat_e7 = 486000000; tlm_geo_push(&g, &cfg, &s, 1000);
    s.t_mono_ms = 1000; s.lat_e7 = 486002700;     /* ~30 m */
    tlm_geo_push(&g, &cfg, &s, 1000);
    CHECK(g.dist_gps_mm == 0, "stationary drift rejected");

    /* A bad fix drops the anchor: we must NOT draw a straight line across the
     * outage when the fix comes back. */
    tlm_geo_reset(&g);
    s.gps_speed_cms = 1000;
    s.t_mono_ms = 0; s.lat_e7 = 486000000; tlm_geo_push(&g, &cfg, &s, 1000);
    s.sats = 2;  s.t_mono_ms = 1000; tlm_geo_push(&g, &cfg, &s, 1000);
    s.sats = 10; s.t_mono_ms = 2000; s.lat_e7 = 486100000;  /* 1.1 km away */
    tlm_geo_push(&g, &cfg, &s, 1000);
    CHECK(g.dist_gps_mm == 0, "no straight line across a fix outage");

    /* Wheel distance is independent of GPS entirely. 1000 RPM * 0.023 =
     * 23 km/h for 3600 s = 23 km. */
    tlm_geo_reset(&g);
    tlm_sample_t r = base_sample();
    r.valid = KV_MOTOR_RPM; r.motor_rpm = 1000;
    for (int i = 0; i < 3600; i++) { r.t_mono_ms = i * 1000; tlm_geo_push(&g, &cfg, &r, 1000); }
    CHECK_NEAR(g.dist_wheel_mm / 1000000.0, 23.0, 0.05, "wheel distance (km)");
}

void test_overspeed(void)
{
    SUITE("overspeed hysteresis");
    tlm_config_t cfg = TLM_CFG_DEFAULT;
    tlm_overspeed_t o; tlm_overspeed_evt_t ev;
    tlm_sample_t s = base_sample();
    int events = 0;

    /* Dithering across the 60 km/h line. A naive threshold emits an event per
     * crossing; hysteresis must emit exactly one run. */
    tlm_overspeed_reset(&o);
    for (int i = 0; i < 60; i++) {
        s.gps_speed_cms = (i % 2) ? 1670 : 1660;    /* 60.1 / 59.8 km/h */
        s.t_utc_ms = i * 1000;
        if (tlm_overspeed_push(&o, &cfg, &s, 1000, &ev)) events++;
    }
    s.gps_speed_cms = 1000;
    if (tlm_overspeed_push(&o, &cfg, &s, 1000, &ev)) events++;
    CHECK(events == 1, "dither -> 1 event, got %d", events);
    CHECK(ev.duration_s >= 55, "run duration %u", ev.duration_s);

    /* A 2-second blip is below the minimum duration and must not report. */
    tlm_overspeed_reset(&o); events = 0;
    for (int i = 0; i < 2; i++) { s.gps_speed_cms = 1900; s.t_utc_ms = i*1000;
        if (tlm_overspeed_push(&o, &cfg, &s, 1000, &ev)) events++; }
    s.gps_speed_cms = 800;
    if (tlm_overspeed_push(&o, &cfg, &s, 1000, &ev)) events++;
    CHECK(events == 0, "2 s blip suppressed");
}

void test_envelope(void)
{
    SUITE("ingest envelope");
    char buf[4096];
    tlm_env_t w;
    tlm_sample_t s = base_sample();
    s.valid |= KV_PACK_V | KV_PACK_I | KV_MOTOR_RPM | KV_TEMPS | KV_THROTTLE;
    s.t_utc_ms = 1788000000000ll;
    s.lat_e7 = 486100000; s.lon_e7 = 73100000;
    s.gps_speed_cms = 1144;            /* 41.184 km/h */
    s.pack_mv = 50200; s.pack_ma = 44600; s.motor_rpm = 1544;
    s.motor_temp_c = 58; s.ctrl_temp_c = 49; s.throttle_pct = 72;
    s.fault_bits = KF_OVER_CURRENT;

    tlm_env_begin(&w, buf, sizeof buf, "DEVT0001");
    tlm_env_add_gps(&w, &s);
    tlm_env_add_can(&w, &s);
    CHECK(tlm_env_end(&w), "no overflow");

    /* The field names must match what the existing server pipeline extracts,
     * byte for byte, or day-one compatibility is a fiction. */
    const char *need[] = { "\"bulkData\"", "\"type\":\"gps\"", "\"type\":\"can\"",
        "\"vehicleno\":\"DEVT0001\"", "\"battery_voltage\":50.2", "\"current\":44.6",
        "\"motor_speed\":1544", "\"motor_temperature\":58",
        "\"controller_temperature\":49", "\"acceleration_pedal_position\":72",
        "\"over_current\":1", "\"motor_error\":0", "\"ignstatus\":1",
        "\"lat\":48.61", "\"lng\":7.31" };
    for (unsigned i = 0; i < sizeof need / sizeof need[0]; i++)
        CHECK(strstr(buf, need[i]) != NULL, "missing %s", need[i]);

    /* Overflow must be sticky and detectable — a truncated batch is a corrupt
     * batch and must never be posted. */
    char tiny[64];
    tlm_env_begin(&w, tiny, sizeof tiny, "DEVT0001");
    tlm_env_add_can(&w, &s);
    CHECK(!tlm_env_end(&w), "overflow reported");
}

void test_geo_gap(void)
{
    SUITE("distance across outages");
    tlm_config_t cfg = TLM_CFG_DEFAULT;
    tlm_geo_t g;
    tlm_sample_t s = base_sample();
    s.gps_speed_cms = 0;

    /* Found by replaying real telemetry: GPS gaps of many hours happen. The
     * bike is switched off in one place and switched on
     * 5 km away. The implied speed across that gap is 0.4 km/h, so the speed
     * gate passes it happily and 5 km of phantom distance enters the total. */
    tlm_geo_reset(&g);
    s.t_mono_ms = 0; s.lat_e7 = 486000000; s.lon_e7 = 73000000;
    tlm_geo_push(&g, &cfg, &s, 1000);
    s.t_mono_ms = 13u * 3600u * 1000u;            /* 13 hours later */
    s.lat_e7 = 486450000;                          /* ~5 km away */
    tlm_geo_push(&g, &cfg, &s, 1000);
    CHECK(g.dist_gps_mm == 0, "13-hour outage is not bridged");

    /* ...but the very next fix, 20 s later, must count normally: the outage
     * re-anchors, it does not disable the receiver. */
    s.t_mono_ms += 20000;
    s.lat_e7 += 1800;                              /* ~20 m */
    s.gps_speed_cms = 300;
    tlm_geo_push(&g, &cfg, &s, 1000);
    CHECK(g.dist_gps_mm > 15000 && g.dist_gps_mm < 25000,
          "tracking resumes after the outage (%llu mm)",
          (unsigned long long)g.dist_gps_mm);
}

void test_geo_no_fix_vs_bad_fix(void)
{
    SUITE("absent position != bad position");
    tlm_config_t cfg = TLM_CFG_DEFAULT;
    tlm_geo_t g;

    /* Samples that carry NO GNSS data at all (a CAN-only tick) must not break
     * the track. Found by replay: treating them as outages lost most of the
     * distance on real telemetry. */
    tlm_geo_reset(&g);
    tlm_sample_t fix = base_sample();
    fix.gps_speed_cms = 1000;
    tlm_sample_t canonly = base_sample();
    canonly.valid = KV_MOTOR_RPM;              /* no position, no speed */
    canonly.motor_rpm = 1300;

    fix.t_mono_ms = 0;     fix.lat_e7 = 486000000; tlm_geo_push(&g, &cfg, &fix, 1000);
    canonly.t_mono_ms = 10000;                     tlm_geo_push(&g, &cfg, &canonly, 1000);
    canonly.t_mono_ms = 20000;                     tlm_geo_push(&g, &cfg, &canonly, 1000);
    fix.t_mono_ms = 30000; fix.lat_e7 = 486026000; tlm_geo_push(&g, &cfg, &fix, 1000);
    CHECK(g.dist_gps_mm > 250000 && g.dist_gps_mm < 320000,
          "track survives CAN-only samples (%llu mm)", (unsigned long long)g.dist_gps_mm);

    /* A sample that DOES carry a position but a bad one still breaks it. */
    tlm_geo_reset(&g);
    tlm_sample_t bad = base_sample();
    bad.gps_speed_cms = 1000; bad.sats = 2;
    fix.t_mono_ms = 0;     fix.lat_e7 = 486000000; tlm_geo_push(&g, &cfg, &fix, 1000);
    bad.t_mono_ms = 10000; bad.lat_e7 = 486010000; tlm_geo_push(&g, &cfg, &bad, 1000);
    fix.t_mono_ms = 20000; fix.lat_e7 = 486026000; tlm_geo_push(&g, &cfg, &fix, 1000);
    CHECK(g.dist_gps_mm == 0, "a bad fix still breaks the track");
}
