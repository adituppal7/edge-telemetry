#include "ktest.h"
#include <string.h>
#include "tlm/tlm_interlock.h"

/* The interlock is the one module that can hurt someone. Every rule in its
 * header gets a test, and each test names the failure it prevents. */

static tlm_sample_t at(uint16_t speed_cms, bool have_fix)
{
    tlm_sample_t s; memset(&s, 0, sizeof s);
    s.fix = have_fix ? 3 : 0; s.sats = have_fix ? 10 : 0; s.hdop_e2 = 100;
    s.gps_speed_cms = speed_cms;
    if (have_fix) s.valid |= KV_GPS_POS | KV_GPS_SPEED;
    return s;
}

void test_interlock(void)
{
    SUITE("immobilise interlock");
    tlm_config_t cfg = TLM_CFG_DEFAULT;
    tlm_interlock_t k;

    /* Rule 1 — a cutoff requested while the bike is at 45 km/h must NOT
     * actuate. The failure this prevents: cutting drive to a moving vehicle
     * in traffic. */
    tlm_interlock_init(&k, KI_RELEASED);
    tlm_interlock_request(&k, 101, 60000);
    for (int i = 0; i < 30; i++) {
        tlm_sample_t s = at(1250, true);
        tlm_interlock_tick(&k, &cfg, &s, 1000);
    }
    CHECK(k.state == KI_PENDING, "stays pending while moving");
    CHECK(!k.output_open, "relay NOT actuated at 45 km/h");
    CHECK(k.reason == KI_R_MOVING, "reason reported to ops");

    /* ...then the rider stops. It must wait the full stability window and
     * only then engage. */
    for (int i = 0; i < 3; i++) { tlm_sample_t s = at(10, true);
        tlm_interlock_tick(&k, &cfg, &s, 1000); }
    CHECK(k.state == KI_PENDING, "3 s stopped is not yet 5 s");
    for (int i = 0; i < 3; i++) { tlm_sample_t s = at(10, true);
        tlm_interlock_tick(&k, &cfg, &s, 1000); }
    CHECK(k.state == KI_ENGAGED && k.output_open, "engages after 5 s stable");

    /* A momentary stop at a traffic light must not count as stable: the timer
     * resets the instant the bike moves again. */
    tlm_interlock_init(&k, KI_RELEASED);
    tlm_interlock_request(&k, 102, 60000);
    for (int i = 0; i < 20; i++) {
        tlm_sample_t s = at(i % 5 == 4 ? 900 : 10, true);   /* rolls every 5 s */
        tlm_interlock_tick(&k, &cfg, &s, 1000);
    }
    CHECK(k.state == KI_PENDING, "stop-go traffic never engages");

    /* Rule: "do not know" never authorises a cutoff. No GNSS fix and no motor
     * signal means we cannot prove the bike is stopped. */
    tlm_interlock_init(&k, KI_RELEASED);
    tlm_interlock_request(&k, 103, 60000);
    for (int i = 0; i < 30; i++) {
        tlm_sample_t s = at(0, false);      /* no fix, no RPM */
        tlm_interlock_tick(&k, &cfg, &s, 1000);
    }
    CHECK(k.state == KI_PENDING && !k.output_open, "no speed source -> refuse");
    CHECK(k.reason == KI_R_NO_SPEED, "reason = no_speed_source");

    /* GNSS-denied but the motor is a valid speed source: a basement park
     * should still be immobilisable. */
    tlm_interlock_init(&k, KI_RELEASED);
    tlm_interlock_request(&k, 104, 60000);
    for (int i = 0; i < 10; i++) {
        tlm_sample_t s = at(0, false);
        s.valid |= KV_MOTOR_RPM; s.motor_rpm = 0;
        tlm_interlock_tick(&k, &cfg, &s, 1000);
    }
    CHECK(k.state == KI_ENGAGED, "motor RPM is an acceptable fallback");

    /* A stale GNSS fix showing 0 km/h while the motor spins at 900 RPM must
     * NOT be believed. This is the corroboration check. */
    tlm_interlock_init(&k, KI_RELEASED);
    tlm_interlock_request(&k, 105, 60000);
    for (int i = 0; i < 30; i++) {
        tlm_sample_t s = at(0, true);       /* fix says parked... */
        s.valid |= KV_MOTOR_RPM; s.motor_rpm = 900;   /* ...motor says 20 km/h */
        tlm_interlock_tick(&k, &cfg, &s, 1000);
    }
    CHECK(k.state == KI_PENDING, "stale fix contradicted by the motor");

    /* Rule 4 — release is unconditional. Even at 45 km/h, even mid-pending. */
    tlm_interlock_init(&k, KI_ENGAGED);
    CHECK(k.output_open, "restored engaged latch holds");
    tlm_sample_t fast = at(1250, true);
    tlm_interlock_release(&k, 106);
    tlm_interlock_tick(&k, &cfg, &fast, 1000);
    CHECK(k.state == KI_RELEASED && !k.output_open, "release is immediate and ungated");

    /* Rule 5 — a request that never finds a safe moment expires instead of
     * firing hours later. The failure this prevents: an immobilise issued at
     * 9 a.m. actuating at 4 p.m. on a highway. */
    tlm_interlock_init(&k, KI_RELEASED);
    tlm_interlock_request(&k, 107, 10000);
    for (int i = 0; i < 15; i++) {
        tlm_sample_t s = at(1250, true);
        tlm_interlock_tick(&k, &cfg, &s, 1000);
    }
    CHECK(k.state == KI_EXPIRED, "stale request expires");
    CHECK(!k.output_open, "expired request never actuates");
    tlm_sample_t stopped = at(0, true);
    for (int i = 0; i < 30; i++) tlm_interlock_tick(&k, &cfg, &stopped, 1000);
    CHECK(k.state == KI_EXPIRED && !k.output_open,
          "an expired request does not fire when the bike later stops");

    /* Rule 3 — an interrupted PENDING must come back RELEASED, not fire on a
     * decision nobody is watching. */
    tlm_interlock_init(&k, KI_PENDING);
    CHECK(k.state == KI_RELEASED, "pending does not survive a reboot");
}
