#include "ktest.h"
#include <string.h>
#include <stdlib.h>
#include "tlm/tlm_ringbuf.h"

/* A small ring: 8 blocks of 4 KB. Real hardware is 128 MB in 128 KB blocks,
 * but the failure modes are the geometry, not the size — and a small ring
 * wraps in a test instead of in a month. */
#define BLK  4096u
#define NBLK 8u

void test_ringbuf(void)
{
    SUITE("flash ring buffer");
    tlm_flash_t f; tlm_flash_sim_t sim;
    tlm_ringbuf_t rb;
    uint8_t buf[256]; uint8_t ty, fl; uint16_t len;

    CHECK(tlm_flash_sim_init(&f, &sim, BLK * NBLK, BLK), "sim init");
    CHECK(tlm_rb_format(&rb, &f), "format");

    /* Round-trip a handful of records. */
    for (int i = 0; i < 10; i++) {
        char p[32]; int n = snprintf(p, sizeof p, "record-%02d", i);
        CHECK(tlm_rb_append(&rb, 7, (uint8_t)i, p, (uint16_t)n), "append %d", i);
    }
    tlm_rb_pos_t pos = tlm_rb_begin(&rb);
    int read = 0;
    while (tlm_rb_next(&rb, &pos, &ty, &fl, buf, sizeof buf, &len)) {
        char want[32]; int n = snprintf(want, sizeof want, "record-%02d", read);
        CHECK(ty == 7 && fl == read && len == n && !memcmp(buf, want, n),
              "record %d round-trips", read);
        read++;
    }
    CHECK(read == 10, "read back 10, got %d", read);

    /* Erase-before-write is the rule the simulator enforces. If the ring ever
     * writes over live flash this is non-zero and every later read is garbage. */
    CHECK(sim.violations == 0, "no write-without-erase (%u)", sim.violations);

    /* Survive a remount: the append point must be found by scanning, not
     * remembered in RAM, because RAM does not survive a brownout. */
    tlm_ringbuf_t rb2;
    CHECK(tlm_rb_mount(&rb2, &f), "remount");
    CHECK(tlm_rb_append(&rb2, 9, 0, "after-reboot", 12), "append after remount");
    pos = tlm_rb_begin(&rb2);
    read = 0;
    while (tlm_rb_next(&rb2, &pos, &ty, &fl, buf, sizeof buf, &len)) read++;
    CHECK(read == 11, "remount preserved 10 + 1 new, got %d", read);

    tlm_flash_sim_free(&sim);
}

void test_ringbuf_wrap(void)
{
    SUITE("ring wrap + wear levelling");
    tlm_flash_t f; tlm_flash_sim_t sim;
    tlm_ringbuf_t rb;
    uint8_t buf[256], ty, fl; uint16_t len;

    tlm_flash_sim_init(&f, &sim, BLK * NBLK, BLK);
    tlm_rb_format(&rb, &f);

    /* Fill the ring several times over. A device that stops recording because
     * its buffer is full has failed; one that drops last month's samples to
     * keep this minute's has merely aged. */
    uint8_t payload[100];
    memset(payload, 0xA5, sizeof payload);
    for (int i = 0; i < 1200; i++)
        CHECK(tlm_rb_append(&rb, 1, 0, payload, sizeof payload) || i < 0,
              "append %d under wrap", i);

    CHECK(rb.wrapped, "ring wrapped");
    CHECK(sim.violations == 0, "still no write-without-erase");

    /* Readable data must be a contiguous, valid suffix — no garbage, no stall. */
    tlm_rb_pos_t pos = tlm_rb_begin(&rb);
    int n = 0;
    while (tlm_rb_next(&rb, &pos, &ty, &fl, buf, sizeof buf, &len)) {
        CHECK(len == sizeof payload && buf[0] == 0xA5, "record %d intact", n);
        n++;
        if (n > 5000) break;
    }
    CHECK(n > 200 && n < 1200, "retains a bounded recent window (%d records)", n);
    CHECK(rb.bad_records == 0, "no CRC failures on a healthy ring");

    /* Wear levelling is not a separate layer here — it is a consequence of the
     * write head rotating through the blocks. Assert it actually happened. */
    uint32_t spread = tlm_flash_sim_wear_spread(&sim);
    CHECK(spread <= 1, "erases spread evenly across blocks (spread %u)", spread);

    tlm_flash_sim_free(&sim);
}

void test_ringbuf_corruption(void)
{
    SUITE("ring buffer corruption containment");
    tlm_flash_t f; tlm_flash_sim_t sim;
    tlm_ringbuf_t rb;
    uint8_t buf[256], ty, fl; uint16_t len;

    tlm_flash_sim_init(&f, &sim, BLK * NBLK, BLK);
    tlm_rb_format(&rb, &f);

    uint8_t payload[64];
    memset(payload, 0x5A, sizeof payload);
    for (int i = 0; i < 200; i++) tlm_rb_append(&rb, 1, 0, payload, sizeof payload);

    /* Flip a bit in the middle of block 2, the way a NAND read disturb or a
     * brownout mid-program would. */
    sim.mem[BLK * 2 + 400] ^= 0x40;

    tlm_rb_pos_t pos = tlm_rb_begin(&rb);
    int n = 0;
    while (tlm_rb_next(&rb, &pos, &ty, &fl, buf, sizeof buf, &len)) {
        CHECK(buf[0] == 0x5A || n < 0, "no corrupt payload escapes as valid");
        n++;
    }
    CHECK(rb.bad_records >= 1, "corruption detected (%u bad records)", rb.bad_records);
    /* The blast radius is one block, not the ring. 8 blocks hold ~200 records;
     * losing one block must still leave the large majority readable. */
    CHECK(n > 120, "corruption costs one block, not the ring (%d records survived)", n);

    tlm_flash_sim_free(&sim);
}

#include "tlm/tlm_codec.h"

/* A codec that loses data is worse than no codec: it corrupts silently and the
 * loss only shows up months later as an inexplicable number in a report. Every
 * field must survive a round trip exactly, including across keyframes. */
void test_codec(void)
{
    SUITE("sample codec");
    tlm_codec_t enc; tlm_codec_reset(&enc);
    tlm_sample_t dec_prev; memset(&dec_prev, 0, sizeof dec_prev);

    uint64_t total = 0;
    int n_exact = 0, n = 0;

    tlm_sample_t s; memset(&s, 0, sizeof s);
    s.t_utc_ms = 1788000000000ll;
    s.lat_e7 = 486100000; s.lon_e7 = 73100000;
    s.pack_mv = 50200; s.pack_ma = 12000; s.motor_rpm = 900;
    s.motor_temp_c = 40; s.ctrl_temp_c = 35; s.fix = 3; s.sats = 11;
    s.hdop_e2 = 90; s.ignition = 1;
    s.valid = KV_GPS_POS|KV_GPS_SPEED|KV_PACK_V|KV_PACK_I|KV_MOTOR_RPM|KV_TEMPS|KV_CLOCK_UTC;

    /* 1,000 seconds of a plausible ride: drifting position, varying current,
     * slowly rising temperature. Crosses three keyframe boundaries. */
    for (int i = 0; i < 1000; i++) {
        s.t_utc_ms += 1000;
        s.lat_e7 += 90 + (i % 7);
        s.lon_e7 += 60 - (i % 5);
        s.gps_speed_cms = (uint16_t)(800 + 200 * ((i / 13) % 3));
        s.motor_rpm = 900 + (i % 60) * 5;
        s.pack_ma = 12000 + (i % 41) * 300;
        s.pack_mv = (uint16_t)(50200 - i / 20);
        s.motor_temp_c = (int16_t)(40 + i / 80);
        s.heading_cdeg = (uint16_t)((i * 37) % 36000);
        s.throttle_pct = (uint8_t)(30 + (i % 50));
        if (i == 500) s.fault_bits = KF_OVER_CURRENT;

        uint8_t buf[128], ty;
        uint16_t len = tlm_codec_encode(&enc, &s, buf, sizeof buf, &ty);
        CHECK(len > 0 || i < 0, "encoded sample %d", i);
        total += len; n++;

        tlm_sample_t got;
        CHECK(tlm_codec_decode(ty, buf, len, &dec_prev, &got) || i < 0,
              "decoded sample %d", i);
        /* Compare the fields the codec claims to carry, exactly. */
        int same = got.t_utc_ms == s.t_utc_ms && got.lat_e7 == s.lat_e7 &&
                   got.lon_e7 == s.lon_e7 && got.gps_speed_cms == s.gps_speed_cms &&
                   got.heading_cdeg == s.heading_cdeg && got.pack_mv == s.pack_mv &&
                   got.pack_ma == s.pack_ma && got.motor_rpm == s.motor_rpm &&
                   got.throttle_pct == s.throttle_pct &&
                   got.motor_temp_c == s.motor_temp_c && got.ctrl_temp_c == s.ctrl_temp_c &&
                   got.fault_bits == s.fault_bits && got.valid == s.valid &&
                   got.ignition == s.ignition && got.fix == s.fix;
        if (same) n_exact++;
    }
    CHECK(n_exact == n, "every sample round-trips exactly (%d/%d)", n_exact, n);
    CHECK(enc.n_key == 1000 / TLM_KEY_EVERY + 1, "keyframe every %d samples (%u)",
          TLM_KEY_EVERY, enc.n_key);

    double avg = (double)total / n;
    /* tlm_sample_t is 72 bytes on the wire if stored raw. The whole 1 Hz
     * architecture rests on this being roughly an order of magnitude smaller. */
    printf("     mean %.1f B/sample over %d samples (raw struct is %zu B, %.1fx)\n",
           avg, n, sizeof(tlm_sample_t), sizeof(tlm_sample_t) / avg);
    CHECK(avg < 24.0, "delta coding beats 24 B/sample (got %.1f)", avg);

    /* A parked bike must cost almost nothing — bikes sit still for most of
     * their lives and that is where a naive format wastes all its space. */
    tlm_codec_t idle; tlm_codec_reset(&idle);
    tlm_sample_t p; memset(&p, 0, sizeof p);
    p.valid = KV_CLOCK_UTC | KV_IGNITION; p.t_utc_ms = 1788000000000ll;
    uint64_t idle_bytes = 0;
    for (int i = 0; i < 600; i++) {
        p.t_utc_ms += 1000;
        uint8_t buf[128], ty;
        idle_bytes += tlm_codec_encode(&idle, &p, buf, sizeof buf, &ty);
    }
    double idle_avg = (double)idle_bytes / 600;
    printf("     parked bike: %.1f B/sample\n", idle_avg);
    CHECK(idle_avg < 4.0, "parked costs under 4 B/sample (got %.2f)", idle_avg);
}

#include "tlm/tlm_signals.h"

/* Signal staleness, and the transport-agnostic bus.
 *
 * "The BMS isn't on CAN at all — RS485/UART instead" is a real hardware
 * risk. These tests pin the behaviour that
 * makes that survivable: the freshness rules are about TIME and BUS LIVENESS,
 * never about what physically carries the bytes. */
void test_signals(void)
{
    SUITE("dual-bus signal table");
    tlm_signals_t t;
    tlm_sample_t s;
    tlm_sig_init(&t);

    /* The controller, cluster, BMS and charger all share ONE 250 kbps vehicle
     * bus. Bus B is an auxiliary battery interface at 500 kbps. */
    CHECK(t.bus[KBUS_A].transport == KTRANSPORT_CAN && t.bus[KBUS_A].baud == 250000,
          "bus A defaults to the 250k vehicle bus");
    CHECK(t.bus[KBUS_B].transport == KTRANSPORT_CAN && t.bus[KBUS_B].baud == 500000,
          "bus B defaults to the 500k auxiliary bus");

    /* Bus B may turn out not to be CAN. One config call, nothing else
     * moves — the point of keeping transport out of the type names. */
    tlm_sig_set_transport(&t, KBUS_B, KTRANSPORT_RS485, 9600);
    CHECK(t.bus[KBUS_B].transport == KTRANSPORT_RS485, "bus B reconfigured to RS485");

    uint32_t now = 100000;
    tlm_sig_bus_frame(&t, KBUS_A, now);
    tlm_sig_bus_frame(&t, KBUS_B, now);
    tlm_sig_set(&t, KSIG_MOTOR_RPM, 1400, KBUS_A, now);
    tlm_sig_set(&t, KSIG_PACK_MV,  51200, KBUS_B, now);
    tlm_sig_set(&t, KSIG_PACK_MA,  18000, KBUS_B, now);

    memset(&s, 0, sizeof s);
    tlm_sig_build(&t, now, 1788000000000ll, true, &s);
    CHECK(kv_has(&s, KV_MOTOR_RPM) && kv_has(&s, KV_PACK_V) && kv_has(&s, KV_PACK_I),
          "fresh signals present regardless of transport");
    CHECK(s.pack_mv == 51200 && s.motor_rpm == 1400, "values carried through");

    /* The pack link dies. Its signals must go INVALID — not stale-but-plausible
     * — while the motor bus carries on untouched. This is the whole point. */
    now += 4000;
    tlm_sig_bus_frame(&t, KBUS_A, now);
    tlm_sig_set(&t, KSIG_MOTOR_RPM, 1450, KBUS_A, now);

    memset(&s, 0, sizeof s);
    tlm_sig_build(&t, now, 1788000004000ll, true, &s);
    CHECK(kv_has(&s, KV_MOTOR_RPM), "motor bus still live");
    CHECK(!kv_has(&s, KV_PACK_V) && !kv_has(&s, KV_PACK_I),
          "dead pack bus invalidates its signals");
    CHECK(s.pack_mv == 0, "and does not leak the last value");
    CHECK(tlm_bus_up(&t, KBUS_A, now) && !tlm_bus_up(&t, KBUS_B, now),
          "bus liveness reported per bus");

    /* A signal on a LIVE bus that simply stopped updating is also stale —
     * per-signal age, not just bus age. */
    tlm_sig_init(&t);
    now = 200000;
    tlm_sig_bus_frame(&t, KBUS_A, now);
    tlm_sig_set(&t, KSIG_THROTTLE, 80, KBUS_A, now);
    now += 1000;                       /* throttle max age is 300 ms */
    tlm_sig_bus_frame(&t, KBUS_A, now);
    CHECK(tlm_bus_up(&t, KBUS_A, now), "bus still up");
    CHECK(!tlm_sig_fresh(&t, KSIG_THROTTLE, now),
          "but a signal past its own max age is stale");

    /* Never seen at all is never fresh — the KSIG_PACK_MA case where an
     * unread field would otherwise look like zero current. */
    CHECK(!tlm_sig_fresh(&t, KSIG_PACK_MA, now), "never-seen signal is never fresh");
}
