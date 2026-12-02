#include "ktest.h"
#include <string.h>
#include "tlm/tlm_hmac.h"
#include "tlm/tlm_uplink.h"

/* Known-answer vectors. A wrong HMAC does not fail loudly — it fails as
 * "every device rejected by ingest", debugged at 2 a.m. against a backend that
 * looks fine. FIPS 180-4 and RFC 4231. */
void test_hmac(void)
{
    SUITE("sha256 / hmac known answers");
    uint8_t h[32]; char hex[65];

    tlm_sha256("", 0, h); tlm_hex(h, 32, hex);
    CHECK(!strcmp(hex, "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"),
          "sha256(\"\") = %s", hex);

    tlm_sha256("abc", 3, h); tlm_hex(h, 32, hex);
    CHECK(!strcmp(hex, "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"),
          "sha256(\"abc\") = %s", hex);

    /* Multi-block, to exercise the buffering path. */
    char big[1000]; memset(big, 'a', sizeof big);
    tlm_sha256(big, sizeof big, h); tlm_hex(h, 32, hex);
    CHECK(strlen(hex) == 64, "sha256 of 1000 bytes produced a digest");

    uint8_t k1[20]; memset(k1, 0x0b, sizeof k1);
    tlm_hmac_sha256(k1, sizeof k1, "Hi There", 8, h); tlm_hex(h, 32, hex);
    CHECK(!strcmp(hex, "b0344c61d8db38535ca8afceaf0bf12b881dc200c9833da726e9376c2e32cff7"),
          "RFC 4231 case 1 = %s", hex);

    tlm_hmac_sha256((const uint8_t *)"Jefe", 4,
                      "what do ya want for nothing?", 28, h);
    tlm_hex(h, 32, hex);
    CHECK(!strcmp(hex, "5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843"),
          "RFC 4231 case 2 = %s", hex);

    /* A key longer than the 64-byte block must be hashed first. */
    uint8_t klong[131]; memset(klong, 0xaa, sizeof klong);
    tlm_hmac_sha256(klong, sizeof klong,
                      "Test Using Larger Than Block-Size Key - Hash Key First", 54, h);
    tlm_hex(h, 32, hex);
    CHECK(!strcmp(hex, "60e431591ee0b67f0d8a26aacbf5b77f8e0bc6213728c5140546040f0ee37f54"),
          "RFC 4231 case 6 = %s", hex);
}

static tlm_trip_t mk_trip(uint32_t id)
{
    tlm_trip_t t; memset(&t, 0, sizeof t);
    t.trip_id = id;
    t.t_start_utc_ms = 1788000000000ll + id * 3600000ll;
    t.t_end_utc_ms = t.t_start_utc_ms + 1800000ll;
    t.moving_s = 1500; t.total_s = 1800;
    t.dist_gps_m = 12000 + id; t.dist_wheel_m = 11900 + id;
    t.wh_out_mwh = 340000; t.energy_n = 1500;
    t.v_max_cms = 1300; t.ratio_med_e6 = 23100; t.ratio_n = 900;
    return t;
}

void test_uplink(void)
{
    SUITE("uplink batching, cursor, retry");
    tlm_flash_t f, cf; tlm_flash_sim_t sim, csim;
    tlm_ringbuf_t ring, cur;
    tlm_flash_sim_init(&f, &sim, 64u * 4096u, 4096u);
    tlm_flash_sim_init(&cf, &csim, 4u * 4096u, 4096u);
    tlm_rb_format(&ring, &f);
    tlm_rb_format(&cur, &cf);

    static char body[16384];
    const uint8_t key[] = "device-0007-secret";
    tlm_uplink_t u;
    tlm_uplink_init(&u, &ring, &cur, "TLM-0007", key, sizeof key - 1,
                      body, sizeof body);

    for (uint32_t i = 1; i <= 30; i++) {
        tlm_event_t ev; ev.kind = KE_TRIP; ev.u.trip = mk_trip(i);
        CHECK(tlm_uplink_record(&ring, &ev), "stored trip %u", i);
    }

    /* A batch must fit the cap and stop cleanly, never truncate. */
    uint16_t n = tlm_uplink_build(&u, 4096);
    CHECK(n > 0 && n < 30, "partial batch under a 4 kB cap (%u of 30)", n);
    CHECK(u.body_len <= 4096, "body within cap (%zu)", u.body_len);
    CHECK(body[u.body_len - 1] == '}', "body is closed JSON");
    CHECK(strstr(body, "\"type\":\"trip\"") != NULL, "carries trip records");
    CHECK(strlen(u.sig_hex) == 64 && strlen(u.hash_hex) == 64, "signed and hashed");
    CHECK(tlm_uplink_may_send(&u), "ready to send");

    /* A FAILED send must rebuild byte-identically. The server dedupes on the
     * sha256 of the body, so a retry that differs by one byte is a duplicate
     * row and double-counted distance. */
    char first_hash[65]; strcpy(first_hash, u.hash_hex);
    size_t first_len = u.body_len;
    tlm_uplink_nack(&u);
    CHECK(u.state == KUP_BACKOFF, "backed off");
    CHECK(!tlm_uplink_may_send(&u), "will not send during backoff");
    tlm_uplink_tick(&u, u.backoff_ms + 1);
    uint16_t n2 = tlm_uplink_build(&u, 4096);
    CHECK(n2 == n && u.body_len == first_len && !strcmp(u.hash_hex, first_hash),
          "retry is byte-identical (dedupe works)");

    /* Ack advances the cursor; the next batch must not repeat what was sent. */
    tlm_uplink_ack(&u);
    uint16_t n3 = tlm_uplink_build(&u, 4096);
    CHECK(n3 > 0, "more to send after ack");
    CHECK(strstr(body, "\"trip_id\":1,") == NULL, "acked records are not resent");

    /* THE REBOOT TEST. The cursor lives in flash, not RAM. Without this a
     * brownout re-sends everything the device holds, which can be months. */
    tlm_uplink_ack(&u);
    tlm_rb_pos_t before = u.acked;
    tlm_ringbuf_t ring2, cur2;
    CHECK(tlm_rb_mount(&ring2, &f), "ring remounts");
    CHECK(tlm_rb_mount(&cur2, &cf), "cursor ring remounts");
    tlm_uplink_t u2;
    tlm_uplink_init(&u2, &ring2, &cur2, "TLM-0007", key, sizeof key - 1,
                      body, sizeof body);
    CHECK(u2.acked.seq == before.seq && u2.acked.off == before.off,
          "cursor survived the reboot (%u:%u vs %u:%u)",
          u2.acked.seq, u2.acked.off, before.seq, before.off);

    tlm_flash_sim_free(&sim); tlm_flash_sim_free(&csim);
}

void test_uplink_backoff(void)
{
    SUITE("backoff jitter (20k-device thundering herd)");
    tlm_flash_t f, cf; tlm_flash_sim_t sim, csim;
    tlm_ringbuf_t ring, cur;
    static char body[4096];

    /* Simulate a fleet-wide outage: every device fails its 5th consecutive
     * attempt at the same instant. If backoff were deterministic they would
     * all retry in the same millisecond. */
    uint32_t lo = 0xFFFFFFFFu, hi = 0, sum = 0;
    const int FLEET = 200;
    for (int i = 0; i < FLEET; i++) {
        char id[24]; snprintf(id, sizeof id, "TLM-%04d", i);
        tlm_flash_sim_init(&f, &sim, 8u * 4096u, 4096u);
        tlm_flash_sim_init(&cf, &csim, 2u * 4096u, 4096u);
        tlm_rb_format(&ring, &f); tlm_rb_format(&cur, &cf);
        tlm_uplink_t u;
        tlm_uplink_init(&u, &ring, &cur, id, (const uint8_t *)"k", 1, body, sizeof body);
        for (int a = 0; a < 5; a++) tlm_uplink_nack(&u);
        if (u.backoff_ms < lo) lo = u.backoff_ms;
        if (u.backoff_ms > hi) hi = u.backoff_ms;
        sum += u.backoff_ms;
        tlm_flash_sim_free(&sim); tlm_flash_sim_free(&csim);
    }
    uint32_t mean = sum / FLEET;
    CHECK(hi > lo, "backoff is spread, not synchronised (%u..%u ms)", lo, hi);
    CHECK(hi - lo > mean / 4, "spread is a meaningful fraction of the wait "
          "(range %u ms, mean %u ms)", hi - lo, mean);
    /* 5 attempts -> 16 s base; jittered to 12-24 s. */
    CHECK(mean > 10000 && mean < 30000, "exponential growth on track (mean %u ms)", mean);
}
