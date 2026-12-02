#include "ktest.h"
int k_pass = 0, k_fail = 0;

void test_hist(void);
void test_energy(void);
void test_geo(void);
void test_geo_gap(void);
void test_geo_no_fix_vs_bad_fix(void);
void test_trip(void);
void test_overspeed(void);
void test_launch(void);
void test_interlock(void);
void test_envelope(void);
void test_ringbuf(void);
void test_ringbuf_wrap(void);
void test_ringbuf_corruption(void);
void test_codec(void);
void test_hmac(void);
void test_uplink(void);
void test_uplink_backoff(void);
void test_signals(void);

int main(void)
{
    test_hist();
    test_energy();
    test_geo();
    test_geo_gap();
    test_geo_no_fix_vs_bad_fix();
    test_trip();
    test_overspeed();
    test_launch();
    test_interlock();
    test_envelope();
    test_ringbuf();
    test_ringbuf_wrap();
    test_ringbuf_corruption();
    test_codec();
    test_hmac();
    test_uplink();
    test_uplink_backoff();
    test_signals();
    printf("\n%d passed, %d failed\n", k_pass, k_fail);
    return k_fail ? 1 : 0;
}
