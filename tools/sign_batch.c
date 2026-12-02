/* sign_batch.c — build and sign a batch with the REAL firmware code.
 *
 * Not a mock: this links the same tlm_envelope, tlm_uplink, tlm_ringbuf
 * and tlm_hmac that will run on the bike. It writes the batch body to a file
 * and prints the signature, so curl can post it to an ingest endpoint and
 * prove the firmware and the backend agree about bytes and MACs before any
 * hardware exists.
 *
 *   sign_batch <master-secret> <device-id> <out.json>
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "tlm/tlm_uplink.h"
#include "tlm/tlm_hmac.h"

int main(int argc, char **argv)
{
    if (argc < 4) { fprintf(stderr, "usage: sign_batch <master> <device-id> <out>\n"); return 2; }
    const char *master = argv[1], *dev = argv[2], *out = argv[3];

    /* The device never holds the master. It is injected at provisioning with
     * exactly this derived key and nothing else. */
    uint8_t key[32];
    tlm_hmac_sha256((const uint8_t *)master, strlen(master), dev, strlen(dev), key);

    tlm_flash_t f, cf; tlm_flash_sim_t sim, csim;
    tlm_ringbuf_t ring, cur;
    tlm_flash_sim_init(&f, &sim, 32u * 4096u, 4096u);
    tlm_flash_sim_init(&cf, &csim, 2u * 4096u, 4096u);
    tlm_rb_format(&ring, &f); tlm_rb_format(&cur, &cf);

    /* Three plausible trips, the shape the edge engine really emits. */
    for (uint32_t i = 1; i <= 3; i++) {
        tlm_event_t ev; memset(&ev, 0, sizeof ev);
        ev.kind = KE_TRIP;
        ev.u.trip.trip_id = i;
        ev.u.trip.t_start_utc_ms = 1789000000000ll + i * 3600000ll;
        ev.u.trip.t_end_utc_ms   = ev.u.trip.t_start_utc_ms + 1800000ll;
        ev.u.trip.total_s = 1800; ev.u.trip.moving_s = 1490; ev.u.trip.idle_s = 310;
        ev.u.trip.stops = 14;
        ev.u.trip.dist_gps_m = 11800 + i * 40;
        ev.u.trip.dist_wheel_m = 11640 + i * 40;
        ev.u.trip.wh_out_mwh = 268000 + i * 900;
        ev.u.trip.energy_n = 1470;
        ev.u.trip.v_max_cms = 1290; ev.u.trip.v_p95_cms = 1180;
        ev.u.trip.v_mean_moving_cms = 790;
        ev.u.trip.ratio_med_e6 = 23880; ev.u.trip.ratio_n = 1102;
        ev.u.trip.motor_temp_max_c = 61; ev.u.trip.ctrl_temp_max_c = 48;
        ev.u.trip.pack_mv_start = 58100; ev.u.trip.pack_mv_end = 51900;
        ev.u.trip.pack_mv_min = 50700;
        tlm_uplink_record(&ring, &ev);
    }

    static char body[32768];
    tlm_uplink_t u;
    tlm_uplink_init(&u, &ring, &cur, dev, key, sizeof key, body, sizeof body);
    uint16_t n = tlm_uplink_build(&u, sizeof body);
    if (!n) { fprintf(stderr, "nothing to send\n"); return 1; }

    FILE *fp = fopen(out, "wb");
    if (!fp) { perror(out); return 1; }
    fwrite(u.body, 1, u.body_len, fp);
    fclose(fp);

    printf("%s\n", u.sig_hex);
    fprintf(stderr, "records=%u bytes=%zu sha256=%s\n", n, u.body_len, u.hash_hex);
    return 0;
}
