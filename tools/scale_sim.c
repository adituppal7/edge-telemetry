/* scale_sim.c — what the backend sees when the fleet comes back at once.
 *
 * Steady state is easy and uninteresting: a device that uploads conclusions
 * rather than raw samples speaks a couple of dozen times a day, so even a very
 * large fleet is a trickle. The number that actually breaks systems is the
 * SPIKE — a tower outage, a regional network fault or a backend deploy ends,
 * and every device that has been queuing tries to drain at the same moment.
 *
 * That is a thundering herd, and it is self-inflicted: if every unit uses the
 * same backoff schedule, they all wake in the same millisecond, overload the
 * endpoint, all get a 503, back off identically, and do it again. The fleet
 * synchronises itself into a denial-of-service against its own server.
 *
 * The existing unit test proves the backoff is jittered at all, across 200
 * devices. This asks the operational question instead: across 20,000 devices,
 * what is the PEAK arrivals per second after an outage, and how long does the
 * recovery take? Those two numbers size the ingest endpoint.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "tlm/tlm_uplink.h"
#include "tlm/tlm_ringbuf.h"
#include "tlm/tlm_flash.h"

#define HORIZON_S 900          /* watch 15 minutes of recovery */

static void run(int fleet, int failures)
{
    static char body[2048];
    static int arrivals[HORIZON_S + 1];
    memset(arrivals, 0, sizeof arrivals);

    uint64_t sum = 0; uint32_t lo = 0xFFFFFFFFu, hi = 0;
    for (int i = 0; i < fleet; i++) {
        char id[24]; snprintf(id, sizeof id, "TLM-%05d", i);
        tlm_flash_t f, cf; tlm_flash_sim_t sim, csim;
        tlm_ringbuf_t ring, cur;
        tlm_flash_sim_init(&f, &sim, 8u * 4096u, 4096u);
        tlm_flash_sim_init(&cf, &csim, 2u * 4096u, 4096u);
        tlm_rb_format(&ring, &f); tlm_rb_format(&cur, &cf);
        tlm_uplink_t u;
        tlm_uplink_init(&u, &ring, &cur, id, (const uint8_t *)"k", 1, body, sizeof body);
        /* The outage: every device fails the same number of attempts at the
         * same instant, which is the worst case the network can hand us. */
        for (int a = 0; a < failures; a++) tlm_uplink_nack(&u);
        uint32_t s = u.backoff_ms / 1000;
        if (u.backoff_ms < lo) lo = u.backoff_ms;
        if (u.backoff_ms > hi) hi = u.backoff_ms;
        sum += u.backoff_ms;
        if (s <= HORIZON_S) arrivals[s]++;
        tlm_flash_sim_free(&sim); tlm_flash_sim_free(&csim);
    }

    int peak = 0, peak_s = 0, first = -1, last = 0, seen = 0;
    for (int s = 0; s <= HORIZON_S; s++) {
        if (arrivals[s] > peak) { peak = arrivals[s]; peak_s = s; }
        if (arrivals[s] && first < 0) first = s;
        if (arrivals[s]) last = s;
        seen += arrivals[s];
    }
    double mean_s = (double)sum / fleet / 1000.0;
    printf("  %6d devices | retry window %3d-%3d s | mean %5.1f s | "
           "PEAK %5d req/s at t=%ds | spread over %d s\n",
           fleet, lo / 1000, hi / 1000, mean_s, peak, peak_s, last - first + 1);
    if (seen < fleet)
        printf("           (%d devices retry beyond the %d s horizon)\n",
               fleet - seen, HORIZON_S);
}

int main(void)
{
    printf("\n=== FLEET SCALE — recovery after a total outage ===\n");
    printf("Every device fails N attempts at the same instant, then retries.\n");

    for (int failures = 1; failures <= 6; failures += 5) {   /* first retry, then deep backoff */
        printf("\n-- after %d consecutive failures --\n", failures);
        run(1000, failures);
        run(10000, failures);
        run(20000, failures);
    }

    printf("\n--- steady state, for comparison --------------------------\n");
    /* Measured from the virtual-bike run: 220 uplink records per bike per
     * 10 days = 22/day. */
    const double REC_PER_DAY = 22.0;
    int sizes[] = { 100, 1000, 10000, 20000 };
    for (unsigned i = 0; i < sizeof sizes / sizeof *sizes; i++)
        printf("  %6d devices: %9.0f requests/day = %6.2f req/s average\n",
               sizes[i], sizes[i] * REC_PER_DAY, sizes[i] * REC_PER_DAY / 86400.0);

    printf("\nReading it: the peak is what the ingest endpoint must absorb without\n"
           "returning errors. If it returns errors the devices back off again and\n"
           "the herd re-forms, so the peak is not merely a latency question —\n"
           "under-provisioning it is self-reinforcing.\n");
    return 0;
}
