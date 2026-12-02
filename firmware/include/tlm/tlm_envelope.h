/* tlm_envelope.h — the JSON batch the device uploads.
 *
 * The device posts a `bulkData` array of {type, vehicleno, data} records,
 * matching an existing ingest format rather than inventing a new schema:
 *
 *   - the existing server pipeline keeps working with ZERO backend changes;
 *   - old and new devices can run side by side through the same pipeline,
 *     which makes comparing them apples-to-apples;
 *   - if the first units are wrong, rolling back is unplugging them.
 *
 * The edge conclusions ride in the same array under NEW type values ("trip",
 * "launch", "overspeed", "health"). A server that only reads type='gps' and
 * type='can' ignores them harmlessly until it is ready to read them.
 * Forward-compatible by construction, not by versioning.
 *
 * No malloc, no snprintf of floats (soft-float printf is enormous on a G0);
 * fixed-point integers are formatted by hand.
 */
#ifndef TLM_ENVELOPE_H
#define TLM_ENVELOPE_H

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include "tlm/tlm_sample.h"
#include "tlm/tlm_edge.h"

typedef struct {
    char    *buf;
    size_t   cap;
    size_t   len;
    bool     overflow;     /* sticky: once true the buffer is not valid JSON */
    bool     first;        /* first element of bulkData not yet written */
    const char *vehicleno;
} tlm_env_t;

void tlm_env_begin(tlm_env_t *w, char *buf, size_t cap, const char *vehicleno);
void tlm_env_add_gps(tlm_env_t *w, const tlm_sample_t *s);
void tlm_env_add_can(tlm_env_t *w, const tlm_sample_t *s);
void tlm_env_add_trip(tlm_env_t *w, const tlm_trip_t *t);
void tlm_env_add_launch(tlm_env_t *w, const tlm_launch_est_t *l);
void tlm_env_add_overspeed(tlm_env_t *w, const tlm_overspeed_evt_t *o);
void tlm_env_add_health(tlm_env_t *w, const tlm_edge_t *e,
                          int64_t t_utc_ms, uint32_t buffer_depth,
                          int16_t rssi_dbm, const char *fw);
/* Returns false if the buffer overflowed at any point — in which case the
 * caller must flush what fits and start a new batch, never post a truncated
 * body. A silently truncated batch is a corrupted batch. */
bool tlm_env_end(tlm_env_t *w);

#endif /* TLM_ENVELOPE_H */
