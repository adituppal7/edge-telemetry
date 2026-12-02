#include "tlm/tlm_envelope.h"
#include <string.h>

static void put(tlm_env_t *w, const char *s, size_t n)
{
    if (w->overflow) return;
    if (w->len + n + 1 > w->cap) { w->overflow = true; return; }
    memcpy(w->buf + w->len, s, n);
    w->len += n;
    w->buf[w->len] = '\0';
}
static void puts_(tlm_env_t *w, const char *s) { put(w, s, strlen(s)); }

static void put_i64(tlm_env_t *w, int64_t v)
{
    char tmp[24];
    int i = sizeof tmp;
    bool neg = v < 0;
    uint64_t u = neg ? (uint64_t)(-(v + 1)) + 1u : (uint64_t)v;
    do { tmp[--i] = (char)('0' + (u % 10)); u /= 10; } while (u);
    if (neg) tmp[--i] = '-';
    put(w, tmp + i, sizeof tmp - i);
}

/* Fixed-point -> decimal, without ever touching a float. `scale` is the number
 * of decimal places, `div` the corresponding power of ten. */
static void put_fixed(tlm_env_t *w, int64_t v, int scale, int64_t div)
{
    bool neg = v < 0;
    uint64_t u = neg ? (uint64_t)(-(v + 1)) + 1u : (uint64_t)v;
    uint64_t ip = u / (uint64_t)div, fp = u % (uint64_t)div;
    if (neg && (ip || fp)) puts_(w, "-");
    put_i64(w, (int64_t)ip);
    if (scale > 0) {
        char frac[12];
        for (int i = scale - 1; i >= 0; i--) { frac[i] = (char)('0' + (fp % 10)); fp /= 10; }
        /* trim trailing zeros, but never leave a bare dot */
        int n = scale;
        while (n > 1 && frac[n - 1] == '0') n--;
        if (!(n == 1 && frac[0] == '0')) { puts_(w, "."); put(w, frac, n); }
    }
}

static void key(tlm_env_t *w, const char *k)
{
    puts_(w, "\""); puts_(w, k); puts_(w, "\":");
}
static void comma(tlm_env_t *w) { puts_(w, ","); }

static void open_rec(tlm_env_t *w, const char *type)
{
    if (!w->first) puts_(w, ",");
    w->first = false;
    puts_(w, "{\"type\":\""); puts_(w, type);
    puts_(w, "\",\"vehicleno\":\""); puts_(w, w->vehicleno);
    puts_(w, "\",\"data\":{");
}
static void close_rec(tlm_env_t *w) { puts_(w, "}}"); }

void tlm_env_begin(tlm_env_t *w, char *buf, size_t cap, const char *vehicleno)
{
    w->buf = buf; w->cap = cap; w->len = 0;
    w->overflow = false; w->first = true; w->vehicleno = vehicleno;
    if (cap) buf[0] = '\0';
    puts_(w, "{\"bulkData\":[");
}

bool tlm_env_end(tlm_env_t *w)
{
    puts_(w, "]}");
    return !w->overflow;
}

/* ---- the two record types the existing pipeline already decodes ---------- */

void tlm_env_add_gps(tlm_env_t *w, const tlm_sample_t *s)
{
    open_rec(w, "gps");
    key(w, "time");      put_i64(w, s->t_utc_ms);                comma(w);
    key(w, "lat");       put_fixed(w, s->lat_e7, 7, 10000000ll); comma(w);
    key(w, "lng");       put_fixed(w, s->lon_e7, 7, 10000000ll); comma(w);
    /* cm/s -> km/h with two decimals: cms * 36 gives 1e-3 km/h. */
    key(w, "speed");     put_fixed(w, (int64_t)s->gps_speed_cms * 36, 3, 1000); comma(w);
    key(w, "heading");   put_fixed(w, s->heading_cdeg, 2, 100);   comma(w);
    key(w, "alti");      put_fixed(w, s->alt_dm, 1, 10);          comma(w);
    key(w, "ignstatus"); put_i64(w, s->ignition ? 1 : 0);
    /* Extensions the old rollup ignores and the new one uses to know how much
     * to trust the fix. */
    comma(w); key(w, "fix");  put_i64(w, s->fix);
    comma(w); key(w, "sats"); put_i64(w, s->sats);
    comma(w); key(w, "hdop"); put_fixed(w, s->hdop_e2, 2, 100);
    close_rec(w);
}

void tlm_env_add_can(tlm_env_t *w, const tlm_sample_t *s)
{
    open_rec(w, "can");
    key(w, "time"); put_i64(w, s->t_utc_ms);

    if (kv_has(s, KV_PACK_V)) { comma(w); key(w, "battery_voltage");
        put_fixed(w, s->pack_mv, 3, 1000); }
    if (kv_has(s, KV_PACK_I)) {
        /* The existing format sends current UNSIGNED and puts the sign in
         * a separate power field. We keep both so a server that still reads the old
         * convention is not surprised, and add `current_signed` for the one
         * that knows better. */
        int32_t ma = s->pack_ma, mag = ma < 0 ? -ma : ma;
        comma(w); key(w, "current");        put_fixed(w, mag, 3, 1000);
        comma(w); key(w, "current_signed"); put_fixed(w, ma, 3, 1000);
        if (kv_has(s, KV_PACK_V)) {
            int64_t w_mw = ((int64_t)s->pack_mv * ma) / 1000;
            comma(w); key(w, "ecu_input_power"); put_fixed(w, w_mw, 3, 1000);
        }
    }
    if (kv_has(s, KV_MOTOR_RPM)) { comma(w); key(w, "motor_speed"); put_i64(w, s->motor_rpm); }
    if (kv_has(s, KV_TEMPS)) {
        comma(w); key(w, "motor_temperature");      put_i64(w, s->motor_temp_c);
        comma(w); key(w, "controller_temperature"); put_i64(w, s->ctrl_temp_c);
    }
    if (kv_has(s, KV_TORQUE))   { comma(w); key(w, "mcu_final_torque");
        put_fixed(w, s->torque_nm_e2, 2, 100); }
    if (kv_has(s, KV_THROTTLE)) { comma(w); key(w, "acceleration_pedal_position");
        put_i64(w, s->throttle_pct); }
    comma(w); key(w, "regen");      put_i64(w, s->regen ? 1 : 0);
    comma(w); key(w, "gear_state"); put_i64(w, s->gear);

    /* Fault bits, expanded back into the individual field names the rollup
     * already sums into fault_flags. */
    static const struct { uint32_t bit; const char *name; } FB[] = {
        { KF_MOTOR_ERR,      "motor_error" },
        { KF_CONTROLLER_ERR, "controller_error" },
        { KF_THROTTLE_ERR,   "throttle_error" },
        { KF_BRAKE_ERR,      "brake_error" },
        { KF_HALL_ERR,       "hall_error" },
        { KF_OVER_CURRENT,   "over_current" },
        { KF_OVER_VOLTAGE,   "over_voltage" },
        { KF_UNDER_VOLTAGE,  "under_voltage" },
        { KF_MOTOR_OVERTEMP, "motor_over_temperature" },
        { KF_CTRL_OVERTEMP,  "controller_over_temperature" }
    };
    for (unsigned i = 0; i < sizeof FB / sizeof FB[0]; i++) {
        comma(w); key(w, FB[i].name); put_i64(w, (s->fault_bits & FB[i].bit) ? 1 : 0);
    }
    close_rec(w);
}

/* ---- the edge conclusions. New types; the old rollup skips them. -------- */

void tlm_env_add_trip(tlm_env_t *w, const tlm_trip_t *t)
{
    open_rec(w, "trip");
    key(w, "trip_id");     put_i64(w, t->trip_id);            comma(w);
    key(w, "time");        put_i64(w, t->t_start_utc_ms);     comma(w);
    key(w, "end_time");    put_i64(w, t->t_end_utc_ms);       comma(w);
    key(w, "total_s");     put_i64(w, t->total_s);            comma(w);
    key(w, "moving_s");    put_i64(w, t->moving_s);           comma(w);
    key(w, "idle_s");      put_i64(w, t->idle_s);             comma(w);
    key(w, "stops");       put_i64(w, t->stops);              comma(w);
    /* Both distances, always. The server decides which to trust; the device
     * does not get to hide the disagreement. */
    key(w, "dist_gps_km");   put_fixed(w, t->dist_gps_m, 3, 1000);   comma(w);
    key(w, "dist_wheel_km"); put_fixed(w, t->dist_wheel_m, 3, 1000); comma(w);
    key(w, "dist_rejected_km"); put_fixed(w, t->dist_rejected_m, 3, 1000); comma(w);
    key(w, "wh_out");      put_fixed(w, t->wh_out_mwh, 3, 1000);     comma(w);
    key(w, "wh_regen");    put_fixed(w, t->wh_regen_mwh, 3, 1000);   comma(w);
    key(w, "energy_n");    put_i64(w, t->energy_n);                  comma(w);
    key(w, "v_max");       put_fixed(w, (int64_t)t->v_max_cms * 36, 3, 1000); comma(w);
    key(w, "v_p95");       put_fixed(w, (int64_t)t->v_p95_cms * 36, 3, 1000); comma(w);
    key(w, "v_mean_moving"); put_fixed(w, (int64_t)t->v_mean_moving_cms * 36, 3, 1000); comma(w);
    key(w, "ratio_med");   put_fixed(w, t->ratio_med_e6, 6, 1000000); comma(w);
    key(w, "ratio_n");     put_i64(w, t->ratio_n);                    comma(w);
    key(w, "motor_temp_max"); put_i64(w, t->motor_temp_max_c);        comma(w);
    key(w, "ctrl_temp_max");  put_i64(w, t->ctrl_temp_max_c);         comma(w);
    key(w, "pack_v_start"); put_fixed(w, t->pack_mv_start, 3, 1000);  comma(w);
    key(w, "pack_v_end");   put_fixed(w, t->pack_mv_end, 3, 1000);    comma(w);
    key(w, "pack_v_min");   put_fixed(w, t->pack_mv_min, 3, 1000);    comma(w);
    key(w, "fault_bits");   put_i64(w, t->fault_bits_seen);           comma(w);
    key(w, "quality");      put_i64(w, t->quality);
    close_rec(w);
}

void tlm_env_add_launch(tlm_env_t *w, const tlm_launch_est_t *l)
{
    open_rec(w, "launch");
    key(w, "time");      put_i64(w, l->t_utc_ms);                  comma(w);
    key(w, "mass_kg");   put_fixed(w, l->mass_kg_e3, 3, 1000);     comma(w);
    key(w, "mass_median_kg"); put_fixed(w, l->mass_median_kg_e3, 3, 1000); comma(w);
    key(w, "mass_ols_kg");    put_fixed(w, l->mass_ols_kg_e3, 3, 1000);    comma(w);
    key(w, "payload_kg");put_fixed(w, l->payload_kg_e3, 3, 1000);  comma(w);
    key(w, "intercept_n"); put_fixed(w, l->intercept_n_e3, 3, 1000); comma(w);
    key(w, "x_spread");  put_fixed(w, l->x_spread_e3, 3, 1000);    comma(w);
    key(w, "r2");        put_fixed(w, l->r2_e4, 4, 10000);         comma(w);
    key(w, "n_points");  put_i64(w, l->n_points);                  comma(w);
    /* src matters more than the number: 1 = controller torque (absolute),
     * 2 = electrical power (relative index, biased by 1/efficiency).
     * method says which estimator won: 1 = OLS, 2 = median ratio. */
    key(w, "src");       put_i64(w, l->src);                       comma(w);
    key(w, "method");    put_i64(w, l->method);                    comma(w);
    key(w, "pitch_deg"); put_fixed(w, l->pitch_cdeg, 2, 100);
    close_rec(w);
}

void tlm_env_add_overspeed(tlm_env_t *w, const tlm_overspeed_evt_t *o)
{
    open_rec(w, "overspeed");
    key(w, "time");     put_i64(w, o->t_start_utc_ms);              comma(w);
    key(w, "duration_s");put_i64(w, o->duration_s);                 comma(w);
    key(w, "peak");     put_fixed(w, (int64_t)o->peak_cms * 36, 3, 1000); comma(w);
    key(w, "mean");     put_fixed(w, (int64_t)o->mean_cms * 36, 3, 1000); comma(w);
    key(w, "lat");      put_fixed(w, o->lat_e7, 7, 10000000ll);     comma(w);
    key(w, "lng");      put_fixed(w, o->lon_e7, 7, 10000000ll);
    close_rec(w);
}

void tlm_env_add_health(tlm_env_t *w, const tlm_edge_t *e,
                          int64_t t_utc_ms, uint32_t buffer_depth,
                          int16_t rssi_dbm, const char *fw)
{
    open_rec(w, "health");
    key(w, "time");        put_i64(w, t_utc_ms);           comma(w);
    key(w, "samples");     put_i64(w, (int64_t)e->n_samples); comma(w);
    key(w, "trips");       put_i64(w, e->n_trips);         comma(w);
    key(w, "overspeed");   put_i64(w, e->n_overspeed);     comma(w);
    key(w, "launches");    put_i64(w, e->n_launch);        comma(w);
    key(w, "dt_anomalies");put_i64(w, e->n_dt_anomalies);  comma(w);
    key(w, "buffer_depth");put_i64(w, buffer_depth);       comma(w);
    key(w, "rssi");        put_i64(w, rssi_dbm);           comma(w);
    key(w, "interlock");   puts_(w, "\"");
        puts_(w, tlm_interlock_state_str(e->interlock.state)); puts_(w, "\""); comma(w);
    key(w, "fw");          puts_(w, "\""); puts_(w, fw); puts_(w, "\"");
    close_rec(w);
}
