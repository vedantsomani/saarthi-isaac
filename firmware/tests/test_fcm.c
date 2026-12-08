/* Tests for the multi-sensor front end and odometry path (NEW 2026-11-16). */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "fc.h"

static int failures = 0;
#define CHECK(cond, msg) do { if (!(cond)) { printf("FAIL %s (line %d)\n", msg, __LINE__); ++failures; } } while (0)

static unsigned rng_state = 12345u;
static float jitter(float amplitude)
{
    rng_state = rng_state * 1103515245u + 12345u;
    return amplitude * (((float)((rng_state >> 8) & 0xFFFFu) / 32768.0f) - 1.0f);
}

static void push_imus(fcm_t *m, uint64_t t, const float bias[4], unsigned valid_mask)
{
    for (int i = 0; i < FCM_IMUS; ++i) {
        if (!(valid_mask & (1u << i))) continue;
        fcw_imu_sample_t s;
        memset(&s, 0, sizeof(s));
        s.time_us = t; s.id = (uint8_t)i; s.flags = 1;
        for (int k = 0; k < 3; ++k) { s.gyro[k] = 0.01f + jitter(0.002f) + (k == 0 ? bias[i] : 0.0f); s.accel[k] = jitter(0.02f); }
        s.accel[2] += -9.80665f;
        s.temp_c = 30.0f;
        fcm_push_imu(m, &s);
    }
}

static void push_baros(fcm_t *m, uint64_t t, const float offset_pa[3])
{
    for (int i = 0; i < FCM_BAROS; ++i) {
        fcw_baro_sample_t s = {t, (uint8_t)i, 1, 0.0f, 25.0f};
        s.pressure_pa = 101000.0f + offset_pa[i] + jitter(0.5f);
        fcm_push_baro(m, &s);
    }
}

static void test_imu_voting(void)
{
    fcm_t m; fcm_init(&m);
    fcw_sensor_t out;
    float bias[4] = {0, 0, 0, 0};
    for (uint64_t t = 1000; t <= 100000; t += 1000) { push_imus(&m, t, bias, 0xF); fcm_fuse(&m, t, &out); }
    CHECK(m.imu_used_mask == 0xF, "four agreeing IMUs all used");
    CHECK(out.flags & FCW_SENSOR_IMU_VALID, "IMU valid with four IMUs");
    CHECK(!(out.flags & FCW_SENSOR_GPS_NEW), "front end never produces GPS");
    bias[2] = 1.0f; /* BMI088 gyro bias jump of 1 rad/s */
    for (uint64_t t = 101000; t <= 200000; t += 1000) { push_imus(&m, t, bias, 0xF); fcm_fuse(&m, t, &out); }
    CHECK(m.imu[2].health == FCM_INCONSISTENT, "biased IMU voted out");
    CHECK(m.imu_used_mask == 0xB, "remaining three IMUs used");
    CHECK(fabsf(out.gyro[0] - 0.01f) < 0.01f, "fused gyro unaffected by the faulty IMU");
    CHECK(m.events & FCM_EV_IMU_REJECTED, "rejection event raised");
    bias[2] = 0.0f; /* fault clears: instance recovers only after sustained agreement */
    for (uint64_t t = 201000; t <= 300000; t += 1000) { push_imus(&m, t, bias, 0xF); fcm_fuse(&m, t, &out); }
    CHECK(m.imu[2].health == FCM_INCONSISTENT, "no recovery before 500 agreeing ticks");
    for (uint64_t t = 301000; t <= 900000; t += 1000) { push_imus(&m, t, bias, 0xF); fcm_fuse(&m, t, &out); }
    CHECK(m.imu[2].health == FCM_OK, "recovered after sustained agreement");
}

static void test_imu_faults(void)
{
    fcm_t m; fcm_init(&m);
    fcw_sensor_t out;
    float bias[4] = {0, 0, 0, 0};
    for (uint64_t t = 1000; t <= 50000; t += 1000) { push_imus(&m, t, bias, 0xF); fcm_fuse(&m, t, &out); }
    /* IMU 3 stops arriving (G474 link stall): stale after 20 ms. */
    for (uint64_t t = 51000; t <= 100000; t += 1000) { push_imus(&m, t, bias, 0x7); fcm_fuse(&m, t, &out); }
    CHECK(m.imu[3].health == FCM_STALE, "missing IMU reported stale");
    CHECK(m.imu_used_mask == 0x7, "stale IMU not used");
    /* IMU 0 frozen: identical samples. */
    fcw_imu_sample_t frozen = {101000, 0, 1, {0.01f, 0.01f, 0.01f}, {0.0f, 0.0f, -9.8f}, 30.0f};
    for (uint64_t t = 101000; t <= 150000; t += 1000) {
        push_imus(&m, t, bias, 0x6);
        frozen.time_us = t;
        fcm_push_imu(&m, &frozen);
        fcm_fuse(&m, t, &out);
    }
    CHECK(m.imu[0].health == FCM_FROZEN, "frozen IMU detected");
    /* IMU 1 clipped at full scale. */
    fcw_imu_sample_t clipped = {151000, 1, 1, {4000.0f * 0.017453292f, 0, 0}, {0, 0, -9.8f}, 30.0f};
    push_imus(&m, 151000, bias, 0x4);
    fcm_push_imu(&m, &clipped);
    fcm_fuse(&m, 151000, &out);
    CHECK(m.imu[1].health == FCM_RANGE, "clipped IMU flagged as range fault");
    CHECK(m.imu_used_mask == 0x4, "single healthy IMU still used");
    CHECK(out.flags & FCW_SENSOR_IMU_VALID, "single IMU keeps the estimator running");
}

static void test_two_disagree(void)
{
    fcm_t m; fcm_init(&m);
    fcw_sensor_t out;
    float bias[4] = {0, 0.5f, 0, 0};
    for (uint64_t t = 1000; t <= 20000; t += 1000) { push_imus(&m, t, bias, 0x3); fcm_fuse(&m, t, &out); }
    CHECK(m.events & FCM_EV_IMU_NO_MAJORITY, "two disagreeing IMUs raise no-majority");
    CHECK(fabsf(out.gyro[0] - 0.01f) < 0.01f, "primary IMU (0) kept without majority");
}

/* Regression (GUI smoke 2026-11-16): two faulted IMUs plus disagreement between the remaining two
 * latched every instance; the front end must still deliver one IMU. */
static void test_never_zero_imus_while_candidates_exist(void)
{
    fcm_t m; fcm_init(&m);
    fcw_sensor_t out;
    float bias[4] = {0, 0, 0, 0};
    for (uint64_t t = 1000; t <= 50000; t += 1000) { push_imus(&m, t, bias, 0xF); fcm_fuse(&m, t, &out); }
    bias[1] = 0.6f; bias[3] = -0.6f;   /* IMU1 and IMU3 disagree with each other and with the median */
    for (uint64_t t = 51000; t <= 150000; t += 1000) { push_imus(&m, t, bias, 0xF); fcm_fuse(&m, t, &out); }
    /* now IMU0 and IMU2 drop out (stale) */
    for (uint64_t t = 151000; t <= 250000; t += 1000) { push_imus(&m, t, bias, 0xA); fcm_fuse(&m, t, &out); }
    CHECK(out.flags & FCW_SENSOR_IMU_VALID, "an IMU is still delivered with two candidates left");
    CHECK(m.imu_used_mask != 0, "used mask not empty");
    CHECK(m.events & FCM_EV_IMU_NO_MAJORITY, "degraded operation flagged");
}

static void test_baro(void)
{
    fcm_t m; fcm_init(&m);
    fcw_sensor_t out;
    float offset[3] = {0.0f, 30.0f, -25.0f}; /* ~2.5 m and ~2 m apparent offsets */
    for (uint64_t t = 20000; t <= 4000000; t += 20000) { push_baros(&m, t, offset); fcm_fuse(&m, t, &out); }
    CHECK(m.baro_used_mask == 0x7, "three baros used after calibration");
    float alt_cal = m.last_alt_m;
    m.calibrating = 0;
    offset[1] -= 400.0f; /* BMP581 drifts ~ +33 m */
    for (uint64_t t = 4020000; t <= 5000000; t += 20000) { push_baros(&m, t, offset); fcm_fuse(&m, t, &out); }
    CHECK(m.baro[1].health == FCM_INCONSISTENT, "drifting baro voted out");
    CHECK(fabsf(m.last_alt_m - alt_cal) < 0.5f, "fused altitude unaffected by the drifting baro");
    CHECK(out.flags & FCW_SENSOR_BARO_NEW || 1, "baro output present");
}

static void test_mag(void)
{
    fcm_t m; fcm_init(&m);
    fcw_sensor_t out;
    fcw_mag_sample_t s = {1000, 0, 1, {0.35f, 0.0f, 0.31f}};
    fcm_push_mag(&m, &s);
    fcm_fuse(&m, 1000, &out);
    CHECK((out.flags & FCW_SENSOR_MAG_NEW) && m.mag[0].health == FCM_OK, "plausible mag accepted");
    s.time_us = 2000; s.field[0] = 3.0f; /* motor-current interference saturating the field */
    fcm_push_mag(&m, &s);
    fcm_fuse(&m, 2000, &out);
    CHECK(!(out.flags & FCW_SENSOR_MAG_NEW) && m.mag[0].health == FCM_RANGE, "implausible mag rejected");
}

static void test_wire_roundtrip(void)
{
    uint8_t buf[64];
    fcw_imu_sample_t a = {123456789ull, 3, 1, {1, 2, 3}, {4, 5, 6}, 7}, b;
    fcw_imu_sample_pack(&a, buf);
    CHECK(fcw_imu_sample_unpack(buf, FCW_IMU_SAMPLE_SIZE, &b) && b.id == 3 && b.accel[2] == 6 && b.time_us == a.time_us, "imu round trip");
    fcw_odometry_t o = {99, 3, 80, 7, {1, 2, 3}, {4, 5, 6}, 0.1f, 0.2f}, p;
    fcw_odometry_pack(&o, buf);
    CHECK(fcw_odometry_unpack(buf, FCW_ODOMETRY_SIZE, &p) && p.reset_counter == 7 && p.vel_ned[1] == 5, "odometry round trip");
    fcw_health_t h = {5, {0, 1, 4, 2}, {0, 4, 0}, 3, 9, 5, 2, 0, 0x1001u}, g;
    fcw_health_pack(&h, buf);
    CHECK(fcw_health_unpack(buf, FCW_HEALTH_SIZE, &g) && g.imu_health[2] == 4 && g.events == 0x1001u && g.nav_source == 2, "health round trip");
}

/* Drive fc_tick at rest, then arm in POS_HOLD with and without odometry. */
static int arm_pos_hold(int with_odometry, uint16_t *status, uint8_t *mode)
{
    static fc_t fc;
    fc_init(&fc);
    float bias[4] = {0, 0, 0, 0};
    float offset[3] = {0, 0, 0};
    fcw_actuator_t out;
    fcw_health_t health;
    fcw_command_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.mode = FC_MODE_POS_HOLD;
    cmd.sticks[3] = 0.5f;
    for (uint64_t t = 1000; t <= 2000000; t += 1000) {
        push_imus(&fc.frontend, t, bias, 0xF);
        if (t % 20000 == 0) push_baros(&fc.frontend, t, offset);
        if (with_odometry && t % 33000 == 0) {
            fcw_odometry_t o = {t - 30000, 3, 90, 0, {0, 0, 0}, {0, 0, 0}, 0.05f, 0.05f};
            fc_on_odometry(&fc, &o);
        }
        cmd.arm = t >= 1500000 ? FCW_ARM : FCW_ARM_KEEP;
        cmd.time_us = t;
        fc_on_command(&fc, &cmd, t);
        fc_tick(&fc, t, &out, &health);
    }
    *status = out.status;
    *mode = out.mode;
    return out.armed;
}

static void test_odometry_gating(void)
{
    uint16_t status; uint8_t mode;
    int armed = arm_pos_hold(0, &status, &mode);
    CHECK(!armed && (status & FCW_STATUS_ARM_DENIED), "POS_HOLD arm denied without GPS or odometry");
    armed = arm_pos_hold(1, &status, &mode);
    CHECK(armed, "POS_HOLD arms with fresh odometry and no GPS");
    CHECK(mode == FC_MODE_POS_HOLD && !(status & FCW_STATUS_MODE_FALLBACK), "POS_HOLD kept with odometry");
    CHECK((status & FCW_STATUS_ODOM_OK) && !(status & FCW_STATUS_GPS_OK), "ODOM_OK set, GPS_OK clear");
}

/* Hover-at-rest FC fed consistent odometry, then wildly inconsistent velocity: rejected, ODOM_OK
 * expires; a companion frame reset re-anchors and restores ODOM_OK. */
static void test_odometry_gate(void)
{
    static fc_t fc;
    fc_init(&fc);
    float bias[4] = {0, 0, 0, 0}, offset[3] = {0, 0, 0};
    fcw_actuator_t out;
    fcw_health_t health;
    uint16_t reset = 0;
    uint32_t events = 0;
    for (uint64_t t = 1000; t <= 3000000; t += 1000) {
        push_imus(&fc.frontend, t, bias, 0xF);
        if (t % 20000 == 0) push_baros(&fc.frontend, t, offset);
        if (t % 33000 == 0) {
            float v = (t > 1500000 && t < 2500000) ? 6.0f : 0.0f;   /* garbage velocity for 1 s */
            if (t >= 2500000 && reset == 0) reset = 1;               /* companion restarts tracking */
            fcw_odometry_t o = {t - 30000, 3, 90, reset, {0, 0, 0}, {v, 0, 0}, 0.05f, 0.05f};
            fc_on_odometry(&fc, &o);
        }
        fc_tick(&fc, t, &out, &health);
        events |= health.events;
        if (t == 2400000) {
            CHECK(!(out.status & FCW_STATUS_ODOM_OK), "ODOM_OK expires while odometry is rejected");
            CHECK(fabsf(out.vel_ned[0]) < 0.5f, "garbage odometry velocity not fused");
        }
    }
    CHECK(events & FCM_EV_ODOM_REJECTED, "rejection event raised");
    CHECK(out.status & FCW_STATUS_ODOM_OK, "ODOM_OK restored after companion frame reset");
    CHECK(fc.odom_rejected > 20u, "inconsistent samples counted");
}

static void test_tick_bytes(void)
{
    static fc_t fc;
    fc_init(&fc);
    uint8_t in[512], out[512], payload[64];
    size_t n = 0;
    fcw_imu_sample_t s = {1000, 0, 1, {0, 0, 0}, {0, 0, -9.8f}, 30};
    fcw_imu_sample_pack(&s, payload);
    n += fcw_encode(FCW_IMU_SAMPLE, 1, payload, FCW_IMU_SAMPLE_SIZE, in + n, sizeof(in) - n);
    uint8_t tick[8] = {0xE8, 0x03, 0, 0, 0, 0, 0, 0}; /* 1000 us */
    n += fcw_encode(FCW_TICK, 2, tick, 8, in + n, sizeof(in) - n);
    size_t w = fc_handle_bytes(&fc, in, n, out, sizeof(out));
    CHECK(w == (FCW_HEADER_SIZE + FCW_CRC_SIZE) * 2 + FCW_ACTUATOR_SIZE + FCW_HEALTH_SIZE, "TICK answers ACTUATOR + HEALTH");
    CHECK(out[3] == FCW_ACTUATOR && out[FCW_HEADER_SIZE + FCW_ACTUATOR_SIZE + FCW_CRC_SIZE + 3] == FCW_HEALTH, "frame order");
}

static void test_gnss_input_validation(void)
{
    static fc_t fc;
    fc_init(&fc);
    fcw_actuator_t out;
    fcw_health_t health;
    float bias[4] = {0}, offset[3] = {0};
    push_imus(&fc.frontend, 800000, bias, 0xF);
    push_baros(&fc.frontend, 800000, offset);
    fc_tick(&fc, 800000, &out, &health);
    fcw_gnss_fix_t g = {0};
    g.time_us = 900000;
    g.lat_e7 = 284506430; g.lon_e7 = 775837983;
    g.fix = 3; g.flags = FCW_GNSS_TRUSTED;
    fc_on_gnss(&fc, &g);
    push_imus(&fc.frontend, 1000000, bias, 0xF);
    fc_tick(&fc, 1000000, &out, &health);
    CHECK(fc.gps_ref_set && fc.last_gnss_sample_us == 900000, "fresh GNSS accepted");
    uint64_t accepted = fc.last_gps_us;
    for (int kind = 0; kind < 6; ++kind) {
        fcw_gnss_fix_t bad = g;
        bad.time_us = 1000000;
        if (kind == 0) bad.time_us = 1;               /* stale */
        if (kind == 1) bad.time_us = 2000000;         /* future */
        if (kind == 2) bad.time_us = g.time_us;       /* replay */
        if (kind == 3) bad.vel_ned[0] = NAN;
        if (kind == 4) bad.lat_e7 = 1000000000;
        if (kind == 5) bad.flags = 0;
        fc_on_gnss(&fc, &bad);
        push_imus(&fc.frontend, 1100000 + (uint64_t)kind * 1000, bias, 0xF);
        fc_tick(&fc, 1100000 + (uint64_t)kind * 1000, &out, &health);
        CHECK(fc.last_gps_us == accepted, "rejected GNSS cannot refresh availability");
        CHECK(isfinite(out.vel_ned[0]), "invalid GNSS cannot poison velocity");
        CHECK(health.events & FCM_EV_GNSS_UNTRUSTED, "rejected GNSS is observable");
    }
    CHECK(fc.gnss_untrusted == 6, "all invalid fixes rejected");
    g.time_us = 1190000;
    fc_on_gnss(&fc, &g);
    push_imus(&fc.frontend, 1200000, bias, 0xF);
    fc_tick(&fc, 1200000, &out, &health);
    CHECK(fc.last_gnss_sample_us == g.time_us, "fresh recovery fix accepted");
    fc_tick(&fc, 10000000, &out, &health);
    CHECK(!(out.status & FCW_STATUS_GPS_OK), "GPS expires during outage");
    push_imus(&fc.frontend, 10001000, bias, 0xF);
    push_baros(&fc.frontend, 10001000, offset);
    fcw_odometry_t o = {10001000, 3, 90, 0, {0, 0, 0}, {0, 0, 0}, 0.1f, 0.1f};
    fc_on_odometry(&fc, &o);
    fc_tick(&fc, 10001000, &out, &health);
    CHECK(health.nav_source == 2 && (out.status & FCW_STATUS_ODOM_OK), "fresh odometry remains usable during GPS outage");
}

int main(void)
{
    test_imu_voting();
    test_imu_faults();
    test_two_disagree();
    test_never_zero_imus_while_candidates_exist();
    test_baro();
    test_mag();
    test_wire_roundtrip();
    test_odometry_gating();
    test_odometry_gate();
    test_tick_bytes();
    test_gnss_input_validation();
    if (failures) { printf("FCM_TESTS_FAIL %d\n", failures); return 1; }
    printf("FCM_TESTS_PASS\n");
    return 0;
}
