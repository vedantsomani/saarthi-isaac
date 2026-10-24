/* Host unit tests for the flight core: protocol, math, mixer, estimator, arming. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "fc.h"

static int failures = 0;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond); failures++; } } while (0)
#define NEAR(a, b, tol) CHECK(fabsf((float)(a) - (float)(b)) <= (tol))

static fc_t fc;

static void test_crc_and_frames(void)
{
    const uint8_t text[] = "123456789";
    CHECK(fcw_crc16(text, 9) == 0x29B1u); /* CRC-16/CCITT-FALSE check value */
    fcw_sensor_t s;
    memset(&s, 0, sizeof(s));
    s.time_us = 123456789012ull;
    s.gyro[1] = -0.25f;
    s.lat_e7 = -284500000;
    s.flags = FCW_SENSOR_IMU_VALID | FCW_SENSOR_GPS_NEW;
    uint8_t body[FCW_SENSOR_SIZE], frame[FCW_MAX_FRAME];
    fcw_sensor_pack(&s, body);
    size_t n = fcw_encode(FCW_SENSOR, 7, body, sizeof(body), frame, sizeof(frame));
    CHECK(n == FCW_HEADER_SIZE + FCW_SENSOR_SIZE + FCW_CRC_SIZE);
    fcw_parser_t parser;
    fcw_parser_init(&parser);
    uint8_t type = 0; uint32_t seq = 0; const uint8_t *payload = NULL; size_t length = 0;
    int complete = 0;
    uint8_t noise[3] = {0x00, 0xA5, 0x11};
    for (int i = 0; i < 3; ++i) complete |= fcw_parser_push(&parser, noise[i], &type, &seq, &payload, &length);
    for (size_t i = 0; i < n; ++i) complete = fcw_parser_push(&parser, frame[i], &type, &seq, &payload, &length);
    CHECK(complete == 1 && type == FCW_SENSOR && seq == 7);
    fcw_sensor_t decoded;
    CHECK(fcw_sensor_unpack(payload, length, &decoded));
    CHECK(decoded.time_us == s.time_us && decoded.lat_e7 == s.lat_e7 && decoded.gyro[1] == -0.25f);
    frame[20] ^= 0x40; /* corrupt: CRC must reject */
    complete = 0;
    for (size_t i = 0; i < n; ++i) complete |= fcw_parser_push(&parser, frame[i], &type, &seq, &payload, &length);
    CHECK(complete == 0 && parser.crc_errors == 1);
}

static void test_quaternion_math(void)
{
    quat q = q_from_euler(0.3f, -0.2f, 1.1f);
    v3 e = q_to_euler(q);
    NEAR(e.x, 0.3f, 1e-5f); NEAR(e.y, -0.2f, 1e-5f); NEAR(e.z, 1.1f, 1e-5f);
    v3 x = q_rotate(q, v3_make(1, 0, 0)), y = q_rotate(q, v3_make(0, 1, 0)), z = q_rotate(q, v3_make(0, 0, 1));
    quat r = q_from_axes(x, y, z);
    NEAR(fabsf(r.w * q.w + r.x * q.x + r.y * q.y + r.z * q.z), 1.0f, 1e-5f);
    quat yawed = q_integrate(q_identity(), v3_make(0, 0, 0.5f), 1.0f);
    NEAR(q_to_euler(yawed).z, 0.5f, 1e-5f);
}

static void test_allocation_round_trip(void)
{
    fc_init(&fc);
    fcw_sensor_t s; fcw_actuator_t a;
    memset(&s, 0, sizeof(s));
    fc_step(&fc, &s, &a); /* builds the allocation */
    CHECK(fc.alloc_ok);
    float target[4] = {14.7f, 0.2f, -0.1f, 0.01f};
    float ratio = fc.params[FC_P_KQ] / fc.params[FC_P_KT];
    float out[4] = {0, 0, 0, 0};
    for (int i = 0; i < 4; ++i) {
        float t = 0;
        for (int j = 0; j < 4; ++j) t += fc.alloc_inv[i][j] * target[j];
        out[0] += t;
        out[1] += -fc.params[FC_P_ROT0_Y + 3 * i] * t;
        out[2] += fc.params[FC_P_ROT0_X + 3 * i] * t;
        out[3] += fc.params[FC_P_ROT0_DIR + 3 * i] * ratio * t;
    }
    for (int k = 0; k < 4; ++k) NEAR(out[k], target[k], 1e-4f);
}

static fcw_sensor_t level_sample(uint64_t t)
{
    fcw_sensor_t s;
    memset(&s, 0, sizeof(s));
    s.time_us = t;
    s.accel[2] = -FC_G;
    s.mag[0] = 0.33f; s.mag[2] = 0.32f;
    s.baro_pa = 101325.0f;
    s.lat_e7 = 284500000; s.lon_e7 = 775800000; s.fix = 3; s.sats = 12;
    s.flags = FCW_SENSOR_IMU_VALID;
    if (t % 20000u == 0) s.flags |= FCW_SENSOR_MAG_NEW | FCW_SENSOR_BARO_NEW;
    if (t % 100000u == 0) s.flags |= FCW_SENSOR_GPS_NEW;
    return s;
}

static void test_estimator_converges_from_wrong_attitude(void)
{
    fc_init(&fc);
    fcw_actuator_t a;
    fcw_sensor_t s = level_sample(0);
    fc_step(&fc, &s, &a);
    fc.q = q_from_euler(0.4f, -0.3f, 0.8f); /* deliberately wrong */
    for (uint64_t t = 1000; t <= 15000000u; t += 1000) { s = level_sample(t); fc_step(&fc, &s, &a); }
    v3 e = q_to_euler(fc.q);
    NEAR(e.x, 0.0f, 0.01f); NEAR(e.y, 0.0f, 0.01f); NEAR(e.z, 0.0f, 0.02f);
    CHECK(a.status & FCW_STATUS_EST_OK);
    CHECK(a.status & FCW_STATUS_GPS_OK);
    NEAR(fc.pos.z, 0.0f, 0.05f);
}

static void command(uint8_t arm, uint8_t mode, float throttle, uint64_t t)
{
    fcw_command_t c;
    memset(&c, 0, sizeof(c));
    c.time_us = t; c.arm = arm; c.mode = mode; c.sticks[3] = throttle;
    fc_on_command(&fc, &c, t);
}

static void test_arming_rules_and_link_failsafe(void)
{
    fc_init(&fc);
    fcw_actuator_t a;
    fcw_sensor_t s = level_sample(0);
    fc_step(&fc, &s, &a);
    command(FCW_ARM, FC_MODE_STABILIZE, 0.0f, 1000); /* estimator not settled yet */
    s = level_sample(1000); fc_step(&fc, &s, &a);
    CHECK(!a.armed && (a.status & FCW_STATUS_ARM_DENIED));
    uint64_t t = 1000;
    for (; t < 1000000u; t += 1000) { s = level_sample(t); fc_step(&fc, &s, &a); }
    command(FCW_ARM, FC_MODE_STABILIZE, 0.0f, t); /* held request: no re-attempt */
    s = level_sample(t); fc_step(&fc, &s, &a);
    CHECK(!a.armed);
    command(FCW_ARM_KEEP, FC_MODE_STABILIZE, 0.0f, t);
    command(FCW_ARM, FC_MODE_STABILIZE, 0.6f, t); /* throttle high: denied */
    t += 1000; s = level_sample(t); fc_step(&fc, &s, &a);
    CHECK(!a.armed);
    command(FCW_ARM_KEEP, FC_MODE_STABILIZE, 0.0f, t);
    command(FCW_ARM, FC_MODE_STABILIZE, 0.0f, t);
    t += 1000; s = level_sample(t); fc_step(&fc, &s, &a);
    CHECK(a.armed && a.mode == FC_MODE_STABILIZE);
    for (int i = 0; i < 4; ++i) NEAR(a.motor[i], 0.0f, 1e-6f); /* zero throttle: idle */
    for (int k = 0; k < 600; ++k) { t += 1000; s = level_sample(t); fc_step(&fc, &s, &a); }
    CHECK(a.mode == FC_MODE_LAND && (a.status & FCW_STATUS_FAILSAFE)); /* no commands for 0.6 s */
    command(FCW_KILL, FC_MODE_STABILIZE, 0.0f, t);
    t += 1000; s = level_sample(t); fc_step(&fc, &s, &a);
    CHECK(!a.armed);
}

static void test_byte_stream_entry_point(void)
{
    fc_init(&fc);
    uint8_t body[FCW_SENSOR_SIZE], in[4 * FCW_MAX_FRAME], out[4 * FCW_MAX_FRAME];
    size_t n = 0;
    for (int k = 0; k < 3; ++k) {
        fcw_sensor_t s = level_sample((uint64_t)k * 1000u);
        fcw_sensor_pack(&s, body);
        n += fcw_encode(FCW_SENSOR, (uint32_t)k, body, sizeof(body), in + n, sizeof(in) - n);
    }
    size_t written = fc_handle_bytes(&fc, in, n, out, sizeof(out));
    CHECK(written == 3 * (FCW_HEADER_SIZE + FCW_ACTUATOR_SIZE + FCW_CRC_SIZE));
    CHECK(out[0] == FCW_SYNC0 && out[3] == FCW_ACTUATOR);
    float value = 0;
    CHECK(fc_param_set(&fc, "MASS", 0.8f) && fc_param_get(&fc, "MASS", &value) && value == 0.8f);
    CHECK(!fc_param_set(&fc, "NOT_A_PARAM", 1.0f));
}

int main(void)
{
    test_crc_and_frames();
    test_quaternion_math();
    test_allocation_round_trip();
    test_estimator_converges_from_wrong_attitude();
    test_arming_rules_and_link_failsafe();
    test_byte_stream_entry_point();
    printf("fc_state_bytes=%u params=%d\n", (unsigned)fc_size(), fc_param_count());
    printf(failures ? "FC_TESTS_FAILED %d\n" : "FC_TESTS_PASS\n", failures);
    return failures ? 1 : 0;
}
