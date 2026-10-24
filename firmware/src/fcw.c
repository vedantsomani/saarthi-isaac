#include "fcw.h"

#include <string.h>

uint16_t fcw_crc16(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < length; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static void put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put_u32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; ++i) p[i] = (uint8_t)(v >> (8 * i)); }
static void put_u64(uint8_t *p, uint64_t v) { for (int i = 0; i < 8; ++i) p[i] = (uint8_t)(v >> (8 * i)); }
static void put_f32(uint8_t *p, float v) { uint32_t bits; memcpy(&bits, &v, 4); put_u32(p, bits); }
static uint16_t get_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint64_t get_u64(const uint8_t *p) { return (uint64_t)get_u32(p) | ((uint64_t)get_u32(p + 4) << 32); }
static float get_f32(const uint8_t *p) { uint32_t bits = get_u32(p); float v; memcpy(&v, &bits, 4); return v; }

size_t fcw_encode(uint8_t type, uint32_t seq, const uint8_t *payload, size_t length,
                  uint8_t *out, size_t capacity)
{
    size_t total = FCW_HEADER_SIZE + length + FCW_CRC_SIZE;
    if (length > FCW_MAX_PAYLOAD || total > capacity) return 0;
    out[0] = FCW_SYNC0;
    out[1] = FCW_SYNC1;
    out[2] = FCW_VERSION;
    out[3] = type;
    put_u16(out + 4, (uint16_t)length);
    put_u32(out + 6, seq);
    if (length) memcpy(out + FCW_HEADER_SIZE, payload, length);
    put_u16(out + FCW_HEADER_SIZE + length, fcw_crc16(out + 2, FCW_HEADER_SIZE - 2 + length));
    return total;
}

void fcw_sensor_pack(const fcw_sensor_t *v, uint8_t *o)
{
    put_u64(o, v->time_us);
    for (int i = 0; i < 3; ++i) {
        put_f32(o + 8 + 4 * i, v->gyro[i]);
        put_f32(o + 20 + 4 * i, v->accel[i]);
        put_f32(o + 32 + 4 * i, v->mag[i]);
    }
    put_f32(o + 44, v->baro_pa);
    put_f32(o + 48, v->baro_temp_c);
    put_u32(o + 52, (uint32_t)v->lat_e7);
    put_u32(o + 56, (uint32_t)v->lon_e7);
    put_f32(o + 60, v->alt_m);
    for (int i = 0; i < 3; ++i) put_f32(o + 64 + 4 * i, v->vel_ned[i]);
    put_f32(o + 76, v->eph_m);
    put_f32(o + 80, v->epv_m);
    o[84] = v->fix;
    o[85] = v->sats;
    put_u16(o + 86, v->flags);
    put_u32(o + 88, 0u); /* reserved */
}

int fcw_sensor_unpack(const uint8_t *p, size_t length, fcw_sensor_t *v)
{
    if (length != FCW_SENSOR_SIZE) return 0;
    v->time_us = get_u64(p);
    for (int i = 0; i < 3; ++i) {
        v->gyro[i] = get_f32(p + 8 + 4 * i);
        v->accel[i] = get_f32(p + 20 + 4 * i);
        v->mag[i] = get_f32(p + 32 + 4 * i);
    }
    v->baro_pa = get_f32(p + 44);
    v->baro_temp_c = get_f32(p + 48);
    v->lat_e7 = (int32_t)get_u32(p + 52);
    v->lon_e7 = (int32_t)get_u32(p + 56);
    v->alt_m = get_f32(p + 60);
    for (int i = 0; i < 3; ++i) v->vel_ned[i] = get_f32(p + 64 + 4 * i);
    v->eph_m = get_f32(p + 76);
    v->epv_m = get_f32(p + 80);
    v->fix = p[84];
    v->sats = p[85];
    v->flags = get_u16(p + 86);
    return 1;
}

void fcw_command_pack(const fcw_command_t *v, uint8_t *o)
{
    put_u64(o, v->time_us);
    o[8] = v->arm;
    o[9] = v->mode;
    put_u16(o + 10, v->reserved);
    for (int i = 0; i < 4; ++i) put_f32(o + 12 + 4 * i, v->sticks[i]);
    for (int i = 0; i < 3; ++i) put_f32(o + 28 + 4 * i, v->sp_pos_ned[i]);
    put_f32(o + 40, v->sp_yaw);
    for (int i = 0; i < 3; ++i) put_f32(o + 44 + 4 * i, v->sp_vel_ned[i]);
}

int fcw_command_unpack(const uint8_t *p, size_t length, fcw_command_t *v)
{
    if (length != FCW_COMMAND_SIZE) return 0;
    v->time_us = get_u64(p);
    v->arm = p[8];
    v->mode = p[9];
    v->reserved = get_u16(p + 10);
    for (int i = 0; i < 4; ++i) v->sticks[i] = get_f32(p + 12 + 4 * i);
    for (int i = 0; i < 3; ++i) v->sp_pos_ned[i] = get_f32(p + 28 + 4 * i);
    v->sp_yaw = get_f32(p + 40);
    for (int i = 0; i < 3; ++i) v->sp_vel_ned[i] = get_f32(p + 44 + 4 * i);
    return 1;
}

void fcw_actuator_pack(const fcw_actuator_t *v, uint8_t *o)
{
    put_u64(o, v->time_us);
    for (int i = 0; i < 4; ++i) put_f32(o + 8 + 4 * i, v->motor[i]);
    o[24] = v->armed;
    o[25] = v->mode;
    put_u16(o + 26, v->status);
    for (int i = 0; i < 4; ++i) put_f32(o + 28 + 4 * i, v->q[i]);
    for (int i = 0; i < 3; ++i) {
        put_f32(o + 44 + 4 * i, v->pos_ned[i]);
        put_f32(o + 56 + 4 * i, v->vel_ned[i]);
    }
}

int fcw_actuator_unpack(const uint8_t *p, size_t length, fcw_actuator_t *v)
{
    if (length != FCW_ACTUATOR_SIZE) return 0;
    v->time_us = get_u64(p);
    for (int i = 0; i < 4; ++i) v->motor[i] = get_f32(p + 8 + 4 * i);
    v->armed = p[24];
    v->mode = p[25];
    v->status = get_u16(p + 26);
    for (int i = 0; i < 4; ++i) v->q[i] = get_f32(p + 28 + 4 * i);
    for (int i = 0; i < 3; ++i) {
        v->pos_ned[i] = get_f32(p + 44 + 4 * i);
        v->vel_ned[i] = get_f32(p + 56 + 4 * i);
    }
    return 1;
}

void fcw_parser_init(fcw_parser_t *parser) { memset(parser, 0, sizeof(*parser)); }

int fcw_parser_push(fcw_parser_t *s, uint8_t byte, uint8_t *type, uint32_t *seq,
                    const uint8_t **payload, size_t *length)
{
    if (s->length == 0 && byte != FCW_SYNC0) return 0;
    if (s->length == 1 && byte != FCW_SYNC1) {
        s->length = (byte == FCW_SYNC0) ? 1u : 0u;
        return 0;
    }
    s->buffer[s->length++] = byte;
    if (s->length == FCW_HEADER_SIZE) {
        size_t payload_length = get_u16(s->buffer + 4);
        if (s->buffer[2] != FCW_VERSION || payload_length > FCW_MAX_PAYLOAD) {
            s->format_errors++;
            s->length = 0;
            return 0;
        }
        s->expected = FCW_HEADER_SIZE + payload_length + FCW_CRC_SIZE;
    }
    if (s->length < FCW_HEADER_SIZE || s->length < s->expected) return 0;
    size_t body = s->expected - FCW_CRC_SIZE;
    uint16_t crc = get_u16(s->buffer + body);
    s->length = 0;
    if (crc != fcw_crc16(s->buffer + 2, body - 2)) {
        s->crc_errors++;
        return 0;
    }
    s->frames++;
    *type = s->buffer[3];
    *seq = get_u32(s->buffer + 6);
    *payload = s->buffer + FCW_HEADER_SIZE;
    *length = body - FCW_HEADER_SIZE;
    return 1;
}
