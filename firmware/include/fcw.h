/*
 * FCW: the flight-controller wire protocol between a simulator (or a HIL host)
 * and the flight firmware. Fixed little-endian layout, independent of the
 * compiler's struct packing, so the same bytes work over UDP, USB-CDC or UART.
 *
 * Frame:  A5 5A | version u8 | type u8 | payload_len u16 | seq u32 | payload | crc16 u16
 * CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over version .. end of payload.
 *
 * Frames (SI units; NED world frame, FRD body frame):
 *   SENSOR   0x01  host -> FC   IMU every step; mag/baro/GPS when flagged new
 *   COMMAND  0x02  host -> FC   arm request, mode, sticks, position setpoint
 *   ACTUATOR 0x10  FC -> host   normalized motor outputs + estimator state
 */
#ifndef FCW_H
#define FCW_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FCW_SYNC0 0xA5u
#define FCW_SYNC1 0x5Au
#define FCW_VERSION 1u
#define FCW_HEADER_SIZE 10u
#define FCW_CRC_SIZE 2u
#define FCW_MAX_PAYLOAD 128u
#define FCW_MAX_FRAME (FCW_HEADER_SIZE + FCW_MAX_PAYLOAD + FCW_CRC_SIZE)

enum fcw_type { FCW_SENSOR = 0x01, FCW_COMMAND = 0x02, FCW_ACTUATOR = 0x10 };
/* Multi-sensor extension (NEW 2026-11-16, payloads in fcm.h): per-instance samples,
 * external odometry and a TICK that runs one control step; the FC answers a TICK with
 * ACTUATOR followed by HEALTH. Frame header/version unchanged. */
enum fcw_type_multi {
    FCW_IMU_SAMPLE = 0x03, FCW_BARO_SAMPLE = 0x04, FCW_MAG_SAMPLE = 0x05,
    FCW_ODOMETRY = 0x06, FCW_TICK = 0x07, FCW_GNSS_FIX = 0x08, FCW_HEALTH = 0x11
};

#define FCW_SENSOR_SIZE 92u
#define FCW_COMMAND_SIZE 56u
#define FCW_ACTUATOR_SIZE 68u

/* SENSOR.flags */
#define FCW_SENSOR_IMU_VALID 0x0001u
#define FCW_SENSOR_MAG_NEW 0x0002u
#define FCW_SENSOR_BARO_NEW 0x0004u
#define FCW_SENSOR_GPS_NEW 0x0008u

typedef struct {
    uint64_t time_us;       /* sample time; the FC's clock in SITL/HIL */
    float gyro[3];          /* rad/s, FRD */
    float accel[3];         /* m/s^2 specific force, FRD (reads -g on z at rest) */
    float mag[3];           /* gauss, FRD */
    float baro_pa;          /* absolute pressure, Pa */
    float baro_temp_c;
    int32_t lat_e7, lon_e7; /* degrees * 1e7 */
    float alt_m;            /* GPS altitude AMSL, m */
    float vel_ned[3];       /* GPS velocity, m/s */
    float eph_m, epv_m;
    uint8_t fix;            /* 0 none, 2 2D, 3 3D */
    uint8_t sats;
    uint16_t flags;
} fcw_sensor_t;

/* COMMAND.arm */
enum fcw_arm_request { FCW_ARM_KEEP = 0, FCW_ARM = 1, FCW_DISARM = 2, FCW_KILL = 3 };

typedef struct {
    uint64_t time_us;
    uint8_t arm;            /* enum fcw_arm_request */
    uint8_t mode;           /* enum fc_mode in fc.h */
    uint16_t reserved;
    float sticks[4];        /* roll, pitch, yaw in [-1,1]; throttle in [0,1] */
    float sp_pos_ned[3];    /* OFFBOARD position setpoint, m, local NED */
    float sp_yaw;           /* rad */
    float sp_vel_ned[3];    /* OFFBOARD velocity feed-forward, m/s */
} fcw_command_t;

/* ACTUATOR.status */
#define FCW_STATUS_EST_OK 0x0001u
#define FCW_STATUS_GPS_OK 0x0002u
#define FCW_STATUS_LINK_OK 0x0004u
#define FCW_STATUS_FAILSAFE 0x0008u
#define FCW_STATUS_LANDED 0x0010u
#define FCW_STATUS_CRASH 0x0020u
#define FCW_STATUS_ARM_DENIED 0x0040u
#define FCW_STATUS_MODE_FALLBACK 0x0080u
#define FCW_STATUS_ODOM_OK 0x0100u /* external odometry fresh: position modes usable without GPS */

typedef struct {
    uint64_t time_us;       /* echo of the SENSOR frame that produced it */
    float motor[4];         /* normalized [0,1]; rotor speed = idle + u * (max - idle) */
    uint8_t armed;
    uint8_t mode;           /* active mode after fallbacks/failsafes */
    uint16_t status;
    float q[4];             /* estimated attitude, w x y z, body FRD -> world NED */
    float pos_ned[3];       /* estimated local position, m */
    float vel_ned[3];       /* estimated velocity, m/s */
} fcw_actuator_t;

uint16_t fcw_crc16(const uint8_t *data, size_t length);

/* Write one frame; returns its size, or 0 if it does not fit. */
size_t fcw_encode(uint8_t type, uint32_t seq, const uint8_t *payload, size_t length,
                  uint8_t *out, size_t capacity);

void fcw_sensor_pack(const fcw_sensor_t *value, uint8_t *out);
int fcw_sensor_unpack(const uint8_t *payload, size_t length, fcw_sensor_t *value);
void fcw_command_pack(const fcw_command_t *value, uint8_t *out);
int fcw_command_unpack(const uint8_t *payload, size_t length, fcw_command_t *value);
void fcw_actuator_pack(const fcw_actuator_t *value, uint8_t *out);
int fcw_actuator_unpack(const uint8_t *payload, size_t length, fcw_actuator_t *value);

/* Byte-at-a-time stream parser: suitable for a UART/USB receive ISR or task. */
typedef struct {
    uint8_t buffer[FCW_MAX_FRAME];
    size_t length;
    size_t expected;
    uint32_t frames;
    uint32_t crc_errors;
    uint32_t format_errors;
} fcw_parser_t;

void fcw_parser_init(fcw_parser_t *parser);
/* Returns 1 when a valid frame completes; type, seq, payload and length then describe it
 * (payload points into the parser buffer and is valid until the next push). */
int fcw_parser_push(fcw_parser_t *parser, uint8_t byte, uint8_t *type,
                    uint32_t *seq, const uint8_t **payload, size_t *length);

#ifdef __cplusplus
}
#endif

#endif
