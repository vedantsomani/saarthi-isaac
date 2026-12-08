/*
 * FCM: Saarthi multi-sensor front end.
 *
 * NEW CODE (2026-11-16, desktop-simulator work). This is not pre-existing Saarthi
 * firmware behaviour: it was added so the controller under test, not the simulator,
 * performs redundancy management for the four IMUs, three barometers and the
 * magnetometer listed in the Saarthi v2 hardware specification. Portable C11, no heap.
 *
 * Per-instance samples arrive with a sensor id and timestamp (FCW IMU/BARO/MAG frames).
 * On each TICK the front end checks staleness, range/finite values, frozen output and
 * cross-instance consistency, then produces one fused fcw_sensor_t for fc_step().
 *
 * Instance ids (data/pinmap.csv, docs/SPEC.md of the PCB project):
 *   IMU 0 ICM-45686 (H7)  1 ISM330DHCX (H7)  2 BMI088 (H7, heated)  3 ICM-42688-P (G474)
 *   BARO 0 ICP-20100 (H7 SPI5)  1 BMP581 (H7 SPI5)  2 BMP390 (G474 I2C2)
 *   MAG 0 MMC5983MA (H7 SPI5, D463)
 */
#ifndef FCM_H
#define FCM_H

#include <stdint.h>

#include "fcw.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FCM_IMUS 4
#define FCM_BAROS 3
#define FCM_MAGS 1

/* Health codes reported per instance (FCW HEALTH frame). */
enum fcm_health {
    FCM_OK = 0,
    FCM_NOT_PRESENT = 1,
    FCM_STALE = 2,
    FCM_RANGE = 3,        /* non-finite, clipped at full scale, or implausible magnitude */
    FCM_INCONSISTENT = 4, /* voted out against the other healthy instances */
    FCM_FROZEN = 5        /* bit-identical output for too long */
};

/* fcm_status_t.events (sticky until read by the host through a HEALTH frame) */
#define FCM_EV_IMU_REJECTED 0x0001u
#define FCM_EV_IMU_NONE 0x0002u
#define FCM_EV_IMU_NO_MAJORITY 0x0004u
#define FCM_EV_BARO_REJECTED 0x0010u
#define FCM_EV_BARO_NONE 0x0020u
#define FCM_EV_MAG_REJECTED 0x0100u
#define FCM_EV_ODOM_RESET 0x1000u
#define FCM_EV_ODOM_REJECTED 0x2000u /* odometry velocity failed the innovation gate */
#define FCM_EV_GNSS_UNTRUSTED 0x4000u /* GNSS failed trust, freshness, ordering or numeric validation */

typedef struct {
    uint64_t time_us;
    uint8_t id;
    uint8_t flags; /* bit0 valid (driver read succeeded) */
    float gyro[3];  /* rad/s, FRD */
    float accel[3]; /* m/s^2 specific force, FRD */
    float temp_c;
} fcw_imu_sample_t;

typedef struct {
    uint64_t time_us;
    uint8_t id;
    uint8_t flags;
    float pressure_pa;
    float temp_c;
} fcw_baro_sample_t;

typedef struct {
    uint64_t time_us;
    uint8_t id;
    uint8_t flags;
    float field[3]; /* gauss, FRD */
} fcw_mag_sample_t;

/* External odometry (companion visual odometry). Local NED, metres. */
typedef struct {
    uint64_t time_us;   /* measurement time (camera exposure midpoint) */
    uint8_t flags;      /* bit0 position valid, bit1 velocity valid */
    uint8_t quality;    /* 0..100 */
    uint16_t reset_counter; /* increments when the odometry frame was reset */
    float pos_ned[3];
    float vel_ned[3];
    float pos_sigma_m;
    float vel_sigma_mps;
} fcw_odometry_t;

typedef struct {
    uint64_t time_us;
    uint8_t imu_health[FCM_IMUS];
    uint8_t baro_health[FCM_BAROS];
    uint8_t mag_health;
    uint8_t imu_used_mask;
    uint8_t baro_used_mask;
    uint8_t nav_source; /* 0 none, 1 GPS, 2 odometry */
    uint8_t reserved;
    uint32_t events;
} fcw_health_t;

#define FCW_IMU_SAMPLE_SIZE 40u
#define FCW_BARO_SAMPLE_SIZE 20u
#define FCW_MAG_SAMPLE_SIZE 24u
/* GNSS fix with an integrity verdict (NEW 2026-11-16). The fix is fused by fc.c's existing GPS path
 * only when FCW_GNSS_TRUSTED is set; an untrusted fix is counted and reported, never fused. The
 * verdict comes from the GNSS integrity monitor upstream of this frame (receiver observables
 * cross-checked against inertial/visual/baro data). */
#define FCW_GNSS_TRUSTED 0x01u
typedef struct {
    uint64_t time_us;
    int32_t lat_e7, lon_e7; /* degrees * 1e7 */
    float alt_m;            /* AMSL, m */
    float vel_ned[3];       /* m/s */
    uint8_t fix;            /* 0 none, 2 2-D, 3 3-D */
    uint8_t flags;          /* FCW_GNSS_TRUSTED */
} fcw_gnss_fix_t;
#define FCW_GNSS_FIX_SIZE 36u
int fcw_gnss_fix_unpack(const uint8_t *p, size_t n, fcw_gnss_fix_t *v);

#define FCW_ODOMETRY_SIZE 44u
#define FCW_TICK_SIZE 8u
#define FCW_HEALTH_SIZE 24u

void fcw_imu_sample_pack(const fcw_imu_sample_t *v, uint8_t *out);
int fcw_imu_sample_unpack(const uint8_t *p, size_t n, fcw_imu_sample_t *v);
void fcw_baro_sample_pack(const fcw_baro_sample_t *v, uint8_t *out);
int fcw_baro_sample_unpack(const uint8_t *p, size_t n, fcw_baro_sample_t *v);
void fcw_mag_sample_pack(const fcw_mag_sample_t *v, uint8_t *out);
int fcw_mag_sample_unpack(const uint8_t *p, size_t n, fcw_mag_sample_t *v);
void fcw_odometry_pack(const fcw_odometry_t *v, uint8_t *out);
int fcw_odometry_unpack(const uint8_t *p, size_t n, fcw_odometry_t *v);
void fcw_health_pack(const fcw_health_t *v, uint8_t *out);
int fcw_health_unpack(const uint8_t *p, size_t n, fcw_health_t *v);

typedef struct {
    fcw_imu_sample_t last;
    uint64_t received_us;
    int present, fresh;
    uint8_t health;
    uint16_t disagree, agree, same_count;
} fcm_imu_slot_t;

typedef struct {
    fcw_baro_sample_t last;
    int present, fresh;
    uint8_t health;
    uint16_t disagree, agree, same_count;
    float offset_m;  /* per-instance offset learned while parked */
    uint32_t cal_n;
} fcm_baro_slot_t;

typedef struct {
    fcw_mag_sample_t last;
    int present, fresh;
    uint8_t health;
} fcm_mag_slot_t;

typedef struct {
    fcm_imu_slot_t imu[FCM_IMUS];
    fcm_baro_slot_t baro[FCM_BAROS];
    fcm_mag_slot_t mag[FCM_MAGS];
    float gyro_fs[FCM_IMUS];  /* full-scale rad/s per instance */
    float accel_fs[FCM_IMUS]; /* full-scale m/s^2 per instance */
    int primary_imu;
    uint8_t imu_used_mask, baro_used_mask;
    uint32_t events;
    float last_alt_m;
    int calibrating; /* baro offsets learn while 1 (parked, disarmed) */
} fcm_t;

void fcm_init(fcm_t *m);
void fcm_push_imu(fcm_t *m, const fcw_imu_sample_t *s);
void fcm_push_baro(fcm_t *m, const fcw_baro_sample_t *s);
void fcm_push_mag(fcm_t *m, const fcw_mag_sample_t *s);
/* Fuse everything received since the previous tick into one fcw_sensor_t (no GPS). */
void fcm_fuse(fcm_t *m, uint64_t now_us, fcw_sensor_t *out);
void fcm_health(fcm_t *m, uint64_t now_us, uint8_t nav_source, fcw_health_t *out);

#ifdef __cplusplus
}
#endif

#endif
