/*
 * Saarthi flight-controller core. Portable C11: no heap, no OS, no hardware.
 *
 * A board port supplies sensor samples and consumes motor outputs; SITL and HIL
 * supply the same samples over FCW frames. Each SENSOR sample runs one full
 * control step (estimator -> supervisor -> position/velocity -> attitude ->
 * rate -> mixer), so the loop rate equals the IMU rate.
 */
#ifndef FC_H
#define FC_H

#include <stddef.h>
#include <stdint.h>

#include "fc_math.h"
#include "fcm.h"
#include "fcw.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    FC_MODE_STABILIZE = 0, /* sticks -> attitude, throttle -> collective thrust */
    FC_MODE_ALT_HOLD = 1,  /* sticks -> attitude, throttle -> climb rate */
    FC_MODE_POS_HOLD = 2,  /* sticks -> velocity, centred -> hold position (needs GPS) */
    FC_MODE_OFFBOARD = 3,  /* companion position setpoint (needs GPS) */
    FC_MODE_LAND = 4,      /* descend at LAND_SPEED, auto-disarm on touchdown */
    FC_MODE_COUNT = 5
} fc_mode_t;

/* Parameters: name, default. Defaults describe the Pegasus/PX4 Iris reference
 * airframe in FRD; replace airframe values with your measured ones.
 * ROTn_DIR: +1 counter-clockwise seen from above (reaction yaw torque +z FRD). */
#define FC_PARAMS(X)                                                              \
    X(MASS, 1.5f) X(IXX, 0.029125f) X(IYY, 0.029125f) X(IZZ, 0.055225f)           \
    X(KT, 8.54858e-6f) X(KQ, 1.0e-6f) X(W_IDLE, 100.0f) X(W_MAX, 1100.0f)        \
    X(ROT0_X, 0.13f) X(ROT0_Y, 0.22f) X(ROT0_DIR, 1.0f)                           \
    X(ROT1_X, -0.13f) X(ROT1_Y, -0.20f) X(ROT1_DIR, 1.0f)                         \
    X(ROT2_X, 0.13f) X(ROT2_Y, -0.22f) X(ROT2_DIR, -1.0f)                         \
    X(ROT3_X, -0.13f) X(ROT3_Y, 0.20f) X(ROT3_DIR, -1.0f)                         \
    X(ATT_P, 6.0f) X(ATT_YAW_P, 3.0f)                                             \
    X(RATE_P, 20.0f) X(RATE_I, 8.0f) X(RATE_D, 0.15f) X(RATE_D_HZ, 40.0f)         \
    X(YRATE_P, 8.0f) X(YRATE_I, 2.0f)                                             \
    X(RATE_MAX, 3.5f) X(YRATE_MAX, 1.5f) X(TILT_MAX, 0.6f)                        \
    X(POS_P, 1.0f) X(VEL_P, 2.2f) X(VEL_I, 0.4f) X(VXY_MAX, 3.0f)                \
    X(ALT_P, 1.4f) X(VZ_P, 4.0f) X(VZ_I, 1.5f) X(VZ_UP_MAX, 2.0f)               \
    X(VZ_DN_MAX, 1.2f) X(LAND_SPEED, 0.5f) X(STICK_DZ, 0.05f)                     \
    X(LINK_TIMEOUT, 0.5f) X(GPS_TIMEOUT, 0.5f) X(CRASH_TILT, 1.05f)               \
    X(AHRS_KP, 1.0f) X(AHRS_KI, 0.05f) X(AHRS_MAG_K, 0.3f) X(MAG_DECL, 0.0f)      \
    X(EST_BARO_W, 2.0f) X(EST_GPS_P, 0.6f) X(EST_GPS_V, 2.0f)                     \
    X(EST_ODO_P, 1.0f) X(EST_ODO_V, 1.5f) X(ODO_TIMEOUT, 0.3f) X(ODO_GATE, 1.5f)

typedef enum {
#define FC_PARAM_ENUM(name, value) FC_P_##name,
    FC_PARAMS(FC_PARAM_ENUM)
#undef FC_PARAM_ENUM
    FC_PARAM_COUNT
} fc_param_id_t;

typedef struct {
    /* estimator */
    int initialized;
    uint64_t init_time_us, last_time_us, last_baro_us, last_gps_us;
    quat q;
    v3 gyro_bias;
    v3 mag_body;
    uint64_t last_mag_us;
    v3 pos, vel;
    v3 accel_lin; /* estimated linear acceleration, NED */
    float accel_bias_z;
    float baro_ref_alt;
    int gps_ref_set;
    uint32_t gps_parked_fixes;
    double gps_ref_lat, gps_ref_lon, gps_cos_lat;
    /* inputs */
    fcw_command_t command;
    uint64_t last_command_us;
    int have_command;
    int arm_pending; /* set on the edge into FCW_ARM; a held request cannot re-arm */
    /* supervisor */
    int armed;
    fc_mode_t mode;
    uint16_t status;
    float landed_timer, crash_timer;
    int landed;
    /* controller memory */
    v3 hold_pos;
    int hold_valid;
    float yaw_sp;
    v3 vel_integral;
    v3 rate_integral;
    v3 gyro_filtered, gyro_prev;
    float collective;
    /* allocation (per-rotor thrust from [T, tx, ty, tz]) */
    float alloc_inv[4][4];
    int alloc_dirty;
    int alloc_ok;
    /* external odometry (NEW 2026-11-16): GPS-denied position source */
    fcw_odometry_t odom;
    int have_odom, odom_new;
    uint64_t last_odom_us;
    uint16_t odom_reset;
    v3 odom_offset;
    uint32_t odom_rejected, odom_reject_run;
    /* GNSS fix gated by an integrity verdict (NEW 2026-11-16): fused only while trusted */
    fcw_gnss_fix_t gnss;
    int gnss_new;
    uint32_t gnss_untrusted;
    uint64_t last_gnss_sample_us;
    /* multi-sensor front end (NEW 2026-11-16, fcm.h) */
    fcm_t frontend;
    /* link */
    fcw_parser_t parser;
    uint32_t tx_seq;
    float params[FC_PARAM_COUNT];
} fc_t;

size_t fc_size(void);
int fc_init(fc_t *fc);
int fc_param_count(void);
const char *fc_param_name(int index);
int fc_param_set(fc_t *fc, const char *name, float value);
int fc_param_get(const fc_t *fc, const char *name, float *value);

/* Direct API for a board main loop. */
void fc_on_command(fc_t *fc, const fcw_command_t *command, uint64_t now_us);
void fc_step(fc_t *fc, const fcw_sensor_t *sensor, fcw_actuator_t *out);
/* Multi-sensor path (NEW): push per-instance samples into fc->frontend with fcm_push_*,
 * optional odometry with fc_on_odometry, then fc_tick runs fusion + one fc_step. */
void fc_on_odometry(fc_t *fc, const fcw_odometry_t *odom);
void fc_on_gnss(fc_t *fc, const fcw_gnss_fix_t *fix);
void fc_tick(fc_t *fc, uint64_t now_us, fcw_actuator_t *out, fcw_health_t *health);

/* Byte-stream API (SITL, HIL over USB/UART): feeds bytes through the parser and
 * writes one ACTUATOR frame per SENSOR frame. Returns bytes written to out. */
size_t fc_handle_bytes(fc_t *fc, const uint8_t *in, size_t length, uint8_t *out, size_t capacity);

#ifdef __cplusplus
}
#endif

#endif
