#include "fc.h"

#include <string.h>

#define P(fc, name) ((fc)->params[FC_P_##name])
#define DT_MIN 1.0e-4f
#define DT_MAX 0.02f
#define R_EARTH 6371000.0
#define DEG2RAD_D 0.017453292519943295 /* GPS math stays in double: 1e-7 deg needs it */

static const char *const PARAM_NAMES[FC_PARAM_COUNT] = {
#define FC_PARAM_NAME(name, value) #name,
    FC_PARAMS(FC_PARAM_NAME)
#undef FC_PARAM_NAME
};
static const float PARAM_DEFAULTS[FC_PARAM_COUNT] = {
#define FC_PARAM_DEFAULT(name, value) value,
    FC_PARAMS(FC_PARAM_DEFAULT)
#undef FC_PARAM_DEFAULT
};

size_t fc_size(void) { return sizeof(fc_t); }
int fc_param_count(void) { return FC_PARAM_COUNT; }
const char *fc_param_name(int index) { return (index >= 0 && index < FC_PARAM_COUNT) ? PARAM_NAMES[index] : NULL; }

static int param_index(const char *name)
{
    if (!name) return -1;
    for (int i = 0; i < FC_PARAM_COUNT; ++i)
        if (strcmp(PARAM_NAMES[i], name) == 0) return i;
    return -1;
}

int fc_param_set(fc_t *fc, const char *name, float value)
{
    int index = param_index(name);
    if (index < 0 || !(value == value)) return 0;
    if (fc->armed && index <= FC_P_ROT3_DIR) return 0; /* airframe is fixed while armed */
    fc->params[index] = value;
    if (index <= FC_P_ROT3_DIR) fc->alloc_dirty = 1;
    return 1;
}

int fc_param_get(const fc_t *fc, const char *name, float *value)
{
    int index = param_index(name);
    if (index < 0 || !value) return 0;
    *value = fc->params[index];
    return 1;
}

int fc_init(fc_t *fc)
{
    if (!fc) return 0;
    memset(fc, 0, sizeof(*fc));
    memcpy(fc->params, PARAM_DEFAULTS, sizeof(PARAM_DEFAULTS));
    fc->q = q_identity();
    fc->mode = FC_MODE_STABILIZE;
    fc->landed = 1;
    fc->alloc_dirty = 1;
    fcw_parser_init(&fc->parser);
    fcm_init(&fc->frontend);
    return 1;
}

/* ------------------------------------------------------------------ allocation */

static float rotor(const fc_t *fc, int i, int field) { return fc->params[FC_P_ROT0_X + 3 * i + field]; }
static float thrust_max(const fc_t *fc) { return P(fc, KT) * P(fc, W_MAX) * P(fc, W_MAX); }

/* Invert B (rows: T, tau_x, tau_y, tau_z; columns: rotors) by Gauss-Jordan. */
static void update_allocation(fc_t *fc)
{
    float a[4][8];
    float ratio = P(fc, KT) > 0.0f ? P(fc, KQ) / P(fc, KT) : 0.0f;
    for (int i = 0; i < 4; ++i) {
        a[0][i] = 1.0f;
        a[1][i] = -rotor(fc, i, 1);
        a[2][i] = rotor(fc, i, 0);
        a[3][i] = rotor(fc, i, 2) * ratio;
        for (int j = 0; j < 4; ++j) a[i][4 + j] = (i == j) ? 1.0f : 0.0f;
    }
    fc->alloc_ok = 0;
    for (int c = 0; c < 4; ++c) {
        int pivot = c;
        for (int r = c + 1; r < 4; ++r)
            if (fabsf(a[r][c]) > fabsf(a[pivot][c])) pivot = r;
        if (fabsf(a[pivot][c]) < 1e-9f) return;
        if (pivot != c)
            for (int k = 0; k < 8; ++k) { float t = a[c][k]; a[c][k] = a[pivot][k]; a[pivot][k] = t; }
        float inv = 1.0f / a[c][c];
        for (int k = 0; k < 8; ++k) a[c][k] *= inv;
        for (int r = 0; r < 4; ++r) {
            if (r == c) continue;
            float f = a[r][c];
            for (int k = 0; k < 8; ++k) a[r][k] -= f * a[c][k];
        }
    }
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) fc->alloc_inv[i][j] = a[i][4 + j];
    fc->alloc_ok = 1;
    fc->alloc_dirty = 0;
}

static float range4(const float v[4])
{
    float lo = v[0], hi = v[0];
    for (int i = 1; i < 4; ++i) { lo = v[i] < lo ? v[i] : lo; hi = v[i] > hi ? v[i] : hi; }
    return hi - lo;
}

/* Thrust + torque -> normalized motor commands, with attitude priority:
 * yaw is reduced first, then roll/pitch, then collective is shifted. */
static void mix(const fc_t *fc, float collective, v3 torque, float motor[4])
{
    float tmax = thrust_max(fc);
    float base[4], rp[4], yaw[4], att[4], thrust[4];
    for (int i = 0; i < 4; ++i) {
        base[i] = fc->alloc_inv[i][0] * collective;
        rp[i] = fc->alloc_inv[i][1] * torque.x + fc->alloc_inv[i][2] * torque.y;
        yaw[i] = fc->alloc_inv[i][3] * torque.z;
    }
    float rp_scale = range4(rp) > tmax ? tmax / range4(rp) : 1.0f;
    float lo = 0.0f, hi = 1.0f;
    for (int iteration = 0; iteration < 12; ++iteration) { /* largest yaw share that fits */
        float s = 0.5f * (lo + hi);
        for (int i = 0; i < 4; ++i) att[i] = rp_scale * rp[i] + s * yaw[i];
        if (range4(att) <= tmax) lo = s; else hi = s;
    }
    float shift_hi = -1e9f, shift_lo = 1e9f;
    for (int i = 0; i < 4; ++i) {
        att[i] = rp_scale * rp[i] + lo * yaw[i];
        thrust[i] = base[i] + att[i];
        shift_hi = thrust[i] > shift_hi ? thrust[i] : shift_hi;
        shift_lo = thrust[i] < shift_lo ? thrust[i] : shift_lo;
    }
    float shift = 0.0f;
    if (shift_hi > tmax) shift = tmax - shift_hi;
    if (shift_lo + shift < 0.0f) shift = -shift_lo;
    float span = P(fc, W_MAX) - P(fc, W_IDLE);
    for (int i = 0; i < 4; ++i) {
        float t = fc_clampf(thrust[i] + shift, 0.0f, tmax);
        float omega = sqrtf(t / P(fc, KT));
        motor[i] = span > 0.0f ? fc_clampf((omega - P(fc, W_IDLE)) / span, 0.0f, 1.0f) : 0.0f;
    }
}

/* ------------------------------------------------------------------- estimator */

static float pressure_altitude(float pa)
{
    return 44330.77f * (1.0f - powf(pa / 101325.0f, 0.190263f));
}

static void estimator_init(fc_t *fc, const fcw_sensor_t *s)
{
    v3 f = v3_make(s->accel[0], s->accel[1], s->accel[2]);
    float roll = atan2f(-f.y, -f.z);
    float pitch = atan2f(f.x, sqrtf(f.y * f.y + f.z * f.z));
    float yaw = 0.0f;
    if (s->flags & FCW_SENSOR_MAG_NEW) {
        quat level = q_from_euler(roll, pitch, 0.0f);
        v3 m = q_rotate(level, v3_make(s->mag[0], s->mag[1], s->mag[2]));
        yaw = fc_wrap_pi(P(fc, MAG_DECL) - atan2f(m.y, m.x));
    }
    fc->q = q_from_euler(roll, pitch, yaw);
    fc->yaw_sp = yaw;
    fc->baro_ref_alt = (s->flags & FCW_SENSOR_BARO_NEW) ? pressure_altitude(s->baro_pa) : 0.0f;
    fc->initialized = (s->flags & FCW_SENSOR_BARO_NEW) ? 1 : 0;
    fc->init_time_us = s->time_us;
}

static void estimator_update(fc_t *fc, const fcw_sensor_t *s, float dt)
{
    v3 gyro = v3_make(s->gyro[0], s->gyro[1], s->gyro[2]);
    v3 f = v3_make(s->accel[0], s->accel[1], s->accel[2]);
    v3 correction = v3_make(0.0f, 0.0f, 0.0f);

    /* Mahony attitude: accelerometer tilt + magnetometer heading. */
    /* The accelerometer measures gravity plus linear acceleration; remove the
     * estimated linear part first, or sustained acceleration pulls the attitude
     * toward level and the inertial prediction lags. */
    v3 gravity_ref = v3_sub(f, q_rotate_inv(fc->q, fc->accel_lin));
    float fn = v3_norm(gravity_ref);
    if (fn > 0.7f * FC_G && fn < 1.3f * FC_G) {
        v3 up_predicted = q_rotate_inv(fc->q, v3_make(0.0f, 0.0f, -1.0f));
        correction = v3_add(correction, v3_scale(v3_cross(v3_scale(gravity_ref, 1.0f / fn), up_predicted), P(fc, AHRS_KP)));
    }
    /* The latest magnetometer vector is held (<= 0.2 s) so heading is corrected
     * every step, not only on the slower magnetometer samples. */
    if (s->flags & FCW_SENSOR_MAG_NEW) {
        fc->mag_body = v3_make(s->mag[0], s->mag[1], s->mag[2]);
        fc->last_mag_us = s->time_us;
    }
    if (fc->last_mag_us && s->time_us - fc->last_mag_us <= 200000u) {
        v3 m = q_rotate(fc->q, fc->mag_body);
        if (m.x * m.x + m.y * m.y > 1e-6f) {
            float error = fc_wrap_pi(P(fc, MAG_DECL) - atan2f(m.y, m.x));
            correction = v3_add(correction, q_rotate_inv(fc->q, v3_make(0.0f, 0.0f, P(fc, AHRS_MAG_K) * error)));
        }
    }
    /* Learn gyro bias only near convergence, so a large initial error cannot wind it up. */
    if (v3_norm(correction) < 0.05f)
        fc->gyro_bias = v3_sub(fc->gyro_bias, v3_scale(correction, P(fc, AHRS_KI) * dt));
    fc->q = q_integrate(fc->q, v3_add(v3_sub(gyro, fc->gyro_bias), correction), dt);

    /* Inertial prediction in NED. */
    v3 accel = q_rotate(fc->q, f);
    accel.z += FC_G - fc->accel_bias_z;
    if (fc->landed && !fc->armed) accel = v3_make(0.0f, 0.0f, 0.0f);
    v3 vel_before = fc->vel;
    fc->vel = v3_add(fc->vel, v3_scale(accel, dt));
    fc->pos = v3_add(fc->pos, v3_scale(fc->vel, dt));

    if (s->flags & FCW_SENSOR_BARO_NEW) {
        float h = fc->last_baro_us ? (float)(s->time_us - fc->last_baro_us) * 1e-6f : dt;
        h = fc_clampf(h, DT_MIN, 0.2f);
        float w = P(fc, EST_BARO_W);
        float r = -(pressure_altitude(s->baro_pa) - fc->baro_ref_alt) - fc->pos.z;
        fc->pos.z += 1.4f * w * h * r;
        fc->vel.z += w * w * h * r;
        fc->accel_bias_z = fc_clampf(fc->accel_bias_z - 0.1f * w * w * w * h * r, -1.0f, 1.0f);
        fc->last_baro_us = s->time_us;
    }
    if ((s->flags & FCW_SENSOR_GPS_NEW) && s->fix >= 3) {
        double lat = s->lat_e7 * 1e-7, lon = s->lon_e7 * 1e-7;
        if (!fc->gps_ref_set) {
            fc->gps_ref_lat = lat;
            fc->gps_ref_lon = lon;
            fc->gps_cos_lat = cos(lat * DEG2RAD_D);
            fc->gps_ref_set = 1;
            fc->pos.x = fc->pos.y = 0.0f;
        }
        float h = fc->last_gps_us ? (float)(s->time_us - fc->last_gps_us) * 1e-6f : 0.1f;
        h = fc_clampf(h, DT_MIN, 0.5f);
        float north = (float)((lat - fc->gps_ref_lat) * DEG2RAD_D * R_EARTH);
        float east = (float)((lon - fc->gps_ref_lon) * DEG2RAD_D * R_EARTH * fc->gps_cos_lat);
        /* Parked: running mean of every fix (error ~ sigma / sqrt(n)), so the home
         * that arming takes is precise. In flight: complementary filter gain. */
        float kp = fc_clampf(P(fc, EST_GPS_P) * h, 0.0f, 1.0f);
        if (!fc->armed && fc->landed) {
            fc->gps_parked_fixes = fc->gps_parked_fixes < 1000u ? fc->gps_parked_fixes + 1u : 1000u;
            kp = fminf(kp, 1.0f / (float)fc->gps_parked_fixes); /* never snap to one fix after landing */
        } else {
            fc->gps_parked_fixes = 0;
        }
        float kv = fc_clampf(P(fc, EST_GPS_V) * h, 0.0f, 1.0f);
        fc->pos.x += kp * (north - fc->pos.x);
        fc->pos.y += kp * (east - fc->pos.y);
        fc->vel.x += kv * (s->vel_ned[0] - fc->vel.x);
        fc->vel.y += kv * (s->vel_ned[1] - fc->vel.y);
        fc->vel.z += 0.2f * kv * (s->vel_ned[2] - fc->vel.z);
        fc->last_gps_us = s->time_us;
    }

    /* External odometry (NEW 2026-11-16): horizontal position/velocity from the companion's
     * visual odometry, in its own local frame. The frame is anchored to the estimate on the
     * first sample and on every reported reset, so a reset never jumps the estimate.
     * Measurement latency is compensated by propagating with the estimated velocity. */
    if (fc->odom_new) {
        fc->odom_new = 0;
        const fcw_odometry_t *o = &fc->odom;
        float age = s->time_us > o->time_us ? (float)(s->time_us - o->time_us) * 1e-6f : 0.0f;
        age = fc_clampf(age, 0.0f, 0.5f);
        /* Innovation gate (NEW): a velocity that disagrees with the inertial estimate by more than
         * max(ODO_GATE, 4 sigma) is rejected, so ODOM_OK expires and position modes fall back.
         * Recovery only on an explicit companion frame reset (tracking restarted): the new frame
         * is re-anchored and the horizontal velocity re-initialised from odometry. */
        int new_frame = !fc->have_odom || o->reset_counter != fc->odom_reset;
        int rejected = 0;
        if (!new_frame && (o->flags & 2u)) {
            float dvx = o->vel_ned[0] - fc->vel.x, dvy = o->vel_ned[1] - fc->vel.y;
            float gate = fmaxf(P(fc, ODO_GATE), 4.0f * o->vel_sigma_mps);
            if (sqrtf(dvx * dvx + dvy * dvy) > gate) {
                rejected = 1;
                fc->odom_rejected++;
                fc->odom_reject_run++;
                fc->frontend.events |= FCM_EV_ODOM_REJECTED;
            }
        }
        if (!rejected && (o->flags & 1u)) {
            if (new_frame && fc->odom_reject_run > 0u && (o->flags & 2u)) {
                fc->vel.x = o->vel_ned[0];   /* inertial velocity was unobserved: restart from odometry */
                fc->vel.y = o->vel_ned[1];
            }
            fc->odom_reject_run = 0u;
            v3 measured = v3_make(o->pos_ned[0] + fc->vel.x * age, o->pos_ned[1] + fc->vel.y * age, 0.0f);
            if (new_frame) {
                fc->odom_offset = v3_make(fc->pos.x - measured.x, fc->pos.y - measured.y, 0.0f);
                fc->odom_reset = o->reset_counter;
                fc->frontend.events |= FCM_EV_ODOM_RESET;
            }
            float h = fc->last_odom_us && o->time_us > fc->last_odom_us ? (float)(o->time_us - fc->last_odom_us) * 1e-6f : 0.05f;
            h = fc_clampf(h, DT_MIN, 0.5f);
            float kp = fc_clampf(P(fc, EST_ODO_P) * h, 0.0f, 1.0f);
            fc->pos.x += kp * (measured.x + fc->odom_offset.x - fc->pos.x);
            fc->pos.y += kp * (measured.y + fc->odom_offset.y - fc->pos.y);
            if (o->flags & 2u) {
                float kv = fc_clampf(P(fc, EST_ODO_V) * h, 0.0f, 1.0f);
                fc->vel.x += kv * (o->vel_ned[0] - fc->vel.x);
                fc->vel.y += kv * (o->vel_ned[1] - fc->vel.y);
            }
            fc->have_odom = 1;
            fc->last_odom_us = o->time_us;
        }
    }

    /* Linear acceleration estimate (GPS-anchored velocity derivative, ~5 Hz) for the AHRS. */
    float alpha = 1.0f - expf(-2.0f * FC_PI * 5.0f * dt);
    v3 derivative = v3_scale(v3_sub(fc->vel, vel_before), 1.0f / dt);
    fc->accel_lin = v3_add(fc->accel_lin, v3_scale(v3_sub(derivative, fc->accel_lin), alpha));
    float magnitude = v3_norm(fc->accel_lin);
    if (magnitude > 8.0f) fc->accel_lin = v3_scale(fc->accel_lin, 8.0f / magnitude);
    if (fc->landed && !fc->armed) { /* zero-velocity update: a parked vehicle does not move */
        fc->accel_lin = v3_make(0.0f, 0.0f, 0.0f);
        fc->vel = v3_make(0.0f, 0.0f, 0.0f);
    }
}

/* ------------------------------------------------------------------ supervisor */

static int link_ok(const fc_t *fc, uint64_t now)
{
    return fc->have_command && (float)(now - fc->last_command_us) * 1e-6f <= P(fc, LINK_TIMEOUT);
}

static int gps_ok(const fc_t *fc, uint64_t now)
{
    return fc->gps_ref_set && (float)(now - fc->last_gps_us) * 1e-6f <= P(fc, GPS_TIMEOUT);
}

static int odom_ok(const fc_t *fc, uint64_t now)
{
    return fc->have_odom && now >= fc->last_odom_us && (float)(now - fc->last_odom_us) * 1e-6f <= P(fc, ODO_TIMEOUT);
}

/* Horizontal position is observable: GPS or external odometry. */
static int nav_ok(const fc_t *fc, uint64_t now) { return gps_ok(fc, now) || odom_ok(fc, now); }

static float tilt(const fc_t *fc)
{
    v3 down = q_rotate(fc->q, v3_make(0.0f, 0.0f, 1.0f));
    return acosf(fc_clampf(down.z, -1.0f, 1.0f));
}

static void reset_controllers(fc_t *fc)
{
    fc->vel_integral = v3_make(0.0f, 0.0f, 0.0f);
    fc->rate_integral = v3_make(0.0f, 0.0f, 0.0f);
    fc->hold_valid = 0;
    fc->yaw_sp = q_to_euler(fc->q).z;
}

static int estimator_ok(const fc_t *fc, uint64_t now)
{
    return fc->initialized && (now - fc->init_time_us) >= 500000u;
}

static void supervise(fc_t *fc, const fcw_sensor_t *s, float dt)
{
    uint64_t now = s->time_us;
    const fcw_command_t *cmd = &fc->command;
    fc->status &= (uint16_t)(FCW_STATUS_CRASH | FCW_STATUS_ARM_DENIED);

    if (fc->have_command && cmd->arm == FCW_KILL) {
        fc->armed = 0;
    } else if (fc->have_command && cmd->arm == FCW_DISARM && fc->landed) {
        fc->armed = 0;
    } else if (fc->arm_pending && !fc->armed) {
        fc->arm_pending = 0;
        int requested_gps = cmd->mode == FC_MODE_POS_HOLD || cmd->mode == FC_MODE_OFFBOARD;
        int throttle_low = !(cmd->mode == FC_MODE_STABILIZE || cmd->mode == FC_MODE_ALT_HOLD) || cmd->sticks[3] <= 0.1f;
        v3 gyro = v3_make(s->gyro[0], s->gyro[1], s->gyro[2]);
        if (estimator_ok(fc, now) && tilt(fc) < 0.35f && v3_norm(gyro) < 0.3f && throttle_low
            && (!requested_gps || nav_ok(fc, now)) && cmd->mode < FC_MODE_COUNT && fc->alloc_ok) {
            fc->armed = 1;
            fc->landed = 1;
            fc->status &= (uint16_t)~(FCW_STATUS_ARM_DENIED | FCW_STATUS_CRASH);
            fc->crash_timer = fc->landed_timer = 0.0f;
            reset_controllers(fc);
            /* Takeoff point becomes altitude zero: shift the baro reference by the
             * filtered estimate rather than one noisy sample. */
            fc->baro_ref_alt -= fc->pos.z;
            fc->pos.z = 0.0f;
            if (fc->gps_ref_set) { /* home = averaged position at arming */
                fc->gps_ref_lat += (double)fc->pos.x / R_EARTH / DEG2RAD_D;
                fc->gps_ref_lon += (double)fc->pos.y / (R_EARTH * fc->gps_cos_lat) / DEG2RAD_D;
                fc->pos.x = fc->pos.y = 0.0f;
            }
        } else {
            fc->status |= FCW_STATUS_ARM_DENIED;
        }
    }

    /* Mode selection with failsafes. */
    fc_mode_t requested = (fc->have_command && cmd->mode < FC_MODE_COUNT) ? (fc_mode_t)cmd->mode : FC_MODE_STABILIZE;
    fc_mode_t active = requested;
    if (fc->armed && !link_ok(fc, now)) {
        active = FC_MODE_LAND;
        fc->status |= FCW_STATUS_FAILSAFE;
    }
    if ((active == FC_MODE_POS_HOLD || active == FC_MODE_OFFBOARD) && !nav_ok(fc, now)) {
        active = FC_MODE_ALT_HOLD;
        fc->status |= FCW_STATUS_MODE_FALLBACK;
    }
    if (active != fc->mode) fc->hold_valid = 0;
    fc->mode = active;

    /* Crash: excessive tilt while armed kills the motors. */
    if (fc->armed && tilt(fc) > P(fc, CRASH_TILT)) {
        fc->crash_timer += dt;
        if (fc->crash_timer > 0.3f) {
            fc->armed = 0;
            fc->status |= FCW_STATUS_CRASH;
        }
    } else {
        fc->crash_timer = 0.0f;
    }

    /* Land detector: commanded descent (or idle thrust), no vertical motion, low thrust. */
    float hover = P(fc, MASS) * FC_G;
    if (fc->armed) {
        int descending = fc->mode == FC_MODE_LAND || (fc->mode == FC_MODE_STABILIZE && cmd->sticks[3] < 0.1f);
        if (fc->mode == FC_MODE_ALT_HOLD || fc->mode == FC_MODE_POS_HOLD) descending = cmd->sticks[3] < 0.3f;
        if (fc->mode == FC_MODE_OFFBOARD) descending = cmd->sp_pos_ned[2] > fc->pos.z + 0.3f;
        if (fc->landed) {
            if (fc->collective > 0.9f * hover) {
                fc->landed = 0;
                fc->landed_timer = 0.0f;
            } else if (fc->mode == FC_MODE_LAND) {
                fc->landed_timer += dt; /* armed on the ground in LAND: disarm */
                if (fc->landed_timer > 1.0f) fc->armed = 0;
            }
        } else if (descending && fabsf(fc->vel.z) < 0.15f && fc->collective < 0.75f * hover) {
            fc->landed_timer += dt;
            if (fc->landed_timer > 1.0f) {
                fc->landed = 1;
                if (fc->mode == FC_MODE_LAND) fc->armed = 0; /* auto-disarm after landing */
            }
        } else {
            fc->landed_timer = 0.0f;
        }
    } else {
        fc->landed = 1;
        fc->landed_timer = 0.0f;
    }

    if (estimator_ok(fc, now)) fc->status |= FCW_STATUS_EST_OK;
    if (gps_ok(fc, now)) fc->status |= FCW_STATUS_GPS_OK;
    if (link_ok(fc, now)) fc->status |= FCW_STATUS_LINK_OK;
    if (odom_ok(fc, now)) fc->status |= FCW_STATUS_ODOM_OK;
    if (fc->landed) fc->status |= FCW_STATUS_LANDED;
}

/* ------------------------------------------------------------------ controllers */

static float stick(const fc_t *fc, int index)
{
    float v = fc->command.sticks[index];
    float dz = P(fc, STICK_DZ);
    if (fabsf(v) <= dz) return 0.0f;
    return (v - (v > 0 ? dz : -dz)) / (1.0f - dz);
}

/* Desired NED acceleration -> attitude setpoint and collective thrust. */
static quat thrust_to_attitude(fc_t *fc, v3 accel_sp, float yaw, float *collective)
{
    float m = P(fc, MASS);
    v3 force = v3_scale(v3_make(accel_sp.x, accel_sp.y, accel_sp.z - FC_G), m);
    float vertical = fminf(force.z, -0.15f * m * FC_G); /* keep some upward thrust */
    float horizontal = sqrtf(force.x * force.x + force.y * force.y);
    float limit = -vertical * tanf(P(fc, TILT_MAX));
    if (horizontal > limit && horizontal > 1e-6f) {
        force.x *= limit / horizontal;
        force.y *= limit / horizontal;
    }
    force.z = vertical;
    v3 z_b = v3_scale(v3_normalized(force), -1.0f);
    v3 x_c = v3_make(cosf(yaw), sinf(yaw), 0.0f);
    v3 y_b = v3_normalized(v3_cross(z_b, x_c));
    v3 x_b = v3_cross(y_b, z_b);
    v3 z_now = q_rotate(fc->q, v3_make(0.0f, 0.0f, 1.0f));
    *collective = fc_clampf(-v3_dot(force, z_now), 0.0f, 4.0f * thrust_max(fc));
    return q_from_axes(x_b, y_b, z_b);
}

static float vertical_accel(fc_t *fc, float vz_sp, float dt)
{
    float error = vz_sp - fc->vel.z;
    if (!fc->landed) fc->vel_integral.z = fc_clampf(fc->vel_integral.z + P(fc, VZ_I) * error * dt, -4.0f, 4.0f);
    return P(fc, VZ_P) * error + fc->vel_integral.z;
}

static v3 horizontal_accel(fc_t *fc, float vx_sp, float vy_sp, float dt)
{
    float ex = vx_sp - fc->vel.x, ey = vy_sp - fc->vel.y;
    if (!fc->landed) {
        fc->vel_integral.x = fc_clampf(fc->vel_integral.x + P(fc, VEL_I) * ex * dt, -3.0f, 3.0f);
        fc->vel_integral.y = fc_clampf(fc->vel_integral.y + P(fc, VEL_I) * ey * dt, -3.0f, 3.0f);
    }
    return v3_make(P(fc, VEL_P) * ex + fc->vel_integral.x, P(fc, VEL_P) * ey + fc->vel_integral.y, 0.0f);
}

static float climb_from_stick(const fc_t *fc)
{
    float t = fc->command.sticks[3] - 0.5f; /* centred throttle holds altitude */
    if (fabsf(t) < 0.5f * P(fc, STICK_DZ) * 2.0f) return 0.0f;
    return t > 0 ? -2.0f * t * P(fc, VZ_UP_MAX) : -2.0f * t * P(fc, VZ_DN_MAX);
}

static quat stick_attitude(fc_t *fc, float dt)
{
    fc->yaw_sp = fc_wrap_pi(fc->yaw_sp + stick(fc, 2) * P(fc, YRATE_MAX) * dt);
    return q_from_euler(stick(fc, 0) * P(fc, TILT_MAX), -stick(fc, 1) * P(fc, TILT_MAX), fc->yaw_sp);
}

static quat velocity_control(fc_t *fc, float vx, float vy, float vz, float dt, float *collective)
{
    float speed = sqrtf(vx * vx + vy * vy);
    if (speed > P(fc, VXY_MAX)) { vx *= P(fc, VXY_MAX) / speed; vy *= P(fc, VXY_MAX) / speed; }
    vz = fc_clampf(vz, -P(fc, VZ_UP_MAX), P(fc, VZ_DN_MAX));
    v3 accel = horizontal_accel(fc, vx, vy, dt);
    accel.z = vertical_accel(fc, vz, dt);
    return thrust_to_attitude(fc, accel, fc->yaw_sp, collective);
}

static quat position_control(fc_t *fc, v3 target, v3 feedforward, float dt, float *collective)
{
    return velocity_control(fc, feedforward.x + P(fc, POS_P) * (target.x - fc->pos.x),
                            feedforward.y + P(fc, POS_P) * (target.y - fc->pos.y),
                            feedforward.z + P(fc, ALT_P) * (target.z - fc->pos.z), dt, collective);
}

static void control(fc_t *fc, const fcw_sensor_t *s, float dt, float motor[4])
{
    v3 gyro = v3_sub(v3_make(s->gyro[0], s->gyro[1], s->gyro[2]), fc->gyro_bias);
    if (!fc->armed || !fc->alloc_ok) {
        for (int i = 0; i < 4; ++i) motor[i] = 0.0f;
        fc->collective = 0.0f;
        reset_controllers(fc);
        fc->gyro_prev = fc->gyro_filtered = gyro;
        return;
    }
    float hover = P(fc, MASS) * FC_G;
    float collective = 0.0f;
    quat q_sp;
    const fcw_command_t *cmd = &fc->command;
    switch (fc->mode) {
    case FC_MODE_STABILIZE:
        q_sp = stick_attitude(fc, dt);
        collective = cmd->sticks[3] * 4.0f * thrust_max(fc);
        break;
    case FC_MODE_ALT_HOLD: {
        q_sp = stick_attitude(fc, dt);
        float az = vertical_accel(fc, fc_clampf(climb_from_stick(fc), -P(fc, VZ_UP_MAX), P(fc, VZ_DN_MAX)), dt);
        v3 down = q_rotate(fc->q, v3_make(0.0f, 0.0f, 1.0f));
        collective = P(fc, MASS) * (FC_G - az) / fmaxf(down.z, 0.5f);
        break;
    }
    case FC_MODE_POS_HOLD: {
        fc->yaw_sp = fc_wrap_pi(fc->yaw_sp + stick(fc, 2) * P(fc, YRATE_MAX) * dt);
        float forward = stick(fc, 1), right = stick(fc, 0);
        float vx, vy;
        if (forward != 0.0f || right != 0.0f) { /* sticks fly velocity in the heading frame */
            float c = cosf(fc->yaw_sp), sn = sinf(fc->yaw_sp);
            vx = (forward * c - right * sn) * P(fc, VXY_MAX);
            vy = (forward * sn + right * c) * P(fc, VXY_MAX);
            fc->hold_valid = 0;
        } else { /* centred sticks capture and hold the current position */
            if (!fc->hold_valid) { fc->hold_pos = fc->pos; fc->hold_valid = 1; }
            vx = P(fc, POS_P) * (fc->hold_pos.x - fc->pos.x);
            vy = P(fc, POS_P) * (fc->hold_pos.y - fc->pos.y);
        }
        q_sp = velocity_control(fc, vx, vy, climb_from_stick(fc), dt, &collective);
        break;
    }
    case FC_MODE_OFFBOARD:
        fc->yaw_sp = cmd->sp_yaw;
        q_sp = position_control(fc, v3_make(cmd->sp_pos_ned[0], cmd->sp_pos_ned[1], cmd->sp_pos_ned[2]),
                               v3_make(cmd->sp_vel_ned[0], cmd->sp_vel_ned[1], cmd->sp_vel_ned[2]), dt, &collective);
        break;
    default: { /* LAND: hold horizontal position if GPS, descend at LAND_SPEED */
        if (!fc->hold_valid) { fc->hold_pos = fc->pos; fc->hold_valid = 1; }
        v3 accel = (fc->status & (FCW_STATUS_GPS_OK | FCW_STATUS_ODOM_OK))
            ? horizontal_accel(fc, P(fc, POS_P) * (fc->hold_pos.x - fc->pos.x), P(fc, POS_P) * (fc->hold_pos.y - fc->pos.y), dt)
            : v3_make(0.0f, 0.0f, 0.0f);
        accel.z = vertical_accel(fc, P(fc, LAND_SPEED), dt);
        q_sp = thrust_to_attitude(fc, accel, fc->yaw_sp, &collective);
        break;
    }
    }

    fc->collective = collective;

    /* Attitude (quaternion error) -> body rate setpoint. */
    quat error = q_mul(q_conj(fc->q), q_sp);
    if (error.w < 0.0f) error = q_make(-error.w, -error.x, -error.y, -error.z);
    v3 rate_sp = v3_make(2.0f * P(fc, ATT_P) * error.x, 2.0f * P(fc, ATT_P) * error.y, 2.0f * P(fc, ATT_YAW_P) * error.z);
    rate_sp.x = fc_clampf(rate_sp.x, -P(fc, RATE_MAX), P(fc, RATE_MAX));
    rate_sp.y = fc_clampf(rate_sp.y, -P(fc, RATE_MAX), P(fc, RATE_MAX));
    rate_sp.z = fc_clampf(rate_sp.z, -P(fc, YRATE_MAX), P(fc, YRATE_MAX));

    /* Rate PID (D on filtered measurement) -> angular acceleration -> torque. */
    float alpha_lp = 1.0f - expf(-2.0f * FC_PI * P(fc, RATE_D_HZ) * dt);
    fc->gyro_filtered = v3_add(fc->gyro_filtered, v3_scale(v3_sub(gyro, fc->gyro_filtered), alpha_lp));
    v3 derivative = v3_scale(v3_sub(fc->gyro_filtered, fc->gyro_prev), 1.0f / dt);
    fc->gyro_prev = fc->gyro_filtered;
    v3 e = v3_sub(rate_sp, gyro);
    if (!fc->landed) {
        fc->rate_integral.x = fc_clampf(fc->rate_integral.x + P(fc, RATE_I) * e.x * dt, -5.0f, 5.0f);
        fc->rate_integral.y = fc_clampf(fc->rate_integral.y + P(fc, RATE_I) * e.y * dt, -5.0f, 5.0f);
        fc->rate_integral.z = fc_clampf(fc->rate_integral.z + P(fc, YRATE_I) * e.z * dt, -3.0f, 3.0f);
    } else {
        fc->rate_integral = v3_make(0.0f, 0.0f, 0.0f);
    }
    v3 alpha = v3_make(P(fc, RATE_P) * e.x + fc->rate_integral.x - P(fc, RATE_D) * derivative.x,
                       P(fc, RATE_P) * e.y + fc->rate_integral.y - P(fc, RATE_D) * derivative.y,
                       P(fc, YRATE_P) * e.z + fc->rate_integral.z);
    v3 inertia = v3_make(P(fc, IXX), P(fc, IYY), P(fc, IZZ));
    v3 j_omega = v3_make(inertia.x * gyro.x, inertia.y * gyro.y, inertia.z * gyro.z);
    v3 torque = v3_add(v3_make(inertia.x * alpha.x, inertia.y * alpha.y, inertia.z * alpha.z), v3_cross(gyro, j_omega));
    if (fc->landed && collective < 0.5f * hover) torque = v3_make(0.0f, 0.0f, 0.0f);
    mix(fc, collective, torque, motor);
}

/* ----------------------------------------------------------------------- API */

void fc_on_command(fc_t *fc, const fcw_command_t *command, uint64_t now_us)
{
    if (command->arm == FCW_ARM && (!fc->have_command || fc->command.arm != FCW_ARM)) fc->arm_pending = 1;
    if (command->arm != FCW_ARM) fc->arm_pending = 0;
    fc->command = *command;
    fc->have_command = 1;
    fc->last_command_us = now_us;
}

void fc_step(fc_t *fc, const fcw_sensor_t *s, fcw_actuator_t *out)
{
    float dt = fc->last_time_us ? (float)(s->time_us - fc->last_time_us) * 1e-6f : 0.001f;
    dt = fc_clampf(dt, DT_MIN, DT_MAX);
    fc->last_time_us = s->time_us;
    if (fc->alloc_dirty) update_allocation(fc);
    if (!fc->initialized) {
        if (s->flags & FCW_SENSOR_IMU_VALID) estimator_init(fc, s);
    } else if (s->flags & FCW_SENSOR_IMU_VALID) {
        estimator_update(fc, s, dt);
    }
    supervise(fc, s, dt);
    memset(out, 0, sizeof(*out));
    control(fc, s, dt, out->motor);
    out->time_us = s->time_us;
    out->armed = (uint8_t)fc->armed;
    out->mode = (uint8_t)fc->mode;
    out->status = fc->status;
    out->q[0] = fc->q.w; out->q[1] = fc->q.x; out->q[2] = fc->q.y; out->q[3] = fc->q.z;
    out->pos_ned[0] = fc->pos.x; out->pos_ned[1] = fc->pos.y; out->pos_ned[2] = fc->pos.z;
    out->vel_ned[0] = fc->vel.x; out->vel_ned[1] = fc->vel.y; out->vel_ned[2] = fc->vel.z;
}

void fc_on_odometry(fc_t *fc, const fcw_odometry_t *odom)
{
    fc->odom = *odom;
    fc->odom_new = 1;
}

void fc_on_gnss(fc_t *fc, const fcw_gnss_fix_t *fix)
{
    fc->gnss = *fix;
    fc->gnss_new = 1;
}

void fc_tick(fc_t *fc, uint64_t now_us, fcw_actuator_t *out, fcw_health_t *health)
{
    fcw_sensor_t fused;
    fc->frontend.calibrating = !fc->armed && fc->landed;
    fcm_fuse(&fc->frontend, now_us, &fused);
    /* GNSS (NEW): hand a fix to the unchanged GPS fusion in fc_step only while the integrity
     * monitor trusts it. An untrusted fix is dropped here, so GPS_OK times out (GPS_TIMEOUT) and
     * navigation continues on external odometry if that is fresh, else position modes fall back. */
    if (fc->gnss_new) {
        fc->gnss_new = 0;
        const fcw_gnss_fix_t *g = &fc->gnss;
        /* Trust is not a substitute for transport/data validation. Never let an old,
         * future, replayed or non-finite fix refresh GPS_OK or poison the estimator. */
        int valid = (g->flags & FCW_GNSS_TRUSTED) && g->fix >= 3
            && g->time_us > fc->last_gnss_sample_us && g->time_us <= now_us
            && now_us - g->time_us <= 500000u
            && g->lat_e7 >= -900000000 && g->lat_e7 <= 900000000
            && g->lon_e7 >= -1800000000 && g->lon_e7 <= 1800000000
            && isfinite(g->alt_m);
        for (int i = 0; i < 3; ++i) valid = valid && isfinite(g->vel_ned[i]);
        if (valid) {
            fc->last_gnss_sample_us = g->time_us;
            fused.lat_e7 = fc->gnss.lat_e7; fused.lon_e7 = fc->gnss.lon_e7; fused.alt_m = fc->gnss.alt_m;
            for (int i = 0; i < 3; ++i) fused.vel_ned[i] = fc->gnss.vel_ned[i];
            fused.fix = fc->gnss.fix;
            fused.flags |= FCW_SENSOR_GPS_NEW;
        } else {
            fc->gnss_untrusted++;
            fc->frontend.events |= FCM_EV_GNSS_UNTRUSTED;
        }
    }
    fc_step(fc, &fused, out);
    uint8_t nav = gps_ok(fc, now_us) ? 1u : (odom_ok(fc, now_us) ? 2u : 0u);
    if (health) fcm_health(&fc->frontend, now_us, nav, health);
}

size_t fc_handle_bytes(fc_t *fc, const uint8_t *in, size_t length, uint8_t *out, size_t capacity)
{
    size_t written = 0;
    for (size_t i = 0; i < length; ++i) {
        uint8_t type;
        uint32_t seq;
        const uint8_t *payload;
        size_t payload_length;
        if (!fcw_parser_push(&fc->parser, in[i], &type, &seq, &payload, &payload_length)) continue;
        if (type == FCW_COMMAND) {
            fcw_command_t command;
            if (fcw_command_unpack(payload, payload_length, &command))
                fc_on_command(fc, &command, fc->last_time_us ? fc->last_time_us : command.time_us);
        } else if (type == FCW_SENSOR) {
            fcw_sensor_t sensor;
            fcw_actuator_t actuator;
            uint8_t body[FCW_ACTUATOR_SIZE];
            if (!fcw_sensor_unpack(payload, payload_length, &sensor)) continue;
            fc_step(fc, &sensor, &actuator);
            fcw_actuator_pack(&actuator, body);
            written += fcw_encode(FCW_ACTUATOR, fc->tx_seq++, body, sizeof(body), out + written, capacity - written);
        } else if (type == FCW_IMU_SAMPLE) {
            fcw_imu_sample_t v;
            if (fcw_imu_sample_unpack(payload, payload_length, &v)) fcm_push_imu(&fc->frontend, &v);
        } else if (type == FCW_BARO_SAMPLE) {
            fcw_baro_sample_t v;
            if (fcw_baro_sample_unpack(payload, payload_length, &v)) fcm_push_baro(&fc->frontend, &v);
        } else if (type == FCW_MAG_SAMPLE) {
            fcw_mag_sample_t v;
            if (fcw_mag_sample_unpack(payload, payload_length, &v)) fcm_push_mag(&fc->frontend, &v);
        } else if (type == FCW_ODOMETRY) {
            fcw_odometry_t v;
            if (fcw_odometry_unpack(payload, payload_length, &v)) fc_on_odometry(fc, &v);
        } else if (type == FCW_GNSS_FIX) {
            fcw_gnss_fix_t v;
            if (fcw_gnss_fix_unpack(payload, payload_length, &v)) fc_on_gnss(fc, &v);
        } else if (type == FCW_TICK && payload_length == FCW_TICK_SIZE) {
            uint64_t now = 0;
            for (int k = 7; k >= 0; --k) now = (now << 8) | payload[k];
            fcw_actuator_t actuator;
            fcw_health_t health;
            uint8_t body[FCW_ACTUATOR_SIZE], hbody[FCW_HEALTH_SIZE];
            fc_tick(fc, now, &actuator, &health);
            fcw_actuator_pack(&actuator, body);
            written += fcw_encode(FCW_ACTUATOR, fc->tx_seq++, body, sizeof(body), out + written, capacity - written);
            fcw_health_pack(&health, hbody);
            written += fcw_encode(FCW_HEALTH, fc->tx_seq++, hbody, sizeof(hbody), out + written, capacity - written);
        }
    }
    return written;
}
