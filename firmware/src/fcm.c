/* Saarthi multi-sensor front end. NEW CODE 2026-11-16; see fcm.h for scope. */
#include "fcm.h"

#include <math.h>
#include <string.h>

#define IMU_STALE_US 20000u
#define BARO_STALE_US 300000u
#define MAG_STALE_US 200000u
#define GYRO_TOL 0.20f   /* rad/s deviation from the median before a sample counts as disagreeing */
#define ACCEL_TOL 2.0f   /* m/s^2 */
#define BARO_TOL_M 4.0f
#define IMU_REJECT_N 30u    /* consecutive-ish disagreeing ticks before rejection (~30 ms at 1 kHz) */
#define IMU_RECOVER_N 500u  /* agreeing ticks before a rejected instance is used again */
#define IMU_FROZEN_N 20u
#define BARO_REJECT_N 10u
#define BARO_RECOVER_N 250u
#define BARO_FROZEN_N 25u

static void put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put_u32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; ++i) p[i] = (uint8_t)(v >> (8 * i)); }
static void put_u64(uint8_t *p, uint64_t v) { for (int i = 0; i < 8; ++i) p[i] = (uint8_t)(v >> (8 * i)); }
static void put_f32(uint8_t *p, float v) { uint32_t b; memcpy(&b, &v, 4); put_u32(p, b); }
static uint16_t get_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint64_t get_u64(const uint8_t *p) { return (uint64_t)get_u32(p) | ((uint64_t)get_u32(p + 4) << 32); }
static float get_f32(const uint8_t *p) { uint32_t b = get_u32(p); float v; memcpy(&v, &b, 4); return v; }

/* ------------------------------------------------------------------ wire */

void fcw_imu_sample_pack(const fcw_imu_sample_t *v, uint8_t *o)
{
    memset(o, 0, FCW_IMU_SAMPLE_SIZE);
    put_u64(o, v->time_us); o[8] = v->id; o[9] = v->flags;
    for (int i = 0; i < 3; ++i) { put_f32(o + 12 + 4 * i, v->gyro[i]); put_f32(o + 24 + 4 * i, v->accel[i]); }
    put_f32(o + 36, v->temp_c);
}

int fcw_imu_sample_unpack(const uint8_t *p, size_t n, fcw_imu_sample_t *v)
{
    if (n != FCW_IMU_SAMPLE_SIZE) return 0;
    v->time_us = get_u64(p); v->id = p[8]; v->flags = p[9];
    for (int i = 0; i < 3; ++i) { v->gyro[i] = get_f32(p + 12 + 4 * i); v->accel[i] = get_f32(p + 24 + 4 * i); }
    v->temp_c = get_f32(p + 36);
    return v->id < FCM_IMUS;
}

void fcw_baro_sample_pack(const fcw_baro_sample_t *v, uint8_t *o)
{
    memset(o, 0, FCW_BARO_SAMPLE_SIZE);
    put_u64(o, v->time_us); o[8] = v->id; o[9] = v->flags;
    put_f32(o + 12, v->pressure_pa); put_f32(o + 16, v->temp_c);
}

int fcw_baro_sample_unpack(const uint8_t *p, size_t n, fcw_baro_sample_t *v)
{
    if (n != FCW_BARO_SAMPLE_SIZE) return 0;
    v->time_us = get_u64(p); v->id = p[8]; v->flags = p[9];
    v->pressure_pa = get_f32(p + 12); v->temp_c = get_f32(p + 16);
    return v->id < FCM_BAROS;
}

void fcw_mag_sample_pack(const fcw_mag_sample_t *v, uint8_t *o)
{
    memset(o, 0, FCW_MAG_SAMPLE_SIZE);
    put_u64(o, v->time_us); o[8] = v->id; o[9] = v->flags;
    for (int i = 0; i < 3; ++i) put_f32(o + 12 + 4 * i, v->field[i]);
}

int fcw_mag_sample_unpack(const uint8_t *p, size_t n, fcw_mag_sample_t *v)
{
    if (n != FCW_MAG_SAMPLE_SIZE) return 0;
    v->time_us = get_u64(p); v->id = p[8]; v->flags = p[9];
    for (int i = 0; i < 3; ++i) v->field[i] = get_f32(p + 12 + 4 * i);
    return v->id < FCM_MAGS;
}

void fcw_odometry_pack(const fcw_odometry_t *v, uint8_t *o)
{
    put_u64(o, v->time_us); o[8] = v->flags; o[9] = v->quality; put_u16(o + 10, v->reset_counter);
    for (int i = 0; i < 3; ++i) { put_f32(o + 12 + 4 * i, v->pos_ned[i]); put_f32(o + 24 + 4 * i, v->vel_ned[i]); }
    put_f32(o + 36, v->pos_sigma_m); put_f32(o + 40, v->vel_sigma_mps);
}

int fcw_odometry_unpack(const uint8_t *p, size_t n, fcw_odometry_t *v)
{
    if (n != FCW_ODOMETRY_SIZE) return 0;
    v->time_us = get_u64(p); v->flags = p[8]; v->quality = p[9]; v->reset_counter = get_u16(p + 10);
    for (int i = 0; i < 3; ++i) { v->pos_ned[i] = get_f32(p + 12 + 4 * i); v->vel_ned[i] = get_f32(p + 24 + 4 * i); }
    v->pos_sigma_m = get_f32(p + 36); v->vel_sigma_mps = get_f32(p + 40);
    return 1;
}

int fcw_gnss_fix_unpack(const uint8_t *p, size_t n, fcw_gnss_fix_t *v)
{
    if (n != FCW_GNSS_FIX_SIZE) return 0;
    v->time_us = get_u64(p);
    v->lat_e7 = (int32_t)get_u32(p + 8); v->lon_e7 = (int32_t)get_u32(p + 12);
    v->alt_m = get_f32(p + 16);
    for (int i = 0; i < 3; ++i) v->vel_ned[i] = get_f32(p + 20 + 4 * i);
    v->fix = p[32]; v->flags = p[33];
    return 1;
}

void fcw_health_pack(const fcw_health_t *v, uint8_t *o)
{
    memset(o, 0, FCW_HEALTH_SIZE);
    put_u64(o, v->time_us);
    for (int i = 0; i < FCM_IMUS; ++i) o[8 + i] = v->imu_health[i];
    for (int i = 0; i < FCM_BAROS; ++i) o[12 + i] = v->baro_health[i];
    o[15] = v->mag_health; o[16] = v->imu_used_mask; o[17] = v->baro_used_mask; o[18] = v->nav_source;
    put_u32(o + 20, v->events);
}

int fcw_health_unpack(const uint8_t *p, size_t n, fcw_health_t *v)
{
    if (n != FCW_HEALTH_SIZE) return 0;
    v->time_us = get_u64(p);
    for (int i = 0; i < FCM_IMUS; ++i) v->imu_health[i] = p[8 + i];
    for (int i = 0; i < FCM_BAROS; ++i) v->baro_health[i] = p[12 + i];
    v->mag_health = p[15]; v->imu_used_mask = p[16]; v->baro_used_mask = p[17]; v->nav_source = p[18];
    v->reserved = 0; v->events = get_u32(p + 20);
    return 1;
}

/* ------------------------------------------------------------- front end */

static int finite3(const float v[3]) { return isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]); }

static float median(float *v, int n)
{
    for (int i = 1; i < n; ++i) { /* insertion sort, n <= 4 */
        float x = v[i]; int j = i - 1;
        while (j >= 0 && v[j] > x) { v[j + 1] = v[j]; --j; }
        v[j + 1] = x;
    }
    return (n & 1) ? v[n / 2] : 0.5f * (v[n / 2 - 1] + v[n / 2]);
}

static float pressure_altitude(float pa) { return 44330.77f * (1.0f - powf(pa / 101325.0f, 0.190263f)); }
static float altitude_pressure(float alt) { return 101325.0f * powf(1.0f - alt / 44330.77f, 1.0f / 0.190263f); }

void fcm_init(fcm_t *m)
{
    memset(m, 0, sizeof(*m));
    /* Full scales configured in the drivers (provisional: maximum datasheet ranges). */
    const float gfs[FCM_IMUS] = {4000.0f, 4000.0f, 2000.0f, 2000.0f};
    const float afs[FCM_IMUS] = {32.0f, 16.0f, 24.0f, 16.0f};
    for (int i = 0; i < FCM_IMUS; ++i) {
        m->gyro_fs[i] = gfs[i] * 0.017453292f;
        m->accel_fs[i] = afs[i] * 9.80665f;
        m->imu[i].health = FCM_NOT_PRESENT;
    }
    for (int i = 0; i < FCM_BAROS; ++i) m->baro[i].health = FCM_NOT_PRESENT;
    m->mag[0].health = FCM_NOT_PRESENT;
    m->calibrating = 1;
}

void fcm_push_imu(fcm_t *m, const fcw_imu_sample_t *s)
{
    if (s->id >= FCM_IMUS) return;
    fcm_imu_slot_t *slot = &m->imu[s->id];
    if (slot->present && memcmp(slot->last.gyro, s->gyro, sizeof(s->gyro)) == 0
        && memcmp(slot->last.accel, s->accel, sizeof(s->accel)) == 0) {
        if (slot->same_count < 60000u) slot->same_count++;
    } else {
        slot->same_count = 0;
    }
    slot->last = *s;
    slot->present = 1;
    slot->fresh = 1;
}

void fcm_push_baro(fcm_t *m, const fcw_baro_sample_t *s)
{
    if (s->id >= FCM_BAROS) return;
    fcm_baro_slot_t *slot = &m->baro[s->id];
    if (slot->present && slot->last.pressure_pa == s->pressure_pa) {
        if (slot->same_count < 60000u) slot->same_count++;
    } else {
        slot->same_count = 0;
    }
    slot->last = *s;
    slot->present = 1;
    slot->fresh = 1;
}

void fcm_push_mag(fcm_t *m, const fcw_mag_sample_t *s)
{
    if (s->id >= FCM_MAGS) return;
    m->mag[s->id].last = *s;
    m->mag[s->id].present = 1;
    m->mag[s->id].fresh = 1;
}

static int imu_in_range(const fcm_t *m, int i)
{
    const fcw_imu_sample_t *s = &m->imu[i].last;
    if (!(s->flags & 1u) || !finite3(s->gyro) || !finite3(s->accel)) return 0;
    for (int k = 0; k < 3; ++k)
        if (fabsf(s->gyro[k]) >= 0.999f * m->gyro_fs[i] || fabsf(s->accel[k]) >= 0.999f * m->accel_fs[i]) return 0;
    return 1;
}

static void fuse_imu(fcm_t *m, uint64_t now, fcw_sensor_t *out)
{
    int cand[FCM_IMUS], n = 0;
    for (int i = 0; i < FCM_IMUS; ++i) {
        fcm_imu_slot_t *s = &m->imu[i];
        if (!s->present) { s->health = FCM_NOT_PRESENT; continue; }
        if (now > s->last.time_us && now - s->last.time_us > IMU_STALE_US) { s->health = FCM_STALE; continue; }
        if (!imu_in_range(m, i)) { s->health = FCM_RANGE; continue; }
        if (s->same_count >= IMU_FROZEN_N) { s->health = FCM_FROZEN; continue; }
        cand[n++] = i;
    }
    /* Cross-instance consistency (needs a majority: three or more candidates). */
    if (n >= 3) {
        float med[6];
        for (int k = 0; k < 6; ++k) {
            float v[FCM_IMUS];
            for (int c = 0; c < n; ++c) {
                const fcw_imu_sample_t *s = &m->imu[cand[c]].last;
                v[c] = k < 3 ? s->gyro[k] : s->accel[k - 3];
            }
            med[k] = median(v, n);
        }
        for (int c = 0; c < n; ++c) {
            fcm_imu_slot_t *s = &m->imu[cand[c]];
            float eg = 0.0f, ea = 0.0f;
            for (int k = 0; k < 3; ++k) {
                eg += (s->last.gyro[k] - med[k]) * (s->last.gyro[k] - med[k]);
                ea += (s->last.accel[k] - med[3 + k]) * (s->last.accel[k] - med[3 + k]);
            }
            if (sqrtf(eg) > GYRO_TOL || sqrtf(ea) > ACCEL_TOL) {
                s->agree = 0;
                if (s->disagree < 60000u) s->disagree++;
            } else {
                if (s->agree < 60000u) s->agree++;
                if (s->disagree) s->disagree--;
            }
        }
    }
    int used[FCM_IMUS], u = 0;
    for (int c = 0; c < n; ++c) {
        fcm_imu_slot_t *s = &m->imu[cand[c]];
        if (s->health == FCM_INCONSISTENT && s->agree < IMU_RECOVER_N) continue;
        if (s->disagree > IMU_REJECT_N) {
            if (s->health != FCM_INCONSISTENT) m->events |= FCM_EV_IMU_REJECTED;
            s->health = FCM_INCONSISTENT;
            s->agree = 0;
            continue;
        }
        s->health = FCM_OK;
        used[u++] = cand[c];
    }
    m->imu_used_mask = 0;
    if (u == 0 && n > 0) {
        /* Every fresh, in-range, non-frozen instance is latched INCONSISTENT. With fewer than three
         * candidates the vote cannot run, so the latch could never clear (observed in the GUI smoke
         * run with IMU0 frozen + IMU2 biased + strong common vibration). Degrade instead of losing
         * all inertial data: use the primary if it is a candidate, else the first candidate. */
        int pick = cand[0];
        for (int c = 0; c < n; ++c)
            if (cand[c] == m->primary_imu) pick = cand[c];
        used[u++] = pick;
        m->events |= FCM_EV_IMU_NO_MAJORITY;
    }
    if (u == 0) {
        m->events |= FCM_EV_IMU_NONE;
        return; /* IMU_VALID stays clear: the estimator holds */
    }
    if (u == 2) { /* two survivors: no majority if they disagree, keep the primary */
        const fcw_imu_sample_t *a = &m->imu[used[0]].last, *b = &m->imu[used[1]].last;
        float eg = 0.0f;
        for (int k = 0; k < 3; ++k) eg += (a->gyro[k] - b->gyro[k]) * (a->gyro[k] - b->gyro[k]);
        if (sqrtf(eg) > GYRO_TOL) {
            m->events |= FCM_EV_IMU_NO_MAJORITY;
            int keep = (used[1] == m->primary_imu) ? used[1] : used[0];
            used[0] = keep;
            u = 1;
        }
    }
    for (int k = 0; k < 6; ++k) {
        float v[FCM_IMUS];
        for (int c = 0; c < u; ++c) {
            const fcw_imu_sample_t *s = &m->imu[used[c]].last;
            v[c] = k < 3 ? s->gyro[k] : s->accel[k - 3];
        }
        float value = median(v, u);
        if (k < 3) out->gyro[k] = value; else out->accel[k - 3] = value;
    }
    for (int c = 0; c < u; ++c) m->imu_used_mask |= (uint8_t)(1u << used[c]);
    if (!(m->imu_used_mask & (1u << m->primary_imu))) m->primary_imu = used[0];
    out->flags |= FCW_SENSOR_IMU_VALID;
}

static void fuse_baro(fcm_t *m, uint64_t now, fcw_sensor_t *out)
{
    int cand[FCM_BAROS], n = 0, any_fresh = 0;
    float alt[FCM_BAROS];
    for (int i = 0; i < FCM_BAROS; ++i) {
        fcm_baro_slot_t *s = &m->baro[i];
        if (!s->present) { s->health = FCM_NOT_PRESENT; continue; }
        if (now > s->last.time_us && now - s->last.time_us > BARO_STALE_US) { s->health = FCM_STALE; continue; }
        float pa = s->last.pressure_pa;
        if (!(s->last.flags & 1u) || !isfinite(pa) || pa < 30000.0f || pa > 110000.0f) { s->health = FCM_RANGE; continue; }
        if (s->same_count >= BARO_FROZEN_N) { s->health = FCM_FROZEN; continue; }
        alt[n] = pressure_altitude(pa);
        cand[n++] = i;
    }
    if (n == 0) {
        m->baro_used_mask = 0;
        if (m->baro[0].present || m->baro[1].present || m->baro[2].present) m->events |= FCM_EV_BARO_NONE;
        return;
    }
    if (m->calibrating && n >= 2) { /* learn per-instance offsets against the raw median while parked */
        float v[FCM_BAROS];
        for (int c = 0; c < n; ++c) v[c] = alt[c];
        float med = median(v, n);
        for (int c = 0; c < n; ++c) {
            fcm_baro_slot_t *s = &m->baro[cand[c]];
            if (!s->fresh) continue;
            s->cal_n = s->cal_n < 500u ? s->cal_n + 1u : 500u;
            s->offset_m += ((alt[c] - med) - s->offset_m) / (float)s->cal_n;
        }
    }
    float corrected[FCM_BAROS], v[FCM_BAROS];
    for (int c = 0; c < n; ++c) corrected[c] = v[c] = alt[c] - m->baro[cand[c]].offset_m;
    float med = median(v, n);
    int used[FCM_BAROS], u = 0;
    for (int c = 0; c < n; ++c) {
        fcm_baro_slot_t *s = &m->baro[cand[c]];
        if (n >= 3 && s->fresh) {
            if (fabsf(corrected[c] - med) > BARO_TOL_M) { s->agree = 0; if (s->disagree < 60000u) s->disagree++; }
            else { if (s->agree < 60000u) s->agree++; if (s->disagree) s->disagree--; }
        }
        if (s->health == FCM_INCONSISTENT && s->agree < BARO_RECOVER_N) continue;
        if (s->disagree > BARO_REJECT_N) {
            if (s->health != FCM_INCONSISTENT) m->events |= FCM_EV_BARO_REJECTED;
            s->health = FCM_INCONSISTENT;
            s->agree = 0;
            continue;
        }
        s->health = FCM_OK;
        v[u] = corrected[c];
        used[u++] = cand[c];
        any_fresh |= s->fresh;
    }
    m->baro_used_mask = 0;
    if (u == 0) { m->events |= FCM_EV_BARO_NONE; return; }
    for (int c = 0; c < u; ++c) m->baro_used_mask |= (uint8_t)(1u << used[c]);
    if (!any_fresh) return;
    m->last_alt_m = median(v, u);
    out->baro_pa = altitude_pressure(m->last_alt_m);
    out->baro_temp_c = m->baro[used[0]].last.temp_c;
    out->flags |= FCW_SENSOR_BARO_NEW;
}

static void fuse_mag(fcm_t *m, uint64_t now, fcw_sensor_t *out)
{
    fcm_mag_slot_t *s = &m->mag[0];
    if (!s->present) { s->health = FCM_NOT_PRESENT; return; }
    if (now > s->last.time_us && now - s->last.time_us > MAG_STALE_US) { s->health = FCM_STALE; return; }
    const float *f = s->last.field;
    float norm = finite3(f) ? sqrtf(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]) : -1.0f;
    if (!(s->last.flags & 1u) || norm < 0.15f || norm > 1.2f) { /* Earth field is ~0.25-0.65 G */
        if (s->health != FCM_RANGE) m->events |= FCM_EV_MAG_REJECTED;
        s->health = FCM_RANGE;
        return;
    }
    s->health = FCM_OK;
    if (s->fresh) {
        for (int k = 0; k < 3; ++k) out->mag[k] = f[k];
        out->flags |= FCW_SENSOR_MAG_NEW;
    }
}

void fcm_fuse(fcm_t *m, uint64_t now_us, fcw_sensor_t *out)
{
    memset(out, 0, sizeof(*out));
    out->time_us = now_us;
    fuse_imu(m, now_us, out);
    fuse_baro(m, now_us, out);
    fuse_mag(m, now_us, out);
    for (int i = 0; i < FCM_IMUS; ++i) m->imu[i].fresh = 0;
    for (int i = 0; i < FCM_BAROS; ++i) m->baro[i].fresh = 0;
    m->mag[0].fresh = 0;
    /* GPS fields stay zero and GPS_NEW is never set: this path is GPS-denied by construction. */
}

void fcm_health(fcm_t *m, uint64_t now_us, uint8_t nav_source, fcw_health_t *out)
{
    memset(out, 0, sizeof(*out));
    out->time_us = now_us;
    for (int i = 0; i < FCM_IMUS; ++i) out->imu_health[i] = m->imu[i].health;
    for (int i = 0; i < FCM_BAROS; ++i) out->baro_health[i] = m->baro[i].health;
    out->mag_health = m->mag[0].health;
    out->imu_used_mask = m->imu_used_mask;
    out->baro_used_mask = m->baro_used_mask;
    out->nav_source = nav_source;
    out->events = m->events;
    m->events = 0;
}
