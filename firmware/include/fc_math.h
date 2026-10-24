/* Small single-precision vector/quaternion helpers (MCU friendly, header only). */
#ifndef FC_MATH_H
#define FC_MATH_H

#include <math.h>

typedef struct { float x, y, z; } v3;
typedef struct { float w, x, y, z; } quat; /* body FRD -> world NED */

#define FC_PI 3.14159265358979f
#define FC_G 9.80665f

static inline v3 v3_make(float x, float y, float z) { v3 r = {x, y, z}; return r; }
static inline v3 v3_add(v3 a, v3 b) { return v3_make(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline v3 v3_sub(v3 a, v3 b) { return v3_make(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline v3 v3_scale(v3 a, float s) { return v3_make(a.x * s, a.y * s, a.z * s); }
static inline float v3_dot(v3 a, v3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline v3 v3_cross(v3 a, v3 b)
{
    return v3_make(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
static inline float v3_norm(v3 a) { return sqrtf(v3_dot(a, a)); }
static inline v3 v3_normalized(v3 a)
{
    float n = v3_norm(a);
    return n > 1e-9f ? v3_scale(a, 1.0f / n) : v3_make(0.0f, 0.0f, 0.0f);
}
static inline float fc_clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline float fc_wrap_pi(float a)
{
    while (a > FC_PI) a -= 2.0f * FC_PI;
    while (a < -FC_PI) a += 2.0f * FC_PI;
    return a;
}

static inline quat q_make(float w, float x, float y, float z) { quat q = {w, x, y, z}; return q; }
static inline quat q_identity(void) { return q_make(1.0f, 0.0f, 0.0f, 0.0f); }
static inline quat q_conj(quat q) { return q_make(q.w, -q.x, -q.y, -q.z); }
static inline quat q_mul(quat a, quat b)
{
    return q_make(a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
                  a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                  a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                  a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w);
}
static inline quat q_normalized(quat q)
{
    float n = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return n > 1e-9f ? q_make(q.w / n, q.x / n, q.y / n, q.z / n) : q_identity();
}
/* Rotate a body vector into the world frame. */
static inline v3 q_rotate(quat q, v3 v)
{
    v3 u = v3_make(q.x, q.y, q.z);
    v3 t = v3_scale(v3_cross(u, v), 2.0f);
    return v3_add(v3_add(v, v3_scale(t, q.w)), v3_cross(u, t));
}
static inline v3 q_rotate_inv(quat q, v3 v) { return q_rotate(q_conj(q), v); }
/* q <- q * exp(omega * dt / 2), omega in the body frame. */
static inline quat q_integrate(quat q, v3 omega, float dt)
{
    float angle = v3_norm(omega) * dt;
    quat dq;
    if (angle > 1e-9f) {
        float s = sinf(0.5f * angle) / (v3_norm(omega));
        dq = q_make(cosf(0.5f * angle), omega.x * s, omega.y * s, omega.z * s);
    } else {
        dq = q_make(1.0f, 0.5f * omega.x * dt, 0.5f * omega.y * dt, 0.5f * omega.z * dt);
    }
    return q_normalized(q_mul(q, dq));
}
static inline quat q_from_euler(float roll, float pitch, float yaw)
{
    float cr = cosf(0.5f * roll), sr = sinf(0.5f * roll);
    float cp = cosf(0.5f * pitch), sp = sinf(0.5f * pitch);
    float cy = cosf(0.5f * yaw), sy = sinf(0.5f * yaw);
    return q_make(cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                  cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy);
}
static inline v3 q_to_euler(quat q) /* roll, pitch, yaw (ZYX) */
{
    float sinp = fc_clampf(2.0f * (q.w * q.y - q.z * q.x), -1.0f, 1.0f);
    return v3_make(atan2f(2.0f * (q.w * q.x + q.y * q.z), 1.0f - 2.0f * (q.x * q.x + q.y * q.y)),
                   asinf(sinp),
                   atan2f(2.0f * (q.w * q.z + q.x * q.y), 1.0f - 2.0f * (q.y * q.y + q.z * q.z)));
}
/* Quaternion from rotation-matrix columns (body axes expressed in world). */
static inline quat q_from_axes(v3 x, v3 y, v3 z)
{
    float trace = x.x + y.y + z.z;
    quat q;
    if (trace > 0.0f) {
        float s = sqrtf(trace + 1.0f) * 2.0f;
        q = q_make(0.25f * s, (y.z - z.y) / s, (z.x - x.z) / s, (x.y - y.x) / s);
    } else if (x.x > y.y && x.x > z.z) {
        float s = sqrtf(1.0f + x.x - y.y - z.z) * 2.0f;
        q = q_make((y.z - z.y) / s, 0.25f * s, (y.x + x.y) / s, (z.x + x.z) / s);
    } else if (y.y > z.z) {
        float s = sqrtf(1.0f + y.y - x.x - z.z) * 2.0f;
        q = q_make((z.x - x.z) / s, (y.x + x.y) / s, 0.25f * s, (z.y + y.z) / s);
    } else {
        float s = sqrtf(1.0f + z.z - x.x - y.y) * 2.0f;
        q = q_make((x.y - y.x) / s, (z.x + x.z) / s, (z.y + y.z) / s, 0.25f * s);
    }
    return q_normalized(q);
}

#endif
