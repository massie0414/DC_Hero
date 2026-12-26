/* vec.h - 3 次元ベクトルと、回転 + 移動の行列 */
#pragma once
#include <math.h>

typedef struct { float x, y, z; } vec3_t;
typedef struct { float x, y, z, w; } quat_t;
/* x, y, z = 各軸の行き先、p = 位置。拡大縮小は扱わない */
typedef struct { vec3_t x, y, z, p; } mat_t;

#define PI 3.14159265f

static inline vec3_t v3(float x, float y, float z) { vec3_t v = { x, y, z }; return v; }
static inline vec3_t v_add(vec3_t a, vec3_t b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline vec3_t v_sub(vec3_t a, vec3_t b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline vec3_t v_mul(vec3_t a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
static inline vec3_t v_mad(vec3_t a, vec3_t b, float s) { return v3(a.x + b.x * s, a.y + b.y * s, a.z + b.z * s); }
static inline float v_dot(vec3_t a, vec3_t b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline vec3_t v_cross(vec3_t a, vec3_t b) { return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
static inline float v_len(vec3_t a) { return sqrtf(v_dot(a, a)); }
static inline vec3_t v_norm(vec3_t a) { float d = v_dot(a, a); return d > 1e-14f ? v_mul(a, 1.0f / sqrtf(d)) : v3(0, 0, 0); }
static inline vec3_t v_limit(vec3_t a, float m) { float d = v_dot(a, a); return d > m * m ? v_mul(a, m / sqrtf(d)) : a; }
static inline float f_clamp(float x, float lo, float hi) { return x < lo ? lo : x > hi ? hi : x; }

/* 向きだけ変える / 位置も変える */
static inline vec3_t m_dir(const mat_t *m, vec3_t v) {
    return v3(m->x.x * v.x + m->y.x * v.y + m->z.x * v.z,
              m->x.y * v.x + m->y.y * v.y + m->z.y * v.z,
              m->x.z * v.x + m->y.z * v.y + m->z.z * v.z);
}
static inline vec3_t m_point(const mat_t *m, vec3_t v) { return v_add(m_dir(m, v), m->p); }

/* 先に a、次に b を適用する行列 */
static inline mat_t m_mul(const mat_t *a, const mat_t *b) {
    mat_t r = { m_dir(b, a->x), m_dir(b, a->y), m_dir(b, a->z), m_point(b, a->p) };
    return r;
}
/* 回転 + 移動の逆 */
static inline mat_t m_inverse(const mat_t *m) {
    mat_t r = { { m->x.x, m->y.x, m->z.x }, { m->x.y, m->y.y, m->z.y }, { m->x.z, m->y.z, m->z.z }, { 0, 0, 0 } };
    r.p = v_mul(m_dir(&r, m->p), -1.0f);
    return r;
}
static inline mat_t m_identity(void) {
    mat_t r = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 }, { 0, 0, 0 } };
    return r;
}
static inline mat_t m_yaw(float a, vec3_t p) {
    float s = sinf(a), c = cosf(a);
    mat_t r = { { c, 0, -s }, { 0, 1, 0 }, { s, 0, c }, p };
    return r;
}
static inline mat_t m_quat(quat_t q, vec3_t p) {
    mat_t r = {
        { 1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y + q.w * q.z), 2 * (q.x * q.z - q.w * q.y) },
        { 2 * (q.x * q.y - q.w * q.z), 1 - 2 * (q.x * q.x + q.z * q.z), 2 * (q.y * q.z + q.w * q.x) },
        { 2 * (q.x * q.z + q.w * q.y), 2 * (q.y * q.z - q.w * q.x), 1 - 2 * (q.x * q.x + q.y * q.y) },
        p
    };
    return r;
}
/* 向き a を向き b に重ねる最短の回転 (a, b は長さ 1)。三角関数はいらない */
static inline mat_t m_from_to(vec3_t a, vec3_t b) {
    float c = v_dot(a, b), k;
    vec3_t v = v_cross(a, b);
    mat_t r;
    if(c < -0.999f) {   /* 真逆のときは、直交する軸で半回転 */
        v = v_norm(fabsf(a.x) < 0.7f ? v_cross(a, v3(1, 0, 0)) : v_cross(a, v3(0, 1, 0)));
        k = 2; c = -1;
        r.x = v3(c + k * v.x * v.x, k * v.x * v.y, k * v.x * v.z);
        r.y = v3(k * v.x * v.y, c + k * v.y * v.y, k * v.y * v.z);
        r.z = v3(k * v.x * v.z, k * v.y * v.z, c + k * v.z * v.z);
    }
    else {
        k = 1.0f / (1.0f + c);
        r.x = v3(c + k * v.x * v.x, k * v.x * v.y + v.z, k * v.x * v.z - v.y);
        r.y = v3(k * v.x * v.y - v.z, c + k * v.y * v.y, k * v.y * v.z + v.x);
        r.z = v3(k * v.x * v.z + v.y, k * v.y * v.z - v.x, c + k * v.z * v.z);
    }
    r.p = v3(0, 0, 0);
    return r;
}
