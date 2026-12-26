/*
 * cape.c - 揺れもの (マント) の物理。DX12 版 Cape.h をドリームキャスト向けに書き直したもの
 *
 * 布の全頂点ではなく、3 列 x 4 段のボーンの先端 12 点だけを動かす。
 *   1. ベレ法で点を進める (重力・風・空気抵抗)
 *   2. 制約をかける: 元の形へ戻す → 横幅を保つ → 曲がりすぎを防ぐ → 体に当てる → 長さを保つ
 *   3. 点の位置に合わせてボーンを回す。布の頂点は、体と同じスキニングで付いてくる
 * 角度は内積と外積だけで扱い、atan2 や sin/cos をなるべく使わない。
 */
#include <stdint.h>
#include <string.h>
#include "cape.h"

#define STEP (1.0f / 90)            /* 計算は 1 秒に 90 回 (画面のコマ数に左右されない) */
#define ITERATIONS 4

static float grad[628][2];          /* 風の乱れに使う向きの表 */

static mat_t rest_of(const model_t *m, int bone) { return m_inverse(&m->bone[bone].inverse_bind); }

static void add_capsule(cape_t *c, const model_t *m, int *n, const char *bone, vec3_t a, vec3_t b, float r) {
    int i = model_find_bone(m, bone);
    const mat_t *inv = &m->bone[i].inverse_bind;
    c->cap[*n].bone = i;
    c->cap[*n].a = m_point(inv, a);
    c->cap[*n].b = m_point(inv, b);
    c->cap[*n].r = r;
    (*n)++;
}

void cape_init(cape_t *c, const model_t *m) {
    char name[16];
    int k, i, n = 0;

    memset(c, 0, sizeof(*c));
    c->stiffness = 0.12f;
    c->damping = 0.3f;
    c->gravity = 1.0f;
    c->air_drag = 2.0f;
    c->move_response = 0.45f;
    c->max_bend = 32.0f;
    c->max_speed = 5.0f;
    c->wind_turbulence = 0.5f;
    c->wind_dir = v3(0, 0, -1);

    for(i = 0; i < 628; i++) {
        grad[i][0] = cosf(i / 100.0f);
        grad[i][1] = sinf(i / 100.0f);
    }

    c->chest = model_find_bone(m, "Chest");
    for(k = 0; k < CAPE_COLS; k++) {
        int up = c->chest;
        for(i = 0; i < CAPE_ROWS; i++) {
            mat_t rest, inv = m->bone[up].inverse_bind;
            strcpy(name, "Cape??");
            name[4] = "LCR"[k];
            name[5] = '1' + i;
            c->col[k].bone[i] = up = model_find_bone(m, name);
            rest = rest_of(m, up);
            c->col[k].local[i] = m_mul(&rest, &inv);
        }
        for(i = 0; i < CAPE_ROWS; i++)  /* 先端は 1 つ上と同じ長さとみなす */
            c->col[k].child[i] = i + 1 < CAPE_ROWS ? c->col[k].local[i + 1].p : c->col[k].child[i - 1];
    }

    /* 体は、線分に太さをつけた「カプセル」10 個で近似する */
    for(k = -1; k <= 1; k += 2) {
        const char *side = k < 0 ? "Right" : "Left";
        vec3_t hip, knee, foot;
        char upper[16], lower[16], feet[16];

        strcpy(upper, side); strcat(upper, "UpperLeg");
        strcpy(lower, side); strcat(lower, "LowerLeg");
        strcpy(feet, side);  strcat(feet, "Foot");
        hip = rest_of(m, model_find_bone(m, upper)).p;
        knee = rest_of(m, model_find_bone(m, lower)).p;
        foot = rest_of(m, model_find_bone(m, feet)).p;
        add_capsule(c, m, &n, "Hips", v3(k * 0.08f, 0.86f, -0.022f), v3(k * 0.08f, 1.1f, -0.022f), 0.135f);
        add_capsule(c, m, &n, "Spine", v3(k * 0.08f, 1.1f, -0.035f), v3(k * 0.08f, 1.3f, -0.075f), 0.125f);
        add_capsule(c, m, &n, upper, hip, knee, 0.115f);
        add_capsule(c, m, &n, lower, knee, foot, 0.11f);
        add_capsule(c, m, &n, feet, foot, v_add(foot, v3(0, -0.04f, -0.03f)), 0.1f);
    }
}

void cape_reset(cape_t *c) { c->ready = 0; }

void cape_shift(cape_t *c, vec3_t d) {
    int k, i;
    for(k = 0; k < CAPE_COLS; k++) for(i = 0; i <= CAPE_ROWS; i++) {
        c->col[k].pos[i] = v_add(c->col[k].pos[i], d);
        c->col[k].prev[i] = v_add(c->col[k].prev[i], d);
    }
    c->last_root.p = v_add(c->last_root.p, d);
}

/* なめらかに変わる乱数 (-1〜1) */
static float dotgrad(int x, int y, float dx, float dy) {
    uint32_t h = (uint32_t)x * 374761393u + (uint32_t)y * 668265263u;
    const float *g;
    h = (h ^ (h >> 13)) * 1274126177u;
    g = grad[(h ^ (h >> 16)) % 628];
    return g[0] * dx + g[1] * dy;
}
static float noise(float x, float y) {  /* x, y は正の数 */
    int ix = (int)x, iy = (int)y;
    float u = x - ix, v = y - iy;
    float fu = u * u * u * (u * (u * 6 - 15) + 10), fv = v * v * v * (v * (v * 6 - 15) + 10);
    float a = dotgrad(ix, iy, u, v), b = dotgrad(ix + 1, iy, u - 1, v);
    float c = dotgrad(ix, iy + 1, u, v - 1), d = dotgrad(ix + 1, iy + 1, u - 1, v - 1);
    a += (b - a) * fu;
    c += (d - c) * fu;
    return f_clamp(1.4f * (a + (c - a) * fv), -1, 1);
}

/* 体の中に入った点を、背中側へ押し出す量 */
static vec3_t push_out(const cape_t *c, vec3_t p, vec3_t back) {
    float moved = 0;
    int i;
    for(i = 0; i < CAPE_CAPSULES; i++) {
        vec3_t a = c->cap[i].wa, ab = v_sub(c->cap[i].wb, a), q = v_mad(p, back, moved), d, lat;
        float l = v_dot(ab, ab), t = l > 1e-8f ? f_clamp(v_dot(v_sub(q, a), ab) / l, 0, 1) : 0;
        float r2 = c->cap[i].r * c->cap[i].r, b, h;
        d = v_sub(q, v_mad(a, ab, t));
        if(v_dot(d, d) >= r2)
            continue;
        b = v_dot(d, back);
        lat = v_mad(d, back, -b);
        h = r2 - v_dot(lat, lat);
        moved += (h > 0 ? sqrtf(h) : 0) - b;
    }
    return v_mul(back, moved);
}

static void collide(cape_t *c, vec3_t back, vec3_t origin) {
    int i, k;
    for(i = 1; i <= CAPE_ROWS; i++) for(k = 0; k < CAPE_COLS; k++) {
        vec3_t *p = c->col[k].pos, m;
        float f;
        p[i] = v_add(p[i], push_out(c, p[i], back));
        /* 点と点の間でも体に当てる */
        m = push_out(c, v_mul(v_add(p[i], p[i - 1]), 0.5f), back);
        if(i > 1) {
            p[i] = v_add(p[i], m);
            p[i - 1] = v_add(p[i - 1], m);
        }
        else p[1] = v_mad(p[1], m, 2);
        if(k + 1 < CAPE_COLS) {
            vec3_t *q = c->col[k + 1].pos;
            m = push_out(c, v_mul(v_add(p[i], q[i]), 0.5f), back);
            p[i] = v_add(p[i], m);
            q[i] = v_add(q[i], m);
        }
        f = -v_dot(v_sub(p[i], origin), back);  /* 体の前へは回り込ませない */
        if(f > 0)
            p[i] = v_mad(p[i], back, f);
    }
}

static void integrate(cape_t *c, vec3_t back) {
    const vec3_t up = { 0, 1, 0 };
    vec3_t side = v_cross(up, c->wind_dir);
    float tb = c->wind_turbulence;
    int k, i;

    for(k = 0; k < CAPE_COLS; k++) {
        vec3_t *p = c->col[k].pos;
        const vec3_t *l = c->col[k ? k - 1 : 0].pos, *r = c->col[k + 1 < CAPE_COLS ? k + 1 : k].pos;
        for(i = 1; i <= CAPE_ROWS; i++) {
            vec3_t vel = v_limit(v_mul(v_sub(p[i], c->col[k].prev[i]), 1 / STEP), c->max_speed);
            vec3_t wind = { 0, 0, 0 }, n, rel, acc;
            if(c->wind_speed > 0.01f) {
                float g1 = noise(c->time * 1.3f + k * 0.35f, 3.1f + i * 0.25f);
                float g2 = noise(c->time * 2.1f + k * 0.6f, 17.7f + i * 0.4f);
                wind = v_mul(c->wind_dir, 1 + tb * g1 * 1.2f);
                wind = v_mad(wind, side, tb * g2 * 0.5f);
                wind = v_mul(v_mad(wind, up, tb * g2 * 0.15f), c->wind_speed);
            }
            /* 布の面に正面から当たる空気ほど、強く押す */
            n = v_norm(v_cross(v_sub(r[i], l[i]), v_sub(p[i < CAPE_ROWS ? i + 1 : i], p[i - 1])));
            if(v_dot(n, n) < 0.5f) n = back;
            rel = v_sub(wind, vel);
            acc = v_mul(v_mad(v_mul(rel, 0.3f), n, 0.7f * v_dot(rel, n)), c->air_drag);
            acc.y -= 9.81f * c->gravity;
            vel = v_mad(v_mul(vel, 1 - c->damping * 0.12f), v_limit(acc, 60), STEP);
            c->col[k].prev[i] = p[i];
            p[i] = v_mad(p[i], vel, STEP);
        }
    }
}

static void keep_length(cape_t *c, int k) {
    vec3_t *p = c->col[k].pos;
    int i;
    for(i = 1; i <= CAPE_ROWS; i++)
        p[i] = v_mad(p[i - 1], v_norm(v_sub(p[i], p[i - 1])), c->col[k].len[i - 1]);
}

static void constrain(cape_t *c, vec3_t back, vec3_t origin) {
    vec3_t before[CAPE_COLS][CAPE_ROWS + 1];
    int k, i;

    /* 元の形へ戻ろうとする力。根元ほど強い */
    for(k = 0; k < CAPE_COLS; k++) {
        vec3_t *p = c->col[k].pos, *t = c->col[k].target;
        for(i = 1; i <= CAPE_ROWS; i++) {
            vec3_t want = v_add(p[i - 1], v_sub(t[i], t[i - 1]));
            p[i] = v_mad(p[i], v_sub(want, p[i]), c->stiffness * 0.06f * (1.6f - i / (float)CAPE_ROWS));
        }
    }
    /* 横の広がりを保つ */
    for(k = 0; k + 1 < CAPE_COLS; k++) for(i = 1; i <= CAPE_ROWS; i++) {
        vec3_t *a = &c->col[k].pos[i], *b = &c->col[k + 1].pos[i], d = v_sub(*b, *a);
        float l = v_len(d), w = c->across[k][i];
        if(l < 1e-5f) continue;
        d = v_mul(d, (l - f_clamp(l, w * 0.8f, w * 1.04f)) / l * 0.5f);
        *a = v_add(*a, d);
        *b = v_sub(*b, d);
    }
    /* 折れ曲がりすぎを防ぐ */
    for(k = 0; k < CAPE_COLS; k++) {
        vec3_t *p = c->col[k].pos, *t = c->col[k].target;
        mat_t carried = m_identity();
        for(i = 1; i <= CAPE_ROWS; i++) {
            vec3_t rest = v_norm(m_dir(&carried, v_sub(t[i], t[i - 1]))), d = v_norm(v_sub(p[i], p[i - 1]));
            float cs = v_dot(rest, d);
            int lim = i > 1;
            mat_t turn;
            if(v_dot(d, d) < 0.5f) d = rest;
            else if(cs < c->cos_bend[lim]) {    /* 上限の角度まで戻す */
                vec3_t across = v_norm(v_mad(d, rest, -cs));
                d = v_mad(v_mul(rest, c->cos_bend[lim]), across, c->sin_bend[lim]);
            }
            p[i] = v_mad(p[i - 1], d, c->col[k].len[i - 1]);
            turn = m_from_to(rest, d);
            carried = m_mul(&carried, &turn);
        }
        memcpy(before[k], p, sizeof(before[k]));
    }
    collide(c, back, origin);
    for(k = 0; k < CAPE_COLS; k++) {
        for(i = 1; i <= CAPE_ROWS; i++)         /* 体に押された分は勢いにしない */
            c->col[k].prev[i] = v_mad(c->col[k].prev[i], v_sub(c->col[k].pos[i], before[k][i]), 0.9f);
        keep_length(c, k);
    }
}

void cape_update(cape_t *c, float dt, mat_t *bones, const mat_t *root) {
    mat_t chest = m_mul(&bones[c->chest], root), inv, moved;
    vec3_t from[CAPE_COLS], back = v_mul(root->z, -1);
    int k, i, s, it, steps;

    /* 物理がないときの点の位置 */
    for(k = 0; k < CAPE_COLS; k++) {
        mat_t up = chest;
        for(i = 0; i < CAPE_ROWS; i++) {
            up = m_mul(&c->col[k].local[i], &up);
            c->col[k].target[i] = up.p;
        }
        c->col[k].target[CAPE_ROWS] = m_point(&up, c->col[k].child[CAPE_ROWS - 1]);
    }
    for(i = 0; i < CAPE_CAPSULES; i++) {
        mat_t m = m_mul(&bones[c->cap[i].bone], root);
        c->cap[i].wa = m_point(&m, c->cap[i].a);
        c->cap[i].wb = m_point(&m, c->cap[i].b);
    }
    for(i = 0; i < 2; i++) {
        float a = c->max_bend * (i ? 1.0f : 1.4f) * PI / 180;
        c->cos_bend[i] = cosf(a);
        c->sin_bend[i] = sinf(a);
    }

    if(!c->ready || v_len(v_sub(root->p, c->last_root.p)) > 2) {    /* 最初と、瞬間移動したとき */
        for(k = 0; k < CAPE_COLS; k++) {
            memcpy(c->col[k].pos, c->col[k].target, sizeof(c->col[k].pos));
            memcpy(c->col[k].prev, c->col[k].target, sizeof(c->col[k].prev));
            for(i = 0; i < CAPE_ROWS; i++)
                c->col[k].len[i] = v_len(v_sub(c->col[k].target[i + 1], c->col[k].target[i]));
        }
        for(k = 0; k + 1 < CAPE_COLS; k++) for(i = 0; i <= CAPE_ROWS; i++)
            c->across[k][i] = v_len(v_sub(c->col[k + 1].pos[i], c->col[k].pos[i]));
        c->last_root = *root;
        c->remain = 0;
        c->ready = 1;
    }

    /* move_response が 1 未満のときは、その分だけマントを体と一緒に運ぶ */
    inv = m_inverse(&c->last_root);
    moved = m_mul(&inv, root);
    for(k = 0; k < CAPE_COLS; k++) for(i = 1; i <= CAPE_ROWS; i++) {
        vec3_t *p = &c->col[k].pos[i];
        vec3_t d = v_mul(v_sub(m_point(&moved, *p), *p), 1 - c->move_response);
        *p = v_add(*p, d);
        c->col[k].prev[i] = v_add(c->col[k].prev[i], d);
    }
    c->last_root = *root;

    c->remain += dt < 0.1f ? dt : 0.1f;
    steps = (int)(c->remain / STEP);
    c->remain -= steps * STEP;
    for(k = 0; k < CAPE_COLS; k++)
        from[k] = c->col[k].pos[0];
    for(s = 1; s <= steps; s++) {
        for(k = 0; k < CAPE_COLS; k++)          /* 根元は体にくっついて動く */
            c->col[k].pos[0] = v_mad(from[k], v_sub(c->col[k].target[0], from[k]), s / (float)steps);
        c->time = fmodf(c->time + STEP, 3600);
        integrate(c, back);
        for(it = 0; it < ITERATIONS; it++)
            constrain(c, back, root->p);
    }

    /* 計算した点の位置に合わせて、ボーンを回す */
    inv = m_inverse(root);
    for(k = 0; k < CAPE_COLS; k++) {
        vec3_t shift = v_sub(c->col[k].target[0], c->col[k].pos[0]);
        mat_t up = chest;
        for(i = 0; i < CAPE_ROWS; i++) {
            mat_t b = m_mul(&c->col[k].local[i], &up), turn;
            vec3_t cur = v_norm(m_dir(&b, c->col[k].child[i]));
            vec3_t want = v_norm(v_sub(v_add(c->col[k].pos[i + 1], shift), b.p));
            turn = m_from_to(cur, want);
            b.x = m_dir(&turn, b.x);
            b.y = m_dir(&turn, b.y);
            b.z = m_dir(&turn, b.z);
            up = b;
            bones[c->col[k].bone[i]] = m_mul(&b, &inv);
        }
    }
}
