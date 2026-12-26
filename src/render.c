/*
 * render.c - 描画
 *
 * SH4 で「位置」ごとに変形・ライティング・投影を 1 回だけ計算し、
 * その結果を並べてストリップで PowerVR2 へ送る。
 */
#include <kos/fs.h>
#include <dc/pvr.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "render.h"

#define NEAR_W 0.1f
#define FOCAL 761.2f                /* 縦の画角 35 度 */
#define FLOOR_R 7                   /* 床の広さ (m)。遠くは背景に溶ける */

typedef struct { float x, y, z; uint32_t argb, oargb; float sx, sy; } screen_t;     /* sx, sy: 影の位置 */

static const model_t *model;
static screen_t *scr;
static float *shadow_z;
static pvr_ptr_t texture;
static pvr_poly_hdr_t hdr_hero, hdr_flat, hdr_blend;
static struct { vec3_t eye, right, up, fwd; } view;
static vec3_t light, fill;         /* 主な光と、背中側を照らす弱い光 */

static const float bg[3] = { 149, 155, 164 }, floor_c[3] = { 149, 153, 160 };

static uint32_t rgb(float a, float r, float g, float b) {
    return ((uint32_t)a << 24) | ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b;
}
static float smooth(float a, float b, float x) {
    x = f_clamp((x - a) / (b - a), 0, 1);
    return x * x * (3 - 2 * x);
}

static int load_texture(const char *path) {
    void *data = NULL;
    ssize_t size = fs_load(path, &data);
    pvr_poly_cxt_t cxt;
    int edge;

    if(size <= 32 || memcmp(data, "DcTx", 4)) return -1;
    size -= 32;                     /* 先頭 32 バイトは pvrtex の DT ヘッダー */
    texture = pvr_mem_malloc(size);
    if(!texture) return -1;
    pvr_txr_load((uint8_t *)data + 32, texture, size);
    edge = size > 256 * 1024 ? 1024 : size > 64 * 1024 ? 512 : 256;
    free(data);

    pvr_poly_cxt_txr(&cxt, PVR_LIST_OP_POLY, PVR_TXRFMT_RGB565 | PVR_TXRFMT_TWIDDLED | PVR_TXRFMT_VQ_ENABLE,
                     edge, edge, texture, PVR_FILTER_BILINEAR);
    cxt.txr.mipmap = PVR_MIPMAP_ENABLE;
    cxt.txr.env = PVR_TXRENV_MODULATE;
    cxt.gen.specular = PVR_SPECULAR_ENABLE;     /* オフセットカラーを金属のつやに使う */
    cxt.gen.culling = PVR_CULLING_CW;
    pvr_poly_compile(&hdr_hero, &cxt);
    return 0;
}

int render_init(const model_t *m) {
    pvr_poly_cxt_t cxt;

    model = m;
    scr = malloc(m->npos * sizeof(*scr));
    shadow_z = malloc(m->npos * sizeof(*shadow_z));
    if(!scr || !shadow_z || load_texture("/rd/hero.dt") < 0)
        return -1;
    pvr_poly_cxt_col(&cxt, PVR_LIST_OP_POLY);
    cxt.gen.culling = PVR_CULLING_NONE;
    pvr_poly_compile(&hdr_flat, &cxt);
    pvr_poly_cxt_col(&cxt, PVR_LIST_TR_POLY);
    cxt.gen.culling = PVR_CULLING_NONE;
    pvr_poly_compile(&hdr_blend, &cxt);
    pvr_set_bg_color(bg[0] / 255, bg[1] / 255, bg[2] / 255);
    light = v_norm(v3(-0.45f, 1.0f, 0.85f));
    fill = v_norm(v3(0.8f, 0.35f, -0.75f));
    return 0;
}

static float project(vec3_t p, float *x, float *y) {    /* 戻り値: カメラからの奥行き */
    vec3_t d = v_sub(p, view.eye);
    float w = v_dot(d, view.fwd), k = FOCAL / (w > NEAR_W ? w : NEAR_W);
    *x = SCREEN_W / 2 + v_dot(d, view.right) * k;
    *y = SCREEN_H / 2 - v_dot(d, view.up) * k;
    return w;
}

/* 金属への映り込みの代わり。上は明るい空、下は暗い床 */
static float sky(vec3_t r) {
    float s = r.y < 0 ? 0.42f + 0.10f * r.y : 0.45f + 0.35f * r.y;
    float box = r.x * light.x + r.y * light.y + r.z * light.z;
    return box > 0.6f ? s + (box - 0.6f) * 1.1f : s;
}

static void shade(const model_pos_t *in, vec3_t p, vec3_t n, screen_t *out) {
    const float k = 1.0f / 255;
    vec3_t v = v_norm(v_sub(view.eye, p)), h = v_norm(v_add(v, light)), r;
    float nl = v_dot(n, light), nf = v_dot(n, fill), nh = v_dot(n, h), nv = v_dot(n, v), metal = in->metal * k, dif, amb, m, s;
    float cr, cg, cb;

    dif = nl > 0 ? nl * 0.62f : 0;
    if(nf > 0) dif += nf * 0.42f;
    amb = 0.40f + 0.12f * n.y;
    r = v_mad(v_mul(v, -1), n, 2 * nv);
    m = sky(r) * metal * 1.15f;
    dif *= 1 - metal * 0.6f;
    amb *= 1 - metal * 0.7f;
    cr = f_clamp((amb * 0.96f + dif * 1.04f + m) * 255, 0, 255);
    cg = f_clamp((amb * 0.99f + dif + m) * 255, 0, 255);
    cb = f_clamp((amb * 1.05f + dif * 0.94f + m) * 255, 0, 255);
    out->argb = rgb(255, cr, cg, cb);

    s = 0;
    if(nh > 0 && nl > 0) {          /* 鏡面反射。2 乗を重ねて pow の代わりにする */
        s = nh * nh; s *= s; s *= s; s *= s;
        s *= (0.10f + 0.5f * metal) * in->gloss;
    }
    out->oargb = rgb(255, s, s, s * 0.95f);
}

void render_prepare(const camera_t *cam, const mat_t *bones, float yaw) {
    mat_t skin[MAX_BONES], root = m_yaw(yaw, v3(0, 0, 0));
    /* 近づくほど顔のあたりを見る */
    vec3_t target = v3(0, 0.92f + 0.62f * smooth(3.4f, 1.3f, cam->distance), 0);
    float cp = cosf(cam->pitch);
    int i, k;

    view.fwd = v3(-sinf(cam->yaw) * cp, -sinf(cam->pitch), -cosf(cam->yaw) * cp);
    view.eye = v_mad(target, view.fwd, -cam->distance);
    view.right = v_norm(v_cross(view.fwd, v3(0, 1, 0)));
    view.up = v_cross(view.right, view.fwd);

    for(i = 0; i < model->nbone; i++) {
        mat_t m = m_mul(&model->bone[i].inverse_bind, &bones[i]);
        skin[i] = m_mul(&m, &root);
    }

    for(i = 0; i < model->npos; i++) {
        const model_pos_t *in = &model->pos[i];
        vec3_t p, n;
        float w;

        __builtin_prefetch(in + 2);
        if(in->weight[0] == 255) {
            p = m_point(&skin[in->bone[0]], in->pos);
            n = m_dir(&skin[in->bone[0]], in->normal);
        }
        else {                      /* 最大 3 本のボーンの動きを、重みに合わせて混ぜる */
            p = n = v3(0, 0, 0);
            for(k = 0; k < 3 && in->weight[k]; k++) {
                float t = in->weight[k] * (1.0f / 255);
                p = v_mad(p, m_point(&skin[in->bone[k]], in->pos), t);
                n = v_mad(n, m_dir(&skin[in->bone[k]], in->normal), t);
            }
            n = v_norm(n);
        }
        w = project(p, &scr[i].x, &scr[i].y);
        scr[i].z = 1.0f / (w > NEAR_W ? w : NEAR_W);
        shade(in, p, n, &scr[i]);
        /* 影: 光の向きに沿って床 (y = 0) へ落とす */
        w = project(v_mad(p, light, -p.y / light.y), &scr[i].sx, &scr[i].sy);
        shadow_z[i] = 1.0005f / (w > NEAR_W ? w : NEAR_W);
    }
}

static inline void vertex(int last, float x, float y, float z, uint32_t argb) {
    pvr_vertex_t *v = pvr_dr_target();
    v->flags = last ? PVR_CMD_VERTEX_EOL : PVR_CMD_VERTEX;
    v->x = x; v->y = y; v->z = z;
    v->u = v->v = 0;
    v->argb = argb;
    v->oargb = 0;
    pvr_dr_commit(v);
}
static void header(const pvr_poly_hdr_t *h) {
    pvr_poly_hdr_t *d = pvr_dr_target();
    *d = *h;
    pvr_dr_commit(d);
}

static void draw_floor(void) {
    static struct { float x, y, z; uint32_t c; } g[FLOOR_R * 2 + 1][FLOOR_R * 2 + 1];
    int i, j, k;

    for(j = 0; j <= FLOOR_R * 2; j++) for(i = 0; i <= FLOOR_R * 2; i++) {
        float x = i - FLOOR_R, z = j - FLOOR_R, t = smooth(2, FLOOR_R, sqrtf(x * x + z * z)), w;
        w = project(v3(x, 0, z), &g[j][i].x, &g[j][i].y);
        g[j][i].z = w > NEAR_W ? 1.0f / w : 0;
        g[j][i].c = rgb(255, floor_c[0] + (bg[0] - floor_c[0]) * t, floor_c[1] + (bg[1] - floor_c[1]) * t,
                        floor_c[2] + (bg[2] - floor_c[2]) * t);
    }
    for(j = 0; j < FLOOR_R * 2; j++) for(i = 0; i < FLOOR_R * 2; i++) {
        if(!g[j][i].z || !g[j][i + 1].z || !g[j + 1][i].z || !g[j + 1][i + 1].z)
            continue;               /* カメラより後ろのマスは画面に入らない */
        for(k = 0; k < 4; k++) {
            int y = j + (k & 1), x = i + (k >> 1);
            vertex(k == 3, g[y][x].x, g[y][x].y, g[y][x].z, g[y][x].c);
        }
    }
}

void render_opaque(void) {
    const uint32_t dark = rgb(255, floor_c[0] * 0.68f, floor_c[1] * 0.68f, floor_c[2] * 0.70f);
    int i;

    header(&hdr_flat);
    draw_floor();
    for(i = 0; i < model->nstrip; i++) {
        const model_vert_t *w = &model->vert[model->strip[i] & ~STRIP_END];
        vertex(model->strip[i] & STRIP_END, scr[w->pos].sx, scr[w->pos].sy, shadow_z[w->pos], dark);
    }

    header(&hdr_hero);
    for(i = 0; i < model->nstrip; i++) {
        const model_vert_t *w = &model->vert[model->strip[i] & ~STRIP_END];
        const screen_t *s = &scr[w->pos];
        pvr_vertex_t *v = pvr_dr_target();
        v->flags = (model->strip[i] & STRIP_END) ? PVR_CMD_VERTEX_EOL : PVR_CMD_VERTEX;
        v->x = s->x; v->y = s->y; v->z = s->z;
        v->u = w->u; v->v = w->v;
        v->argb = s->argb;
        v->oargb = s->oargb;
        pvr_dr_commit(v);
    }
}

/* 床の上の線を 1 区間ずつ描く。遠くでも 1 ドットより細くならないようにする (途切れて見えるため) */
static void draw_line(vec3_t p, vec3_t dir, vec3_t side) {
    float x[4] = { 0 }, y[4] = { 0 }, z[2] = { 0 }, a[2] = { 0 };
    int i, k, ok = 0;

    for(i = 0; i <= FLOOR_R * 2; i++, p = v_add(p, dir)) {
        float dist, r = p.x * p.x + p.z * p.z, dx, dy, l;
        if(r > 45) { ok = 0; continue; }    /* 遠くは背景に溶けて見えない */
        dist = v_dot(v_sub(p, view.eye), view.fwd);
        x[0] = x[2]; y[0] = y[2]; x[1] = x[3]; y[1] = y[3]; z[0] = z[1]; a[0] = a[1];
        project(v_mad(p, side, 0.005f), &x[2], &y[2]);
        project(v_mad(p, side, -0.005f), &x[3], &y[3]);
        dx = x[3] - x[2]; dy = y[3] - y[2]; l = sqrtf(dx * dx + dy * dy);
        if(l < 1.5f && l > 1e-3f) {
            l = (1.5f / l - 1) * 0.5f;
            x[2] -= dx * l; y[2] -= dy * l; x[3] += dx * l; y[3] += dy * l;
        }
        z[1] = 1.001f / dist;
        a[1] = 90 * (1 - smooth(1.5f, 6.5f, sqrtf(r)));
        if(dist < NEAR_W) { ok = 0; continue; }
        if(ok && a[0] + a[1] >= 1)
            for(k = 0; k < 4; k++)
                vertex(k == 3, x[k], y[k], z[k >> 1], rgb(a[k >> 1], 60, 64, 72));
        ok = 1;
    }
}

static void draw_arrow(vec3_t dir, float level) {
    /* いつも画面の左側、勇者の横に出す */
    vec3_t f = v_norm(v3(view.fwd.x, 0, view.fwd.z)), side = v3(-dir.z, 0, dir.x);
    vec3_t c = v_mul(v3(f.z, 0, -f.x), 0.95f);
    float len = 0.18f + 0.22f * level, x, y, w;
    const float pt[7][2] = { { -1, 0.035f }, { -1, -0.035f }, { 1, 0.035f }, { 1, -0.035f }, { 1, 0.12f }, { 1, -0.12f }, { 0, 0 } };
    int i;

    for(i = 0; i < 7; i++) {
        float along = i == 6 ? len + 0.2f : pt[i][0] * len;
        w = project(v_mad(v_mad(c, dir, along), side, pt[i][1]), &x, &y);
        vertex(i == 3 || i == 6, x, y, 1.002f / w, rgb(200, 236, 242, 255));
    }
}

void render_translucent(vec3_t scroll, vec3_t wind_dir, float wind_level) {
    float fx = scroll.x * 2 - floorf(scroll.x * 2), fz = scroll.z * 2 - floorf(scroll.z * 2);
    int i;

    header(&hdr_blend);
    for(i = -FLOOR_R * 2 + 1; i < FLOOR_R * 2; i++) {       /* 50cm ごとの線 */
        draw_line(v3((i - fx) * 0.5f, 0, -FLOOR_R), v3(0, 0, 1), v3(1, 0, 0));
        draw_line(v3(-FLOOR_R, 0, (i - fz) * 0.5f), v3(1, 0, 0), v3(0, 0, 1));
    }
    if(wind_level > 0.01f)
        draw_arrow(wind_dir, wind_level);
}
