/* model.c - モデルの読み込みと、動きの再生 (DX12 版 Animation.h に対応) */
#include <kos/fs.h>
#include <stdio.h>
#include <string.h>
#include "model.h"

#define CLIP_FPS 24.0f
#define FADE_SECONDS 0.25f

typedef struct { char magic[4]; int32_t npos, nvert, nstrip, ntri, nbone, nclip, source_tri; } header_t;

_Static_assert(sizeof(model_pos_t) == 36 && sizeof(model_vert_t) == 12 && sizeof(model_bone_t) == 80,
               "convert.py / reduce.c の書き出しと同じ並びにする");

static size_t frame_size(const model_t *m) { return sizeof(vec3_t) + m->nbone * sizeof(model_rot_t); }

int model_load(model_t *m, const char *path) {
    void *data = NULL;
    ssize_t size = fs_load(path, &data);    /* 最後まで使うので解放しない */
    const uint8_t *p = data;
    header_t h;
    int i;

    if(size < (ssize_t)sizeof(h))
        return -1;
    memcpy(&h, p, sizeof(h));
    p += sizeof(h);
    if(memcmp(h.magic, "HERO", 4) || h.nbone > MAX_BONES || h.nclip != MAX_CLIPS)
        return -1;
    m->npos = h.npos; m->nvert = h.nvert; m->nstrip = h.nstrip; m->ntri = h.ntri;
    m->nbone = h.nbone; m->nclip = h.nclip; m->source_tri = h.source_tri;

    m->bone = (const model_bone_t *)p;
    p += h.nbone * sizeof(model_bone_t);
    for(i = 0; i < h.nclip; i++) {
        m->clip[i].name = (const char *)p;
        memcpy(&m->clip[i].frames, p + 16, 4);
        m->clip[i].data = p + 20;
        p += 20 + m->clip[i].frames * frame_size(m);
    }
    m->pos = (const model_pos_t *)p;
    p += h.npos * sizeof(model_pos_t);
    m->vert = (const model_vert_t *)p;
    p += h.nvert * sizeof(model_vert_t);
    m->strip = (const uint16_t *)p;
    p += h.nstrip * sizeof(uint16_t);
    return p == (const uint8_t *)data + size ? 0 : -1;
}

int model_find_bone(const model_t *m, const char *name) {
    int i;
    for(i = 0; i < m->nbone; i++)
        if(!strncmp(m->bone[i].name, name, sizeof(m->bone[i].name)))
            return i;
    printf("bone not found: %s\n", name);
    return 0;
}

/* 2 つの向きの間をとる。コマの間隔が細かいので nlerp で足りる */
static quat_t q_mix(quat_t a, quat_t b, float t) {
    float s = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w < 0 ? -t : t, u = 1 - t, k;
    quat_t r = { a.x * u + b.x * s, a.y * u + b.y * s, a.z * u + b.z * s, a.w * u + b.w * s };
    k = 1.0f / sqrtf(r.x * r.x + r.y * r.y + r.z * r.z + r.w * r.w);
    r.x *= k; r.y *= k; r.z *= k; r.w *= k;
    return r;
}

static quat_t unpack(const model_rot_t *r) {
    const float k = 1.0f / 32767.0f;
    quat_t q = { r->q[0] * k, r->q[1] * k, r->q[2] * k, r->q[3] * k };
    return q;
}

static float clip_length(const animator_t *a, anim_id_t c) { return (a->model->clip[c].frames - 1) / CLIP_FPS; }

/* ある時刻の姿勢を、前後のコマの間をとって求める */
static void sample(const animator_t *a, pose_t *out) {
    const model_t *m = a->model;
    const model_clip_t *c = &m->clip[a->clip];
    float f = a->time * CLIP_FPS, t;
    int i = (int)f, b;
    const uint8_t *f0, *f1;

    if(i > c->frames - 2) i = c->frames - 2;
    t = f - i;
    f0 = c->data + i * frame_size(m);
    f1 = f0 + frame_size(m);
    out->hip = v_add(v_mul(*(const vec3_t *)f0, 1 - t), v_mul(*(const vec3_t *)f1, t));
    for(b = 0; b < m->nbone; b++)
        out->rot[b] = q_mix(unpack((const model_rot_t *)(f0 + sizeof(vec3_t)) + b),
                            unpack((const model_rot_t *)(f1 + sizeof(vec3_t)) + b), t);
    out->walk = a->clip == ANIM_WALK ? 1.0f : 0.0f;
}

void anim_init(animator_t *a, const model_t *m) {
    a->model = m;
    a->clip = ANIM_IDLE;
    a->time = 0;
    a->fade = 1;
    sample(a, &a->current);
}

void anim_play(animator_t *a, anim_id_t clip) {
    if(clip == a->clip && clip != ANIM_WAVE)    /* 手を振るだけは、途中でもやり直せる */
        return;
    a->from = a->current;
    a->clip = clip;
    a->time = a->fade = 0;
}

void anim_update(animator_t *a, float dt) {
    int b;

    a->time += dt;
    if(a->clip == ANIM_WAVE && a->time >= clip_length(a, ANIM_WAVE) - FADE_SECONDS)
        anim_play(a, ANIM_IDLE);                /* 1 回振ったら待機へ戻る */
    a->time = fmodf(a->time, clip_length(a, a->clip));
    a->fade += dt / FADE_SECONDS;
    sample(a, &a->current);
    if(a->fade < 1) {
        float u = a->fade * a->fade * (3 - 2 * a->fade);
        a->current.hip = v_add(v_mul(a->from.hip, 1 - u), v_mul(a->current.hip, u));
        for(b = 0; b < a->model->nbone; b++)
            a->current.rot[b] = q_mix(a->from.rot[b], a->current.rot[b], u);
        a->current.walk = a->from.walk + (a->current.walk - a->from.walk) * u;
    }
    else a->fade = 1;
}

void anim_bones(const animator_t *a, mat_t *bones) {
    const model_t *m = a->model;
    int i;

    for(i = 0; i < m->nbone; i++) {
        mat_t l = m_quat(a->current.rot[i], i ? m->bone[i].offset : a->current.hip);
        bones[i] = m->bone[i].parent < 0 ? l : m_mul(&l, &bones[m->bone[i].parent]);
    }
}
