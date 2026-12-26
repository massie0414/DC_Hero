/* model.h - 勇者のデータ (romdisk/hero.mdl) と、動きの再生 */
#pragma once
#include <stdint.h>
#include "vec.h"

#define MAX_BONES 40
#define MAX_CLIPS 3
#define STRIP_END 0x8000

typedef struct {            /* 位置ごとのデータ。ボーンの変形と光の計算はここだけで済ませる */
    vec3_t pos, normal;
    uint8_t bone[4], weight[4];     /* weight は合計 255。使うのは 3 本まで */
    uint8_t metal, gloss, pad[2];
} model_pos_t;

typedef struct {            /* 描くときの頂点 = 位置の番号 + UV */
    uint16_t pos, pad;
    float u, v;
} model_vert_t;

typedef struct {
    char name[16];
    int32_t parent;         /* 親は必ず自分より前にある */
    vec3_t offset;          /* 親から見た位置 */
    mat_t inverse_bind;
} model_bone_t;

typedef struct { int16_t q[4]; } model_rot_t;

typedef struct {
    const char *name;
    int frames;             /* 24fps */
    const uint8_t *data;    /* 1 コマ = 腰の位置 + 全ボーンの回転 */
} model_clip_t;

typedef struct {
    int npos, nvert, nstrip, ntri, nbone, nclip, source_tri;
    const model_bone_t *bone;
    const model_pos_t *pos;
    const model_vert_t *vert;
    const uint16_t *strip;  /* 頂点の番号。STRIP_END が付いたものが帯の最後 */
    model_clip_t clip[MAX_CLIPS];
} model_t;

typedef enum { ANIM_IDLE, ANIM_WAVE, ANIM_WALK } anim_id_t;     /* convert.py の CLIPS と同じ順 */

typedef struct { vec3_t hip; quat_t rot[MAX_BONES]; float walk; } pose_t;

typedef struct {
    const model_t *model;
    anim_id_t clip;
    float time, fade;
    pose_t from, current;
} animator_t;

int model_load(model_t *m, const char *path);
int model_find_bone(const model_t *m, const char *name);

void anim_init(animator_t *a, const model_t *m);
void anim_play(animator_t *a, anim_id_t clip);
void anim_update(animator_t *a, float dt);
/* 勇者から見た各ボーンの行列 */
void anim_bones(const animator_t *a, mat_t *bones);
