/* cape.h - 揺れもの (マント) の物理 */
#pragma once
#include "model.h"

#define CAPE_COLS 3                 /* 左・中央・右の 3 列 */
#define CAPE_ROWS 4                 /* 1 列にボーン 4 本 (点は根元を入れて 5 個) */
#define CAPE_CAPSULES 10

typedef struct {
    /* ---- 揺れ方 (好みで変えてよい。初期値は cape_init) ---- */
    float stiffness;                /* 元の形に戻ろうとする強さ。大きいほど硬い布 */
    float damping;                  /* 揺れの収まりやすさ */
    float gravity;                  /* 重力の強さ */
    float air_drag;                 /* 空気の抵抗。大きいほど移動や風でなびく */
    float move_response;            /* 移動・回転にどれだけ反応するか (0〜1) */
    float max_bend;                 /* 1 か所で曲がれる角度の上限 (度) */
    float max_speed;                /* 速さの上限 (m/秒) */
    float wind_turbulence;          /* 風の強弱のばらつき */
    /* ---- 風 ---- */
    vec3_t wind_dir;                /* 風が吹いていく向き (長さ 1) */
    float wind_speed;               /* m/秒 */

    /* ---- 内部 ---- */
    struct {
        int bone[CAPE_ROWS];
        mat_t local[CAPE_ROWS];     /* 親から見た元の姿勢 */
        vec3_t child[CAPE_ROWS];    /* ボーンから見た次の点 */
        float len[CAPE_ROWS];
        vec3_t pos[CAPE_ROWS + 1], prev[CAPE_ROWS + 1], target[CAPE_ROWS + 1];
    } col[CAPE_COLS];
    struct { int bone; vec3_t a, b; float r; vec3_t wa, wb; } cap[CAPE_CAPSULES];
    float across[CAPE_COLS][CAPE_ROWS + 1];
    float cos_bend[2], sin_bend[2];
    float remain, time;
    int chest, ready;
    mat_t last_root;
} cape_t;

void cape_init(cape_t *c, const model_t *m);
void cape_reset(cape_t *c);         /* 次の計算で元の形に戻す */
/* bones: 勇者から見た各ボーンの行列 (マントの分を書き換える) / root: 勇者の位置と向き */
void cape_update(cape_t *c, float dt, mat_t *bones, const mat_t *root);
/* 位置の数字が大きくなりすぎないように、全体をずらす */
void cape_shift(cape_t *c, vec3_t d);
