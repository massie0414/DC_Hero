/* render.h - カメラ・勇者・影・床の描画 */
#pragma once
#include "model.h"

#define SCREEN_W 640
#define SCREEN_H 480

typedef struct { float yaw, pitch, distance; } camera_t;

int render_init(const model_t *m);
/* bones: 勇者から見た各ボーン / yaw: 勇者の向き / scroll: 歩いた位置 */
void render_prepare(const camera_t *cam, const mat_t *bones, float yaw);
void render_opaque(void);
/* wind_level: 0 なら矢印を出さない */
void render_translucent(vec3_t scroll, vec3_t wind_dir, float wind_level);
