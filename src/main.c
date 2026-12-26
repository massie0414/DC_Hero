/*
 * main.c - ドリームキャスト 揺れもの (マント) サンプル
 *
 * 起動すると自動デモ。何か操作すると手動に切り替わる。
 *   左 / 右 : 勇者の向き      下 : 一気に振り向く      上 : 歩く / 止まる
 *   A : 手を振る   B : マントの物理 ON / OFF   X : 風の強さ   Y : 風の向き
 *   アナログ : カメラを回す   L / R : 引く / 寄る       START : 終了
 */
#include <kos.h>
#include <dc/maple.h>
#include <dc/maple/controller.h>
#include <dc/pvr.h>
#include <stdio.h>
#include <stdlib.h>
#include "cape.h"
#include "hud.h"
#include "model.h"
#include "render.h"

KOS_INIT_FLAGS(INIT_DEFAULT);        /* romdisk/ は Makefile が組み込み、/rd にマウントされる */

static pvr_init_params_t pvr_params = {
    /* 不透明, 不透明MOD, 半透明, 半透明MOD, パンチスルー */
    { PVR_BINSIZE_32, PVR_BINSIZE_0, PVR_BINSIZE_16, PVR_BINSIZE_0, PVR_BINSIZE_0 },
    768 * 1024,     /* 頂点バッファ */
    0,              /* 頂点 DMA は使わない */
    0,              /* FSAA は使わない */
    1,              /* 半透明の自動ソートを切り、送った順に重ねる */
    3,              /* OPB の予備 */
    0,
};

static const float wind_speeds[] = { 0, 5, 11, 20 };
static const char *const wind_names[] = { "OFF", "LOW", "MID", "HIGH" };

static model_t model;
static animator_t anim;
static cape_t cape;
static mat_t bones[MAX_BONES];
static camera_t cam = { 2.45f, 0.12f, 4.1f };

static float yaw, target_yaw, turn, wind_angle = PI;    /* 風は最初、正面から吹く */
static vec3_t position;
static int wind, physics = 1, demo = 1;

static float approach(float x, float to, float step) { return x + f_clamp(to - x, -step, step); }

static void set_physics(int on) {
    physics = on;
    cape_reset(&cape);
}

static void update_hero(float dt) {
    mat_t root;
    float go;

    anim_update(&anim, dt);
    anim_bones(&anim, bones);

    if(turn != 0) target_yaw = yaw += turn * 4.2f * dt; /* 押している間は回り続ける */
    else yaw = approach(yaw, target_yaw, 9.4f * dt);    /* 振り向きは一気に */
    if(fabsf(yaw) > 100) {
        float k = floorf(yaw / (2 * PI)) * 2 * PI;
        yaw -= k;
        target_yaw -= k;
    }
    go = 1.1f * anim.current.walk * dt;
    position.x += sinf(yaw) * go;
    position.z += cosf(yaw) * go;
    if(fabsf(position.x) > 100 || fabsf(position.z) > 100) {    /* 床の模様は 50cm ごとなので、ずらしても見た目は同じ */
        vec3_t to = v3(fmodf(position.x, 0.5f), 0, fmodf(position.z, 0.5f));
        cape_shift(&cape, v_sub(to, position));
        position = to;
    }

    cape.wind_dir = v3(sinf(wind_angle), 0, cosf(wind_angle));
    cape.wind_speed = approach(cape.wind_speed, wind_speeds[wind], 14 * dt);    /* 風は少しずつ変わる */
    root = m_yaw(yaw, position);
    if(physics)
        cape_update(&cape, dt, bones, &root);
}

/* 自動デモ。マントの反応がわかる順に見せる */
static void update_demo(float dt) {
    static const struct { float at; int event; } script[] = {
        { 3, 1 }, { 8, 2 }, { 11, 3 }, { 14, 3 }, { 17, 4 }, { 19, 5 }, { 22, 6 }, { 25, 6 }, { 28, 7 }, { 33, 8 }, { 36, 0 }
    };
    static float time;
    static unsigned int next;

    cam.yaw += 0.22f * dt;
    time += dt;
    if(time < script[next].at) return;
    switch(script[next].event) {
        case 0: time = 0; wind_angle = PI; break;
        case 1: wind = 2; break;
        case 2: wind = 0; anim_play(&anim, ANIM_WALK); break;
        case 3: target_yaw += PI; break;
        case 4: anim_play(&anim, ANIM_IDLE); break;
        case 5: wind = 3; anim_play(&anim, ANIM_WAVE); break;
        case 6: wind_angle += PI / 4; break;
        case 7: wind = 1; set_physics(0); break;        /* 見比べ用 */
        case 8: wind = 0; set_physics(1); break;
    }
    next = (next + 1) % (sizeof(script) / sizeof(script[0]));
}

/* 終了なら 0 を返す */
static int handle_input(float dt) {
    static uint32_t prev;
    maple_device_t *dev = maple_enum_type(0, MAPLE_FUNC_CONTROLLER);
    cont_state_t *st = dev ? (cont_state_t *)maple_dev_status(dev) : NULL;
    uint32_t hit;
    int sx, sy;

    turn = 0;
    if(!st) return 1;
    hit = st->buttons & ~prev;
    prev = st->buttons;
    sx = abs(st->joyx) > 16 ? st->joyx : 0;
    sy = abs(st->joyy) > 16 ? st->joyy : 0;

    if(hit & CONT_START) return 0;
    if(demo && (hit || sx || sy || st->ltrig > 16 || st->rtrig > 16)) {
        demo = 0;
        if(!physics) set_physics(1);
    }
    if(demo) return 1;

    if(st->buttons & CONT_DPAD_LEFT) turn = -1;
    if(st->buttons & CONT_DPAD_RIGHT) turn = 1;
    if(hit & CONT_DPAD_DOWN) target_yaw += PI;
    if(hit & CONT_DPAD_UP) anim_play(&anim, anim.clip == ANIM_WALK ? ANIM_IDLE : ANIM_WALK);
    if(hit & CONT_A) anim_play(&anim, ANIM_WAVE);
    if(hit & CONT_B) set_physics(!physics);
    if(hit & CONT_X) wind = (wind + 1) % 4;
    if(hit & CONT_Y) wind_angle = fmodf(wind_angle + PI / 4, 2 * PI);

    cam.yaw = fmodf(cam.yaw - sx * dt * 0.018f, 2 * PI);
    cam.pitch = f_clamp(cam.pitch + sy * dt * 0.010f, 0.02f, 1.2f);
    cam.distance = f_clamp(cam.distance + (st->ltrig - st->rtrig) * dt * 0.010f, 1.3f, 5.5f);
    return 1;
}

static void update_hud(float fps, float cpu_ms) {
    static const char *const names[] = { "IDLE", "WAVE", "WALK" };
    char s[64];

    snprintf(s, sizeof(s), "%s  WIND:%s  CAPE PHYSICS:%s", names[anim.clip], wind_names[wind], physics ? "ON" : "OFF");
    hud_text(0, s);
    snprintf(s, sizeof(s), "%d POLY  %dFPS  CPU %d.%dMS %s", model.ntri, (int)(fps + 0.5f),
             (int)cpu_ms, (int)(cpu_ms * 10) % 10, demo ? "DEMO" : "");
    hud_text(1, s);
    hud_flush();
}

int main(int argc, char **argv) {
    uint64_t last, stat_start, cpu = 0, cape_us = 0;
    int frames = 0;

    (void)argc;
    (void)argv;
    if(pvr_init(&pvr_params) < 0) return 1;
    if(model_load(&model, "/rd/hero.mdl") < 0 || render_init(&model) < 0 || hud_init() < 0) {
        printf("initialization failed\n");
        return 1;
    }
    printf("hero: %d polygons (original %d), %d positions, free VRAM %lu\n", model.ntri, model.source_tri,
           model.npos, (unsigned long)pvr_mem_available());
    anim_init(&anim, &model);
    cape_init(&cape, &model);
    hud_text(2, "A:WAVE B:PHYSICS X:WIND Y:DIRECTION");
    hud_text(3, "UP:WALK LEFT/RIGHT/DOWN:TURN STICK/L/R:CAM");
    update_hud(0, 0);

    last = stat_start = timer_us_gettime64();
    for(;;) {
        uint64_t now, t0;
        float dt;

        pvr_wait_ready();
        now = t0 = timer_us_gettime64();
        dt = f_clamp((now - last) * 1e-6f, 0, 0.1f);
        last = now;

        if(!handle_input(dt)) break;
        if(demo) update_demo(dt);
        update_hero(dt);
        cape_us += timer_us_gettime64() - t0;
        render_prepare(&cam, bones, yaw);

        pvr_scene_begin();
        pvr_list_begin(PVR_LIST_OP_POLY);
        render_opaque();
        pvr_list_finish();
        pvr_list_begin(PVR_LIST_TR_POLY);
        render_translucent(position, cape.wind_dir, cape.wind_speed / wind_speeds[3]);
        hud_draw(!demo && cam.distance > 2);
        pvr_list_finish();
        pvr_scene_finish();
        cpu += timer_us_gettime64() - t0;

        frames++;
        if(now - stat_start >= 500000) {
            update_hud(frames * 1e6f / (now - stat_start), cpu * 0.001f / frames);
            printf("fps %.1f  cpu %.2f ms (animation + cape %.2f ms)\n", (double)(frames * 1e6f / (now - stat_start)),
                   (double)(cpu * 0.001f / frames), (double)(cape_us * 0.001f / frames));
            frames = 0;
            cpu = cape_us = 0;
            stat_start = now;
        }
    }
    pvr_shutdown();
    return 0;
}
