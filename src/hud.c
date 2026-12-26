/* hud.c - BIOS フォントを 512x128 のテクスチャに書き、2 枚の帯として貼る */
#include <dc/pvr.h>
#include <dc/biosfont.h>
#include <stdint.h>
#include "hud.h"

#define TEX_W 512
#define TEX_H 128
#define LINE_H 24

static uint16_t pixels[TEX_W * TEX_H] __attribute__((aligned(32)));
static pvr_ptr_t tex;
static pvr_poly_hdr_t hdr;

int hud_init(void) {
    pvr_poly_cxt_t cxt;

    tex = pvr_mem_malloc(sizeof(pixels));
    if(!tex) return -1;
    pvr_poly_cxt_txr(&cxt, PVR_LIST_TR_POLY, PVR_TXRFMT_ARGB4444 | PVR_TXRFMT_NONTWIDDLED,
                     TEX_W, TEX_H, tex, PVR_FILTER_NONE);
    pvr_poly_compile(&hdr, &cxt);
    bfont_set_encoding(BFONT_CODE_ISO8859_1);
    return 0;
}

void hud_text(int line, const char *s) {
    uint16_t *dst = pixels + line * LINE_H * TEX_W;
    int i;
    for(i = 0; i < LINE_H * TEX_W; i++) dst[i] = 0x7000;
    bfont_draw_str_ex(dst + 4, TEX_W, 0xffff, 0x7000, 16, true, s);
}

void hud_flush(void) { pvr_txr_load(pixels, tex, sizeof(pixels)); }

static void band(float y, float v0) {
    pvr_vertex_t v;
    int i;
    pvr_prim(&hdr, sizeof(hdr));
    v.argb = 0xffffffff;
    v.oargb = 0;
    v.z = 100;
    for(i = 0; i < 4; i++) {
        v.flags = i == 3 ? PVR_CMD_VERTEX_EOL : PVR_CMD_VERTEX;
        v.x = 64 + (i & 2) * (TEX_W / 2);
        v.y = y + (i & 1 ? 0 : LINE_H * 2);
        v.u = (i & 2) / 2;
        v.v = (v0 + v.y - y) / TEX_H;
        pvr_prim(&v, sizeof(v));
    }
}

void hud_draw(int help) {
    band(16, 0);
    if(help) band(480 - 16 - LINE_H * 2, LINE_H * 2);
}
