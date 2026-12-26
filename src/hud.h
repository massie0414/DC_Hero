/* hud.h - 文字表示 (BIOS フォント) */
#pragma once
int hud_init(void);
void hud_text(int line, const char *s);     /* 0, 1: 上の状態表示 / 2, 3: 下の説明 */
void hud_flush(void);
void hud_draw(int help);                    /* 半透明リストの最後に呼ぶ */
