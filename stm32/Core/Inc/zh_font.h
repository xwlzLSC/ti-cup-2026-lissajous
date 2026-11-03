#ifndef ZH_FONT_H
#define ZH_FONT_H

#include "main.h"

#define ZH_FONT_WIDTH  16U
#define ZH_FONT_HEIGHT 16U
#define ZH_FONT_BYTES  32U
#define ZH_FONT_COUNT  137U

extern const uint16_t zhFontCodepoints[ZH_FONT_COUNT];
extern const uint8_t zhFontBitmaps[ZH_FONT_COUNT][ZH_FONT_BYTES];

/* 按 Unicode 码点查找字模索引,未收录返回 -1。 */
int ZhFont_Find(uint16_t codepoint);

#endif
