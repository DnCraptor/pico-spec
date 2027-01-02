#pragma once
#include <stdint.h>

// 254x156 keyboard help bitmap, colours 0-7 (0 = skip), packed: tools/kbd_img_pack.py.
#define KBD_IMG_W 254
#define KBD_IMG_H 156
extern const uint8_t kbd_img[];
