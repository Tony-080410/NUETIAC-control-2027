#ifndef OLED_GRAPHICS_H
#define OLED_GRAPHICS_H

#include <stdbool.h>
#include <stdint.h>

#define OLED_W     128U
#define OLED_H     64U
#define OLED_PAGES (OLED_H / 8U)

/* 5x7 点阵，可打印 ASCII 0x20..0x7E。字宽 5 + 1 间距，字高 6 + 1 空行 */
void oled_clear(void);
void oled_pixel(int16_t x, int16_t y, bool on);
void oled_fill_rect(int16_t x, int16_t y, int16_t w, int16_t h, bool on);
void oled_text(int16_t x, int16_t y, const char* s, uint8_t scale);
void oled_text_center(int16_t y, const char* s, uint8_t scale);
uint16_t oled_text_width(const char* s, uint8_t scale);
const uint8_t* oled_buffer(void);

#endif
