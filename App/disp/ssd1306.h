#ifndef SSD1306_H
#define SSD1306_H

#include <stdbool.h>
#include <stdint.h>

/* 软件 I2C 的 SSD1306/SSD1315（128x64）。启动时自动探测三组引脚，
   每组都试 SCL/SDA 两个方向，地址试 0x3C/0x3D，找不到就全地址扫。
   调试时用 openocd 读 ssd1306_debug_state 看卡在哪一步。 */
extern volatile uint8_t ssd1306_debug_state;

bool ssd1306_init(void);
void ssd1306_update(void);
uint8_t ssd1306_address(void);

#endif
