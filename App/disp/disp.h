#ifndef DISP_H
#define DISP_H

#include <stdint.h>

/* OLED 显示层（SSD1306 128x64，软 I2C）。
 * 屏幕内容不变就不推 I2C —— 一次全屏 1024 字节约 40ms，别在主循环里无脑刷。 */

void disp_init(void);

/* 任务码：从 FF+9+FE 包的 9 字节里取前 7 位，如 "132+312"，顶部大字显示 */
void disp_task(const uint8_t pkt[9]);

/* 每轮给视觉发指令时调用：显示指令码、视觉链路时延、IMU 角度 */
void disp_step(uint8_t cmd);

#endif
