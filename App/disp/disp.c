#include "disp.h"

#include "board_hal.h"
#include "oled_graphics.h"
#include "ssd1306.h"

#include <stdio.h>
#include <string.h>

extern volatile uint32_t Serial_RxTick; /* Serial.c 里每收完一帧记一次 */
extern float fAngle[3];                 /* pid.c 里的 IMU 角度 */

#define LINK_TIMEOUT_MS 500U            /* 超过这个时间没收到帧就算断链 */

static char s_task[8]  = "-------";
static char s_step[8]  = "";
static char s_link[16] = "";
static char s_ang[16]  = "";
static char s_last[64] = "";            /* 上一屏内容，用来判断要不要重推 */

static void render(void) {
    char now[64];
    snprintf(now, sizeof now, "%s|%s|%s|%s", s_task, s_step, s_link, s_ang);
    if (strcmp(now, s_last) == 0) {
        return;                         /* 没变，跳过整帧 I2C */
    }
    strcpy(s_last, now);

    oled_clear();
    oled_text_center(0, s_task, 2);     /* 任务码：7 字 x 12px = 84px */
    oled_text(0, 20, s_step, 1);
    oled_text(0, 30, s_link, 1);
    oled_text(0, 40, s_ang, 1);
    ssd1306_update();
}

void disp_init(void) {
    if (!ssd1306_init()) {
        return;                         /* 没 ACK，ssd1306_debug_state = 99 */
    }
    oled_clear();
    oled_text_center(0, "ECU", 2);
    oled_text_center(28, "nailong_stm32", 1);
    ssd1306_update();
    s_last[0] = '\0';                   /* 下一屏从头比对 */
}

void disp_task(const uint8_t pkt[9]) {
    for (uint8_t i = 0; i < 7U; ++i) {
        const uint8_t c = pkt[i];
        s_task[i]       = (c >= 0x20U && c < 0x7FU) ? (char)c : '-';
    }
    s_task[7] = '\0';
    render();
}

void disp_step(uint8_t cmd) {
    snprintf(s_step, sizeof s_step, "CMD %c", (cmd >= 0x20U && cmd < 0x7FU) ? cmd : '-');

    const uint32_t age = HAL_GetTick() - Serial_RxTick;
    if (Serial_RxTick == 0U || age > LINK_TIMEOUT_MS) {
        snprintf(s_link, sizeof s_link, "NO VISION");
    } else {
        snprintf(s_link, sizeof s_link, "LINK %lums", (unsigned long)age);
    }

    /* 不走 printf 浮点（nano.specs 没开 %f），放大 10 倍按整数打印 */
    const float a = fAngle[2];
    const int a10 = (int)(a * 10.0f + (a >= 0.0f ? 0.5f : -0.5f));
    snprintf(
        s_ang, sizeof s_ang, "ANG %s%d.%d", a10 < 0 ? "-" : "", (a10 < 0 ? -a10 : a10) / 10,
        (a10 < 0 ? -a10 : a10) % 10);

    render();
}
