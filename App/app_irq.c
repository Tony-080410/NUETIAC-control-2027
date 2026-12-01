/* Cube 侧的 stm32f4xx_it.c 只负责"清标志 → 调 HAL 回调"，业务搬到这里。
 * 和原来手写 ISR 的差别：UIF 现在是 HAL 先清、再进回调（原来是回调后清）。
 * 这几个定时器都是 ms 级的周期任务，顺序差异不影响行为。 */
#include "Serial.h"
#include "board_hal.h"

extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim5;

void PWM_PeriodElapsed(void);
void PID_PeriodElapsed(void);
void imu_PeriodElapsed(void);

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim) {
    if (htim->Instance == TIM2) {
        PWM_PeriodElapsed();
    } else if (htim->Instance == TIM4) {
        PID_PeriodElapsed();
    } else if (htim->Instance == TIM5) {
        imu_PeriodElapsed();
    }
}

/* PA0 按键：原来在 EXTI0_IRQHandler 里直接发 0x72（让视觉重启）。
 * Cube 的 EXTI0_IRQHandler 调 HAL_GPIO_EXTI_IRQHandler → 这里。 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if (GPIO_Pin == GPIO_PIN_0) {
        Serial_SendByte(0x72);
    }
}
