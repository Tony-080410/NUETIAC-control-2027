#include "board_hal.h"
#include "timer_hal.h" // Device header

extern TIM_HandleTypeDef htim5;

void Timer5_Init(void) {
    __HAL_RCC_TIM5_CLK_ENABLE();
    htim5.Instance               = TIM5;
    htim5.Init.Prescaler         = 840 - 1;
    htim5.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim5.Init.Period            = 50000 - 1;
    htim5.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim5.Init.RepetitionCounter = 0;
    htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim5) != HAL_OK) {
        Error_Handler();
    }
    __HAL_TIM_CLEAR_FLAG(&htim5, TIM_FLAG_UPDATE);
    __HAL_TIM_ENABLE_IT(&htim5, TIM_IT_UPDATE);
    HAL_NVIC_SetPriority(TIM5_IRQn, 3, 3);
    HAL_NVIC_EnableIRQ(TIM5_IRQn);
    /* Original Timer5_Init configures TIM5 without starting its counter. */
}
