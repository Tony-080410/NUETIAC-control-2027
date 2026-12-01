#ifndef NAILONG_TIMER_HAL_H
#define NAILONG_TIMER_HAL_H
#include "board_hal.h"

extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim5;

void PWM_PeriodElapsed(void);
void PID_PeriodElapsed(void);

#endif
