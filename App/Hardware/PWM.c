#include "board_hal.h"
#include "delay.h"
#include "math.h"
#include "nailong_move.h"
#include "servo.h"
#include "timer_hal.h"                  // Device header

typedef struct {
    float start_angle;                  // 从什么角度开始
    float target_angle;                 // 目标是旋转多少角度
    float current_angle;                // 当前的角度是多少
    int moving_flag;                    // 插值更新标志，1: 正在运动；0: 空闲
    float t;                            // 时间变量，用于插值计算
    float time;                         // 整个插值运动所需的时间
    void (*SetServoAngle)(float angle); // 设置当前角度的函数指针
} Servo_t;

Servo_t turntable      = {60.84f, 0.0f, 60.84f, 0, 0, 0, Servo_SetAngle_Turntable};
Servo_t gripper        = {2.7f, 2.7f, 2.7f, 0, 0, 0, Servo_SetAngle_Gripper};
Servo_t block_platform = {20.0f, 20.0f, 20.0f, 0, 0, 0, Servo_SetAngle_BlockPlatform};

extern TIM_HandleTypeDef htim2;

void PWM_Init(void) {
    GPIO_InitTypeDef gpio = {0};
    TIM_OC_InitTypeDef oc = {0};

    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    gpio.Pin       = GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(GPIOA, &gpio);

    htim2.Instance               = TIM2;
    htim2.Init.Prescaler         = 84 - 1;
    htim2.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim2.Init.Period            = 20000 - 1;
    htim2.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.RepetitionCounter = 0;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_PWM_Init(&htim2) != HAL_OK) {
        Error_Handler();
    }

    oc.OCMode     = TIM_OCMODE_PWM1;
    oc.Pulse      = 0;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&htim2, &oc, TIM_CHANNEL_2) != HAL_OK
        || HAL_TIM_PWM_ConfigChannel(&htim2, &oc, TIM_CHANNEL_3) != HAL_OK
        || HAL_TIM_PWM_ConfigChannel(&htim2, &oc, TIM_CHANNEL_4) != HAL_OK) {
        Error_Handler();
    }
    /* SPL left CCR preload disabled. HAL PWM configuration enables it. */
    __HAL_TIM_DISABLE_OCxPRELOAD(&htim2, TIM_CHANNEL_2);
    __HAL_TIM_DISABLE_OCxPRELOAD(&htim2, TIM_CHANNEL_3);
    __HAL_TIM_DISABLE_OCxPRELOAD(&htim2, TIM_CHANNEL_4);
    /* Official HAL channel helper preserves the original all-channels-before-CEN order. */
    TIM_CCxChannelCmd(TIM2, TIM_CHANNEL_2, TIM_CCx_ENABLE);
    TIM_CCxChannelCmd(TIM2, TIM_CHANNEL_3, TIM_CCx_ENABLE);
    TIM_CCxChannelCmd(TIM2, TIM_CHANNEL_4, TIM_CCx_ENABLE);

    HAL_NVIC_SetPriority(TIM2_IRQn, 1, 1);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
    /* Preserve the initial UG/UIF state: the original did not clear it here. */
    __HAL_TIM_ENABLE(&htim2);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 520);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 648);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, 838);
    __HAL_TIM_ENABLE_IT(&htim2, TIM_IT_UPDATE);
}

void PWM_SetCompare2(uint16_t Compare) {
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, Compare); // 设置CCR2的值
}

void PWM_SetCompare3(uint16_t Compare) {
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, Compare); // 设置CCR3的值
}

void PWM_SetCompare4(uint16_t Compare) {
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, Compare); // 设置CCR4的值
}

// 公共函数：设置目标角度（相对变化量）********
void set_servo_angle(Servo_t* servo, float target) {
    servo->target_angle = target;
    servo->moving_flag  = 1;
}

// 插值函数
float interpolate(float start, float target, float t) {
    if (t < 200) {
        return (25.0f / 8.0f) * target * pow(t / 1000.0f, 2) + start;
    } else if (t < 800) {
        return (5.0f / 4.0f) * target * (t / 1000.0f) - target / 8.0f + start;
    } else if (t < 1000) {
        return (-25.0f / 8.0f) * target * pow(t / 1000.0f, 2)
             + (25.0f / 4.0f) * target * (t / 1000.0f) - (17.0f / 8.0f) * target + start;
    } else {
        return start + target;
    }
}

// 插值更新函数
void servo_update(Servo_t* servo) {
    double tau, s;
    if (servo->moving_flag == 1) {
        servo->t += 20;
        tau = servo->t / servo->time;
        if (tau <= 0.0) {
            servo->current_angle = servo->start_angle;
        } else if (tau >= 1.0) {
            servo->current_angle = servo->target_angle;
            servo->start_angle   = servo->target_angle;
            servo->t             = 0;
            servo->moving_flag   = 0;
        } else {
            s = 6 * tau * tau * tau * tau * tau - 15 * tau * tau * tau * tau + 10 * tau * tau * tau;
            servo->current_angle =
                servo->start_angle + (servo->target_angle - servo->start_angle) * s;
        }
        servo->SetServoAngle(servo->current_angle);
    }
}

// 278度为抓物块的位置
//???度为放置到物块平台的位置
// 77.4度为初始位置
void turntable_set_angle(float target, float time) {
    Servo_t* servo = &turntable;
    target -= 7.9f;
    if (target <= 25.8f) {
        target = 25.8f;
    }
    servo->target_angle = target;
    servo->time         = time;
    servo->moving_flag  = 1;
    // 等待运动完成，注意这里改为等待moving_flag为0
    //    while(servo->moving_flag != 0){}
    //    delay_ms1(50);
}

// 2.7度为初始位置
// 10度为抓物块的位置
// 60度张开夹爪
void gripper_set_angle(float target, float time) {
    target -= 1.0f;
    Servo_t* servo      = &gripper;
    servo->target_angle = target;
    servo->time         = time;
    servo->moving_flag  = 1;
    // 等待运动完成，注意这里改为等待moving_flag为0
    while (servo->moving_flag != 0) {}
    delay_ms1(30);
}

void gripper_close(void) { gripper_set_angle(5.0f, 1300); }

void gripper_open(void) { gripper_set_angle(60.0f, 300); }

// 20.0f度放置物块一
// 20.0f+113.0f度放置物块二
// 20.0f+113.0f+117.0f度放置物块三
void block_platform_set_angle(float target, float time) {
    target -= 0.0f;
    Servo_t* servo      = &block_platform;
    servo->target_angle = target;
    servo->time         = time;
    servo->moving_flag  = 1;
    // 等待运动完成，注意这里改为等待moving_flag为0
    //    while(servo->moving_flag != 0){}
    //    delay_ms1(50);
}

void block_platform_set_slot(int pos) {
    if (pos == 0x01) {
        block_platform_set_angle(20.0f, 300);
    } else if (pos == 0x02) {
        block_platform_set_angle(20.0f + 1190.0f, 300);
    } else if (pos == 0x03) {
        block_platform_set_angle(20.0f + 119.0f + 117.0f, 300);
    }
}

// 统一调用三个伺服的更新函数
void PWM_PeriodElapsed(void) {
    /* IRQ owner checks UIF/UIE and clears UIF after these original operations. */
    servo_update(&turntable);
    servo_update(&gripper);
    servo_update(&block_platform);
}

/*前三个参数分别为
        平推的目标位置：65.0f 到 -122.0 之间
        平推的速度： 1000 rpm
        平推的加速度：200rpm
  中间三个参数分别为
        升降的目标位置：0.0f 到 130.0f
        升降的速度：1000 rpm
        升降的加速度：200 rpm
  最后两个参数分别为
        云台的目标位置：0 到 360
        云台的转速：13左右

*/
int move_all(
    float target_pos, uint16_t speed, uint8_t accel, float target_pos1, uint16_t speed1,
    uint8_t accel1, float target, float turntable_speed) {
    accel1       = 240;
    accel        = 230;
    speed1       = 2000;
    double time1 = push_control(target_pos, speed, accel);
    double time2 = lift_control(target_pos1, speed1, accel1);
    double time;
    if (fabs(target - turntable.current_angle) <= 28) {
        time = 120 * fabs(target - turntable.current_angle) / 13.0f;
    } else if (fabs(target - turntable.current_angle) <= 50) {
        time = 100 * fabs(target - turntable.current_angle) / 13.0f;
    } else if (fabs(target - turntable.current_angle) <= 100) {
        time = 85 * fabs(target - turntable.current_angle) / 13.0f;
    } else if (fabs(target - turntable.current_angle) <= 150) {
        time = 70 * fabs(target - turntable.current_angle) / 13.0f;
    } else if (fabs(target - turntable.current_angle) <= 250) {
        time = 60 * fabs(target - turntable.current_angle) / 13.0f;
    } else {
        time = 50 * fabs(target - turntable.current_angle) / 13.0f;
    }
    turntable_set_angle(target, time);
    double max = fmax(time, fmax(time1, time2));
    delay_ms1((int)max);
    return (int)max;
}

int move_all1(
    float target_pos, uint16_t speed, uint8_t accel, float target_pos1, uint16_t speed1,
    uint8_t accel1, float target, float turntable_speed) {
    accel1       = 240;
    accel        = 230;
    speed1       = 2000;
    double time1 = push_control(target_pos, speed, accel);
    double time2 = lift_control(target_pos1, speed1, accel1);
    double time;
    if (fabs(target - turntable.current_angle) <= 28) {
        time = 120 * fabs(target - turntable.current_angle) / 13.0f;
    } else if (fabs(target - turntable.current_angle) <= 50) {
        time = 100 * fabs(target - turntable.current_angle) / 13.0f;
    } else if (fabs(target - turntable.current_angle) <= 100) {
        time = 85 * fabs(target - turntable.current_angle) / 13.0f;
    } else if (fabs(target - turntable.current_angle) <= 150) {
        time = 70 * fabs(target - turntable.current_angle) / 13.0f;
    } else if (fabs(target - turntable.current_angle) <= 250) {
        time = 60 * fabs(target - turntable.current_angle) / 13.0f;
    } else {
        time = 50 * fabs(target - turntable.current_angle) / 13.0f;
    }
    turntable_set_angle(target, time);
    double max = fmax(time, fmax(time1, time2));
    return (int)max;
}
