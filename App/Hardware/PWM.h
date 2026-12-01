#ifndef __PWM_H
#define __PWM_H
#include "board_hal.h"

// 定义伺服机构参数结构体
typedef struct {
    float start_angle;                  // 从什么角度开始
    float target_angle;                 // 目标是旋转多少角度
    float current_angle;                // 当前的角度是多少
    int moving_flag;                    // 插值更新标志，1: 正在运动；0: 空闲
    float t;                            // 时间变量，用于插值计算
    float time;                         // 整个插值运动所需的时间
    void (*SetServoAngle)(float angle); // 设置当前角度的函数指针
} Servo_t;

void PWM_Init(void);
void PWM_SetCompare2(uint16_t Compare);
void PWM_SetCompare3(uint16_t Compare);
void PWM_SetCompare4(uint16_t Compare);

void gripper_close(void);
void gripper_open(void);
void turntable_set_angle(float target, float time);
void gripper_set_angle(float target_abs, float speed);
void block_platform_set_angle(float target_abs, float speed);
void block_platform_set_slot(int pos);

int move_all(
    float target_pos, uint16_t speed, uint8_t accel, float target_pos1, uint16_t speed1,
    uint8_t accel1, float target, float turntable_speed);
int move_all1(
    float target_pos, uint16_t speed, uint8_t accel, float target_pos1, uint16_t speed1,
    uint8_t accel1, float target, float turntable_speed);
#endif
