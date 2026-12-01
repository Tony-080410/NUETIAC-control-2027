#ifndef __IMU_H
#define __IMU_H
#include "board_hal.h"

void imu_init(void);
void imu_scan(float* fAcc, float* fGyro, float* fAngle);
void Uart2Send(unsigned char* p_data, unsigned int uiSize);
void Usart2Init(unsigned int uiBaud);

#endif
