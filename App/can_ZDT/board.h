#ifndef __BOARD_H
#define __BOARD_H

#include "board_hal.h"

extern CAN_HandleTypeDef hcan1;

void nvic_init(void);
void clock_init(void);
void can_init(void);
void board_init(void);

#endif
