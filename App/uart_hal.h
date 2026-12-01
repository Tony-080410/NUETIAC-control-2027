#ifndef NAILONG_UART_HAL_H
#define NAILONG_UART_HAL_H
#include "board_hal.h"

extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart5;
extern UART_HandleTypeDef huart6;

void Error_Handler(void);
void UART_HAL_Configure(UART_HandleTypeDef* huart, USART_TypeDef* instance, uint32_t baud);
void UART_HAL_ReceiveStart(UART_HandleTypeDef* huart);
void UART_HAL_IRQHandler(UART_HandleTypeDef* huart);
void UART5_RxByte(uint8_t byte);

/* The old drivers have three distinct TXE/TC contracts and permit ISR re-entry.
 * HAL_UART_Transmit waits for TC and uses a handle lock. Its use here would
 * change blocking boundaries or drop a re-entrant ISR write as HAL_BUSY.
 * All register-level UART access is confined to this write primitive; setup,
 * receive, interrupts and flags use HAL. No timeout tick is used in an ISR. */
static __inline void UART_HAL_WriteData(UART_HandleTypeDef* huart, uint8_t byte) {
    WRITE_REG(huart->Instance->DR, (uint32_t)byte);
}
static __inline void UART_HAL_WaitTxEmpty(UART_HandleTypeDef* huart) {
    while (__HAL_UART_GET_FLAG(huart, UART_FLAG_TXE) == RESET) {}
}
static __inline void UART_HAL_WaitComplete(UART_HandleTypeDef* huart) {
    while (__HAL_UART_GET_FLAG(huart, UART_FLAG_TC) == RESET) {}
}
#endif
