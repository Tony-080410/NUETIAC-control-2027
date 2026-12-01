#include "board.h"

/* Emm V5 bxCAN example by ZHANGDATOU: HAL transport adaptation. */
extern CAN_HandleTypeDef hcan1;

void nvic_init(void) {
    /* Priority grouping is set once by the board-level HAL startup. */
    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 3, 3);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
}

void clock_init(void) {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_CAN1_CLK_ENABLE();
}

void can_init(void) {
    GPIO_InitTypeDef gpio    = {0};
    CAN_FilterTypeDef filter = {0};

    gpio.Pin       = GPIO_PIN_12;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF9_CAN1;
    HAL_GPIO_Init(GPIOA, &gpio);

    gpio.Pin  = GPIO_PIN_11;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &gpio);

    hcan1.Instance               = CAN1;
    hcan1.Init.Prescaler         = 7;
    hcan1.Init.Mode              = CAN_MODE_NORMAL;
    hcan1.Init.SyncJumpWidth     = CAN_SJW_1TQ;
    hcan1.Init.TimeSeg1          = CAN_BS1_9TQ;
    hcan1.Init.TimeSeg2          = CAN_BS2_2TQ;
    hcan1.Init.TimeTriggeredMode = DISABLE;
    hcan1.Init.AutoBusOff        = DISABLE;
    hcan1.Init.AutoWakeUp        = DISABLE;
    /* SPL NART=DISABLE means automatic retransmission is enabled. */
    hcan1.Init.AutoRetransmission   = ENABLE;
    hcan1.Init.ReceiveFifoLocked    = DISABLE;
    hcan1.Init.TransmitFifoPriority = DISABLE;
    (void)HAL_CAN_Init(&hcan1);

    /* Preserve bank 1 and the original IDE-only extended-frame mask. */
    filter.FilterBank           = 1;
    filter.FilterMode           = CAN_FILTERMODE_IDMASK;
    filter.FilterScale          = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh         = 0;
    filter.FilterIdLow          = CAN_ID_EXT;
    filter.FilterMaskIdHigh     = 0;
    filter.FilterMaskIdLow      = CAN_ID_EXT;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterActivation     = ENABLE;
    /* Reset partition on the dual-bxCAN F407: banks 0..13 belong to CAN1. */
    filter.SlaveStartFilterBank = 14;
    (void)HAL_CAN_ConfigFilter(&hcan1, &filter);
    (void)HAL_CAN_Start(&hcan1);
    (void)HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
}

void board_init(void) {
    nvic_init();
    clock_init();
    can_init();
}
