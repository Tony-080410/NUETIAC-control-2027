#include "can_zdt.h"

/* Emm V5 bxCAN example by ZHANGDATOU: HAL transport adaptation. */
uint8_t can_RxFlag = 0;
uint8_t test4      = 0;

__IO CAN_t can = {0};

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* hcan) {
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
    uint8_t index;

    if (hcan != &hcan1) {
        return;
    }
    /* Consume exactly one frame per IRQ, matching the original handler. */
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, data) != HAL_OK) {
        return;
    }

    can.CAN_RxMsg.IDE = (uint8_t)header.IDE;
    /* The inactive identifier retains its previous value in the SPL code. */
    if (header.IDE == CAN_ID_STD) {
        can.CAN_RxMsg.StdId = header.StdId;
    } else {
        can.CAN_RxMsg.ExtId = header.ExtId;
    }
    can.CAN_RxMsg.RTR = (uint8_t)header.RTR;
    can.CAN_RxMsg.DLC = (uint8_t)header.DLC;
    can.CAN_RxMsg.FMI = (uint8_t)header.FilterMatchIndex;
    for (index = 0; index < 8; ++index) {
        can.CAN_RxMsg.Data[index] = data[index];
    }
    can.rxFrameFlag = true;
    /* can_RxFlag intentionally stays independent, as in the source. */
}

void can_SendCmd(__IO uint8_t* cmd, uint8_t len) {
    __IO uint8_t i = 0, j = 0, k = 0, l = 0, packNum = 0;
    CAN_TxHeaderTypeDef header;
    uint8_t data[8];
    uint32_t mailbox;
    uint8_t index;

    j = len - 2;
    while (i < j) {
        k                     = j - i;
        can.CAN_TxMsg.StdId   = 0x00;
        can.CAN_TxMsg.ExtId   = ((uint32_t)cmd[0] << 8) | (uint32_t)packNum;
        can.CAN_TxMsg.Data[0] = cmd[1];
        can.CAN_TxMsg.IDE     = CAN_ID_EXT;
        can.CAN_TxMsg.RTR     = CAN_RTR_DATA;

        if (k < 8) {
            for (l = 0; l < k; l++, i++) {
                can.CAN_TxMsg.Data[l + 1] = cmd[i + 2];
            }
            can.CAN_TxMsg.DLC = k + 1;
        } else {
            for (l = 0; l < 7; l++, i++) {
                can.CAN_TxMsg.Data[l + 1] = cmd[i + 2];
            }
            can.CAN_TxMsg.DLC = 8;
        }

        header.StdId              = can.CAN_TxMsg.StdId;
        header.ExtId              = can.CAN_TxMsg.ExtId;
        header.IDE                = can.CAN_TxMsg.IDE;
        header.RTR                = can.CAN_TxMsg.RTR;
        header.DLC                = can.CAN_TxMsg.DLC;
        header.TransmitGlobalTime = DISABLE;
        for (index = 0; index < 8; ++index) {
            data[index] = can.CAN_TxMsg.Data[index];
        }
        (void)HAL_CAN_AddTxMessage(&hcan1, &header, data, &mailbox);
        ++packNum;
    }
}

uint8_t can_GetRxFlag(void) {
    if (can_RxFlag == 1) {
        can_RxFlag = 0;
        return 1;
    }
    return 0;
}
