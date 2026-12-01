#ifndef __SYS_H
#define __SYS_H
#include "board_hal.h"
#define SYSTEM_SUPPORT_OS 0
/* No application uses the former GPIO bit-band lvalue macros.
 * GPIO accesses in migrated modules use HAL_GPIO_* instead. */
void WFI_SET(void);
void INTX_DISABLE(void);
void INTX_ENABLE(void);
void MSR_MSP(u32 addr);
#endif
