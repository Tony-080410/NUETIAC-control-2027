#include "sys.h"
void WFI_SET(void) { __WFI(); }
void INTX_DISABLE(void) { __disable_irq(); }
void INTX_ENABLE(void) { __enable_irq(); }
/* Naked ARMCC leaf preserves the original MSP switch without a stack epilogue. */
#if defined(__CC_ARM) && !defined(__clang__)
__asm void MSR_MSP(u32 addr)
{
    MSR MSP, r0
    BX lr
}
#else
__attribute__((naked)) void MSR_MSP(u32 addr)
{
    __asm volatile ("msr msp, r0\n bx lr");
}
#endif
