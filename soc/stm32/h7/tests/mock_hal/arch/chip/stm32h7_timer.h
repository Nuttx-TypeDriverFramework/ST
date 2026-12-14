#ifndef __H7_MOCK_ARCH_CHIP_STM32H7_TIMER_H
#define __H7_MOCK_ARCH_CHIP_STM32H7_TIMER_H

#define stm32h7_timer_priv_storage stm32h7_timer_priv_storage_arm32
#include <stm32h7_timer.h>
#undef stm32h7_timer_priv_storage

typedef struct stm32h7_timer_priv_storage
{
  _Alignas(8) uint8_t opaque[512];
} stm32h7_timer_priv_storage;

#endif /* __H7_MOCK_ARCH_CHIP_STM32H7_TIMER_H */
