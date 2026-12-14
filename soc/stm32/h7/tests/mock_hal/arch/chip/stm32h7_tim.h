#ifndef __H7_MOCK_ARCH_CHIP_STM32H7_TIM_H
#define __H7_MOCK_ARCH_CHIP_STM32H7_TIM_H

/* On 64-bit host, pointers are 8 bytes instead of 4 bytes (Cortex-M7), so
 * stm32h7_tim_host exceeds the 32-bit ARM 56-byte priv storage ceiling.
 * Expand priv_storage to 96 bytes for 64-bit host tests while keeping all
 * real config structs and API prototypes from <stm32h7_tim.h> intact.
 */
#define stm32h7_tim_priv_storage stm32h7_tim_priv_storage_arm32
#include <stm32h7_tim.h>
#undef stm32h7_tim_priv_storage

typedef struct stm32h7_tim_priv_storage
{
  _Alignas(8) uint8_t opaque[96];
} stm32h7_tim_priv_storage;

#endif /* __H7_MOCK_ARCH_CHIP_STM32H7_TIM_H */
