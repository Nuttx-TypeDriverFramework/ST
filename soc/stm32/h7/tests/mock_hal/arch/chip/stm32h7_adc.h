#ifndef __H7_MOCK_ARCH_CHIP_STM32H7_ADC_H
#define __H7_MOCK_ARCH_CHIP_STM32H7_ADC_H

/* On 64-bit host, pointers are 8 bytes instead of 4 bytes (Cortex-M7), so
 * stm32h7_adc_ch_hw (6 pointers + flags = 56 B) exceeds the 32-bit ARM
 * 32-byte priv storage ceiling. Expand priv_storage for 64-bit host tests
 * while keeping all real config structs from <stm32h7_adc.h> intact.
 */
#define stm32h7_adc_ch_priv_storage stm32h7_adc_ch_priv_storage_arm32
#include <stm32h7_adc.h>
#undef stm32h7_adc_ch_priv_storage

typedef struct stm32h7_adc_ch_priv_storage
{
  _Alignas(8) uint8_t opaque[128];
} stm32h7_adc_ch_priv_storage;

#endif /* __H7_MOCK_ARCH_CHIP_STM32H7_ADC_H */
