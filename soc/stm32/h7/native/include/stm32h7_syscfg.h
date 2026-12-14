#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_SYSCFG_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_SYSCFG_H

#include <nuttx/typed/types.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

os_result stm32h7_enable_io_compensation(void);
void stm32h7_syscfg_config_analog_switch(uint32_t switch_id, uint32_t state);
void stm32h7_syscfg_eth_interface_select(uint32_t eth_interface);
void stm32h7_syscfg_i2c_fast_mode_plus(uint32_t fmp_mask, bool enable);

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_SYSCFG_H */
