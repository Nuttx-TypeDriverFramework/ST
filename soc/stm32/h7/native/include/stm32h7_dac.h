#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_DAC_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_DAC_H

#include <arch/chip/stm32h7_variant.h>
#include <nuttx/typed/dac.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/types.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef USE_HAL_DRIVER

struct os_device_desc;

typedef struct stm32h7_dac_hw_channel
{
  uint32_t hal_channel;     /* DAC_CHANNEL_1 (0x00) or DAC_CHANNEL_2 (0x10) */
  uint16_t sh_sample_time;  /* 0..1023 (used when output_mode == INTERNAL_SAMPLE_HOLD) */
  uint16_t sh_hold_time;    /* 0..1023 */
  uint8_t  sh_refresh_time; /* 0..255 */
  uint8_t  output_mode;     /* os_dac_output_mode */
} stm32h7_dac_hw_channel;

struct stm32h7_dac_driver_config
{
  DAC_TypeDef                  *instance;      /* DAC1_BASE (0x40007400) */
  const struct os_device_desc  *trigger_tim;   /* Optional Stage-20 stm32h7_tim host */
  const stm32h7_dac_hw_channel *channels;      /* DTB ARRAY pointer (1..2 entries in config_arena) */
  uint32_t                      channel_count; /* Companion count for channels (1 or 2; Gate 6 checked) */
  uint32_t                      tim_trigger;   /* DAC_TRIGGER_T6_TRGO etc. (0 if no DMA) */
  bool                          has_dma;       /* True iff Trigger + Dma configured */
};

typedef struct stm32h7_dac_driver_config stm32h7_dac_driver_config_t;

typedef struct stm32h7_dac_priv_storage
{
  _Alignas(8) uint8_t opaque[256]; /* Guarded by _Static_assert in stm32h7_dac.c */
} stm32h7_dac_priv_storage;

OS_DRIVER_DECLARE(stm32h7_dac_driver, struct stm32h7_dac_driver_config);

#endif /* USE_HAL_DRIVER */

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_DAC_H */
