#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_ADC_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_ADC_H

#include <arch/chip/stm32h7_variant.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/types.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef USE_HAL_DRIVER

typedef struct stm32h7_adc_hw_channel
{
  uint8_t channel_number;   /* 0..19 (external) or ADC3 internal (16/17/18) */
  uint8_t sample_time_idx;  /* 0..7 index into ADC1/2 or ADC3 SMP table */
  uint8_t internal_kind;    /* os_adc_internal_kind (0..3) */
  bool    differential;     /* false=single-ended, true=differential */
} stm32h7_adc_hw_channel;

struct stm32h7_adc_driver_config
{
  ADC_TypeDef *instance;
  uint32_t     instance_number; /* 1, 2, or 3 */
  uint32_t     vref_uv;         /* External VREF+ in uV (1600000..3600000) */
  IRQn_Type    irqn;            /* ADC_IRQn (18) or ADC3_IRQn (127) */
  uint8_t      irq_priority;    /* NVIC priority 8..15 */
  uint8_t      resolution_bits; /* ADC1/2: 16/14/12/10/8; ADC3: 12/10/8/6 */
  uint8_t      transport_mode;  /* os_transport_mode (Poll/Irq/Dma) */
  bool         is_adc3_v90;     /* true for ADC3 on STM32H723/H73x */
};

struct stm32h7_adc_ch_driver_config
{
  const os_device_desc         *parent_adc;
  const stm32h7_adc_hw_channel *channels;
  uint32_t                      channel_count;
};

struct stm32h7_adc_stream_driver_config
{
  ADC_TypeDef                  *instance;
  const os_device_desc         *trigger_tim;
  uint16_t                     *ring_buf;
  const stm32h7_adc_hw_channel *channels;
  uint32_t                      instance_number;
  uint32_t                      extsel;
  uint32_t                      ring_bytes;
  uint32_t                      channel_count;
  IRQn_Type                     irqn;
  uint8_t                       irq_priority;
  uint8_t                       resolution_bits;
  bool                          is_adc3_v90;
};

typedef struct stm32h7_adc_priv_storage
{
  _Alignas(32) uint8_t opaque[352];
} stm32h7_adc_priv_storage;

typedef struct stm32h7_adc_ch_priv_storage
{
  _Alignas(8) uint8_t opaque[32];
} stm32h7_adc_ch_priv_storage;

typedef struct stm32h7_adc_stream_priv_storage
{
  _Alignas(8) uint8_t opaque[192];
} stm32h7_adc_stream_priv_storage;

OS_DRIVER_DECLARE(stm32h7_adc_driver, struct stm32h7_adc_driver_config);
OS_DRIVER_DECLARE(stm32h7_adc_ch_driver, struct stm32h7_adc_ch_driver_config);
OS_DRIVER_DECLARE(stm32h7_adc_stream_driver,
                  struct stm32h7_adc_stream_driver_config);

#endif /* USE_HAL_DRIVER */

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_ADC_H */
