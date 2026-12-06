#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_CLOCK_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_CLOCK_H

#include <arch/chip/stm32h7_variant.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef USE_HAL_DRIVER
/* Internal sub-series silicon clock hook table implemented in chip/stm32h7<line>/ */

typedef struct stm32h7_clock_variant_ops_t
{
  uint32_t spi456_max_hz;
  uint32_t crs_usb_sync_source;
  void (*compute_flash_timing)(uint32_t vos_scale,
                               uint32_t hclk_hz,
                               uint32_t *out_latency,
                               uint32_t *out_delay);
  bool (*configure_periph_mux)(const stm32h7_clock_config_t *cfg,
                               bool use_pll1,
                               RCC_PeriphCLKInitTypeDef *periph_init);
  void (*enable_d2_sram_clocks)(void);
} stm32h7_clock_variant_ops_t;

extern const stm32h7_clock_variant_ops_t g_stm32h7_clock_variant_ops;
#endif

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_CLOCK_H */
