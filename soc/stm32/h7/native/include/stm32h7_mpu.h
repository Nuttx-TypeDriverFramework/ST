#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_MPU_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_MPU_H

#include <arch/chip/stm32h7_variant.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/types.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void stm32h7_mpu_init_base(void);
void stm32h7_mpu_apply_regions(const stm32h7_mpu_region_desc *regions,
                               size_t count);
void stm32h7_mpu_reset_external_regions(void);

os_result stm32h7_mpu_config_external_ram(uint8_t region_number,
                                          uint32_t base_addr,
                                          uint32_t size_bytes,
                                          os_cache_policy cache_policy,
                                          bool allow_execute,
                                          bool read_only);
os_result stm32h7_mpu_validate_external_flash(uint8_t region_number,
                                              uint32_t base_addr,
                                              uint32_t size_bytes);
os_result stm32h7_mpu_config_external_flash(uint8_t region_number,
                                            uint32_t base_addr,
                                            uint32_t size_bytes,
                                            bool allow_execute);
void stm32h7_mpu_disable_region(uint8_t region_number);

os_result stm32h7_memory_initialize(const os_platform_boot_desc *boot_desc);
os_result stm32h7_memory_refresh_window(uintptr_t cpu_base,
                                        size_t size,
                                        uint8_t desired_access);

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_MPU_H */
