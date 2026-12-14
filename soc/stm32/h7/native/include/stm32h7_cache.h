#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_CACHE_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_CACHE_H

#include <stddef.h>
#include <stdint.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/types.h>

#ifdef __cplusplus
extern "C" {
#endif

extern const os_cache_ops g_stm32h7_cache_ops;

os_result stm32h7_query_mpu_window_policy(uintptr_t base, size_t length,
                                          uint8_t *out_access,
                                          uint8_t *out_policy,
                                          uint16_t *out_line_bytes);

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_CACHE_H */
