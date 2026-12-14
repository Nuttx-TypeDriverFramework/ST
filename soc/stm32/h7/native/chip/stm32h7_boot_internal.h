/* Internal chip-private contracts across split STM32H7 boot/clock/MPU/tick TUs */
#ifndef __MODULES_ST_STM32H7_CHIP_STM32H7_BOOT_INTERNAL_H
#define __MODULES_ST_STM32H7_CHIP_STM32H7_BOOT_INTERNAL_H

#include <nuttx/typed/types.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void stm32h7_tick_reanchor_hz(uint32_t core_hz);
void stm32h7_tick_advance_cycles(uint32_t start_cyccnt,
                                 uint32_t end_cyccnt,
                                 uint64_t elapsed_cyc);

os_result stm32h7_rcc_enable_csi(uint32_t timeout_ms);

uint8_t stm32h7_mpu_decode_rasr_policy(uint32_t rasr, bool force_wt, bool siwt);

static inline bool stm32h7_mpu_ap_is_accessible(uint32_t rasr)
{
#if defined(MPU_RASR_AP_Msk) && defined(MPU_RASR_AP_Pos)
  uint32_t ap = (rasr & MPU_RASR_AP_Msk) >> MPU_RASR_AP_Pos;
#else
  uint32_t ap = (rasr >> 24u) & UINT32_C(0x7);
#endif
  return ap != 0u && ap != 4u;
}

void stm32h7_clock_mark_pll3_configured(bool configured);
bool stm32h7_clock_is_pll3_configured(void);

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_CHIP_STM32H7_BOOT_INTERNAL_H */
