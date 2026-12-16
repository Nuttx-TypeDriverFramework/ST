/* Wave 1 Boot / Clock / MPU / Cache / Memory / SYSCFG / Tick / Core Provider
 * Host Clang ASan/UBSan Regression Suite.
 *
 * Directly compiles and executes the real Wave 1 STM32H7 C translation units
 * against minimal deterministic register/barrier/PRIMASK mocks.
 */
#define STM32H723xx 1
#define CONFIG_HEAP_COLORATION 1
#define CONFIG_ARMV7M_SYSTICK 1
#define CONFIG_ARMV7M_ITCM 1
#define H7_MOCK_CUSTOM_LL_USART 1
#define H7_MOCK_CUSTOM_LL_LPUART 1
#define H7_MOCK_CUSTOM_LL_EXTI 1
#define H7_MOCK_CUSTOM_LL_GPIO 1
#define H7_MOCK_CUSTOM_LL_SYSTEM 1

#include "h7_test_common.h"

#include <nuttx/irq.h>
#include <nuttx/typed/backend/gpio.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/provider.h>
#include <arch/chip/irq.h>
#include <arch/chip/stm32h7_cache.h>
#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_gpio.h>
#include <arch/chip/stm32h7_gpio_driver.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_mpu.h>
#include <arch/chip/stm32h7_rcc.h>
#include <arch/chip/stm32h7_syscfg.h>
#include <arch/chip/stm32h7_uart_early.h>
#include <arch/chip/stm32h7_variant.h>
#include <stm32h7xx_ll_bus.h>
#include <stm32h7xx_ll_exti.h>
#include <stm32h7xx_ll_gpio.h>
#include <stm32h7xx_ll_lpuart.h>
#include <stm32h7xx_ll_rcc.h>
#include <stm32h7xx_ll_system.h>
#include <stm32h7xx_ll_usart.h>
#include <nuttx/cache.h>

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* ==================== Shared Barrier / NVIC Event Trace ==================== */
typedef enum w1_trace_evt
{
  EVT_NONE = 0,
  EVT_DSB,
  EVT_ISB,
  EVT_DMB,
  EVT_NVIC_DISABLE,
  EVT_NVIC_ENABLE,
  EVT_NVIC_CLEAR_PENDING,
  EVT_NVIC_SET_PRIO,
  EVT_IRQ_ATTACH,
  EVT_IRQ_DETACH,
  EVT_EXTI_CLEAR_FLAG
} w1_trace_evt;

static w1_trace_evt g_w1_trace[64];
static size_t       g_w1_trace_len;

static void w1_trace_reset(void)
{
  g_w1_trace_len = 0u;
  memset(g_w1_trace, 0, sizeof(g_w1_trace));
}

static void w1_trace_push(w1_trace_evt evt)
{
  if (g_w1_trace_len < (sizeof(g_w1_trace) / sizeof(g_w1_trace[0])))
    {
      g_w1_trace[g_w1_trace_len++] = evt;
    }
}

static void w1_dsb(void) { w1_trace_push(EVT_DSB); }
static void w1_isb(void) { w1_trace_push(EVT_ISB); }
static void w1_dmb(void) { w1_trace_push(EVT_DMB); }

#define __DSB() w1_dsb()
#define __ISB() w1_isb()
#define __DMB() w1_dmb()

/* ==================== PRIMASK Simulation (P1-1 / P1-2) ==================== */
static uint32_t g_w1_primask;
static uint32_t g_w1_primask_enter_cnt;
static uint32_t g_w1_primask_exit_cnt;

static uint32_t w1_get_primask(void) { return g_w1_primask; }
static void w1_disable_irq(void)
{
  g_w1_primask = 1u;
  g_w1_primask_enter_cnt++;
}
static void w1_set_primask(uint32_t pm)
{
  g_w1_primask = pm;
  if (pm == 0u)
    {
      g_w1_primask_exit_cnt++;
    }
}

#define __get_PRIMASK()  w1_get_primask()
#define __disable_irq()  w1_disable_irq()
#define __set_PRIMASK(x) w1_set_primask((x))

/* ==================== GPIO / HAL / LL Constants ==================== */
#define GPIO_MODE_INPUT          0u
#define GPIO_MODE_OUTPUT_PP      1u
#define GPIO_MODE_OUTPUT_OD      2u
#define GPIO_MODE_AF_PP          3u
#define GPIO_MODE_AF_OD          4u
#define GPIO_MODE_ANALOG         5u
#define GPIO_NOPULL              0UL
#define GPIO_PULLUP              1UL
#define GPIO_PULLDOWN            2UL
#define GPIO_SPEED_FREQ_LOW      0UL
#define GPIO_SPEED_FREQ_VERY_HIGH 3UL
#define GPIO_PIN_RESET           0u
#define GPIO_PIN_SET             1u
#define GPIO_PIN_0               ((uint16_t)0x0001u)
#define GPIO_PIN_1               ((uint16_t)0x0002u)
#define GPIO_PIN_2               ((uint16_t)0x0004u)
#define GPIO_PIN_15              ((uint16_t)0x8000u)
#define GPIO_PIN_All             ((uint16_t)0xFFFFu)

#define SYSCFG_SWITCH_PA0          0u
#define SYSCFG_SWITCH_PA1          1u
#define SYSCFG_SWITCH_PC2          2u
#define SYSCFG_SWITCH_PC3          3u
#define SYSCFG_SWITCH_PA0_CLOSE    0x10u
#define SYSCFG_SWITCH_PA0_OPEN     0x20u
#define SYSCFG_SWITCH_PA1_CLOSE    0x11u
#define SYSCFG_SWITCH_PA1_OPEN     0x21u
#define SYSCFG_SWITCH_PC2_CLOSE    0x12u
#define SYSCFG_SWITCH_PC2_OPEN     0x22u
#define SYSCFG_SWITCH_PC3_CLOSE    0x13u
#define SYSCFG_SWITCH_PC3_OPEN     0x23u

typedef struct
{
  uint32_t Pin;
  uint32_t Mode;
  uint32_t Pull;
  uint32_t Speed;
  uint32_t Alternate;
} GPIO_InitTypeDef;

static GPIO_TypeDef g_w1_gpio_ports[STM32H7_GPIO_PORT_COUNT];
#define GPIOA (&g_w1_gpio_ports[0])
#define GPIOB (&g_w1_gpio_ports[1])
#define GPIOC (&g_w1_gpio_ports[2])
#define GPIOD (&g_w1_gpio_ports[3])
#define GPIOE (&g_w1_gpio_ports[4])
#define GPIOF (&g_w1_gpio_ports[5])
#define GPIOG (&g_w1_gpio_ports[6])
#define GPIOH (&g_w1_gpio_ports[7])
#define GPIOJ (&g_w1_gpio_ports[9])
#define GPIOK (&g_w1_gpio_ports[10])

/* ==================== 1. Early UART Unit Under Test ==================== */
static uint32_t g_eu_core_hz = UINT32_C(120000000);
static uint32_t g_eu_ker_hz  = UINT32_C(120000000);
static uint32_t g_eu_last_presc;
static uint32_t g_eu_txe_calls;
static uint32_t g_eu_txe_unlocked_violations;
static uint32_t g_eu_tc_calls;
static uint32_t g_eu_tc_unlocked_violations;
static uint32_t g_eu_tx_bytes;
static uint8_t  g_eu_last_tx_byte;
static uint32_t g_eu_disable_calls;
static uint32_t g_eu_rcc_claim_calls;
static uint32_t g_eu_rcc_release_calls;
static uint32_t g_eu_gpio_claim_calls;
static uint32_t g_eu_gpio_release_calls;
static uint32_t g_eu_enabled_flag = 1u;
static uint32_t g_eu_dir_flag     = LL_USART_DIRECTION_TX;
static uint32_t g_eu_txe_ready_at = 1u;
static uint32_t g_eu_tc_ready_at  = 1u;
static void (*g_eu_on_txe)(uint32_t call_idx);
static void (*g_eu_on_tc)(uint32_t call_idx);

static void eu_ll_usart_cfg_char(USART_TypeDef *u, uint32_t w, uint32_t p, uint32_t s)
{
  (void)u; (void)w; (void)p; (void)s;
}
static void eu_ll_usart_set_presc(USART_TypeDef *u, uint32_t presc)
{
  (void)u;
  g_eu_last_presc = presc;
}
static void eu_ll_usart_set_baud(USART_TypeDef *u, uint32_t clk, uint32_t presc,
                                 uint32_t os, uint32_t baud)
{
  (void)clk; (void)presc; (void)os;
  u->BRR = baud;
}
static void eu_ll_usart_set_dir(USART_TypeDef *u, uint32_t d)
{
  u->CR1 = (u->CR1 & ~LL_USART_DIRECTION_TX) | d;
  g_eu_dir_flag = d;
}
static uint32_t eu_ll_usart_get_dir(const USART_TypeDef *u)
{
  (void)u;
  return g_eu_dir_flag;
}
static void eu_ll_usart_enable(USART_TypeDef *u)
{
  u->CR1 |= 1u;
  g_eu_enabled_flag = 1u;
}
static uint32_t eu_ll_usart_is_enabled(const USART_TypeDef *u)
{
  (void)u;
  return g_eu_enabled_flag;
}
static void eu_ll_usart_disable(USART_TypeDef *u)
{
  u->CR1 &= ~1u;
  g_eu_enabled_flag = 0u;
  g_eu_disable_calls++;
}
static uint32_t eu_ll_usart_is_txe(const USART_TypeDef *u)
{
  (void)u;
  g_eu_txe_calls++;
  if (g_w1_primask == 0u)
    {
      g_eu_txe_unlocked_violations++;
    }
  if (g_eu_on_txe != NULL)
    {
      g_eu_on_txe(g_eu_txe_calls);
    }
  return (g_eu_txe_calls >= g_eu_txe_ready_at) ? 1u : 0u;
}
static uint32_t eu_ll_usart_is_tc(const USART_TypeDef *u)
{
  (void)u;
  g_eu_tc_calls++;
  if (g_w1_primask == 0u)
    {
      g_eu_tc_unlocked_violations++;
    }
  if (g_eu_on_tc != NULL)
    {
      g_eu_on_tc(g_eu_tc_calls);
    }
  return (g_eu_tc_calls >= g_eu_tc_ready_at) ? 1u : 0u;
}
static void eu_ll_usart_tx8(USART_TypeDef *u, uint8_t b)
{
  u->TDR = b;
  g_eu_last_tx_byte = b;
  g_eu_tx_bytes++;
}
static void eu_ll_lpuart_set_baud(USART_TypeDef *u, uint32_t clk,
                                  uint32_t presc, uint32_t baud)
{
  (void)clk; (void)presc;
  u->BRR = baud;
}

static uint32_t eu_core_clock_hz(void) { return g_eu_core_hz; }
static uint32_t eu_periph_clock_hz(uint64_t sel) { (void)sel; return g_eu_ker_hz; }
static bool eu_rcc_claim(uint8_t bg, uint32_t m)
{
  (void)bg; (void)m;
  g_eu_rcc_claim_calls++;
  return true;
}
static void eu_rcc_release(uint8_t bg, uint32_t m)
{
  (void)bg; (void)m;
  g_eu_rcc_release_calls++;
}
static bool eu_pin_spec_valid(stm32h7_pin_spec s)
{
  return (s & STM32H7_PIN_SPEC_RESERVED_MASK) == 0u &&
         stm32h7_pin_port(s) < STM32H7_GPIO_PORT_COUNT &&
         stm32h7_pin_port(s) != 8u;
}
static GPIO_TypeDef *eu_port_by_index(uint32_t idx)
{
  return (idx < STM32H7_GPIO_PORT_COUNT && idx != 8u) ? &g_w1_gpio_ports[idx] : NULL;
}
static os_result eu_gpio_claim(stm32h7_pin_spec s)
{
  (void)s;
  g_eu_gpio_claim_calls++;
  return OS_RESULT_OK;
}
static void eu_gpio_release(uint32_t p, uint32_t m)
{
  (void)p; (void)m;
  g_eu_gpio_release_calls++;
}

#define LL_USART_ConfigCharacter       eu_ll_usart_cfg_char
#define LL_USART_SetPrescaler          eu_ll_usart_set_presc
#define LL_USART_SetBaudRate           eu_ll_usart_set_baud
#define LL_USART_SetTransferDirection  eu_ll_usart_set_dir
#define LL_USART_GetTransferDirection  eu_ll_usart_get_dir
#define LL_USART_Enable                eu_ll_usart_enable
#define LL_USART_IsEnabled             eu_ll_usart_is_enabled
#define LL_USART_Disable               eu_ll_usart_disable
#define LL_USART_IsActiveFlag_TXE_TXFNF eu_ll_usart_is_txe
#define LL_USART_IsActiveFlag_TC       eu_ll_usart_is_tc
#define LL_USART_TransmitData8         eu_ll_usart_tx8
#define LL_LPUART_ConfigCharacter      eu_ll_usart_cfg_char
#define LL_LPUART_SetPrescaler         eu_ll_usart_set_presc
#define LL_LPUART_SetBaudRate          eu_ll_lpuart_set_baud
#define LL_LPUART_SetTransferDirection eu_ll_usart_set_dir
#define LL_LPUART_Enable               eu_ll_usart_enable
#define stm32h7_variant_core_clock_hz  eu_core_clock_hz
#define stm32h7_periph_clock_hz        eu_periph_clock_hz
#define stm32h7_rcc_claim_early_clock  eu_rcc_claim
#define stm32h7_rcc_release_early_clock eu_rcc_release
#define stm32h7_pin_spec_valid         eu_pin_spec_valid
#define stm32h7_gpio_port_by_index     eu_port_by_index
#define stm32h7_gpio_claim_early_pin   eu_gpio_claim
#define stm32h7_gpio_release_early_pin eu_gpio_release
#define stm32h7_early_uart_release     w1_early_uart_release
#define stm32h7_early_uart_notify_driver_active w1_early_uart_notify_driver_active

#include <stm32h7_uart_early.c>

#undef LL_USART_ConfigCharacter
#undef LL_USART_SetPrescaler
#undef LL_USART_SetBaudRate
#undef LL_USART_SetTransferDirection
#undef LL_USART_GetTransferDirection
#undef LL_USART_Enable
#undef LL_USART_IsEnabled
#undef LL_USART_Disable
#undef LL_USART_IsActiveFlag_TXE_TXFNF
#undef LL_USART_IsActiveFlag_TC
#undef LL_USART_TransmitData8
#undef LL_LPUART_ConfigCharacter
#undef LL_LPUART_SetPrescaler
#undef LL_LPUART_SetBaudRate
#undef LL_LPUART_SetTransferDirection
#undef LL_LPUART_Enable
#undef stm32h7_variant_core_clock_hz
#undef stm32h7_periph_clock_hz
#undef stm32h7_rcc_claim_early_clock
#undef stm32h7_rcc_release_early_clock
#undef stm32h7_pin_spec_valid
#undef stm32h7_gpio_port_by_index
#undef stm32h7_gpio_claim_early_pin
#undef stm32h7_gpio_release_early_pin

/* ==================== 2. Cache + MPU + Memory UUTs ==================== */
typedef struct
{
  volatile uint32_t TYPE;
  volatile uint32_t CTRL;
  volatile uint32_t RNR;
  volatile uint32_t RBAR;
  volatile uint32_t RASR;
} MPU_Type;

typedef struct
{
  volatile uint32_t CCR;
  volatile uint32_t CACR;
} SCB_Type;

#define MPU_TYPE_DREGION_Pos          8u
#define MPU_TYPE_DREGION_Msk          (UINT32_C(0xFF) << MPU_TYPE_DREGION_Pos)
#define MPU_CTRL_ENABLE_Msk           UINT32_C(0x00000001)
#define MPU_CTRL_PRIVDEFENA_Msk       UINT32_C(0x00000004)
#define MPU_RASR_ENABLE_Msk           UINT32_C(0x00000001)
#define MPU_RASR_SIZE_Pos             1u
#define MPU_RASR_SIZE_Msk             (UINT32_C(0x1F) << MPU_RASR_SIZE_Pos)
#define MPU_RASR_SRD_Pos              8u
#define MPU_RASR_SRD_Msk              (UINT32_C(0xFF) << MPU_RASR_SRD_Pos)
#define MPU_RASR_B_Pos                16u
#define MPU_RASR_B_Msk                (UINT32_C(1) << MPU_RASR_B_Pos)
#define MPU_RASR_C_Pos                17u
#define MPU_RASR_C_Msk                (UINT32_C(1) << MPU_RASR_C_Pos)
#define MPU_RASR_S_Pos                18u
#define MPU_RASR_S_Msk                (UINT32_C(1) << MPU_RASR_S_Pos)
#define MPU_RASR_TEX_Pos              19u
#define MPU_RASR_TEX_Msk              (UINT32_C(0x7) << MPU_RASR_TEX_Pos)
#define MPU_RASR_AP_Pos               24u
#define MPU_RASR_AP_Msk               (UINT32_C(0x7) << MPU_RASR_AP_Pos)
#define MPU_RASR_XN_Pos               28u
#define MPU_RASR_XN_Msk               (UINT32_C(1) << MPU_RASR_XN_Pos)

#define SCB_CCR_DC_Msk                (UINT32_C(1) << 16)
#define SCB_CCR_IC_Msk                (UINT32_C(1) << 17)
#define SCB_CACR_SIWT_Msk             (UINT32_C(1) << 0)
#define SCB_CACR_FORCEWT_Msk          (UINT32_C(1) << 2)

#define MPU_REGION_DISABLE            0u
#define MPU_REGION_ENABLE             1u
#define MPU_REGION_NUMBER0            0u
#define MPU_REGION_NUMBER1            1u
#define MPU_REGION_NUMBER2            2u
#define MPU_REGION_NUMBER3            3u
#define MPU_REGION_NUMBER4            4u
#define MPU_REGION_NUMBER5            5u
#define MPU_REGION_NUMBER8            8u
#define MPU_REGION_NUMBER9            9u
#define MPU_REGION_NUMBER10           10u
#define MPU_REGION_NUMBER11           11u
#define MPU_REGION_NUMBER12           12u
#define MPU_REGION_NUMBER13           13u
#define MPU_REGION_SIZE_4KB           11u
#define MPU_REGION_SIZE_64KB          15u
#define MPU_REGION_SIZE_128KB         16u
#define MPU_REGION_SIZE_512KB         18u
#define MPU_REGION_SIZE_1MB           19u
#define MPU_REGION_SIZE_2MB           20u
#define MPU_REGION_SIZE_4MB           21u
#define MPU_REGION_SIZE_8MB           22u
#define MPU_REGION_SIZE_16MB          23u
#define MPU_REGION_SIZE_32MB          24u
#define MPU_REGION_SIZE_64MB          25u
#define MPU_REGION_SIZE_128MB         26u
#define MPU_REGION_SIZE_256MB         27u
#define MPU_REGION_SIZE_512MB         28u
#define MPU_REGION_SIZE_4GB           31u
#define MPU_REGION_NO_ACCESS          0u
#define MPU_REGION_FULL_ACCESS        3u
#define MPU_REGION_PRIV_RO_URO        6u
#define MPU_INSTRUCTION_ACCESS_ENABLE  0u
#define MPU_INSTRUCTION_ACCESS_DISABLE 1u
#define MPU_TEX_LEVEL0                0u
#define MPU_TEX_LEVEL1                1u
#define MPU_ACCESS_NOT_CACHEABLE      0u
#define MPU_ACCESS_CACHEABLE          1u
#define MPU_ACCESS_NOT_BUFFERABLE     0u
#define MPU_ACCESS_BUFFERABLE         1u
#define MPU_ACCESS_NOT_SHAREABLE      0u
#define MPU_ACCESS_SHAREABLE          1u

typedef struct
{
  uint8_t  Enable;
  uint8_t  Number;
  uint32_t BaseAddress;
  uint8_t  Size;
  uint8_t  SubRegionDisable;
  uint8_t  TypeExtField;
  uint32_t AccessPermission;
  uint8_t  DisableExec;
  uint8_t  IsShareable;
  uint8_t  IsCacheable;
  uint8_t  IsBufferable;
} MPU_Region_InitTypeDef;

static MPU_Type g_w1_mpu_regs;
static uint32_t g_w1_mpu_cur_rnr;
static uint32_t g_w1_mpu_slot_rbar[16];
static uint32_t g_w1_mpu_slot_rasr[16];
static SCB_Type g_w1_scb_regs;

static uint32_t g_w1_dcache_clean_calls;
static uintptr_t g_w1_dcache_clean_start;
static uintptr_t g_w1_dcache_clean_end;
static uint32_t g_w1_dcache_clean_all_calls;
static uint32_t g_w1_dcache_inv_calls;
static uint32_t g_w1_dcache_flush_calls;
static uint32_t g_w1_dcache_flush_all_calls;
static uint32_t g_w1_icache_inv_all_calls;
static uint32_t g_w1_mpu_disable_calls;
static bool     g_w1_mpu_ctrl_always_on;

static void w1_mpu_sync(void)
{
  uint32_t old_r = g_w1_mpu_cur_rnr & 0x0Fu;
  uint32_t new_r = g_w1_mpu_regs.RNR & 0x0Fu;

  g_w1_mpu_slot_rbar[old_r] = g_w1_mpu_regs.RBAR;
  g_w1_mpu_slot_rasr[old_r] = g_w1_mpu_regs.RASR;
  if (new_r != old_r)
    {
      g_w1_mpu_regs.RBAR = g_w1_mpu_slot_rbar[new_r];
      g_w1_mpu_regs.RASR = g_w1_mpu_slot_rasr[new_r];
      g_w1_mpu_cur_rnr = new_r;
    }
}

static MPU_Type *w1_mpu_ptr(void)
{
  w1_mpu_sync();
  return &g_w1_mpu_regs;
}

static void w1_mpu_reset(void)
{
  memset(&g_w1_mpu_regs, 0, sizeof(g_w1_mpu_regs));
  memset(g_w1_mpu_slot_rbar, 0, sizeof(g_w1_mpu_slot_rbar));
  memset(g_w1_mpu_slot_rasr, 0, sizeof(g_w1_mpu_slot_rasr));
  memset(&g_w1_scb_regs, 0, sizeof(g_w1_scb_regs));
  g_w1_mpu_cur_rnr = 0u;
  g_w1_mpu_regs.TYPE = 16u << MPU_TYPE_DREGION_Pos;
  g_w1_mpu_regs.CTRL = MPU_CTRL_ENABLE_Msk | MPU_CTRL_PRIVDEFENA_Msk;
  g_w1_scb_regs.CCR  = SCB_CCR_DC_Msk | SCB_CCR_IC_Msk;
  g_w1_dcache_clean_calls     = 0u;
  g_w1_dcache_clean_start     = 0u;
  g_w1_dcache_clean_end       = 0u;
  g_w1_dcache_clean_all_calls = 0u;
  g_w1_dcache_inv_calls       = 0u;
  g_w1_dcache_flush_calls     = 0u;
  g_w1_dcache_flush_all_calls = 0u;
  g_w1_icache_inv_all_calls   = 0u;
  g_w1_mpu_disable_calls      = 0u;
  g_w1_mpu_ctrl_always_on     = true;
  g_w1_primask                = 0u;
}

static uint32_t w1_pack_rasr(const MPU_Region_InitTypeDef *reg)
{
  return ((uint32_t)reg->DisableExec << MPU_RASR_XN_Pos) |
         ((reg->AccessPermission & 0x7u) << MPU_RASR_AP_Pos) |
         (((uint32_t)reg->TypeExtField & 0x7u) << MPU_RASR_TEX_Pos) |
         (((uint32_t)reg->IsShareable & 1u) << MPU_RASR_S_Pos) |
         (((uint32_t)reg->IsCacheable & 1u) << MPU_RASR_C_Pos) |
         (((uint32_t)reg->IsBufferable & 1u) << MPU_RASR_B_Pos) |
         ((uint32_t)reg->SubRegionDisable << MPU_RASR_SRD_Pos) |
         (((uint32_t)reg->Size & 0x1Fu) << MPU_RASR_SIZE_Pos) |
         ((uint32_t)reg->Enable & 1u);
}

static void w1_hal_mpu_config_region(MPU_Region_InitTypeDef *reg)
{
  uint32_t idx = (uint32_t)reg->Number & 0x0Fu;

  w1_mpu_sync();
  if ((g_w1_mpu_regs.CTRL & MPU_CTRL_ENABLE_Msk) == 0u)
    {
      g_w1_mpu_ctrl_always_on = false;
    }
  g_w1_mpu_slot_rbar[idx] = reg->BaseAddress;
  g_w1_mpu_slot_rasr[idx] = w1_pack_rasr(reg);
  if (g_w1_mpu_cur_rnr == idx)
    {
      g_w1_mpu_regs.RBAR = g_w1_mpu_slot_rbar[idx];
      g_w1_mpu_regs.RASR = g_w1_mpu_slot_rasr[idx];
    }
}

__attribute__((unused)) static void w1_hal_mpu_disable(void)
{
  g_w1_mpu_disable_calls++;
  g_w1_mpu_regs.CTRL &= ~MPU_CTRL_ENABLE_Msk;
  g_w1_mpu_ctrl_always_on = false;
}

static void w1_clean_dcache(uintptr_t s, uintptr_t e)
{
  g_w1_dcache_clean_calls++;
  g_w1_dcache_clean_start = s;
  g_w1_dcache_clean_end   = e;
}
static void w1_clean_dcache_all(void) { g_w1_dcache_clean_all_calls++; }
static void w1_inv_dcache(uintptr_t s, uintptr_t e)
{
  (void)s; (void)e;
  g_w1_dcache_inv_calls++;
}
static void w1_flush_dcache(uintptr_t s, uintptr_t e)
{
  (void)s; (void)e;
  g_w1_dcache_flush_calls++;
}
static void w1_flush_dcache_all(void)
{
  if ((g_w1_mpu_regs.CTRL & MPU_CTRL_ENABLE_Msk) == 0u)
    {
      g_w1_mpu_ctrl_always_on = false;
    }
  g_w1_dcache_flush_all_calls++;
}
static void w1_inv_icache_all(void) { g_w1_icache_inv_all_calls++; }

const stm32h7_mpu_region_desc *stm32h7_variant_mpu_regions(size_t *out_count)
{
  if (out_count != NULL)
    {
      *out_count = 0u;
    }
  return NULL;
}

#define MPU                      w1_mpu_ptr()
#define SCB                      (&g_w1_scb_regs)
#define HAL_MPU_ConfigRegion     w1_hal_mpu_config_region
#define HAL_MPU_Disable          w1_hal_mpu_disable
#define up_clean_dcache          w1_clean_dcache
#define up_clean_dcache_all      w1_clean_dcache_all
#define up_invalidate_dcache     w1_inv_dcache
#define up_flush_dcache          w1_flush_dcache
#define up_flush_dcache_all      w1_flush_dcache_all
#define up_invalidate_icache_all w1_inv_icache_all

#include <stm32h7_cache.c>
#include <stm32h7_mpu.c>

/* Capture memory topology submitted by stm32h7_memory.c */
static os_memory_window g_w1_topo_wins[16];
static uint32_t         g_w1_topo_win_cnt;
static os_dma_heap_desc g_w1_topo_heap0;
static os_memory_window g_w1_refreshed_win;

static os_result w1_validate_heap_tbl(const os_onchip_heap_table_header *t)
{
  (void)t;
  return OS_RESULT_OK;
}
static os_result w1_set_mem_topo(const os_memory_topology *topo)
{
  uint32_t n = topo->window_count;
  if (n > 16u) { n = 16u; }
  memcpy(g_w1_topo_wins, topo->windows, n * sizeof(os_memory_window));
  g_w1_topo_win_cnt = topo->window_count;
  if (topo->heap_count > 0u && topo->heaps != NULL)
    {
      g_w1_topo_heap0 = topo->heaps[0];
    }
  return OS_RESULT_OK;
}
static os_result w1_apply_onchip_heaps(const os_onchip_heap_table_header *t)
{
  (void)t;
  return OS_RESULT_OK;
}
static os_result w1_update_win_policy(uintptr_t base, size_t size,
                                      uint8_t access, uint8_t policy,
                                      uint16_t line)
{
  g_w1_refreshed_win.cpu_base         = base;
  g_w1_refreshed_win.size             = size;
  g_w1_refreshed_win.access           = access;
  g_w1_refreshed_win.cache_policy     = policy;
  g_w1_refreshed_win.cache_line_bytes = line;
  return OS_RESULT_OK;
}
static void w1_set_mem_sync_hook(os_platform_memory_sync_fn fn) { (void)fn; }

#define os_dma_validate_onchip_heap_table w1_validate_heap_tbl
#define os_dma_set_memory_topology        w1_set_mem_topo
#define os_dma_apply_onchip_heaps         w1_apply_onchip_heaps
#define os_dma_update_window_policy       w1_update_win_policy
#define os_platform_set_memory_sync_hook  w1_set_mem_sync_hook

#include <stm32h7_memory.c>

#undef os_dma_validate_onchip_heap_table
#undef os_dma_set_memory_topology
#undef os_dma_apply_onchip_heaps
#undef os_dma_update_window_policy
#undef os_platform_set_memory_sync_hook
#undef MPU
#undef SCB
#undef HAL_MPU_ConfigRegion
#undef HAL_MPU_Disable
#undef up_clean_dcache
#undef up_clean_dcache_all
#undef up_invalidate_dcache
#undef up_flush_dcache
#undef up_flush_dcache_all
#undef up_invalidate_icache_all

/* ==================== 3. Heap Allocator UUT (P2-1) ==================== */
uint8_t g_w1_eram_base[64];
#define g_idle_topstack  g_w1_top_under_sym
#define _eram            g_w1_eram_base
#define up_allocate_heap w1_allocate_heap_under
const uintptr_t g_w1_top_under_sym = (uintptr_t)(g_w1_eram_base + 32u);
#include <stm32_allocateheap.c>
#undef g_idle_topstack
#undef _eram
#undef up_allocate_heap

#define g_idle_topstack  g_w1_top_eq_sym
#define _eram            g_w1_eram_base
#define up_allocate_heap w1_allocate_heap_eq
const uintptr_t g_w1_top_eq_sym = (uintptr_t)g_w1_eram_base;
#include <stm32_allocateheap.c>
#undef g_idle_topstack
#undef _eram
#undef up_allocate_heap

/* ==================== 4. SYSCFG UUT (P2-6) ==================== */
static uint32_t g_w1_cmpcr_calls;
static uint32_t g_w1_cmpcr_ready_at;
static uint32_t g_w1_analog_sw_calls;
static uint32_t g_w1_analog_sw_last_id;
static uint32_t g_w1_analog_sw_last_state;

static uint32_t w1_ll_syscfg_cmpcr(void)
{
  g_w1_cmpcr_calls++;
  return (g_w1_cmpcr_ready_at > 0u && g_w1_cmpcr_calls >= g_w1_cmpcr_ready_at)
             ? 1u : 0u;
}
static void w1_hal_enable_comp_cell(void) {}
static void w1_hal_syscfg_analog_sw(uint32_t id, uint32_t st)
{
  g_w1_analog_sw_calls++;
  g_w1_analog_sw_last_id    = id;
  g_w1_analog_sw_last_state = st;
}
static void w1_ll_syscfg_fmp_en(uint32_t m)  { (void)m; }
static void w1_ll_syscfg_fmp_dis(uint32_t m) { (void)m; }
static uint32_t g_w1_exti_src_port[16];
static void w1_ll_syscfg_set_exti_src(uint32_t p, uint32_t l)
{
  if (l < 16u) { g_w1_exti_src_port[l] = p; }
}

os_result stm32h7_rcc_enable_csi(uint32_t timeout_ms)
{
  (void)timeout_ms;
  return OS_RESULT_OK;
}

#define LL_SYSCFG_IsActiveFlag_CMPCR     w1_ll_syscfg_cmpcr
#define HAL_EnableCompensationCell       w1_hal_enable_comp_cell
#define HAL_SYSCFG_AnalogSwitchConfig    w1_hal_syscfg_analog_sw
#define LL_SYSCFG_EnableFastModePlus     w1_ll_syscfg_fmp_en
#define LL_SYSCFG_DisableFastModePlus    w1_ll_syscfg_fmp_dis
#define LL_SYSCFG_SetEXTISource          w1_ll_syscfg_set_exti_src
#define stm32h7_enable_io_compensation   w1_enable_io_compensation

#include <stm32h7_syscfg.c>

#undef stm32h7_enable_io_compensation

/* ==================== 5. Tick UUT (P2-7 / R2-P2-2) ==================== */
typedef struct
{
  volatile uint32_t CYCCNT;
} DWT_Type;

static DWT_Type g_w1_dwt;
static uint32_t g_w1_sys_core_clock = UINT32_C(64000000);
static uint32_t g_w1_tick_prio;
static struct timer_lowerhalf_s *g_w1_registered_timer;
static struct timer_lowerhalf_s *g_w1_systick_ret;

#define NVIC_SYSH_PRIORITY_DEFAULT 0x80u

struct timer_lowerhalf_s *systick_initialize(bool coreclk,
                                             unsigned int freq,
                                             int minor)
{
  (void)coreclk; (void)freq; (void)minor;
  return g_w1_systick_ret;
}

void up_timer_set_lowerhalf(struct timer_lowerhalf_s *lower)
{
  g_w1_registered_timer = lower;
}

#define DWT                           (&g_w1_dwt)
#define SystemCoreClock               g_w1_sys_core_clock
#define uwTickPrio                    g_w1_tick_prio
#define HAL_GetTick                   w1_tick_HAL_GetTick
#define stm32h7_variant_core_clock_hz eu_core_clock_hz

#include <stm32h7_tick.c>

#undef DWT
#undef SystemCoreClock
#undef uwTickPrio
#undef HAL_GetTick
#undef stm32h7_variant_core_clock_hz

/* ==================== 6. Clock Query & PLL3R UUT ==================== */
#define HSI_VALUE                     UINT32_C(64000000)
#define CSI_VALUE                     UINT32_C(4000000)
#define HSE_VALUE                     UINT32_C(25000000)
#define HSI48_VALUE                   UINT32_C(48000000)
#define LSE_VALUE                     UINT32_C(32768)
#define RCC_CR_HSIDIV_Pos             3u
#define RCC_FLAG_HSIRDY               (UINT32_C(1) << 2)
#define RCC_FLAG_HSIDIV               (UINT32_C(1) << 3)
#define RCC_FLAG_CSIRDY               (UINT32_C(1) << 4)
#define RCC_FLAG_HSI48RDY             (UINT32_C(1) << 5)
#define RCC_FLAG_LSERDY               (UINT32_C(1) << 6)
#define RCC_FLAG_PLLRDY               (UINT32_C(1) << 7)
#define RCC_FLAG_PLL2RDY              (UINT32_C(1) << 8)
#define RCC_FLAG_PLL3RDY              (UINT32_C(1) << 9)
#define RCC_CLKPSOURCE_CSI            2u
#define RCC_CLKPSOURCE_HSE            3u
#define RCC_PERIPHCLK_USART16         (UINT64_C(1) << 5)
#define RCC_PERIPHCLK_USART234578     (UINT64_C(1) << 6)
#define RCC_PERIPHCLK_LPUART1         (UINT64_C(1) << 7)
#define RCC_PERIPHCLK_SPI123          (UINT64_C(1) << 8)
#define RCC_PERIPHCLK_SPI45           (UINT64_C(1) << 9)
#define RCC_PERIPHCLK_SPI6            (UINT64_C(1) << 10)
#define RCC_PERIPHCLK_FMC             (UINT64_C(1) << 11)
#define RCC_PERIPHCLK_I2C4            (UINT64_C(1) << 12)
#define RCC_PERIPHCLK_SDMMC           (UINT64_C(1) << 13)
#define RCC_PERIPHCLK_ADC             (UINT64_C(1) << 14)
#define RCC_PERIPHCLK_FDCAN           (UINT64_C(1) << 15)
#define RCC_PERIPHCLK_RNG             (UINT64_C(1) << 16)
#define RCC_PERIPHCLK_USB             (UINT64_C(1) << 17)
#define RCC_USART16CLKSOURCE_PLL2     3u
#define RCC_USART16CLKSOURCE_PLL3     4u
#define RCC_USART16CLKSOURCE_CSI      5u
#define RCC_USART16CLKSOURCE_LSE      6u
#define RCC_USART234578CLKSOURCE_D2PCLK1 0u
#define RCC_USART234578CLKSOURCE_PLL2 1u
#define RCC_USART234578CLKSOURCE_PLL3 2u
#define RCC_USART234578CLKSOURCE_HSI  3u
#define RCC_USART234578CLKSOURCE_CSI  4u
#define RCC_USART234578CLKSOURCE_LSE  5u
#define RCC_LPUART1CLKSOURCE_D3PCLK1  0u
#define RCC_LPUART1CLKSOURCE_PLL2     1u
#define RCC_LPUART1CLKSOURCE_PLL3     2u
#define RCC_LPUART1CLKSOURCE_HSI      3u
#define RCC_LPUART1CLKSOURCE_CSI      4u
#define RCC_LPUART1CLKSOURCE_LSE      5u
#define RCC_SPI123CLKSOURCE_PLL       0u
#define RCC_SPI123CLKSOURCE_PLL2      1u
#define RCC_SPI123CLKSOURCE_PLL3      2u
#define RCC_SPI123CLKSOURCE_CLKP      3u
#define RCC_SPI45CLKSOURCE_D2PCLK2    0u
#define RCC_SPI45CLKSOURCE_PLL2       1u
#define RCC_SPI45CLKSOURCE_PLL3       2u
#define RCC_SPI45CLKSOURCE_HSI        3u
#define RCC_SPI45CLKSOURCE_CSI        4u
#define RCC_SPI45CLKSOURCE_HSE        5u
#define RCC_SPI6CLKSOURCE_D3PCLK1     0u
#define RCC_SPI6CLKSOURCE_PLL2        1u
#define RCC_SPI6CLKSOURCE_PLL3        2u
#define RCC_SPI6CLKSOURCE_HSI         3u
#define RCC_SPI6CLKSOURCE_CSI         4u
#define RCC_SPI6CLKSOURCE_HSE         5u
#define RCC_FMCCLKSOURCE_D1HCLK       0u
#define RCC_FMCCLKSOURCE_PLL          1u
#define RCC_FMCCLKSOURCE_PLL2         2u
#define RCC_FMCCLKSOURCE_CLKP         3u
#define RCC_I2C4CLKSOURCE_D3PCLK1     0u
#define RCC_I2C4CLKSOURCE_PLL3        1u
#define RCC_I2C4CLKSOURCE_HSI         2u
#define RCC_I2C4CLKSOURCE_CSI         3u
#define RCC_SDMMCCLKSOURCE_PLL        0u
#define RCC_SDMMCCLKSOURCE_PLL2       1u
#define RCC_USBCLKSOURCE_HSI48        0u
#define RCC_USBCLKSOURCE_PLL          1u
#define RCC_USBCLKSOURCE_PLL3         2u
#define RCC_RNGCLKSOURCE_HSI48        0u
#define RCC_RNGCLKSOURCE_PLL          1u
#define RCC_RNGCLKSOURCE_LSE          2u
#define RCC_RNGCLKSOURCE_LSI          3u
#define RCC_ADCCLKSOURCE_PLL2         0u
#define RCC_ADCCLKSOURCE_PLL3         1u
#define RCC_ADCCLKSOURCE_CLKP         2u
#define RCC_FDCANCLKSOURCE_HSE        0u
#define RCC_FDCANCLKSOURCE_PLL        1u
#define RCC_FDCANCLKSOURCE_PLL2       2u
#define RCC_LPTIM1CLKSOURCE_PLL3      1u
#define RCC_LPTIM2CLKSOURCE_PLL3      1u
#define RCC_LPTIM345CLKSOURCE_PLL3    1u
#define RCC_SPDIFRXCLKSOURCE_PLL3     1u

#define LL_RCC_APB1_DIV_1             0u
#define LL_RCC_APB1_DIV_2             1u
#define LL_RCC_APB1_DIV_4             2u
#define LL_RCC_APB2_DIV_1             0u
#define LL_RCC_APB2_DIV_2             1u
#define LL_RCC_APB2_DIV_4             2u
#define LL_RCC_APB3_DIV_1             0u
#define LL_RCC_APB3_DIV_2             1u
#define LL_RCC_APB3_DIV_4             2u
#define LL_RCC_APB3_DIV_8             3u
#define LL_RCC_APB3_DIV_16            4u
#define LL_RCC_APB4_DIV_1             0u
#define LL_RCC_APB4_DIV_2             1u
#define LL_RCC_APB4_DIV_4             2u
#define LL_RCC_APB4_DIV_8             3u
#define LL_RCC_APB4_DIV_16            4u
#define LL_RCC_TIM_PRESCALER_TWICE    0u
#define LL_RCC_TIM_PRESCALER_FOUR_TIMES 1u

typedef struct { uint32_t PLL1_P_Frequency, PLL1_Q_Frequency, PLL1_R_Frequency; } PLL1_ClocksTypeDef;
typedef struct { uint32_t PLL2_P_Frequency, PLL2_Q_Frequency, PLL2_R_Frequency; } PLL2_ClocksTypeDef;

static uint32_t g_cq_hclk_hz  = UINT32_C(240000000);
static uint32_t g_cq_pclk1_hz = UINT32_C(120000000);
static uint32_t g_cq_pclk2_hz = UINT32_C(120000000);
static uint32_t g_cq_apb3_div = LL_RCC_APB3_DIV_2;
static uint32_t g_cq_apb4_div = LL_RCC_APB4_DIV_4;
static uint32_t g_cq_pll3_m   = 32u; /* Reset state DIVM3 == 32! */
static uint32_t g_cq_pll3_r   = 10u;
static uint32_t g_cq_pll3_on  = 1u;
static uint32_t g_cq_pll3_rdy = 1u;
static uint32_t g_cq_pll3_fail_locks;
static uint32_t g_cq_pll3_p_en;
static uint32_t g_cq_pll3_q_en;
static uint32_t g_cq_pll3_r_en = 1u;
static uint32_t g_cq_pll3_disable_calls;
static uint32_t g_cq_pll3_enable_calls;
static uint32_t g_cq_i2c1_src;
static uint32_t g_cq_i2c4_src;
static uint32_t g_cq_adc_src;
static uint32_t g_cq_lptim1_src;
static uint32_t g_cq_lptim2_src;
static uint32_t g_cq_lptim345_src;
static uint32_t g_cq_spdifrx_src;
static stm32h7_clock_config_t g_cq_clk_cfg;

static uint32_t cq_get_hclk(void)  { return g_cq_hclk_hz; }
static uint32_t cq_get_pclk1(void) { return g_cq_pclk1_hz; }
static uint32_t cq_get_pclk2(void) { return g_cq_pclk2_hz; }
static uint32_t cq_get_d1pclk1(void) { return g_cq_hclk_hz >> g_cq_apb3_div; }
static uint32_t cq_get_d3pclk1(void) { return g_cq_hclk_hz >> g_cq_apb4_div; }
static uint32_t cq_apb1_presc(void) { return LL_RCC_APB1_DIV_2; }
static uint32_t cq_apb2_presc(void) { return LL_RCC_APB2_DIV_2; }
static uint32_t cq_tim_presc(void)  { return LL_RCC_TIM_PRESCALER_TWICE; }
static uint32_t cq_pll1q_en(void)   { return 1u; }
static uint32_t cq_pll2p_en(void)   { return 1u; }
static uint32_t cq_pll2q_en(void)   { return 1u; }
static uint32_t cq_pll2r_en(void)   { return 1u; }
static void cq_get_pll1(PLL1_ClocksTypeDef *p) { memset(p, 0, sizeof(*p)); }
static void cq_get_pll2(PLL2_ClocksTypeDef *p) { memset(p, 0, sizeof(*p)); }
static uint32_t cq_get_periph_fallback(uint64_t c) { (void)c; return 0u; }

static uint32_t cq_pll3_rdy(void) { return g_cq_pll3_rdy; }
static uint32_t cq_pll3_p(void)   { return g_cq_pll3_p_en; }
static uint32_t cq_pll3_q(void)   { return g_cq_pll3_q_en; }
static uint32_t cq_pll3_r(void)   { return g_cq_pll3_r_en; }
static uint32_t cq_pll3_get_m(void) { return g_cq_pll3_m; }
static uint32_t cq_pll3_get_r(void) { return g_cq_pll3_r; }
static void cq_pll3_dis(void)
{
  g_cq_pll3_on  = 0u;
  g_cq_pll3_rdy = 0u;
  g_cq_pll3_disable_calls++;
}
static void cq_pll3_set_r(uint32_t r) { g_cq_pll3_r = r; }
static void cq_pll3_r_enable(void) { g_cq_pll3_r_en = 1u; }
static void cq_pll3_r_disable(void) { g_cq_pll3_r_en = 0u; }
static void cq_pll3_en(void)
{
  g_cq_pll3_on = 1u;
  if (g_cq_pll3_fail_locks > 0u)
    {
      g_cq_pll3_fail_locks--;
      g_cq_pll3_rdy = 0u;
    }
  else
    {
      g_cq_pll3_rdy = 1u;
    }
  g_cq_pll3_enable_calls++;
}

#define g_stm32h7_clock_config             g_cq_clk_cfg
#define HAL_RCC_GetHCLKFreq                cq_get_hclk
#define HAL_RCC_GetPCLK1Freq               cq_get_pclk1
#define HAL_RCC_GetPCLK2Freq               cq_get_pclk2
#define HAL_RCCEx_GetD1PCLK1Freq           cq_get_d1pclk1
#define HAL_RCCEx_GetD3PCLK1Freq           cq_get_d3pclk1
#define HAL_RCCEx_GetPLL1ClockFreq         cq_get_pll1
#define HAL_RCCEx_GetPLL2ClockFreq         cq_get_pll2
#define HAL_RCCEx_GetPeriphCLKFreq         cq_get_periph_fallback
#define LL_RCC_GetAPB1Prescaler            cq_apb1_presc
#define LL_RCC_GetAPB2Prescaler            cq_apb2_presc
#define LL_RCC_GetTIMPrescaler             cq_tim_presc
#define LL_RCC_PLL1Q_IsEnabled             cq_pll1q_en
#define LL_RCC_PLL2P_IsEnabled             cq_pll2p_en
#define LL_RCC_PLL2Q_IsEnabled             cq_pll2q_en
#define LL_RCC_PLL2R_IsEnabled             cq_pll2r_en
#define LL_RCC_PLL3_IsReady                cq_pll3_rdy
#define LL_RCC_PLL3P_IsEnabled             cq_pll3_p
#define LL_RCC_PLL3Q_IsEnabled             cq_pll3_q
#define LL_RCC_PLL3R_IsEnabled             cq_pll3_r
#define LL_RCC_PLL3_GetM                   cq_pll3_get_m
#define LL_RCC_PLL3_GetR                   cq_pll3_get_r
#define LL_RCC_PLL3_Disable                cq_pll3_dis
#define LL_RCC_PLL3_SetR                   cq_pll3_set_r
#define LL_RCC_PLL3R_Enable                cq_pll3_r_enable
#define LL_RCC_PLL3R_Disable               cq_pll3_r_disable
#define LL_RCC_PLL3_Enable                 cq_pll3_en
#define __HAL_RCC_GET_HSI_DIVIDER()        0u
#define __HAL_RCC_GET_CLKP_SOURCE()        RCC_CLKPSOURCE_HSI
#define __HAL_RCC_GET_USART1_SOURCE()      RCC_USART16CLKSOURCE_D2PCLK2
#define __HAL_RCC_GET_USART2_SOURCE()      RCC_USART234578CLKSOURCE_D2PCLK1
#define __HAL_RCC_GET_LPUART1_SOURCE()     RCC_LPUART1CLKSOURCE_D3PCLK1
#define __HAL_RCC_GET_SPI123_SOURCE()      RCC_SPI123CLKSOURCE_PLL
#define __HAL_RCC_GET_SPI45_SOURCE()       RCC_SPI45CLKSOURCE_D2PCLK2
#define __HAL_RCC_GET_SPI6_SOURCE()        RCC_SPI6CLKSOURCE_D3PCLK1
#define __HAL_RCC_GET_FMC_SOURCE()         RCC_FMCCLKSOURCE_D1HCLK
#define __HAL_RCC_GET_OSPI_SOURCE()        RCC_OSPICLKSOURCE_D1HCLK
#define __HAL_RCC_GET_QSPI_SOURCE()        RCC_QSPICLKSOURCE_D1HCLK
#define __HAL_RCC_GET_SDMMC_SOURCE()       RCC_SDMMCCLKSOURCE_PLL
#define __HAL_RCC_GET_USB_SOURCE()         RCC_USBCLKSOURCE_HSI48
#define __HAL_RCC_GET_RNG_SOURCE()         RCC_RNGCLKSOURCE_HSI48
#define __HAL_RCC_GET_FDCAN_SOURCE()       RCC_FDCANCLKSOURCE_HSE
#define __HAL_RCC_GET_I2C1_SOURCE()        (g_cq_i2c1_src)
#define __HAL_RCC_GET_I2C4_SOURCE()        (g_cq_i2c4_src)
#define __HAL_RCC_GET_ADC_SOURCE()         (g_cq_adc_src)
#define __HAL_RCC_GET_LPTIM1_SOURCE()      (g_cq_lptim1_src)
#define __HAL_RCC_GET_LPTIM2_SOURCE()      (g_cq_lptim2_src)
#define __HAL_RCC_GET_LPTIM345_SOURCE()    (g_cq_lptim345_src)
#define __HAL_RCC_GET_SPDIFRX_SOURCE()     (g_cq_spdifrx_src)
#define stm32h7_clock_mark_pll3_configured w1_clock_mark_pll3_configured
#define stm32h7_clock_is_pll3_configured   w1_clock_is_pll3_configured
#define stm32h7_adc_clock_hz               w1_adc_clock_hz
#define stm32h7_fdcan_clock_hz             w1_fdcan_clock_hz

#define stm32h7_variant_core_clock_hz      eu_core_clock_hz
#include <stm32h7_clock_query.c>

/* ==================== 7. RCC Provider UUT (P2-10 / WWDG-P3-1) ==================== */
#include <stm32h7_rcc_provider.c>
#undef stm32h7_variant_core_clock_hz

/* ==================== 8. IRQ + GPIO Provider + GPIO Driver UUTs ==================== */
static bool     g_w1_nvic_enabled[256];
static uint32_t g_w1_nvic_disable_calls;
static uint32_t g_w1_nvic_enable_calls;
static uint32_t g_w1_nvic_setprio_calls;
static uint32_t g_w1_irq_attach_calls;
static uint32_t g_w1_irq_detach_calls;
static uint32_t g_w1_gpio_deinit_calls;
static uint32_t g_w1_gpio_deinit_last_mask;
static uint32_t g_w1_exti_imr;
static uint32_t g_w1_exti_rtsr;
static uint32_t g_w1_exti_ftsr;
static uint32_t g_w1_exti_pr;
static int      g_w1_dummy_gpio_dev;
static uint32_t g_w1_gpio_irq_events;

static uint32_t w1_nvic_get_enable(IRQn_Type irqn)
{
  return ((int32_t)irqn >= 0 && (uint32_t)irqn < 256u &&
          g_w1_nvic_enabled[(uint32_t)irqn]) ? 1u : 0u;
}
static void w1_nvic_disable(IRQn_Type irqn)
{
  if ((int32_t)irqn >= 0 && (uint32_t)irqn < 256u)
    {
      g_w1_nvic_enabled[(uint32_t)irqn] = false;
    }
  g_w1_nvic_disable_calls++;
  w1_trace_push(EVT_NVIC_DISABLE);
}
static void w1_nvic_enable(IRQn_Type irqn)
{
  if ((int32_t)irqn >= 0 && (uint32_t)irqn < 256u)
    {
      g_w1_nvic_enabled[(uint32_t)irqn] = true;
    }
  g_w1_nvic_enable_calls++;
  w1_trace_push(EVT_NVIC_ENABLE);
}
static void w1_nvic_clear_pending(IRQn_Type irqn)
{
  (void)irqn;
  w1_trace_push(EVT_NVIC_CLEAR_PENDING);
}
static void w1_nvic_set_prio(IRQn_Type irqn, uint32_t p, uint32_t sp)
{
  (void)irqn; (void)p; (void)sp;
  g_w1_nvic_setprio_calls++;
  w1_trace_push(EVT_NVIC_SET_PRIO);
}
typedef int (*w1_xcpt_t)(int irq, void *context, void *arg);
static int w1_irq_attach(int irq, w1_xcpt_t isr, void *arg)
{
  (void)irq; (void)isr; (void)arg;
  g_w1_irq_attach_calls++;
  w1_trace_push(EVT_IRQ_ATTACH);
  return 0;
}
static int w1_irq_detach(int irq)
{
  (void)irq;
  g_w1_irq_detach_calls++;
  w1_trace_push(EVT_IRQ_DETACH);
  return 0;
}

static void w1_hal_gpio_init(GPIO_TypeDef *p, const GPIO_InitTypeDef *i)
{
  (void)p; (void)i;
}
static void w1_hal_gpio_deinit(GPIO_TypeDef *p, uint32_t mask)
{
  (void)p;
  g_w1_gpio_deinit_calls++;
  g_w1_gpio_deinit_last_mask = mask;
}
static void w1_hal_gpio_write(GPIO_TypeDef *p, uint16_t pin, uint32_t st)
{
  if (st == GPIO_PIN_SET) { p->ODR |= pin; } else { p->ODR &= (uint32_t)~pin; }
}
static uint32_t w1_hal_gpio_read(const GPIO_TypeDef *p, uint16_t pin)
{
  return (p->ODR & pin) != 0u ? GPIO_PIN_SET : GPIO_PIN_RESET;
}
static void w1_hal_gpio_toggle(GPIO_TypeDef *p, uint16_t pin) { p->ODR ^= pin; }
static void w1_ll_gpio_set_otype(GPIO_TypeDef *p, uint32_t m, uint32_t t)
{
  (void)p; (void)m; (void)t;
}
static void w1_exti_en_it(uint32_t m)     { g_w1_exti_imr |= m; }
static void w1_exti_dis_it(uint32_t m)    { g_w1_exti_imr &= ~m; }
static uint32_t w1_exti_is_it(uint32_t m) { return (g_w1_exti_imr & m) != 0u ? 1u : 0u; }
static void w1_exti_en_rise(uint32_t m)   { g_w1_exti_rtsr |= m; }
static void w1_exti_dis_rise(uint32_t m)  { g_w1_exti_rtsr &= ~m; }
static void w1_exti_en_fall(uint32_t m)   { g_w1_exti_ftsr |= m; }
static void w1_exti_dis_fall(uint32_t m)  { g_w1_exti_ftsr &= ~m; }
static uint32_t w1_exti_is_flag(uint32_t m) { return (g_w1_exti_pr & m) != 0u ? 1u : 0u; }
static void w1_exti_clr_flag(uint32_t m)
{
  g_w1_exti_pr &= ~m;
  w1_trace_push(EVT_EXTI_CLEAR_FLAG);
}

static os_result w1_gpio_register_device(const os_device_desc *d,
                                         os_gpio_backend *hw)
{
  if (d == NULL || d->family != OS_FAMILY_GPIO)
    {
      return (os_result){ OS_TYPE_MISMATCH, OS_DOMAIN_GPIO, 0u, 0u };
    }
  if (hw != NULL)
    {
      __atomic_store_n(&hw->owner,
                       (os_gpio_dev *)(void *)&g_w1_dummy_gpio_dev,
                       __ATOMIC_RELEASE);
    }
  return OS_RESULT_OK;
}
static void w1_gpio_backend_irq_ev(os_gpio_dev *l,
                                   os_gpio_phys_edge edge,
                                   bool hi)
{
  (void)l; (void)edge; (void)hi;
  g_w1_gpio_irq_events++;
}

#define NVIC_GetEnableIRQ             w1_nvic_get_enable
#define HAL_NVIC_DisableIRQ           w1_nvic_disable
#define HAL_NVIC_EnableIRQ            w1_nvic_enable
#define HAL_NVIC_ClearPendingIRQ      w1_nvic_clear_pending
#define HAL_NVIC_SetPriority          w1_nvic_set_prio
#define irq_attach                    w1_irq_attach
#define irq_detach                    w1_irq_detach
#define stm32h7_irq                   w1_stm32h7_irq
#define stm32h7_irq_detach            w1_stm32h7_irq_detach
#define stm32h7_irq_attach_internal   w1_stm32h7_irq_attach_internal
#define stm32h7_irq_enable_internal   w1_stm32h7_irq_enable_internal
#define stm32h7_irq_disable_internal  w1_stm32h7_irq_disable_internal
#define HAL_GPIO_Init                 w1_hal_gpio_init
#define HAL_GPIO_DeInit               w1_hal_gpio_deinit
#define HAL_GPIO_WritePin             w1_hal_gpio_write
#define HAL_GPIO_ReadPin              w1_hal_gpio_read
#define HAL_GPIO_TogglePin            w1_hal_gpio_toggle
#define LL_GPIO_SetPinOutputType      w1_ll_gpio_set_otype
#define LL_EXTI_EnableIT_0_31         w1_exti_en_it
#define LL_EXTI_DisableIT_0_31        w1_exti_dis_it
#define LL_EXTI_IsEnabledIT_0_31      w1_exti_is_it
#define LL_EXTI_EnableRisingTrig_0_31 w1_exti_en_rise
#define LL_EXTI_DisableRisingTrig_0_31 w1_exti_dis_rise
#define LL_EXTI_EnableFallingTrig_0_31 w1_exti_en_fall
#define LL_EXTI_DisableFallingTrig_0_31 w1_exti_dis_fall
#define LL_EXTI_IsActiveFlag_0_31     w1_exti_is_flag
#define LL_EXTI_ClearFlag_0_31        w1_exti_clr_flag
#define stm32h7_gpio_write_claimed_pin w1_gpio_write_claimed_pin
#define os_gpio_register_device       w1_gpio_register_device
#define os_gpio_backend_irq_event     w1_gpio_backend_irq_ev

#include <stm32h7_irq_provider.c>
#include <stm32h7_gpio_provider.c>
#include <stm32h7_gpio_driver.c>

/* ==================== Test Case Implementations ==================== */
static USART_TypeDef g_eu_uart1;
static USART_TypeDef g_eu_uart2;

static void reset_early_uart_env(void)
{
  memset(&g_early_uart, 0, sizeof(g_early_uart));
  memset(&g_eu_uart1, 0, sizeof(g_eu_uart1));
  memset(&g_eu_uart2, 0, sizeof(g_eu_uart2));
  g_w1_primask                 = 0u;
  g_w1_primask_enter_cnt       = 0u;
  g_w1_primask_exit_cnt        = 0u;
  g_eu_core_hz                 = UINT32_C(120000000);
  g_eu_ker_hz                  = UINT32_C(120000000);
  g_eu_last_presc              = UINT32_MAX;
  g_eu_txe_calls               = 0u;
  g_eu_txe_unlocked_violations = 0u;
  g_eu_tc_calls                = 0u;
  g_eu_tc_unlocked_violations  = 0u;
  g_eu_tx_bytes                = 0u;
  g_eu_last_tx_byte            = 0u;
  g_eu_disable_calls           = 0u;
  g_eu_rcc_claim_calls         = 0u;
  g_eu_rcc_release_calls       = 0u;
  g_eu_gpio_claim_calls        = 0u;
  g_eu_gpio_release_calls      = 0u;
  g_eu_enabled_flag            = 1u;
  g_eu_dir_flag                = LL_USART_DIRECTION_TX;
  g_eu_txe_ready_at            = 1u;
  g_eu_tc_ready_at             = 1u;
  g_eu_on_txe                  = NULL;
  g_eu_on_tc                   = NULL;
}

static void hook_detach_on_txe_2(uint32_t call_idx)
{
  if (call_idx == 2u)
    {
      (void)stm32h7_early_uart_detach_bus_clock_locked(
          STM32H7_LL_BUS_APB1_GRP1, UINT32_C(1) << 18, NULL, NULL);
    }
}

static void hook_handoff_on_tc_1(uint32_t call_idx)
{
  if (call_idx == 1u)
    {
      w1_early_uart_release((uintptr_t)&g_eu_uart1);
    }
}

static void hook_detach_on_tc_1(uint32_t call_idx)
{
  if (call_idx == 1u)
    {
      (void)stm32h7_early_uart_detach_bus_clock_locked(
          STM32H7_LL_BUS_APB1_GRP1, UINT32_C(1) << 18, NULL, NULL);
    }
}

int test_w1_early_uart_primask_handoff_baud(void)
{
  stm32h7_early_uart_config_t cfg;
  stm32h7_pin_spec tx_pa9 = STM32H7_PIN_SPEC(0u, 9u, STM32H7_PIN_MODE_AF_PP,
                                             GPIO_NOPULL, GPIO_SPEED_FREQ_VERY_HIGH,
                                             7u, false, false);
  uint32_t saved_s0_limit;

  /* P2-4: low baud 1200 bps @ 120 MHz USART requires PRESC DIV2 (code 1) */
  reset_early_uart_env();
  memset(&cfg, 0, sizeof(cfg));
  cfg.enabled        = true;
  cfg.register_base  = (uintptr_t)&g_eu_uart1;
  cfg.baudrate       = 1200u;
  cfg.bus_group      = STM32H7_LL_BUS_APB1_GRP1;
  cfg.ll_bus_periph  = UINT32_C(1) << 18;
  cfg.hal_periph_clk = RCC_PERIPHCLK_USART234578;
  cfg.tx_pin         = tx_pa9;

  stm32h7_early_uart_init(&cfg);
  TEST_CHECK(g_early_uart.stage0_state == EARLY_S0_ACTIVE);
  TEST_CHECK(g_eu_last_presc == LL_USART_PRESCALER_DIV2);
  TEST_CHECK(g_eu_rcc_claim_calls == 1u);
  TEST_CHECK(g_eu_gpio_claim_calls == 1u);

  /* Impossible baud (5 bps @ 120 MHz -> BRR=93750 > 65535 even at DIV256) */
  reset_early_uart_env();
  cfg.baudrate = 5u;
  stm32h7_early_uart_init(&cfg);
  TEST_CHECK(g_early_uart.stage0_state == EARLY_S0_NONE);
  TEST_CHECK(g_eu_rcc_claim_calls == 1u && g_eu_rcc_release_calls == 1u);

  /* LPUART 9600 bps @ 64 MHz picks DIV2 (code 1) */
  reset_early_uart_env();
  g_eu_uart1.is_lpuart = true;
  g_eu_ker_hz = UINT32_C(64000000);
  cfg.baudrate = 9600u;
  stm32h7_early_uart_init(&cfg);
  TEST_CHECK(g_early_uart.stage0_state == EARLY_S0_ACTIVE);
  TEST_CHECK(g_eu_last_presc == LL_LPUART_PRESCALER_DIV2);

  /* P1-1: arm_lowputc polls TXE strictly inside PRIMASK and stops on detach */
  reset_early_uart_env();
  cfg.baudrate = 115200u;
  stm32h7_early_uart_init(&cfg);
  g_eu_txe_ready_at = 3u;
  arm_lowputc('Z');
  TEST_CHECK(g_eu_tx_bytes == 1u && g_eu_last_tx_byte == (uint8_t)'Z');
  TEST_CHECK(g_eu_txe_calls == 3u);
  TEST_CHECK(g_eu_txe_unlocked_violations == 0u);
  TEST_CHECK(g_w1_primask == 0u);

  g_eu_txe_calls = 0u;
  g_eu_tx_bytes  = 0u;
  g_eu_txe_ready_at = 100u;
  g_eu_on_txe = hook_detach_on_txe_2;
  arm_lowputc('X');
  TEST_CHECK(g_eu_txe_calls == 2u); /* Stopped before touching ungated reg */
  TEST_CHECK(g_eu_tx_bytes == 0u);
  TEST_CHECK(g_eu_txe_unlocked_violations == 0u);

  /* P1-1: driver_active preserves IsEnabled && DIRECTION_TX check */
  reset_early_uart_env();
  w1_early_uart_notify_driver_active((uintptr_t)&g_eu_uart2, 115200u,
                                     STM32H7_LL_BUS_APB1_GRP1, UINT32_C(1) << 19,
                                     true, true);
  g_eu_enabled_flag = 0u;
  arm_lowputc('N');
  TEST_CHECK(g_eu_tx_bytes == 0u && g_eu_txe_calls == 0u);
  g_eu_enabled_flag = 1u;
  g_eu_dir_flag = 0u;
  arm_lowputc('N');
  TEST_CHECK(g_eu_tx_bytes == 0u && g_eu_txe_calls == 0u);

  /* P1-2 + R2-P2-1: RETIRING -> HANDOFF stops TC under PRIMASK, skips
   * LL_USART_Disable, AND unconditionally releases early clock + early pin!
   */
  reset_early_uart_env();
  stm32h7_early_uart_init(&cfg);
  g_eu_tc_ready_at = 50u;
  g_eu_on_tc = hook_handoff_on_tc_1;
  stm32h7_early_uart_retire_unclaimed();
  TEST_CHECK(g_eu_tc_calls == 1u);
  TEST_CHECK(g_eu_tc_unlocked_violations == 0u);
  TEST_CHECK(g_early_uart.stage0_state == EARLY_S0_NONE);
  TEST_CHECK(g_eu_disable_calls == 0u);
  TEST_CHECK(g_eu_gpio_release_calls == 1u);
  TEST_CHECK(g_eu_rcc_release_calls == 1u); /* R2-P2-1: NO refcount leak */

  /* P1-2 + P2-4: detach_bus_clock_locked clears RETIRING -> NONE */
  reset_early_uart_env();
  stm32h7_early_uart_init(&cfg);
  g_eu_tc_ready_at = 50u;
  g_eu_on_tc = hook_detach_on_tc_1;
  stm32h7_early_uart_retire_unclaimed();
  TEST_CHECK(g_eu_tc_calls == 1u);
  TEST_CHECK(g_early_uart.stage0_state == EARLY_S0_NONE);
  TEST_CHECK(g_eu_disable_calls == 1u); /* Disabled inside detach once */

  /* P1-2: fallback from faster driver console restores stage0_poll_limit */
  reset_early_uart_env();
  cfg.baudrate = 9600u;
  stm32h7_early_uart_init(&cfg);
  saved_s0_limit = g_early_uart.stage0_poll_limit;
  w1_early_uart_notify_driver_active((uintptr_t)&g_eu_uart2, 2000000u,
                                     STM32H7_LL_BUS_APB1_GRP1, UINT32_C(1) << 19,
                                     true, true);
  TEST_CHECK(g_early_uart.console_poll_limit < saved_s0_limit);
  w1_early_uart_notify_driver_active((uintptr_t)&g_eu_uart2, 0u, 0u, 0u,
                                     false, false);
  TEST_CHECK(g_early_uart.console_regs == &g_eu_uart1);
  TEST_CHECK(!g_early_uart.driver_active);
  TEST_CHECK(g_early_uart.console_poll_limit == saved_s0_limit);

  /* R1-P2-1: releasing a distinct console UART while Stage-0 is ACTIVE restores Stage-0 */
  w1_early_uart_notify_driver_active((uintptr_t)&g_eu_uart2, 2000000u,
                                     STM32H7_LL_BUS_APB1_GRP1, UINT32_C(1) << 19,
                                     true, true);
  stm32h7_early_uart_release((uintptr_t)&g_eu_uart2);
  TEST_CHECK(g_early_uart.console_regs == &g_eu_uart1);
  TEST_CHECK(g_early_uart.console_bus_group == g_early_uart.stage0_bus_group);
  TEST_CHECK(g_early_uart.console_bus_periph == g_early_uart.stage0_bus_periph);
  TEST_CHECK(g_early_uart.console_poll_limit == saved_s0_limit);
  TEST_CHECK(!g_early_uart.driver_active);

  /* Releasing distinct console when Stage-0 is NONE clears console fields */
  stm32h7_early_uart_retire_unclaimed();
  w1_early_uart_notify_driver_active((uintptr_t)&g_eu_uart2, 2000000u,
                                     STM32H7_LL_BUS_APB1_GRP1, UINT32_C(1) << 19,
                                     true, true);
  stm32h7_early_uart_release((uintptr_t)&g_eu_uart2);
  TEST_CHECK(g_early_uart.console_regs == NULL);
  TEST_CHECK(g_early_uart.console_bus_group == 0u);
  TEST_CHECK(g_early_uart.console_bus_periph == 0u);
  TEST_CHECK(!g_early_uart.driver_active);
  return 0;
}

int test_w1_mpu_cache_and_memory(void)
{
  uint8_t access = 0u;
  uint8_t policy = 0u;
  uint16_t line = 0u;
  os_result res;
  os_onchip_heap_table_header dummy_tbl;
  os_platform_boot_desc boot_desc;
  static const os_memory_window k_wins[] =
  {
    { "itcm",      0x00000000u, 0x00000000u, 0x00010000u, 1u, OS_MEMORY_ACCESS_RW | OS_MEMORY_ACCESS_EXECUTE, 0u, 0u },
    { "dtcm",      0x20000000u, 0x20000000u, 0x00020000u, 1u, OS_MEMORY_ACCESS_RW | OS_MEMORY_ACCESS_EXECUTE, 0u, 0u },
    { "flash_sub", 0x08100000u, 0x08100000u, 0x00080000u, 1u, OS_MEMORY_ACCESS_READ | OS_MEMORY_ACCESS_EXECUTE, 0u, 0u },
    { "gap_lo",    0x00020000u, 0x00020000u, 0x00001000u, 1u, OS_MEMORY_ACCESS_RW, 0u, 0u },
    { "gap_mid",   0x10000000u, 0x10000000u, 0x00001000u, 1u, OS_MEMORY_ACCESS_RW, 0u, 0u },
    { "gap_dtcm",  0x20030000u, 0x20030000u, 0x00001000u, 1u, OS_MEMORY_ACCESS_RW, 0u, 0u },
    { "axi_sram",  0x24000000u, 0x24000000u, 0x00050000u, 1u, OS_MEMORY_ACCESS_RW, 0u, 0u }
  };

  /* P2-3: cache ops ignore len == 0 and addr + len wraparound */
  w1_mpu_reset();
  g_stm32h7_cache_ops.clean(0x24000000u, 0u);
  g_stm32h7_cache_ops.invalidate(UINTPTR_MAX - 16u, 64u);
  g_stm32h7_cache_ops.clean_invalidate(UINTPTR_MAX - 8u, 32u);
  TEST_CHECK(g_w1_dcache_clean_calls == 0u);
  TEST_CHECK(g_w1_dcache_inv_calls == 0u);
  TEST_CHECK(g_w1_dcache_flush_calls == 0u);

  g_stm32h7_cache_ops.clean(0x24000000u, 64u);
  g_stm32h7_cache_ops.invalidate(0x24000000u, 64u);
  g_stm32h7_cache_ops.clean_invalidate(0x24000000u, 64u);
  TEST_CHECK(g_w1_dcache_clean_calls == 1u);
  TEST_CHECK(g_w1_dcache_inv_calls == 1u);
  TEST_CHECK(g_w1_dcache_flush_calls == 1u);

  /* P2-2: shift < 5 returns OS_CONFIG_CONFLICT; RBAR low bits align-masked */
  w1_mpu_reset();
  g_w1_mpu_slot_rbar[1] = 0x24000000u;
  g_w1_mpu_slot_rasr[1] = MPU_RASR_ENABLE_Msk | (3u << MPU_RASR_SIZE_Pos) |
                          (MPU_REGION_FULL_ACCESS << MPU_RASR_AP_Pos);
  res = stm32h7_query_mpu_window_policy(0x24000000u, 32u, &access, &policy, &line);
  TEST_CHECK(res.code == OS_CONFIG_CONFLICT);

  w1_mpu_reset();
  g_w1_mpu_slot_rbar[1] = 0x2400001Fu; /* Unaligned low bits for 64 KB slot */
  g_w1_mpu_slot_rasr[1] = MPU_RASR_ENABLE_Msk |
                          (MPU_REGION_SIZE_64KB << MPU_RASR_SIZE_Pos) |
                          (MPU_REGION_FULL_ACCESS << MPU_RASR_AP_Pos) |
                          (MPU_TEX_LEVEL1 << MPU_RASR_TEX_Pos) |
                          MPU_RASR_C_Msk | MPU_RASR_B_Msk;
  res = stm32h7_query_mpu_window_policy(0x24000000u, 4096u, &access, &policy, &line);
  TEST_CHECK(res.code == OS_OK);
  TEST_CHECK(policy == OS_CACHE_POLICY_WRITE_BACK && line == 32u);

  /* P1-4 + P2-5: atomic MPU update never calls HAL_MPU_Disable, flushes via
   * up_flush_dcache_all(), invalidates I-Cache on XN==0, resets R10..R13.
   */
  w1_mpu_reset();
  res = stm32h7_mpu_config_external_ram(MPU_REGION_NUMBER10, 0xC0000000u,
                                        32u * 1024u * 1024u,
                                        OS_CACHE_POLICY_WRITE_BACK, false, false);
  TEST_CHECK(res.code == OS_OK);
  TEST_CHECK(g_w1_mpu_disable_calls == 0u && g_w1_mpu_ctrl_always_on);

  /* Reconfigure active 32 MB R10 (>= 32 KB) -> promotes to up_clean_dcache_all */
  res = stm32h7_mpu_config_external_ram(MPU_REGION_NUMBER10, 0xC0000000u,
                                        16u * 1024u * 1024u,
                                        OS_CACHE_POLICY_NONE, false, false);
  TEST_CHECK(res.code == OS_OK);
  TEST_CHECK(g_w1_dcache_clean_all_calls == 1u && g_w1_dcache_clean_calls == 0u);
  TEST_CHECK(g_w1_dcache_flush_all_calls == 1u);
  TEST_CHECK(g_w1_mpu_disable_calls == 0u && g_w1_mpu_ctrl_always_on);

  /* Sub-32 KB R10 reconfiguration uses targeted range clean (up_clean_dcache) */
  w1_mpu_sync();
  g_w1_dcache_clean_calls     = 0u;
  g_w1_dcache_clean_all_calls = 0u;
  g_w1_mpu_slot_rbar[10] = 0xC0000000u;
  g_w1_mpu_slot_rasr[10] = MPU_RASR_ENABLE_Msk |
                           (MPU_REGION_SIZE_4KB << MPU_RASR_SIZE_Pos) |
                           (MPU_REGION_FULL_ACCESS << MPU_RASR_AP_Pos) |
                           (MPU_TEX_LEVEL1 << MPU_RASR_TEX_Pos) |
                           MPU_RASR_C_Msk | MPU_RASR_B_Msk;
  if (g_w1_mpu_cur_rnr == 10u)
    {
      g_w1_mpu_regs.RBAR = g_w1_mpu_slot_rbar[10];
      g_w1_mpu_regs.RASR = g_w1_mpu_slot_rasr[10];
    }
  stm32h7_mpu_disable_region(MPU_REGION_NUMBER10);
  TEST_CHECK(g_w1_dcache_clean_calls == 1u && g_w1_dcache_clean_all_calls == 0u);
  TEST_CHECK(g_w1_dcache_clean_start == 0xC0000000u);
  TEST_CHECK(g_w1_dcache_clean_end == 0xC0001000u);

  /* shift == 31 (2 GB @ 0x80000000) wrap guard triggers up_clean_dcache_all */
  w1_mpu_sync();
  g_w1_mpu_slot_rbar[10] = UINT32_C(0x80000000);
  g_w1_mpu_slot_rasr[10] = MPU_RASR_ENABLE_Msk |
                           (30u << MPU_RASR_SIZE_Pos) |
                           (MPU_REGION_FULL_ACCESS << MPU_RASR_AP_Pos) |
                           (MPU_TEX_LEVEL1 << MPU_RASR_TEX_Pos) |
                           MPU_RASR_C_Msk | MPU_RASR_B_Msk;
  if (g_w1_mpu_cur_rnr == 10u)
    {
      g_w1_mpu_regs.RBAR = g_w1_mpu_slot_rbar[10];
      g_w1_mpu_regs.RASR = g_w1_mpu_slot_rasr[10];
    }
  g_w1_dcache_clean_all_calls = 0u;
  stm32h7_mpu_disable_region(MPU_REGION_NUMBER10);
  TEST_CHECK(g_w1_dcache_clean_all_calls == 1u);

  /* Enable R11 (RAM), R12 & R13 (executable Flash XIP) then reset all 4 */
  w1_mpu_sync();
  g_w1_mpu_regs.RNR = 3u;
  w1_mpu_sync();
  TEST_CHECK(stm32h7_mpu_config_external_ram(MPU_REGION_NUMBER11, 0xD0000000u,
                                             16u * 1024u * 1024u,
                                             OS_CACHE_POLICY_WRITE_BACK,
                                             false, false).code == OS_OK);
  TEST_CHECK(g_w1_mpu_regs.RNR == 3u);
  TEST_CHECK(stm32h7_mpu_config_external_flash(MPU_REGION_NUMBER12, 0x90000000u,
                                               16u * 1024u * 1024u, true).code == OS_OK);
  TEST_CHECK(stm32h7_mpu_config_external_flash(MPU_REGION_NUMBER13, 0x70000000u,
                                               16u * 1024u * 1024u, false).code == OS_OK);
  g_w1_dcache_flush_all_calls = 0u;
  g_w1_icache_inv_all_calls   = 0u;
  stm32h7_mpu_reset_external_regions();
  TEST_CHECK(g_w1_mpu_regs.RNR == 3u);
  w1_mpu_sync();
  TEST_CHECK((g_w1_mpu_slot_rasr[10] & MPU_RASR_ENABLE_Msk) == 0u);
  TEST_CHECK((g_w1_mpu_slot_rasr[11] & MPU_RASR_ENABLE_Msk) == 0u);
  TEST_CHECK((g_w1_mpu_slot_rasr[12] & MPU_RASR_ENABLE_Msk) == 0u);
  TEST_CHECK((g_w1_mpu_slot_rasr[13] & MPU_RASR_ENABLE_Msk) == 0u);
  TEST_CHECK(g_w1_dcache_flush_all_calls == 3u); /* R11 + R12 + R13 cacheable */
  TEST_CHECK(g_w1_icache_inv_all_calls == 1u);   /* R12 executable */
  TEST_CHECK(g_w1_mpu_disable_calls == 0u && g_w1_mpu_ctrl_always_on);

  /* P1-3 + P3-5: stm32h7_memory.c bypasses MPU ONLY for exact ITCM/DTCM */
  w1_mpu_reset();
  g_stm32h7_initialized = false;
  stm32h7_mpu_init_base();
  {
    static const stm32h7_mpu_region_desc k_soc[] =
    {
      STM32H7_MPU_FLASH(UINT32_C(2048) * 1024u),
      STM32H7_MPU_SRAM_WBWA(MPU_REGION_NUMBER5, 0x24000000u,
                            MPU_REGION_SIZE_512KB, 0x00u,
                            MPU_INSTRUCTION_ACCESS_ENABLE)
    };
    stm32h7_mpu_apply_regions(k_soc, 2u);
  }
  memset(&dummy_tbl, 0, sizeof(dummy_tbl));
  memset(&boot_desc, 0, sizeof(boot_desc));
  boot_desc.memory_windows      = k_wins;
  boot_desc.memory_window_count = (uint32_t)(sizeof(k_wins) / sizeof(k_wins[0]));
  boot_desc.onchip_heaps        = &dummy_tbl;

  res = stm32h7_memory_initialize(&boot_desc);
  TEST_CHECK(res.code == OS_OK);
  TEST_CHECK(g_w1_topo_heap0.preference == OS_DMA_HEAP_ONCHIP_FAST);
  /* H-2: ITCM (R1 enabled) is RWX with L1-cache NONE; DTCM R4 XN=1 strips EXECUTE */
  TEST_CHECK(g_w1_topo_wins[0].access == (OS_MEMORY_ACCESS_RW | OS_MEMORY_ACCESS_EXECUTE));
  TEST_CHECK(g_w1_topo_wins[0].cache_policy == OS_CACHE_POLICY_NONE &&
             g_w1_topo_wins[0].cache_line_bytes == 0u);
  TEST_CHECK(g_w1_topo_wins[1].access == OS_MEMORY_ACCESS_RW);
  TEST_CHECK(g_w1_topo_wins[1].cache_policy == OS_CACHE_POLICY_NONE &&
             g_w1_topo_wins[1].cache_line_bytes == 0u);
  /* Flash sub-window 0x08100000 queries live MPU -> WT / 32B */
  TEST_CHECK(g_w1_topo_wins[2].access == (OS_MEMORY_ACCESS_READ | OS_MEMORY_ACCESS_EXECUTE));
  TEST_CHECK(g_w1_topo_wins[2].cache_policy == OS_CACHE_POLICY_WRITE_THROUGH);
  TEST_CHECK(g_w1_topo_wins[2].cache_line_bytes == 32u);
  /* Unmapped DTB holes clamped by live MPU R0 NO_ACCESS */
  TEST_CHECK(g_w1_topo_wins[3].access == OS_MEMORY_ACCESS_NONE);
  TEST_CHECK(g_w1_topo_wins[4].access == OS_MEMORY_ACCESS_NONE);
  TEST_CHECK(g_w1_topo_wins[5].access == OS_MEMORY_ACCESS_NONE);
  /* AXI SRAM WBWA / 32B */
  TEST_CHECK(g_w1_topo_wins[6].cache_policy == OS_CACHE_POLICY_WRITE_BACK &&
             g_w1_topo_wins[6].cache_line_bytes == 32u);

  /* H-2: Disabled ITCM (R1 off -> R0 NO_ACCESS) resolves to OS_MEMORY_ACCESS_NONE */
  {
    uint32_t saved_r1_rasr;
    uint32_t saved_r4_rasr;

    w1_mpu_sync();
    saved_r1_rasr = g_w1_mpu_slot_rasr[1];
    g_w1_mpu_slot_rasr[1] = 0u;
    if (g_w1_mpu_cur_rnr == 1u)
      {
        g_w1_mpu_regs.RASR = 0u;
      }

    res = stm32h7_memory_refresh_window(
        0x00000000u, 0x00010000u, OS_MEMORY_ACCESS_RW | OS_MEMORY_ACCESS_EXECUTE);
    TEST_CHECK(res.code == OS_OK);
    TEST_CHECK(g_w1_refreshed_win.access == OS_MEMORY_ACCESS_NONE);
    TEST_CHECK(g_w1_refreshed_win.cache_policy == OS_CACHE_POLICY_NONE &&
               g_w1_refreshed_win.cache_line_bytes == 0u);

    /* Restore R1 for boundary-spill check below */
    g_w1_mpu_slot_rasr[1] = saved_r1_rasr;
    if (g_w1_mpu_cur_rnr == 1u)
      {
        g_w1_mpu_regs.RASR = saved_r1_rasr;
      }

    /* H-2: Even if DTCM R4 carried WBWA attrs + XN=1, access strips EXECUTE
     * while TCM cache override still forces OS_CACHE_POLICY_NONE / 0 B.
     */
    saved_r4_rasr = g_w1_mpu_slot_rasr[4];
    g_w1_mpu_slot_rasr[4] |= MPU_RASR_C_Msk | MPU_RASR_B_Msk;
    if (g_w1_mpu_cur_rnr == 4u)
      {
        g_w1_mpu_regs.RASR = g_w1_mpu_slot_rasr[4];
      }

    res = stm32h7_memory_refresh_window(
        0x20000000u, 0x00020000u, OS_MEMORY_ACCESS_RW | OS_MEMORY_ACCESS_EXECUTE);
    TEST_CHECK(res.code == OS_OK);
    TEST_CHECK(g_w1_refreshed_win.access == OS_MEMORY_ACCESS_RW);
    TEST_CHECK(g_w1_refreshed_win.cache_policy == OS_CACHE_POLICY_NONE &&
               g_w1_refreshed_win.cache_line_bytes == 0u);

    g_w1_mpu_slot_rasr[4] = saved_r4_rasr;
    if (g_w1_mpu_cur_rnr == 4u)
      {
        g_w1_mpu_regs.RASR = saved_r4_rasr;
      }
  }

  /* Spill across ITCM boundary does NOT bypass MPU -> partial overlap conflict */
  res = stm32h7_memory_refresh_window(0x00008000u, 0x00010000u, OS_MEMORY_ACCESS_RW);
  TEST_CHECK(res.code == OS_CONFIG_CONFLICT);
  return 0;
}

int test_w1_heap_syscfg_tick_and_pll3r(void)
{
  void *hstart = NULL;
  size_t hsize = 999u;
  size_t i;
  os_result res;

  /* P2-1: _eram <= g_idle_topstack yields size == 0 (no underflow) & HEAP_COLOR defined */
  w1_allocate_heap_under(&hstart, &hsize);
  TEST_CHECK(hsize == 0u);
  TEST_CHECK(HEAP_COLOR == 'h');

  hsize = 999u;
  w1_allocate_heap_eq(&hstart, &hsize);
  TEST_CHECK(hsize == 0u);

  /* P2-6: SYSCFG I/O compensation returns OS_TIMEOUT on stuck CMPCR == 0 */
  h7_mock_env_reset();
  g_w1_cmpcr_calls    = 0u;
  g_w1_cmpcr_ready_at = 0u;
  res = w1_enable_io_compensation();
  TEST_CHECK(res.code == OS_TIMEOUT);

  g_w1_cmpcr_calls    = 0u;
  g_w1_cmpcr_ready_at = 4u;
  res = w1_enable_io_compensation();
  TEST_CHECK(res.code == OS_OK);

  /* P2-7 + R2-P2-2: SysTick NULL guard & pre-stall + stall cycle accounting */
  g_systick_inner = NULL;
  TEST_CHECK(stm32h7_timer_start(&g_stm32h7_timer_wrapper) == -ENODEV);
  TEST_CHECK(stm32h7_timer_stop(&g_stm32h7_timer_wrapper) == -ENODEV);
  stm32h7_timer_setcallback(&g_stm32h7_timer_wrapper, NULL, NULL);

  g_hal_tick_ms     = 0u;
  g_hal_cyc_rem     = 0u;
  g_hal_last_cyccnt = 1000u;
  g_w1_dwt.CYCCNT   = 1000u;
  stm32h7_tick_reanchor_hz(UINT32_C(1000000)); /* 1000 cyc/ms */
  /* 500 pre-stall cycles + 2500 stall cycles = 3000 cycles = 3 ms */
  stm32h7_tick_advance_cycles(1500u, 4000u, UINT64_C(2500));
  TEST_CHECK(g_hal_tick_ms == 3u && g_hal_last_cyccnt == 4000u);

  /* PLL3R reconfigure: reset-state DIVM3 == 32 rejected when !configured */
  g_cq_pll3_m             = 32u;
  g_cq_pll3_r             = 10u;
  g_cq_pll3_rdy           = 1u;
  g_cq_pll3_p_en          = 0u;
  g_cq_pll3_q_en          = 0u;
  g_cq_pll3_r_en          = 1u;
  g_cq_pll3_disable_calls = 0u;
  g_cq_pll3_enable_calls  = 0u;
  g_cq_i2c1_src = g_cq_i2c4_src = g_cq_adc_src = 0u;
  g_cq_lptim1_src = g_cq_lptim2_src = g_cq_lptim345_src = g_cq_spdifrx_src = 0u;
  w1_clock_mark_pll3_configured(false);
  TEST_CHECK(stm32h7_pll3r_reconfigure(12u).code == OS_CONFIG_CONFLICT);
  TEST_CHECK(g_cq_pll3_disable_calls == 0u);

  /* All 7 PLL3R muxes + PLL3P + PLL3Q block reconfigure */
  w1_clock_mark_pll3_configured(true);
  g_cq_pll3_p_en = 1u;
  TEST_CHECK(stm32h7_pll3r_reconfigure(12u).code == OS_CONFIG_CONFLICT);
  g_cq_pll3_p_en = 0u;
  g_cq_pll3_q_en = 1u;
  TEST_CHECK(stm32h7_pll3r_reconfigure(12u).code == OS_CONFIG_CONFLICT);
  g_cq_pll3_q_en = 0u;

  {
    struct { uint32_t *reg; uint32_t pll3_val; } muxes[7] =
    {
      { &g_cq_i2c1_src,     RCC_I2C123CLKSOURCE_PLL3   },
      { &g_cq_i2c4_src,     RCC_I2C4CLKSOURCE_PLL3     },
      { &g_cq_adc_src,      RCC_ADCCLKSOURCE_PLL3      },
      { &g_cq_lptim1_src,   RCC_LPTIM1CLKSOURCE_PLL3   },
      { &g_cq_lptim2_src,   RCC_LPTIM2CLKSOURCE_PLL3   },
      { &g_cq_lptim345_src, RCC_LPTIM345CLKSOURCE_PLL3 },
      { &g_cq_spdifrx_src,  RCC_SPDIFRXCLKSOURCE_PLL3  }
    };
    for (i = 0u; i < 7u; i++)
      {
        *muxes[i].reg = muxes[i].pll3_val;
        TEST_CHECK(stm32h7_pll3r_reconfigure(12u).code == OS_CONFIG_CONFLICT);
        *muxes[i].reg = 0u;
      }
  }

  /* Clean reconfigure succeeds */
  TEST_CHECK(stm32h7_pll3r_reconfigure(12u).code == OS_OK);
  TEST_CHECK(g_cq_pll3_r == 12u);
  TEST_CHECK(g_cq_pll3_disable_calls == 1u && g_cq_pll3_enable_calls == 1u);

  /* Headless VCO3-only boot (PLL3RDY=0, DIVR3EN=0, pll3_configured=true)
   * enables DIVR3 and locks PLL3 on demand even when target_r matches placeholder R.
   */
  g_cq_pll3_m             = 5u;
  g_cq_pll3_r             = 2u;
  g_cq_pll3_on            = 0u;
  g_cq_pll3_rdy           = 0u;
  g_cq_pll3_fail_locks    = 0u;
  g_cq_pll3_p_en          = 0u;
  g_cq_pll3_q_en          = 0u;
  g_cq_pll3_r_en          = 0u;
  g_cq_pll3_disable_calls = 0u;
  g_cq_pll3_enable_calls  = 0u;
  TEST_CHECK(stm32h7_pll3r_reconfigure(2u).code == OS_OK);
  TEST_CHECK(g_cq_pll3_r == 2u && g_cq_pll3_r_en == 1u &&
             g_cq_pll3_on == 1u && g_cq_pll3_rdy == 1u);
  TEST_CHECK(g_cq_pll3_enable_calls == 1u);

  /* H-M1 / H1-B: VCO3-only (PLL3RDY=0) lock timeout rollback leaves PLL3ON=0,
   * DIVR3EN=0, pll3_configured=true, and allows a subsequent retry to succeed.
   */
  g_cq_pll3_m             = 5u;
  g_cq_pll3_r             = 2u;
  g_cq_pll3_on            = 0u;
  g_cq_pll3_rdy           = 0u;
  g_cq_pll3_fail_locks    = 1u;
  g_cq_pll3_p_en          = 0u;
  g_cq_pll3_q_en          = 0u;
  g_cq_pll3_r_en          = 0u;
  g_cq_pll3_disable_calls = 0u;
  g_cq_pll3_enable_calls  = 0u;
  w1_clock_mark_pll3_configured(true);
  TEST_CHECK(stm32h7_pll3r_reconfigure(6u).code == OS_TIMEOUT);
  TEST_CHECK(g_cq_pll3_on == 0u && g_cq_pll3_rdy == 0u);
  TEST_CHECK(g_cq_pll3_r_en == 0u && g_cq_pll3_r == 2u);
  TEST_CHECK(g_cq_pll3_enable_calls == 1u);
  TEST_CHECK(w1_clock_is_pll3_configured());

  /* Subsequent retry after transient VCO3-only timeout succeeds cleanly */
  TEST_CHECK(stm32h7_pll3r_reconfigure(6u).code == OS_OK);
  TEST_CHECK(g_cq_pll3_on == 1u && g_cq_pll3_rdy == 1u);
  TEST_CHECK(g_cq_pll3_r_en == 1u && g_cq_pll3_r == 6u);

  /* Active PLL3 (saved_pll3_on==true) whose rollback lock ALSO times out
   * explicitly disables PLL3ON before clearing pll3_configured.
   */
  g_cq_pll3_fail_locks    = 2u;
  g_cq_pll3_disable_calls = 0u;
  g_cq_pll3_enable_calls  = 0u;
  TEST_CHECK(stm32h7_pll3r_reconfigure(8u).code == OS_TIMEOUT);
  TEST_CHECK(g_cq_pll3_on == 0u && g_cq_pll3_rdy == 0u);
  TEST_CHECK(g_cq_pll3_r_en == 1u && g_cq_pll3_r == 6u);
  TEST_CHECK(g_cq_pll3_enable_calls == 2u && g_cq_pll3_disable_calls == 3u);
  TEST_CHECK(!w1_clock_is_pll3_configured());
  g_cq_pll3_fail_locks = 0u;

  /* pclk3 / pclk4 helper accuracy */
  g_cq_hclk_hz  = UINT32_C(240000000);
  g_cq_apb3_div = LL_RCC_APB3_DIV_2;
  g_cq_apb4_div = LL_RCC_APB4_DIV_4;
  TEST_CHECK(stm32h7_pclk3_hz() == UINT32_C(120000000));
  TEST_CHECK(stm32h7_pclk4_hz() == UINT32_C(60000000));
  return 0;
}

static uint32_t g_rcc_cb_calls;
static uint32_t g_rcc_cb_last_mask;
static bool     g_rcc_cb_last_en;
static bool     g_rcc_cb_last_rst;

static bool w1_rcc_bus_hook(uint8_t bg, uint32_t mask, bool en, bool rst)
{
  (void)bg;
  g_rcc_cb_calls++;
  g_rcc_cb_last_mask = mask;
  g_rcc_cb_last_en   = en;
  g_rcc_cb_last_rst  = rst;
  return true;
}

static void w1_dummy_irq_cb(os_irq_listener *self)
{
  (void)self;
}

static void w1_dummy_exti_cb(stm32h7_exti_listener *self, uint32_t line)
{
  (void)self; (void)line;
}

static int find_trace_subseq(const w1_trace_evt *want, size_t want_len)
{
  size_t i;
  size_t j = 0u;

  for (i = 0u; i < g_w1_trace_len && j < want_len; i++)
    {
      if (g_w1_trace[i] == want[j])
        {
          j++;
        }
    }
  return (j == want_len) ? 1 : 0;
}

int test_w1_rcc_irq_and_gpio_providers(void)
{
  struct stm32h7_rcc_config rcc_cfg;
  struct stm32h7_irq_config irq_cfg;
  uint64_t rate_hz = 0u;
  stm32h7_pin_spec pa0_spec =
      (stm32h7_pin_spec)(STM32H7_PIN_SPEC(0u, 0u, STM32H7_PIN_MODE_INPUT,
                                          GPIO_NOPULL, GPIO_SPEED_FREQ_LOW,
                                          0u, false, true) |
                         STM32H7_PIN_SPEC_EXTI);
  stm32h7_pin_spec pa15_spec = STM32H7_PIN_SPEC(0u, 15u, STM32H7_PIN_MODE_AF_PP,
                                                GPIO_NOPULL, GPIO_SPEED_FREQ_LOW,
                                                7u, false, false);
  stm32h7_pin_spec pa2_spec = STM32H7_PIN_SPEC(0u, 2u, STM32H7_PIN_MODE_OUTPUT_PP,
                                               GPIO_NOPULL, GPIO_SPEED_FREQ_LOW,
                                               0u, false, false);
  struct stm32h7_gpio_config pin_cfg;
  bool high = false;

  /* P2-10: RCC release_early_clock NEVER gates unowned refcount==0 bit */
  h7_mock_env_reset();
  memset(g_rcc_refcount, 0, sizeof(g_rcc_refcount));
  memset(g_rcc_early_mask, 0, sizeof(g_rcc_early_mask));
  g_rcc_cb_calls = 0u;
  g_h7_mock.on_bus_clk_ctrl = w1_rcc_bus_hook;

  stm32h7_rcc_release_early_clock(STM32H7_LL_BUS_APB1_GRP1, UINT32_C(1) << 3);
  TEST_CHECK(g_rcc_cb_calls == 0u);

  /* P2-10: claim_early_clock pulse-resets ONLY bits transitioning 0 -> 1 */
  memset(&rcc_cfg, 0, sizeof(rcc_cfg));
  rcc_cfg.bus_group     = STM32H7_LL_BUS_APB1_GRP1;
  rcc_cfg.ll_bus_periph = UINT32_C(1) << 0;
  TEST_CHECK(rcc_enable(&rcc_cfg).code == OS_OK);
  g_rcc_cb_calls = 0u;
  TEST_CHECK(stm32h7_rcc_claim_early_clock(
      STM32H7_LL_BUS_APB1_GRP1, (UINT32_C(1) << 0) | (UINT32_C(1) << 1)));
  TEST_CHECK(g_rcc_cb_calls == 1u);
  TEST_CHECK(g_rcc_cb_last_mask == (UINT32_C(1) << 1));
  TEST_CHECK(g_rcc_cb_last_en && g_rcc_cb_last_rst);

  /* WWDG-P3-1: rcc_get_rate_hz resolves APB3/APB4 when hal_periph_clk == 0 */
  g_cq_hclk_hz  = UINT32_C(240000000);
  g_cq_apb3_div = LL_RCC_APB3_DIV_2;
  g_cq_apb4_div = LL_RCC_APB4_DIV_4;
  rcc_cfg.hal_periph_clk = 0u;
  rcc_cfg.bus_group = STM32H7_LL_BUS_APB3_GRP1;
  TEST_CHECK(rcc_get_rate_hz(&rcc_cfg, &rate_hz).code == OS_OK);
  TEST_CHECK(rate_hz == UINT64_C(120000000));
  rcc_cfg.bus_group = STM32H7_LL_BUS_APB4_GRP1;
  TEST_CHECK(rcc_get_rate_hz(&rcc_cfg, &rate_hz).code == OS_OK);
  TEST_CHECK(rate_hz == UINT64_C(60000000));
  rcc_cfg.bus_group = (stm32h7_ll_bus_group)99u;
  TEST_CHECK(rcc_get_rate_hz(&rcc_cfg, &rate_hz).code == OS_INVALID_ARGUMENT);

  /* P1-3: stm32h7_rcc validate_config & runtime strict device-clock allowlist */
  {
    static const struct
    {
      stm32h7_ll_bus_group bus;
      uint32_t             mask;
    } k_blocked_clks[] =
    {
      { STM32H7_LL_BUS_AHB1_GRP1, LL_AHB1_GRP1_PERIPH_DMA1 },
      { STM32H7_LL_BUS_AHB1_GRP1, LL_AHB1_GRP1_PERIPH_DMA2 },
      { STM32H7_LL_BUS_AHB1_GRP1, LL_AHB1_GRP1_PERIPH_ETH1MAC | LL_AHB1_GRP1_PERIPH_DMA1 },
      { STM32H7_LL_BUS_AHB1_GRP1, UINT32_C(1) << 31 },
      { STM32H7_LL_BUS_AHB2_GRP1, LL_AHB2_GRP1_PERIPH_D2SRAM1 },
      { STM32H7_LL_BUS_AHB2_GRP1, LL_AHB2_GRP1_PERIPH_D2SRAM2 },
      { STM32H7_LL_BUS_AHB2_GRP1, UINT32_C(0x80000000) }, /* D2SRAM3 (H743) / reserved (H723) */
      { STM32H7_LL_BUS_AHB3_GRP1, LL_AHB3_GRP1_PERIPH_MDMA },
      { STM32H7_LL_BUS_AHB3_GRP1, UINT32_C(0x00000020) }, /* JPGDEC absent on H723 */
      { STM32H7_LL_BUS_AHB4_GRP1, LL_AHB4_GRP1_PERIPH_GPIOA },
      { STM32H7_LL_BUS_AHB4_GRP1, LL_AHB4_GRP1_PERIPH_GPIOB },
      { STM32H7_LL_BUS_AHB4_GRP1, LL_AHB4_GRP1_PERIPH_GPIOC },
      { STM32H7_LL_BUS_AHB4_GRP1, LL_AHB4_GRP1_PERIPH_GPIOD },
      { STM32H7_LL_BUS_AHB4_GRP1, LL_AHB4_GRP1_PERIPH_GPIOE },
      { STM32H7_LL_BUS_AHB4_GRP1, LL_AHB4_GRP1_PERIPH_GPIOF },
      { STM32H7_LL_BUS_AHB4_GRP1, LL_AHB4_GRP1_PERIPH_GPIOG },
      { STM32H7_LL_BUS_AHB4_GRP1, LL_AHB4_GRP1_PERIPH_GPIOH },
      { STM32H7_LL_BUS_AHB4_GRP1, UINT32_C(1) << 8 },     /* GPIOI absent on H723 */
      { STM32H7_LL_BUS_AHB4_GRP1, LL_AHB4_GRP1_PERIPH_GPIOJ },
      { STM32H7_LL_BUS_AHB4_GRP1, LL_AHB4_GRP1_PERIPH_GPIOK },
      { STM32H7_LL_BUS_AHB4_GRP1, LL_AHB4_GRP1_PERIPH_BDMA },
      { STM32H7_LL_BUS_AHB4_GRP1, LL_AHB4_GRP1_PERIPH_BKPRAM },
      { STM32H7_LL_BUS_AHB4_GRP1, LL_AHB4_GRP1_PERIPH_SRDSRAM },
      { STM32H7_LL_BUS_APB1_GRP1, UINT32_C(0x00000800) }, /* WWDG2 / reserved */
      { STM32H7_LL_BUS_APB1_GRP2, LL_APB1_GRP2_PERIPH_CRS },
      { STM32H7_LL_BUS_APB2_GRP1, UINT32_C(1) << 31 },
      { STM32H7_LL_BUS_APB3_GRP1, UINT32_C(1) << 0 },
      { STM32H7_LL_BUS_APB4_GRP1, LL_APB4_GRP1_PERIPH_SYSCFG },
      { STM32H7_LL_BUS_APB4_GRP1, LL_APB4_GRP1_PERIPH_LPUART1 | LL_APB4_GRP1_PERIPH_SYSCFG },
      { (stm32h7_ll_bus_group)0u, LL_APB1_GRP1_PERIPH_TIM2 },
      { (stm32h7_ll_bus_group)STM32H7_LL_BUS_GROUP_COUNT, LL_APB1_GRP1_PERIPH_TIM2 },
      { (stm32h7_ll_bus_group)99u, LL_APB1_GRP1_PERIPH_TIM2 },
      { STM32H7_LL_BUS_APB1_GRP1, 0u }
    };
    static const struct
    {
      stm32h7_ll_bus_group bus;
      uint32_t             mask;
    } k_allowed_clks[] =
    {
      { STM32H7_LL_BUS_AHB1_GRP1, LL_AHB1_GRP1_PERIPH_ADC12 },
      { STM32H7_LL_BUS_AHB1_GRP1, LL_AHB1_GRP1_PERIPH_ETH1MAC | LL_AHB1_GRP1_PERIPH_ETH1TX | LL_AHB1_GRP1_PERIPH_ETH1RX },
      { STM32H7_LL_BUS_AHB1_GRP1, LL_AHB1_GRP1_PERIPH_USB1OTGHS },
      { STM32H7_LL_BUS_AHB1_GRP1, LL_AHB1_GRP1_PERIPH_USB1OTGHSULPI },
      { STM32H7_LL_BUS_AHB2_GRP1, LL_AHB2_GRP1_PERIPH_RNG },
      { STM32H7_LL_BUS_AHB2_GRP1, LL_AHB2_GRP1_PERIPH_SDMMC2 },
      { STM32H7_LL_BUS_AHB3_GRP1, LL_AHB3_GRP1_PERIPH_DMA2D },
      { STM32H7_LL_BUS_AHB3_GRP1, LL_AHB3_GRP1_PERIPH_FMC },
      { STM32H7_LL_BUS_AHB3_GRP1, LL_AHB3_GRP1_PERIPH_OSPI1 },
      { STM32H7_LL_BUS_AHB3_GRP1, LL_AHB3_GRP1_PERIPH_OSPI2 },
      { STM32H7_LL_BUS_AHB3_GRP1, LL_AHB3_GRP1_PERIPH_OCTOSPIM },
      { STM32H7_LL_BUS_AHB3_GRP1, LL_AHB3_GRP1_PERIPH_SDMMC1 },
      { STM32H7_LL_BUS_AHB4_GRP1, LL_AHB4_GRP1_PERIPH_CRC },
      { STM32H7_LL_BUS_AHB4_GRP1, LL_AHB4_GRP1_PERIPH_ADC3 },
      { STM32H7_LL_BUS_APB1_GRP1, LL_APB1_GRP1_PERIPH_USART2 },
      { STM32H7_LL_BUS_APB1_GRP1, LL_APB1_GRP1_PERIPH_I2C5 },
      { STM32H7_LL_BUS_APB1_GRP1, LL_APB1_GRP1_PERIPH_DAC12 },
      { STM32H7_LL_BUS_APB1_GRP2, LL_APB1_GRP2_PERIPH_FDCAN },
      { STM32H7_LL_BUS_APB1_GRP2, LL_APB1_GRP2_PERIPH_TIM23 | LL_APB1_GRP2_PERIPH_TIM24 },
      { STM32H7_LL_BUS_APB2_GRP1, LL_APB2_GRP1_PERIPH_USART1 },
      { STM32H7_LL_BUS_APB2_GRP1, LL_APB2_GRP1_PERIPH_UART9 | LL_APB2_GRP1_PERIPH_USART10 },
      { STM32H7_LL_BUS_APB2_GRP1, LL_APB2_GRP1_PERIPH_SPI1 },
      { STM32H7_LL_BUS_APB3_GRP1, LL_APB3_GRP1_PERIPH_LTDC },
      { STM32H7_LL_BUS_APB3_GRP1, LL_APB3_GRP1_PERIPH_WWDG1 },
      { STM32H7_LL_BUS_APB4_GRP1, LL_APB4_GRP1_PERIPH_LPUART1 },
      { STM32H7_LL_BUS_APB4_GRP1, LL_APB4_GRP1_PERIPH_SPI6 },
      { STM32H7_LL_BUS_APB4_GRP1, LL_APB4_GRP1_PERIPH_I2C4 },
      { STM32H7_LL_BUS_APB4_GRP1, LL_APB4_GRP1_PERIPH_RTCAPB }
    };
    size_t k;

    TEST_CHECK(stm32h7_rcc.base.validate_config != NULL);
    TEST_CHECK(!stm32h7_rcc.base.validate_config(&stm32h7_rcc.base, NULL));
    for (k = 0u; k < sizeof(k_blocked_clks) / sizeof(k_blocked_clks[0]); k++)
      {
        struct stm32h7_rcc_config bad = { k_blocked_clks[k].bus, k_blocked_clks[k].mask, 0u };
        TEST_CHECK(!stm32h7_rcc.base.validate_config(
            &stm32h7_rcc.base, (const uint8_t *)&bad));
        TEST_CHECK(rcc_enable(&bad).code == OS_INVALID_ARGUMENT);
        TEST_CHECK(rcc_disable(&bad).code == OS_INVALID_ARGUMENT);
      }

    for (k = 0u; k < sizeof(k_allowed_clks) / sizeof(k_allowed_clks[0]); k++)
      {
        struct stm32h7_rcc_config ok = { k_allowed_clks[k].bus, k_allowed_clks[k].mask, 0u };
        TEST_CHECK(stm32h7_rcc.base.validate_config(
            &stm32h7_rcc.base, (const uint8_t *)&ok));
      }

    /* Shared peripheral clocks never conflict via stm32h7_rcc (genuine NULL fast-path) */
    TEST_CHECK(stm32h7_rcc.base.conflicts == NULL);
  }

  /* P2-11: IRQ provider AN321 __DSB/__ISB & STM32H7_EXT_IRQ_COUNT (163) */
  w1_trace_reset();
  w1_stm32h7_irq_detach((IRQn_Type)162);
  {
    static const w1_trace_evt k_exp[] =
    {
      EVT_NVIC_DISABLE, EVT_DSB, EVT_ISB, EVT_NVIC_CLEAR_PENDING, EVT_IRQ_DETACH
    };
    TEST_CHECK(find_trace_subseq(k_exp, 5u));
  }

  irq_cfg.irqn     = (IRQn_Type)163; /* OOB for H723 (163 = 0..162) */
  irq_cfg.priority = STM32H7_IRQ_MIN_PRIORITY;
  TEST_CHECK(nvic_disable(&irq_cfg).code == OS_INVALID_ARGUMENT);
  irq_cfg.irqn     = (IRQn_Type)162;
  irq_cfg.priority = STM32H7_IRQ_MIN_PRIORITY - 1u;
  TEST_CHECK(nvic_disable(&irq_cfg).code == OS_INVALID_ARGUMENT);
  irq_cfg.priority = STM32H7_IRQ_MAX_PRIORITY;
  w1_trace_reset();
  TEST_CHECK(nvic_disable(&irq_cfg).code == OS_OK);
  {
    static const w1_trace_evt k_dis[] = { EVT_NVIC_DISABLE, EVT_DSB, EVT_ISB };
    TEST_CHECK(find_trace_subseq(k_dis, 3u));
  }

  /* R1-P2-2 + Overlay IRQ hardening: ARMv7-M B3.4.9, owner table, and
   * public rejection of chip-internal dispatcher vectors (EXTI/DMA/BDMA/MDMA/ADC).
   */
  {
    os_irq_listener dummy_listener = { .on_irq = w1_dummy_irq_cb };
    os_irq_listener other_listener = { .on_irq = w1_dummy_irq_cb };
    static const w1_trace_evt k_att_en[] =
    {
      EVT_NVIC_DISABLE, EVT_DSB, EVT_ISB,
      EVT_IRQ_ATTACH, EVT_NVIC_SET_PRIO, EVT_NVIC_ENABLE
    };
    static const w1_trace_evt k_en_en[] =
    {
      EVT_NVIC_DISABLE, EVT_DSB, EVT_ISB, EVT_NVIC_SET_PRIO, EVT_NVIC_ENABLE
    };
    static const IRQn_Type k_blocked_vecs[] =
    {
      EXTI0_IRQn, EXTI4_IRQn, EXTI9_5_IRQn, EXTI15_10_IRQn,
      DMA1_Stream0_IRQn, DMA1_Stream7_IRQn, DMA2_Stream0_IRQn, DMA2_Stream7_IRQn,
      BDMA_Channel0_IRQn, BDMA_Channel7_IRQn,
      MDMA_IRQn, ADC_IRQn, ADC3_IRQn
    };
    size_t b;

    memset(g_w1_nvic_enabled, 0, sizeof(g_w1_nvic_enabled));
    memset(g_irq_owners, 0, sizeof(g_irq_owners));

    /* All chip-internal dispatcher vectors rejected by public os_irq_provider */
    for (b = 0u; b < sizeof(k_blocked_vecs) / sizeof(k_blocked_vecs[0]); b++)
      {
        irq_cfg.irqn     = k_blocked_vecs[b];
        irq_cfg.priority = STM32H7_IRQ_MIN_PRIORITY;
        TEST_CHECK(!w1_stm32h7_irq.base.validate_config(
            &w1_stm32h7_irq.base, (const uint8_t *)&irq_cfg));
        TEST_CHECK(nvic_attach(&irq_cfg, &dummy_listener).code == OS_CONFIG_CONFLICT);
        TEST_CHECK(nvic_enable(&irq_cfg).code == OS_CONFIG_CONFLICT);
        TEST_CHECK(nvic_disable(&irq_cfg).code == OS_CONFIG_CONFLICT);
      }

    /* Internal helper allows dispatcher vectors, requires owner before enable */
    irq_cfg.irqn     = DMA1_Stream0_IRQn;
    irq_cfg.priority = STM32H7_IRQ_MIN_PRIORITY;
    g_w1_nvic_enable_calls  = 0u;
    g_w1_nvic_setprio_calls = 0u;
    TEST_CHECK(w1_stm32h7_irq_enable_internal(&irq_cfg).code == OS_INVALID_CONTEXT);
    TEST_CHECK(g_w1_nvic_enable_calls == 0u);
    TEST_CHECK(g_w1_nvic_setprio_calls == 0u);
    TEST_CHECK(!g_w1_nvic_enabled[(uint32_t)DMA1_Stream0_IRQn]);
    TEST_CHECK(w1_stm32h7_irq_attach_internal(&irq_cfg, &dummy_listener).code == OS_OK);
    TEST_CHECK(w1_stm32h7_irq_attach_internal(&irq_cfg, &other_listener).code == OS_BUSY);
    TEST_CHECK(w1_stm32h7_irq_enable_internal(&irq_cfg).code == OS_OK);
    TEST_CHECK(w1_stm32h7_irq_disable_internal(&irq_cfg).code == OS_OK);
    w1_stm32h7_irq_detach(DMA1_Stream0_IRQn);
    TEST_CHECK(w1_stm32h7_irq_enable_internal(&irq_cfg).code == OS_INVALID_CONTEXT);
    TEST_CHECK(w1_stm32h7_irq_attach_internal(&irq_cfg, &other_listener).code == OS_OK);
    w1_stm32h7_irq_detach(DMA1_Stream0_IRQn);

    /* Non-dispatcher peripheral IRQ (USART1_IRQn = 37) passes public provider,
     * but nvic_enable rejects unattached vectors while nvic_disable remains safe.
     */
    irq_cfg.irqn     = USART1_IRQn;
    irq_cfg.priority = STM32H7_IRQ_MIN_PRIORITY;
    TEST_CHECK(w1_stm32h7_irq.base.validate_config(
        &w1_stm32h7_irq.base, (const uint8_t *)&irq_cfg));
    TEST_CHECK(w1_stm32h7_irq.base.conflicts(
        &w1_stm32h7_irq.base, (const uint8_t *)&irq_cfg, (const uint8_t *)&irq_cfg));

    g_w1_nvic_disable_calls = 0u;
    g_w1_nvic_enable_calls  = 0u;
    g_w1_nvic_setprio_calls = 0u;
    TEST_CHECK(nvic_enable(&irq_cfg).code == OS_INVALID_CONTEXT);
    TEST_CHECK(g_w1_nvic_enable_calls == 0u);
    TEST_CHECK(g_w1_nvic_setprio_calls == 0u);
    TEST_CHECK(!g_w1_nvic_enabled[(uint32_t)USART1_IRQn]);
    TEST_CHECK(nvic_disable(&irq_cfg).code == OS_OK);

    g_w1_nvic_disable_calls = 0u;
    g_w1_nvic_enable_calls  = 0u;
    g_w1_nvic_setprio_calls = 0u;
    TEST_CHECK(nvic_attach(&irq_cfg, &dummy_listener).code == OS_OK);
    TEST_CHECK(g_w1_nvic_disable_calls == 0u);
    TEST_CHECK(g_w1_nvic_enable_calls == 0u);
    TEST_CHECK(g_w1_nvic_setprio_calls == 1u);

    /* Different listener on same IRQn -> OS_BUSY */
    TEST_CHECK(nvic_attach(&irq_cfg, &other_listener).code == OS_BUSY);

    /* Same listener idempotent re-attach while enabled preserves ARMv7-M B3.4.9 */
    g_w1_nvic_enabled[(uint32_t)USART1_IRQn] = true;
    w1_trace_reset();
    TEST_CHECK(nvic_attach(&irq_cfg, &dummy_listener).code == OS_OK);
    TEST_CHECK(find_trace_subseq(k_att_en, 6u));
    TEST_CHECK(g_w1_nvic_enabled[(uint32_t)USART1_IRQn]);

    w1_trace_reset();
    TEST_CHECK(nvic_enable(&irq_cfg).code == OS_OK);
    TEST_CHECK(find_trace_subseq(k_en_en, 5u));
    TEST_CHECK(g_w1_nvic_enabled[(uint32_t)USART1_IRQn]);

    g_w1_nvic_enabled[(uint32_t)USART1_IRQn] = false;
    g_w1_nvic_disable_calls = 0u;
    g_w1_nvic_enable_calls  = 0u;
    g_w1_nvic_setprio_calls = 0u;
    TEST_CHECK(nvic_enable(&irq_cfg).code == OS_OK);
    TEST_CHECK(g_w1_nvic_disable_calls == 0u);
    TEST_CHECK(g_w1_nvic_setprio_calls == 1u);
    TEST_CHECK(g_w1_nvic_enable_calls == 1u);
    w1_stm32h7_irq_detach(USART1_IRQn);
    TEST_CHECK(g_irq_owners[(uint32_t)USART1_IRQn] == NULL);
    g_w1_nvic_enabled[(uint32_t)USART1_IRQn] = false;
    g_w1_nvic_enable_calls  = 0u;
    g_w1_nvic_setprio_calls = 0u;
    TEST_CHECK(nvic_enable(&irq_cfg).code == OS_INVALID_CONTEXT);
    TEST_CHECK(g_w1_nvic_enable_calls == 0u);
    TEST_CHECK(g_w1_nvic_setprio_calls == 0u);
    TEST_CHECK(!g_w1_nvic_enabled[(uint32_t)USART1_IRQn]);
  }

  /* P2-13 + P3-12: GPIO provider claim consistency, unclaimed skip,
   * GPIO_PIN_All early release bound, and 4-row analog switch table.
   */
  memset(&g_gpio_state, 0, sizeof(g_gpio_state));
  g_w1_gpio_deinit_calls = 0u;
  g_w1_analog_sw_calls   = 0u;
  g_h7_mock.on_bus_clk_ctrl = NULL;

  /* Unclaimed pin release performs 0 HAL_GPIO_DeInit calls */
  pin_cfg.pins = &pa2_spec;
  pin_cfg.pin_count = 1u;
  TEST_CHECK(gpio_release(&pin_cfg).code == OS_OK);
  TEST_CHECK(g_w1_gpio_deinit_calls == 0u);

  /* Early-only pin excluded from BOTH read_claimed & write_claimed */
  TEST_CHECK(stm32h7_gpio_claim_early_pin(pa15_spec).code == OS_OK);
  TEST_CHECK(stm32h7_gpio_claim_early_pin(pa0_spec).code == OS_OK);
  TEST_CHECK(g_w1_analog_sw_calls == 1u);
  TEST_CHECK(g_w1_analog_sw_last_id == SYSCFG_SWITCH_PA0);
  TEST_CHECK(g_w1_analog_sw_last_state == SYSCFG_SWITCH_PA0_CLOSE);
  TEST_CHECK(stm32h7_gpio_read_claimed_pin(0u, 15u, &high).code == OS_CONFIG_CONFLICT);
  TEST_CHECK(w1_gpio_write_claimed_pin(0u, 15u, true).code == OS_CONFIG_CONFLICT);

  /* Claim PA0 via device, then release early mask (GPIO_PIN_0 | GPIO_PIN_15 = 0x8001) */
  pin_cfg.pins = &pa0_spec;
  pin_cfg.pin_count = 1u;
  TEST_CHECK(gpio_apply(&pin_cfg).code == OS_OK);
  stm32h7_gpio_release_early_pin(0u, (uint32_t)(GPIO_PIN_0 | GPIO_PIN_15));
  TEST_CHECK(g_w1_gpio_deinit_calls == 1u);
  TEST_CHECK(g_w1_gpio_deinit_last_mask == (uint32_t)GPIO_PIN_15); /* PA0 preserved! */

  /* P2-14 + P2-12: GPIO driver atomic in-place EXTI edge update (0 detach!) */
  {
    stm32h7_gpio_priv_storage priv;
    struct stm32h7_gpio_driver_config drv_cfg;
    os_resource res_desc;
    os_device_desc dev;
    stm32h7_gpio_hw *hw;
    stm32h7_exti_listener other = { .on_exti = w1_dummy_exti_cb };

    memset(&priv, 0, sizeof(priv));
    memset(&drv_cfg, 0, sizeof(drv_cfg));
    memset(&res_desc, 0, sizeof(res_desc));
    memset(&dev, 0, sizeof(dev));

    res_desc.kind        = OS_RESOURCE_PIN;
    res_desc.config      = (const uint8_t *)&pin_cfg;
    res_desc.config_size = sizeof(pin_cfg);
    drv_cfg.irq_enabled  = false;
    drv_cfg.irq_priority = 10u;
    dev.family           = OS_FAMILY_GPIO;
    dev.resources        = &res_desc;
    dev.resource_count   = 1u;
    dev.drv_priv         = (uintptr_t)&priv;

    /* P1-2: Wrong family rejected with OS_TYPE_MISMATCH BEFORE dereferencing family_config */
    {
      uint8_t foreign_fam_cfg[32];
      memset(foreign_fam_cfg, 0xFF, sizeof(foreign_fam_cfg));
      dev.family        = OS_FAMILY_UART;
      dev.family_config = foreign_fam_cfg;
      TEST_CHECK(stm32h7_gpio_driver_probe(&dev, &drv_cfg).code == OS_TYPE_MISMATCH);
      dev.family        = OS_FAMILY_NONE;
      TEST_CHECK(stm32h7_gpio_driver_probe(&dev, &drv_cfg).code == OS_TYPE_MISMATCH);
      dev.family        = OS_FAMILY_GPIO;
      dev.family_config = NULL;
    }

    /* Bit-22 EXTI mismatch (pin has EXTI bit set, drv_cfg.irq_enabled == false) -> OS_CONFIG_CONFLICT */
    TEST_CHECK(stm32h7_gpio_driver_probe(&dev, &drv_cfg).code == OS_CONFIG_CONFLICT);

    /* stm32h7_pin_spec_reconfig preserves bit 22 EXTI */
    TEST_CHECK(stm32h7_pin_exti(stm32h7_pin_spec_reconfig(
        pa0_spec, STM32H7_PIN_MODE_OUTPUT_PP, 0u, true)));
    TEST_CHECK(!stm32h7_pin_exti(stm32h7_pin_spec_reconfig(
        pa2_spec, STM32H7_PIN_MODE_INPUT, 0u, false)));

    /* GPIO provider validate_config & conflicts (pins + EXTI lines + reserved bits) */
    {
      stm32h7_pin_spec bad_resv = (stm32h7_pin_spec)(pa2_spec | (UINT32_C(1) << 23u));
      stm32h7_pin_spec dup_pin[2] = { pa2_spec, pa2_spec };
      stm32h7_pin_spec pb0_exti =
          (stm32h7_pin_spec)(STM32H7_PIN_SPEC(1u, 0u, STM32H7_PIN_MODE_INPUT,
                                              GPIO_NOPULL, GPIO_SPEED_FREQ_LOW,
                                              0u, false, false) |
                             STM32H7_PIN_SPEC_EXTI);
      stm32h7_pin_spec pb0_noexti =
          STM32H7_PIN_SPEC(1u, 0u, STM32H7_PIN_MODE_INPUT,
                           GPIO_NOPULL, GPIO_SPEED_FREQ_LOW, 0u, false, false);
      stm32h7_pin_spec dup_exti[2] = { pa0_spec, pb0_exti };
      struct stm32h7_gpio_config c_bad = { &bad_resv, 1u };
      struct stm32h7_gpio_config c_dup = { dup_pin, 2u };
      struct stm32h7_gpio_config c_dexti = { dup_exti, 2u };
      struct stm32h7_gpio_config c_pa0 = { &pa0_spec, 1u };
      struct stm32h7_gpio_config c_pb0e = { &pb0_exti, 1u };
      struct stm32h7_gpio_config c_pb0n = { &pb0_noexti, 1u };

      TEST_CHECK(!stm32h7_gpio.base.validate_config(&stm32h7_gpio.base, (const uint8_t *)&c_bad));
      TEST_CHECK(!stm32h7_gpio.base.validate_config(&stm32h7_gpio.base, (const uint8_t *)&c_dup));
      TEST_CHECK(!stm32h7_gpio.base.validate_config(&stm32h7_gpio.base, (const uint8_t *)&c_dexti));
      TEST_CHECK(stm32h7_gpio.base.validate_config(&stm32h7_gpio.base, (const uint8_t *)&c_pa0));
      TEST_CHECK(stm32h7_gpio.base.conflicts(&stm32h7_gpio.base,
                                             (const uint8_t *)&c_pa0, (const uint8_t *)&c_pb0e));
      TEST_CHECK(!stm32h7_gpio.base.conflicts(&stm32h7_gpio.base,
                                              (const uint8_t *)&c_pa0, (const uint8_t *)&c_pb0n));
    }

    drv_cfg.irq_enabled  = true;
    TEST_CHECK(stm32h7_gpio_driver_probe(&dev, &drv_cfg).code == OS_OK);
    hw = (stm32h7_gpio_hw *)&priv;

    g_w1_irq_attach_calls   = 0u;
    g_w1_irq_detach_calls   = 0u;
    g_w1_nvic_disable_calls = 0u;
    TEST_CHECK(stm32h7_gpio_set_irq_edge(&hw->base, OS_GPIO_PHYS_EDGE_RISING).code == OS_OK);
    TEST_CHECK(g_w1_irq_attach_calls == 1u);
    TEST_CHECK((g_w1_exti_rtsr & LL_EXTI_LINE_0) != 0u &&
               (g_w1_exti_ftsr & LL_EXTI_LINE_0) == 0u);

    /* Different listener rejected with OS_BUSY */
    TEST_CHECK(stm32h7_gpio_exti_attach(0u, 0u, STM32H7_EXTI_FALLING, 10u, &other).code == OS_BUSY);

    /* Same owner updates edge in-place: ZERO irq_detach / NVIC disable! */
    TEST_CHECK(stm32h7_gpio_set_irq_edge(&hw->base, OS_GPIO_PHYS_EDGE_FALLING).code == OS_OK);
    TEST_CHECK(g_w1_irq_detach_calls == 0u);
    TEST_CHECK(g_w1_nvic_disable_calls == 0u);
    TEST_CHECK((g_w1_exti_rtsr & LL_EXTI_LINE_0) == 0u &&
               (g_w1_exti_ftsr & LL_EXTI_LINE_0) != 0u);

    /* P2-12: EXTI detach emits EXTI_CLEAR -> DSB -> NVIC_DISABLE -> DSB -> ISB -> CLEAR -> DETACH */
    w1_trace_reset();
    TEST_CHECK(stm32h7_gpio_shutdown(&hw->base).code == OS_OK);
    {
      static const w1_trace_evt k_exti_det[] =
      {
        EVT_EXTI_CLEAR_FLAG, EVT_DSB, EVT_NVIC_DISABLE, EVT_DSB, EVT_ISB,
        EVT_NVIC_CLEAR_PENDING, EVT_IRQ_DETACH
      };
      TEST_CHECK(find_trace_subseq(k_exti_det, 7u));
    }
  }

  return 0;
}
