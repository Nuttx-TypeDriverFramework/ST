/* STM32H7 family reset entry, Stage-0 boot sequence & LL bus clock control */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/cache.h>
#include <nuttx/init.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/platform.h>
#include <arch/chip/chip.h>
#include <arch/chip/irq.h>
#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_mpu.h>
#include <arch/chip/stm32h7_uart_early.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_bus.h>

#include "stm32h7_boot_internal.h"

_Static_assert(STM32H7_DCACHE_LINE_BYTES == __SCB_DCACHE_LINE_SIZE,
               "STM32H7 cache line must match CMSIS");
_Static_assert(NVIC_SYSH_PRIORITY_STEP == (1 << (8 - __NVIC_PRIO_BITS)),
               "STM32H7 NVIC priority step must match __NVIC_PRIO_BITS");

extern uint8_t _sbss[];
extern uint8_t _ebss[];
extern uint8_t _sdata[];
extern uint8_t _edata[];
extern const uint32_t _sidata[];
#ifdef CONFIG_ARCH_RAMFUNCS
extern const uint8_t _framfuncs[];
extern uint8_t _sramfuncs[];
extern uint8_t _eramfuncs[];
#endif

__attribute__((weak)) extern uint8_t _sdtcm_bss[];
__attribute__((weak)) extern uint8_t _edtcm_bss[];
__attribute__((weak)) extern uint8_t __ics_abi_bss_vars_start[];
__attribute__((weak)) extern uint8_t __ics_abi_bss_vars_end[];

#ifdef CONFIG_ARCH_FPU
extern void arm_fpuconfig(void);
#endif
#ifdef CONFIG_ARMV7M_STACKCHECK
extern void arm_stack_check_init(void) noinstrument_function;
#endif
#if defined(CONFIG_STACK_COLORATION) && \
    defined(CONFIG_ARCH_INTERRUPTSTACK) && CONFIG_ARCH_INTERRUPTSTACK > 3
extern void arm_color_intstack(void);
#endif
#ifdef CONFIG_ARM_MPU_EARLY_RESET
extern void mpu_early_reset(void);
#else
#  define mpu_early_reset() do { } while (0)
#endif
#ifdef CONFIG_ARM_MPU_RESET
extern void mpu_reset(void);
#else
#  define mpu_reset() do { } while (0)
#endif
extern void irq_initialize(void);

#if defined(CONFIG_DEBUG_FEATURES) && defined(CONFIG_ARCH_LOWPUTC)
#  define showprogress(c) up_putc(c)
#else
#  define showprogress(c) do { } while (0)
#endif

static spinlock_t g_bus_clk_lock = SP_UNLOCKED;
static uint32_t g_stm32h7_boot_reset_flags;

const uintptr_t g_idle_topstack =
    (uintptr_t)_ebss + CONFIG_IDLETHREAD_STACKSIZE;

static noinstrument_function void clear_range(uint8_t *start, uint8_t *end)
{
  volatile uint32_t *dst;

  if (start == NULL || end == NULL || end <= start)
    {
      return;
    }

  if ((((uintptr_t)start | (uintptr_t)end) & (uintptr_t)3u) != 0u)
    {
      for (;;)
        {
          __NOP();
        }
    }

  dst = (volatile uint32_t *)(uintptr_t)start;
  while (dst < (const volatile uint32_t *)(uintptr_t)end)
    {
      *dst++ = 0u;
    }
}

static noinstrument_function void copy_initialized_section(
    uint8_t *start, uint8_t *end, const uint32_t *load)
{
  volatile uint32_t *dst;

  if (start == NULL || end == NULL || end <= start)
    {
      return;
    }

  if (load == NULL ||
      (((uintptr_t)start | (uintptr_t)end | (uintptr_t)load) &
       (uintptr_t)3u) != 0u)
    {
      for (;;)
        {
          __NOP();
        }
    }

  dst = (volatile uint32_t *)(uintptr_t)start;
  while (dst < (const volatile uint32_t *)(uintptr_t)end)
    {
      *dst++ = *load++;
    }
}

static noinstrument_function void boot_enable_tcm(void)
{
#ifdef CONFIG_ARMV7M_ITCM
  SCB->ITCMCR = (SCB->ITCMCR & ~(SCB_ITCMCR_EN_Msk | SCB_ITCMCR_RMW_Msk |
                                 SCB_ITCMCR_RETEN_Msk)) |
                SCB_ITCMCR_EN_Msk | SCB_ITCMCR_RMW_Msk | SCB_ITCMCR_RETEN_Msk;
#else
  SCB->ITCMCR &= ~SCB_ITCMCR_EN_Msk;
#endif
  /* Keep Cortex-M7 128 KB DTCM enabled with atomic 39-bit ECC RMW enabled
   * before .bss/.data/.ramfunc initialization so DTCM accesses preserve ECC.
   */
  SCB->DTCMCR = (SCB->DTCMCR & ~(SCB_DTCMCR_EN_Msk | SCB_DTCMCR_RMW_Msk |
                                 SCB_DTCMCR_RETEN_Msk)) |
                SCB_DTCMCR_EN_Msk | SCB_DTCMCR_RMW_Msk | SCB_DTCMCR_RETEN_Msk;
  __DSB();
  __ISB();
}

static noinstrument_function void boot_init_memory(void)
{
  /* Idempotently retire inherited caches/FPU across debugger soft-reset */
  if ((SCB->CCR & SCB_CCR_DC_Msk) != 0u)
    {
      SCB_DisableDCache();
    }

  if ((SCB->CCR & SCB_CCR_IC_Msk) != 0u)
    {
      SCB_DisableICache();
    }

#ifndef CONFIG_ARCH_FPU
  FPU->FPCCR &= ~(FPU_FPCCR_ASPEN_Msk | FPU_FPCCR_LSPEN_Msk |
                  FPU_FPCCR_LSPACT_Msk);
  __set_CONTROL(__get_CONTROL() & ~CONTROL_FPCA_Msk);
  SCB->CPACR &= ~(0x0fu << 20);
  __DSB();
  __ISB();
#endif

  HAL_MPU_Disable();
  mpu_early_reset();

  /* Enable D2 SRAM1/2(/3) clocks and ITCM/DTCM before memory init.
   * RM0433/RM0468: D3 SRAM4 is unconditionally clocked in Run mode (bit 29 in
   * RCC->AHB4ENR is Reserved on H723/H743; LL_AHB4_GRP1_PERIPH_SRAM4 aliases
   * RCC_AHB4LPENR_SRAM4LPEN). Re-assert Sleep retention via EnableClockSleep,
   * and only touch AHB4ENR on silicon defining RCC_AHB4ENR_SRDSRAMEN.
   */
  LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_D2SRAM1 |
                           LL_AHB2_GRP1_PERIPH_D2SRAM2
#ifdef LL_AHB2_GRP1_PERIPH_D2SRAM3
                           | LL_AHB2_GRP1_PERIPH_D2SRAM3
#endif
                           );
#ifdef RCC_AHB4ENR_SRDSRAMEN
  LL_AHB4_GRP1_EnableClock(LL_AHB4_GRP1_PERIPH_SRDSRAM);
#endif
  LL_AHB4_GRP1_EnableClockSleep(LL_AHB4_GRP1_PERIPH_SRAM4);
  boot_enable_tcm();

  clear_range(_sbss, _ebss);
  clear_range(_sdtcm_bss, _edtcm_bss);
  clear_range(__ics_abi_bss_vars_start, __ics_abi_bss_vars_end);

#if defined(CONFIG_STACK_COLORATION) && \
    defined(CONFIG_ARCH_INTERRUPTSTACK) && CONFIG_ARCH_INTERRUPTSTACK > 3
  arm_color_intstack();
#endif
  copy_initialized_section(_sdata, _edata, _sidata);
#ifdef CONFIG_ARCH_RAMFUNCS
  copy_initialized_section(_sramfuncs, _eramfuncs,
                           (const uint32_t *)(uintptr_t)_framfuncs);
#endif
}

static noinstrument_function void boot_latch_reset_flags(void)
{
  static const struct
  {
    uint32_t rcc_flag;
    uint32_t boot_flag;
  } k_reset_flags[7] =
  {
    { RCC_FLAG_IWDG1RST, STM32H7_RESET_FLAG_IWDG1 },
    { RCC_FLAG_WWDG1RST, STM32H7_RESET_FLAG_WWDG1 },
    { RCC_FLAG_SFTRST,   STM32H7_RESET_FLAG_SFT   },
    { RCC_FLAG_PINRST,   STM32H7_RESET_FLAG_PIN   },
    { RCC_FLAG_PORRST,   STM32H7_RESET_FLAG_POR   },
    { RCC_FLAG_BORRST,   STM32H7_RESET_FLAG_BOR   },
    { RCC_FLAG_LPWR1RST, STM32H7_RESET_FLAG_LPWR1 }
  };
  uint32_t flags = STM32H7_RESET_FLAG_NONE;
  size_t i;

  for (i = 0u; i < sizeof(k_reset_flags) / sizeof(k_reset_flags[0]); i++)
    {
      if (__HAL_RCC_GET_FLAG(k_reset_flags[i].rcc_flag) != 0u)
        {
          flags |= k_reset_flags[i].boot_flag;
        }
    }

  g_stm32h7_boot_reset_flags = flags;
  __HAL_RCC_CLEAR_RESET_FLAGS();
}

static noinstrument_function void boot_init_core_nvic(void)
{
  uint32_t irqn;

  /* Enable Cortex-M7 DWT cycle counter so HAL_GetTick advances pre-OS */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  __DSB();
  __ISB();
  DWT->LAR = UINT32_C(0xC5ACCE55);
  DWT->CYCCNT = 0u;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  /* Retire inherited SysTick, pending core exceptions, and NVIC pending IRQs */
  SysTick->CTRL = 0u;
  SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk | SCB_ICSR_PENDSVCLR_Msk;
  HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);
  for (irqn = 0u; irqn < (uint32_t)(NR_IRQS - ARMV7M_IRQ_EXTINT); irqn++)
    {
      HAL_NVIC_DisableIRQ((IRQn_Type)irqn);
      HAL_NVIC_ClearPendingIRQ((IRQn_Type)irqn);
    }

#ifdef CONFIG_ARCH_FPU
  arm_fpuconfig();
  __DSB();
  __ISB();
#endif

  irq_initialize();
  HAL_NVIC_SetPriority(PendSV_IRQn,
                       (uint32_t)(NVIC_SYSH_PRIORITY_MIN >>
                                  (8u - __NVIC_PRIO_BITS)),
                       0u);
#ifdef CONFIG_ARMV7M_STACKCHECK
  arm_stack_check_init();
#endif
}

static noinstrument_function void boot_disable_fmc_bank1(void)
{
  bool was_enabled =
      LL_AHB3_GRP1_IsEnabledClock(LL_AHB3_GRP1_PERIPH_FMC) != 0u;

  if (!was_enabled)
    {
      LL_AHB3_GRP1_EnableClock(LL_AHB3_GRP1_PERIPH_FMC);
    }

  /* RM0433/RM0468 + ST AN4838: clear Bank1 NOR/PSRAM MBKEN before enabling
   * L1 I/D-Cache to prevent speculative AXI stalls to unpopulated 0x60000000.
   */
  CLEAR_BIT(FMC_Bank1_R->BTCR[0], FMC_BCRx_MBKEN);
  (void)FMC_Bank1_R->BTCR[0];
  __DSB();

  if (!was_enabled)
    {
      LL_AHB3_GRP1_DisableClock(LL_AHB3_GRP1_PERIPH_FMC);
    }
}

static noinstrument_function void boot_init_tcm_and_caches(void)
{
  mpu_reset();
  stm32h7_mpu_init_base();
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
  showprogress('B');
  showprogress('C');

  boot_disable_fmc_bank1();

#ifdef CONFIG_ARMV7M_ICACHE
  up_enable_icache();
#endif
#ifdef CONFIG_ARMV7M_DCACHE
#  ifdef CONFIG_ARMV7M_DCACHE_WRITETHROUGH
  SCB->CACR |= SCB_CACR_FORCEWT_Msk | SCB_CACR_SIWT_Msk;
#  else
  SCB->CACR &= ~(SCB_CACR_FORCEWT_Msk | SCB_CACR_SIWT_Msk);
#  endif
  __DSB();
  up_enable_dcache();
#endif
  showprogress('D');
}

static noinstrument_function void boot_init_platform(uint32_t core_hz)
{
#ifndef CONFIG_ARCH_PERF_EVENTS
  (void)core_hz;
#endif

  /* Register SoC platform lifecycle hooks before nx_start() enters
   * board_late_initialize(). When CONFIG_STM32H7_UART is disabled,
   * stm32_console_stub.c provides link-time zero-overhead stubs.
   */
#ifdef CONFIG_TYPED_DRIVER_FRAMEWORK
  os_platform_set_memory_init_hook(stm32h7_memory_initialize);
  os_platform_set_early_retire_hook(stm32h7_early_uart_retire_unclaimed);
#endif

#ifdef CONFIG_ARCH_PERF_EVENTS
  up_perf_init((void *)(uintptr_t)core_hz);
#endif
}

static __attribute__((used, no_instrument_function)) void stm32h7_boot_c(void);

/* Common ARMv7-M start sets MSP. STM32H7 power supply commit must execute
 * without touching SRAM stack frames before entering C initialization.
 */
__attribute__((naked, no_instrument_function)) void __start(void)
{
  __asm__ volatile ("cpsid i\n"
                    "bl stm32h7_variant_supply_init\n"
                    "mov lr, #0\n"
                    "b stm32h7_boot_c");
}

static __attribute__((used, no_instrument_function)) void stm32h7_boot_c(void)
{
  uint32_t core_hz;

#ifdef CONFIG_ARMV7M_STACKCHECK
  __asm__ volatile ("sub r10, sp, %0" : :
                    "r"(CONFIG_IDLETHREAD_STACKSIZE - 64));
#endif

  boot_init_memory();
  boot_latch_reset_flags();
  boot_init_core_nvic();

  /* Stage 0: initialize PLL/clock tree directly from firmware C struct */
#ifdef CONFIG_TYPED_DRIVER_FRAMEWORK
  core_hz = stm32h7_variant_clock_init(&g_stm32h7_clock_config);
#else
  core_hz = stm32h7_variant_clock_init(NULL);
#endif
  stm32h7_tick_reanchor_hz(core_hz);

#ifdef CONFIG_TYPED_DRIVER_FRAMEWORK
  stm32h7_early_uart_init(&g_stm32h7_early_uart_config);
#endif
  showprogress('A');

  boot_init_tcm_and_caches();
  boot_init_platform(core_hz);

  showprogress('E');
  showprogress('\r');
  showprogress('\n');
  nx_start();
}

uint32_t stm32h7_boot_reset_flags(void)
{
  return g_stm32h7_boot_reset_flags;
}

#define BUS_CLK_OP(grp)                                    \
  case STM32H7_LL_BUS_##grp:                               \
    if (enable)      { LL_##grp##_EnableClock(periph_mask); } \
    if (pulse_reset)                                       \
      {                                                    \
        LL_##grp##_ForceReset(periph_mask);                \
        LL_##grp##_ReleaseReset(periph_mask);              \
      }                                                    \
    if (!enable)     { LL_##grp##_DisableClock(periph_mask); } \
    break

/* LL bus clock helper: ST HAL has no parameterized runtime-mask bus clock gate API */
bool stm32h7_ll_bus_clock_control(uint8_t bus_group, uint32_t periph_mask,
                                  bool enable, bool pulse_reset)
{
  irqstate_t flags = spin_lock_irqsave(&g_bus_clk_lock);
  bool ok = true;

  switch (bus_group)
    {
      BUS_CLK_OP(AHB1_GRP1);
      BUS_CLK_OP(AHB2_GRP1);
      BUS_CLK_OP(AHB3_GRP1);
      BUS_CLK_OP(AHB4_GRP1);
      BUS_CLK_OP(APB1_GRP1);
      BUS_CLK_OP(APB1_GRP2);
      BUS_CLK_OP(APB2_GRP1);
      BUS_CLK_OP(APB3_GRP1);
      BUS_CLK_OP(APB4_GRP1);
      default:
        ok = false;
        break;
    }

  spin_unlock_irqrestore(&g_bus_clk_lock, flags);
  return ok;
}

#undef BUS_CLK_OP

os_result stm32h7_rcc_enable_csi(uint32_t timeout_ms)
{
  irqstate_t flags;
  os_deadline deadline;

  flags = spin_lock_irqsave(&g_bus_clk_lock);
  __HAL_RCC_CSI_ENABLE();
  spin_unlock_irqrestore(&g_bus_clk_lock, flags);

  deadline = OS_DEADLINE_MS(timeout_ms);
  for (;;)
    {
      if (__HAL_RCC_GET_FLAG(RCC_FLAG_CSIRDY) != 0u)
        {
          return OS_RESULT_OK;
        }

      if (os_typed_deadline_expired(deadline))
        {
          break;
        }

      os_typed_sleep_us(200u);
    }

  return (__HAL_RCC_GET_FLAG(RCC_FLAG_CSIRDY) != 0u) ?
         OS_RESULT_OK :
         (os_result){ OS_TIMEOUT, OS_DOMAIN_PLATFORM, 0u, 0u };
}
