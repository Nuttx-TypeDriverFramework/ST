/* STM32H7 family reset entry, Stage-0 C-struct clock/early-UART init, All-Cacheable SRAM init, and SysTick */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/cache.h>
#include <nuttx/clock.h>
#include <nuttx/init.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <nuttx/timers/arch_timer.h>
#include <nuttx/timers/timer.h>
#include <nuttx/typed/platform.h>
#include <arch/chip/irq.h>
#include <arch/chip/stm32h7_uart_early.h>
#include <arch/chip/stm32h7_variant.h>

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_bus.h>
#include <stm32h7xx_ll_rcc.h>
#include <stm32h7xx_ll_system.h>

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
#ifdef CONFIG_ARMV7M_SYSTICK
extern struct timer_lowerhalf_s *systick_initialize(bool coreclk,
                                                    unsigned int freq,
                                                    int minor);
#endif
extern void irq_initialize(void);

#if defined(CONFIG_DEBUG_FEATURES) && defined(CONFIG_ARCH_LOWPUTC)
#  define showprogress(c) up_putc(c)
#else
#  define showprogress(c) do { } while (0)
#endif

static spinlock_t g_bus_clk_lock = SP_UNLOCKED;
static spinlock_t g_syscfg_lock = SP_UNLOCKED;

const uintptr_t g_idle_topstack =
    (uintptr_t)_ebss + CONFIG_IDLETHREAD_STACKSIZE;

static uint32_t g_core_clock_hz;
static uint32_t g_stm32h7_boot_reset_flags;
static uint32_t g_hal_tick_ms;
static uint32_t g_hal_last_cyccnt;
static uint32_t g_hal_cyc_rem;
static uint32_t g_hal_cpms = 64000u;

static uint32_t hal_advance_dwt(void)
{
  irqstate_t flags = up_irq_save();
  uint32_t cyc = DWT->CYCCNT;
  uint32_t delta = cyc - g_hal_last_cyccnt;
  uint32_t tick_ms;

  g_hal_last_cyccnt = cyc;
  if (delta > 0u)
    {
      uint64_t total = (uint64_t)g_hal_cyc_rem + delta;
      g_hal_tick_ms += (uint32_t)(total / g_hal_cpms);
      g_hal_cyc_rem = (uint32_t)(total % g_hal_cpms);
    }

  tick_ms = g_hal_tick_ms;
  up_irq_restore(flags);
  return tick_ms;
}

static void hal_reanchor_clock_hz(uint32_t core_hz)
{
  irqstate_t flags = up_irq_save();
  uint32_t cyc = DWT->CYCCNT;
  uint32_t delta = cyc - g_hal_last_cyccnt;

  g_hal_last_cyccnt = cyc;
  if (delta > 0u)
    {
      uint64_t total = (uint64_t)g_hal_cyc_rem + delta;
      g_hal_tick_ms += (uint32_t)(total / g_hal_cpms);
    }

  g_hal_cyc_rem = 0u;
  g_hal_cpms = core_hz >= 1000u ? (core_hz / 1000u) : 64000u;
  up_irq_restore(flags);
}

os_result stm32h7_silicon_identify_expected(uint32_t expected_dev_id,
                                            uint32_t *out_dev_id,
                                            uint16_t *out_rev_id)
{
  uint32_t dev;
  uint16_t rev;

  if (out_dev_id == NULL || out_rev_id == NULL)
    {
      return (os_result){ OS_INVALID_ARGUMENT, OS_DOMAIN_PLATFORM, 0u, 0u };
    }

  dev = HAL_GetDEVID();
  rev = (uint16_t)HAL_GetREVID();
  if (dev != expected_dev_id)
    {
      return (os_result){ OS_UNSUPPORTED, OS_DOMAIN_PLATFORM, 0u, 0u };
    }

  *out_dev_id = dev;
  *out_rev_id = rev;
  return OS_RESULT_OK;
}

void stm32h7_mpu_apply_regions(const stm32h7_mpu_region_desc *regions,
                               size_t count)
{
  MPU_Region_InitTypeDef reg = { 0 };
  size_t i;

  if (regions == NULL)
    {
      return;
    }

  for (i = 0u; i < count; i++)
    {
      reg.Enable           = MPU_REGION_ENABLE;
      reg.Number           = regions[i].number;
      reg.BaseAddress      = regions[i].base;
      reg.Size             = regions[i].size;
      reg.SubRegionDisable = regions[i].srd;
      reg.TypeExtField     = regions[i].tex;
      reg.AccessPermission = regions[i].access;
      reg.DisableExec      = regions[i].exec;
      reg.IsShareable      = regions[i].shareable;
      reg.IsCacheable      = regions[i].cacheable;
      reg.IsBufferable     = regions[i].bufferable;
      HAL_MPU_ConfigRegion(&reg);
    }
}

/* ST AN4838 Cortex-M7 MPU table configured before enabling L1 I/D-Cache:
 * Region 0 guards 0x00000000..0xDFFFFFFF (including uninitialized 0x70000000
 * OCTOSPI2, 0x90000000 OCTOSPI1, 0xC0000000/0xD0000000 FMC SDRAM, and unmapped
 * AXI holes) as No-Access / XN=1 to block speculative cache linefills; SubRegion 7
 * (0xE0000000..0xFFFFFFFF PPB/System) uses MPU_PRIVILEGED_DEFAULT. Higher regions
 * enable valid on-chip memories with S=0 (Not-Shareable) so Cortex-M7 L1 D-Cache
 * operates in true WT (Flash) and WBWA (AXI/D2/D3 SRAMs), matching stm32h7_cache.c
 * inspection. Sub-series Flash & AXI/D2/D3 SRAM geometry (R2/R5/R6/R7[/R14]) is
 * configured by stm32h7_variant_mpu_config() in chip/stm32h7<line>/.
 */
static void stm32h7_configure_mpu(void)
{
  static const stm32h7_mpu_region_desc k_common_regions[] =
  {
    /* R0: 4 GB background guard (SRD=0x80 leaves 0xE0000000..0xFFFFFFFF PPB) */
    { MPU_REGION_NUMBER0, 0x00000000u, MPU_REGION_SIZE_4GB,   0x80u,
      MPU_REGION_NO_ACCESS,   MPU_INSTRUCTION_ACCESS_DISABLE,
      MPU_TEX_LEVEL0, MPU_ACCESS_NOT_CACHEABLE, MPU_ACCESS_NOT_BUFFERABLE,
      MPU_ACCESS_SHAREABLE },

    /* R1: ITCM 64 KB (0x00000000..0x0000FFFF) - Normal Non-Cacheable RWX */
    { MPU_REGION_NUMBER1, 0x00000000u, MPU_REGION_SIZE_64KB,  0x00u,
      MPU_REGION_FULL_ACCESS, MPU_INSTRUCTION_ACCESS_ENABLE,
      MPU_TEX_LEVEL1, MPU_ACCESS_NOT_CACHEABLE, MPU_ACCESS_NOT_BUFFERABLE,
      MPU_ACCESS_NOT_SHAREABLE },

    /* R3: System OTP / UID / Flash size (0x1FF00000..0x1FF1FFFF) - RO XN=1 */
    { MPU_REGION_NUMBER3, 0x1FF00000u, MPU_REGION_SIZE_128KB, 0x00u,
      MPU_REGION_PRIV_RO_URO, MPU_INSTRUCTION_ACCESS_DISABLE,
      MPU_TEX_LEVEL1, MPU_ACCESS_NOT_CACHEABLE, MPU_ACCESS_NOT_BUFFERABLE,
      MPU_ACCESS_NOT_SHAREABLE },

    /* R4: DTCM 128 KB (0x20000000..0x2001FFFF) - Normal Non-Cacheable XN=1 */
    { MPU_REGION_NUMBER4, 0x20000000u, MPU_REGION_SIZE_128KB, 0x00u,
      MPU_REGION_FULL_ACCESS, MPU_INSTRUCTION_ACCESS_DISABLE,
      MPU_TEX_LEVEL1, MPU_ACCESS_NOT_CACHEABLE, MPU_ACCESS_NOT_BUFFERABLE,
      MPU_ACCESS_NOT_SHAREABLE },

    /* R8: Backup SRAM 4 KB (0x38800000..0x38800FFF) - Device XN=1 */
    { MPU_REGION_NUMBER8, 0x38800000u, MPU_REGION_SIZE_4KB,   0x00u,
      MPU_REGION_FULL_ACCESS, MPU_INSTRUCTION_ACCESS_DISABLE,
      MPU_TEX_LEVEL0, MPU_ACCESS_NOT_CACHEABLE, MPU_ACCESS_BUFFERABLE,
      MPU_ACCESS_SHAREABLE },

    /* R9: Peripherals 512 MB (0x40000000..0x5FFFFFFF) - Device XN=1 */
    { MPU_REGION_NUMBER9, 0x40000000u, MPU_REGION_SIZE_512MB, 0x00u,
      MPU_REGION_FULL_ACCESS, MPU_INSTRUCTION_ACCESS_DISABLE,
      MPU_TEX_LEVEL0, MPU_ACCESS_NOT_CACHEABLE, MPU_ACCESS_BUFFERABLE,
      MPU_ACCESS_SHAREABLE }
  };

  stm32h7_mpu_apply_regions(
      k_common_regions,
      sizeof(k_common_regions) / sizeof(k_common_regions[0]));
  stm32h7_variant_mpu_config();
}

static uint8_t stm32h7_mpu_size_encoding(uint32_t size_bytes, bool *out_ok)
{
  switch (size_bytes)
    {
      case (UINT32_C(1) << 20): *out_ok = true; return MPU_REGION_SIZE_1MB;
      case (UINT32_C(1) << 21): *out_ok = true; return MPU_REGION_SIZE_2MB;
      case (UINT32_C(1) << 22): *out_ok = true; return MPU_REGION_SIZE_4MB;
      case (UINT32_C(1) << 23): *out_ok = true; return MPU_REGION_SIZE_8MB;
      case (UINT32_C(1) << 24): *out_ok = true; return MPU_REGION_SIZE_16MB;
      case (UINT32_C(1) << 25): *out_ok = true; return MPU_REGION_SIZE_32MB;
      case (UINT32_C(1) << 26): *out_ok = true; return MPU_REGION_SIZE_64MB;
      case (UINT32_C(1) << 27): *out_ok = true; return MPU_REGION_SIZE_128MB;
      case (UINT32_C(1) << 28): *out_ok = true; return MPU_REGION_SIZE_256MB;
      default:
        *out_ok = false;
        return 0u;
    }
}

os_result stm32h7_mpu_config_external_ram(uint8_t region_number,
                                          uint32_t base_addr,
                                          uint32_t size_bytes,
                                          os_cache_policy cache_policy,
                                          bool allow_execute,
                                          bool read_only)
{
  MPU_Region_InitTypeDef reg = { 0 };
  bool size_ok = false;
  uint8_t mpu_size;
  uint64_t end_addr;
  irqstate_t flags;

  if (region_number != MPU_REGION_NUMBER10 &&
      region_number != MPU_REGION_NUMBER11)
    {
      return (os_result){ OS_INVALID_ARGUMENT, OS_DOMAIN_MEMORY, 0u, 1u };
    }

  mpu_size = stm32h7_mpu_size_encoding(size_bytes, &size_ok);
  if (!size_ok)
    {
      return (os_result){ OS_INVALID_ARGUMENT, OS_DOMAIN_MEMORY, 0u, 2u };
    }

  if ((base_addr & (size_bytes - 1u)) != 0u)
    {
      return (os_result){ OS_ALIGNMENT_ERROR, OS_DOMAIN_MEMORY, 0u, 3u };
    }

  end_addr = (uint64_t)base_addr + (uint64_t)size_bytes;
  if (base_addr < UINT32_C(0xC0000000) || end_addr > UINT64_C(0xE0000000))
    {
      return (os_result){ OS_INVALID_ARGUMENT, OS_DOMAIN_MEMORY, 0u, 4u };
    }

  reg.Enable           = MPU_REGION_ENABLE;
  reg.Number           = region_number;
  reg.BaseAddress      = base_addr;
  reg.Size             = mpu_size;
  reg.SubRegionDisable = 0x00u;
  reg.AccessPermission = read_only ? MPU_REGION_PRIV_RO_URO :
                                     MPU_REGION_FULL_ACCESS;
  reg.DisableExec      = allow_execute ? MPU_INSTRUCTION_ACCESS_ENABLE :
                                         MPU_INSTRUCTION_ACCESS_DISABLE;
  reg.IsShareable      = MPU_ACCESS_NOT_SHAREABLE;

  switch (cache_policy)
    {
      case OS_CACHE_POLICY_WRITE_BACK:
        reg.TypeExtField = MPU_TEX_LEVEL1;
        reg.IsCacheable  = MPU_ACCESS_CACHEABLE;
        reg.IsBufferable = MPU_ACCESS_BUFFERABLE;
        break;
      case OS_CACHE_POLICY_WRITE_THROUGH:
        reg.TypeExtField = MPU_TEX_LEVEL0;
        reg.IsCacheable  = MPU_ACCESS_CACHEABLE;
        reg.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;
        break;
      case OS_CACHE_POLICY_NONE:
        reg.TypeExtField = MPU_TEX_LEVEL1;
        reg.IsCacheable  = MPU_ACCESS_NOT_CACHEABLE;
        reg.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;
        break;
      default:
        return (os_result){ OS_INVALID_ARGUMENT, OS_DOMAIN_MEMORY, 0u, 5u };
    }

  flags = up_irq_save();
  __DMB();
  HAL_MPU_Disable();
  HAL_MPU_ConfigRegion(&reg);
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
  __DSB();
  __ISB();
  up_irq_restore(flags);
  return OS_RESULT_OK;
}

os_result stm32h7_mpu_validate_external_flash(uint8_t region_number,
                                              uint32_t base_addr,
                                              uint32_t size_bytes)
{
  bool size_ok = false;
  uint64_t end_addr;
  uint32_t win_start;
  uint64_t win_end;

  if (region_number == MPU_REGION_NUMBER12)
    {
      win_start = UINT32_C(0x90000000);
      win_end   = UINT64_C(0xA0000000);
    }
  else if (region_number == MPU_REGION_NUMBER13)
    {
      win_start = UINT32_C(0x70000000);
      win_end   = UINT64_C(0x80000000);
    }
  else
    {
      return (os_result){ OS_INVALID_ARGUMENT, OS_DOMAIN_MEMORY, 0u, 11u };
    }

  (void)stm32h7_mpu_size_encoding(size_bytes, &size_ok);
  if (!size_ok)
    {
      return (os_result){ OS_INVALID_ARGUMENT, OS_DOMAIN_MEMORY, 0u, 12u };
    }

  if ((base_addr & (size_bytes - 1u)) != 0u)
    {
      return (os_result){ OS_ALIGNMENT_ERROR, OS_DOMAIN_MEMORY, 0u, 13u };
    }

  end_addr = (uint64_t)base_addr + (uint64_t)size_bytes;
  if (base_addr < win_start || end_addr > win_end)
    {
      return (os_result){ OS_INVALID_ARGUMENT, OS_DOMAIN_MEMORY, 0u, 14u };
    }

  return OS_RESULT_OK;
}

os_result stm32h7_mpu_config_external_flash(uint8_t region_number,
                                            uint32_t base_addr,
                                            uint32_t size_bytes,
                                            bool allow_execute)
{
  MPU_Region_InitTypeDef reg = { 0 };
  bool size_ok = false;
  uint8_t mpu_size;
  irqstate_t flags;
  os_result res;

  res = stm32h7_mpu_validate_external_flash(region_number,
                                            base_addr,
                                            size_bytes);
  if (res.code != OS_OK)
    {
      return res;
    }

  mpu_size = stm32h7_mpu_size_encoding(size_bytes, &size_ok);
  if (!size_ok)
    {
      return (os_result){ OS_INVALID_ARGUMENT, OS_DOMAIN_MEMORY, 0u, 12u };
    }

  reg.Enable           = MPU_REGION_ENABLE;
  reg.Number           = region_number;
  reg.BaseAddress      = base_addr;
  reg.Size             = mpu_size;
  reg.SubRegionDisable = 0x00u;
  reg.AccessPermission = MPU_REGION_PRIV_RO_URO;
  reg.DisableExec      = allow_execute ? MPU_INSTRUCTION_ACCESS_ENABLE :
                                         MPU_INSTRUCTION_ACCESS_DISABLE;
  /* Normal Write-Through, Not-Shareable (TEX=0, C=1, B=0, S=0), matching R2 */
  reg.TypeExtField     = MPU_TEX_LEVEL0;
  reg.IsCacheable      = MPU_ACCESS_CACHEABLE;
  reg.IsBufferable     = MPU_ACCESS_NOT_BUFFERABLE;
  reg.IsShareable      = MPU_ACCESS_NOT_SHAREABLE;

  flags = up_irq_save();
  __DMB();
  HAL_MPU_Disable();
  HAL_MPU_ConfigRegion(&reg);
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
  __DSB();
  __ISB();
  up_irq_restore(flags);
  return OS_RESULT_OK;
}

void stm32h7_mpu_disable_region(uint8_t region_number)
{
  MPU_Region_InitTypeDef reg = { 0 };
  irqstate_t flags;

  if (region_number != MPU_REGION_NUMBER10 &&
      region_number != MPU_REGION_NUMBER11 &&
      region_number != MPU_REGION_NUMBER12 &&
      region_number != MPU_REGION_NUMBER13)
    {
      return;
    }

  reg.Enable = MPU_REGION_DISABLE;
  reg.Number = region_number;

  flags = up_irq_save();
  __DMB();
  HAL_MPU_Disable();
  HAL_MPU_ConfigRegion(&reg);
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
  __DSB();
  __ISB();
  up_irq_restore(flags);
}

void stm32h7_mpu_reset_external_ram_regions(void)
{
  stm32h7_mpu_disable_region(MPU_REGION_NUMBER10);
  stm32h7_mpu_disable_region(MPU_REGION_NUMBER11);
}

void stm32h7_syscfg_config_analog_switch(uint32_t switch_id, uint32_t state)
{
  irqstate_t flags;

  (void)stm32h7_ll_bus_clock_control(STM32H7_LL_BUS_APB4_GRP1,
                                     LL_APB4_GRP1_PERIPH_SYSCFG,
                                     true, false);
  flags = spin_lock_irqsave(&g_syscfg_lock);
  HAL_SYSCFG_AnalogSwitchConfig(switch_id, state);
  (void)SYSCFG->PMCR;
  spin_unlock_irqrestore(&g_syscfg_lock, flags);
}

void stm32h7_syscfg_eth_interface_select(uint32_t eth_interface)
{
#if defined(SYSCFG_PMCR_EPIS_SEL)
  irqstate_t flags;

  (void)stm32h7_ll_bus_clock_control(STM32H7_LL_BUS_APB4_GRP1,
                                     LL_APB4_GRP1_PERIPH_SYSCFG,
                                     true, false);
  flags = spin_lock_irqsave(&g_syscfg_lock);
  HAL_SYSCFG_ETHInterfaceSelect(eth_interface);
  (void)SYSCFG->PMCR;
  spin_unlock_irqrestore(&g_syscfg_lock, flags);
#else
  (void)eth_interface;
#endif
}

void stm32h7_syscfg_i2c_fast_mode_plus(uint32_t fmp_mask, bool enable)
{
  irqstate_t flags;

  if (fmp_mask == 0u)
    {
      return;
    }

  (void)stm32h7_ll_bus_clock_control(STM32H7_LL_BUS_APB4_GRP1,
                                     LL_APB4_GRP1_PERIPH_SYSCFG,
                                     true, false);
  flags = spin_lock_irqsave(&g_syscfg_lock);
  if (enable)
    {
      LL_SYSCFG_EnableFastModePlus(fmp_mask);
    }
  else
    {
      LL_SYSCFG_DisableFastModePlus(fmp_mask);
    }
  (void)SYSCFG->PMCR;
  spin_unlock_irqrestore(&g_syscfg_lock, flags);
}

void stm32h7_enable_io_compensation(void)
{
  uint32_t tries;
  irqstate_t flags;

  /* RM0468 §12.3.7: Enable SYSCFG clock first via synchronized APB4 helper */
  (void)stm32h7_ll_bus_clock_control(STM32H7_LL_BUS_APB4_GRP1,
                                     LL_APB4_GRP1_PERIPH_SYSCFG,
                                     true, false);
  __DSB();

  if ((SYSCFG->CCCSR & SYSCFG_CCCSR_READY) != 0u)
    {
      return;
    }

  /* CSI clock is required by the STM32H7 I/O compensation cell */
  flags = spin_lock_irqsave(&g_bus_clk_lock);
  __HAL_RCC_CSI_ENABLE();
  spin_unlock_irqrestore(&g_bus_clk_lock, flags);

  for (tries = 0u; tries < 2000u; tries++)
    {
      if (__HAL_RCC_GET_FLAG(RCC_FLAG_CSIRDY) != 0u)
        {
          break;
        }

      up_udelay(10u);
    }

  if (__HAL_RCC_GET_FLAG(RCC_FLAG_CSIRDY) == 0u)
    {
      return;
    }

  /* Enable standard I/O compensation cell only (NEVER set HSLV at 3.3V) */
  flags = spin_lock_irqsave(&g_syscfg_lock);
  HAL_EnableCompensationCell();
  spin_unlock_irqrestore(&g_syscfg_lock, flags);

  for (tries = 0u; tries < 2000u; tries++)
    {
      if ((SYSCFG->CCCSR & SYSCFG_CCCSR_READY) != 0u)
        {
          return;
        }

      up_udelay(10u);
    }
}

static noinstrument_function void clear_range(uint8_t *start, uint8_t *end)
{
  volatile uint32_t *dst;
  if (start == NULL || end == NULL || end <= start)
    {
      return;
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
  volatile uint32_t *dst = (volatile uint32_t *)(uintptr_t)start;
  while (dst < (const volatile uint32_t *)(uintptr_t)end)
    {
      *dst++ = *load++;
    }
}

static noinstrument_function void stm32h7_latch_boot_reset_flags(void)
{
  uint32_t flags = STM32H7_RESET_FLAG_NONE;

  if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDG1RST) != 0u)
    {
      flags |= STM32H7_RESET_FLAG_IWDG1;
    }

  if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDG1RST) != 0u)
    {
      flags |= STM32H7_RESET_FLAG_WWDG1;
    }

  if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST) != 0u)
    {
      flags |= STM32H7_RESET_FLAG_SFT;
    }

  if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST) != 0u)
    {
      flags |= STM32H7_RESET_FLAG_PIN;
    }

  if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST) != 0u)
    {
      flags |= STM32H7_RESET_FLAG_POR;
    }

  if (__HAL_RCC_GET_FLAG(RCC_FLAG_BORRST) != 0u)
    {
      flags |= STM32H7_RESET_FLAG_BOR;
    }

  if (__HAL_RCC_GET_FLAG(RCC_FLAG_LPWR1RST) != 0u)
    {
      flags |= STM32H7_RESET_FLAG_LPWR1;
    }

  g_stm32h7_boot_reset_flags = flags;
  __HAL_RCC_CLEAR_RESET_FLAGS();
}

uint32_t stm32h7_boot_reset_flags(void)
{
  return g_stm32h7_boot_reset_flags;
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
  uint32_t irqn;

#ifdef CONFIG_ARMV7M_STACKCHECK
  __asm__ volatile ("sub r10, sp, %0" : :
                    "r"(CONFIG_IDLETHREAD_STACKSIZE - 64));
#endif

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

  /* Enable D2 SRAM1/2(/3) & D3 SRAM4 clocks */
  LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_D2SRAM1 |
                           LL_AHB2_GRP1_PERIPH_D2SRAM2
#ifdef LL_AHB2_GRP1_PERIPH_D2SRAM3
                           | LL_AHB2_GRP1_PERIPH_D2SRAM3
#endif
                           );
  LL_AHB4_GRP1_EnableClock(LL_AHB4_GRP1_PERIPH_SRAM4);

  clear_range(_sbss, _ebss);

#if defined(CONFIG_STACK_COLORATION) && \
    defined(CONFIG_ARCH_INTERRUPTSTACK) && CONFIG_ARCH_INTERRUPTSTACK > 3
  arm_color_intstack();
#endif
  copy_initialized_section(_sdata, _edata, _sidata);
#ifdef CONFIG_ARCH_RAMFUNCS
  copy_initialized_section(_sramfuncs, _eramfuncs,
                           (const uint32_t *)(uintptr_t)_framfuncs);
#endif

  /* Latch RCC->RSR reset causes once after .bss/.data init and clear sticky flags */
  stm32h7_latch_boot_reset_flags();

  /* Enable Cortex-M7 DWT cycle counter so HAL_GetTick advances pre-OS */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->LAR = 0xC5ACCE55u;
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

  /* §6.3 Stage 0: initialize PLL/clock tree directly from firmware C struct */
#ifdef CONFIG_TYPED_DRIVER_FRAMEWORK
  g_core_clock_hz = stm32h7_variant_clock_init(&g_stm32h7_clock_config);
#else
  g_core_clock_hz = stm32h7_variant_clock_init(NULL);
#endif
  hal_reanchor_clock_hz(g_core_clock_hz);

#if defined(CONFIG_TYPED_DRIVER_FRAMEWORK) && defined(CONFIG_OS_UART)
  stm32h7_early_uart_init(&g_stm32h7_early_uart_config);
#endif
  showprogress('A');

  mpu_reset();
  stm32h7_configure_mpu();
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
  showprogress('B');

#ifdef CONFIG_ARMV7M_ITCM
  SCB->ITCMCR = (SCB->ITCMCR & ~(SCB_ITCMCR_EN_Msk | SCB_ITCMCR_RMW_Msk |
                                 SCB_ITCMCR_RETEN_Msk)) |
                SCB_ITCMCR_EN_Msk | SCB_ITCMCR_RMW_Msk | SCB_ITCMCR_RETEN_Msk;
#else
  SCB->ITCMCR &= ~SCB_ITCMCR_EN_Msk;
#endif
  /* Keep Cortex-M7 128 KB DTCM enabled with atomic 39-bit ECC RMW enabled
   * so sub-word byte/halfword writes to .dtcm_bss preserve ECC checkbits.
   */
  SCB->DTCMCR = (SCB->DTCMCR & ~(SCB_DTCMCR_EN_Msk | SCB_DTCMCR_RMW_Msk |
                                 SCB_DTCMCR_RETEN_Msk)) |
                SCB_DTCMCR_EN_Msk | SCB_DTCMCR_RMW_Msk | SCB_DTCMCR_RETEN_Msk;
  __DSB();
  __ISB();
  clear_range(_sdtcm_bss, _edtcm_bss);
  showprogress('C');

  /* Disable FMC Bank1 before enabling I/D-Cache to prevent speculative stalls */
  if (!LL_AHB3_GRP1_IsEnabledClock(LL_AHB3_GRP1_PERIPH_FMC))
    {
      LL_AHB3_GRP1_EnableClock(LL_AHB3_GRP1_PERIPH_FMC);
      FMC_Bank1_R->BTCR[0] = 0x000030D2u;
      (void)FMC_Bank1_R->BTCR[0];
      __DSB();
      LL_AHB3_GRP1_DisableClock(LL_AHB3_GRP1_PERIPH_FMC);
    }
  else
    {
      FMC_Bank1_R->BTCR[0] = 0x000030D2u;
      (void)FMC_Bank1_R->BTCR[0];
      __DSB();
    }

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

  /* Register SoC platform lifecycle hooks before nx_start() enters
   * board_late_initialize():
   *   1) memory_init runs first in os_platform_boot_late (before Stage 10..60
   *      device probes) to validate live SCB/MPU policies and arm DMA bounce;
   *   2) early_retire runs strictly after os_console_late_initialize() to
   *      release any unclaimed Stage-0 early UART pin/clock resources.
   */
#ifdef CONFIG_TYPED_DRIVER_FRAMEWORK
  os_platform_set_memory_init_hook(stm32h7_memory_initialize);
#  ifdef CONFIG_OS_UART
  os_platform_set_early_retire_hook(stm32h7_early_uart_retire_unclaimed);
#  endif
#endif

#ifdef CONFIG_ARCH_PERF_EVENTS
  up_perf_init((void *)(uintptr_t)g_core_clock_hz);
#endif
  showprogress('E');
  showprogress('\r');
  showprogress('\n');
  nx_start();
}

/* LL bus clock helper: ST HAL has no parameterized runtime-mask bus clock gate API */
bool stm32h7_ll_bus_clock_control(uint8_t bus_group, uint32_t periph_mask,
                                  bool enable, bool pulse_reset)
{
  irqstate_t flags = spin_lock_irqsave(&g_bus_clk_lock);
  bool ok = true;

  switch (bus_group)
    {
      case STM32H7_LL_BUS_AHB1_GRP1:
        if (enable)      { LL_AHB1_GRP1_EnableClock(periph_mask); }
        if (pulse_reset) { LL_AHB1_GRP1_ForceReset(periph_mask); LL_AHB1_GRP1_ReleaseReset(periph_mask); }
        if (!enable)     { LL_AHB1_GRP1_DisableClock(periph_mask); }
        break;
      case STM32H7_LL_BUS_AHB2_GRP1:
        if (enable)      { LL_AHB2_GRP1_EnableClock(periph_mask); }
        if (pulse_reset) { LL_AHB2_GRP1_ForceReset(periph_mask); LL_AHB2_GRP1_ReleaseReset(periph_mask); }
        if (!enable)     { LL_AHB2_GRP1_DisableClock(periph_mask); }
        break;
      case STM32H7_LL_BUS_AHB3_GRP1:
        if (enable)      { LL_AHB3_GRP1_EnableClock(periph_mask); }
        if (pulse_reset) { LL_AHB3_GRP1_ForceReset(periph_mask); LL_AHB3_GRP1_ReleaseReset(periph_mask); }
        if (!enable)     { LL_AHB3_GRP1_DisableClock(periph_mask); }
        break;
      case STM32H7_LL_BUS_AHB4_GRP1:
        if (enable)      { LL_AHB4_GRP1_EnableClock(periph_mask); }
        if (pulse_reset) { LL_AHB4_GRP1_ForceReset(periph_mask); LL_AHB4_GRP1_ReleaseReset(periph_mask); }
        if (!enable)     { LL_AHB4_GRP1_DisableClock(periph_mask); }
        break;
      case STM32H7_LL_BUS_APB1_GRP1:
        if (enable)      { LL_APB1_GRP1_EnableClock(periph_mask); }
        if (pulse_reset) { LL_APB1_GRP1_ForceReset(periph_mask); LL_APB1_GRP1_ReleaseReset(periph_mask); }
        if (!enable)     { LL_APB1_GRP1_DisableClock(periph_mask); }
        break;
      case STM32H7_LL_BUS_APB1_GRP2:
        if (enable)      { LL_APB1_GRP2_EnableClock(periph_mask); }
        if (pulse_reset) { LL_APB1_GRP2_ForceReset(periph_mask); LL_APB1_GRP2_ReleaseReset(periph_mask); }
        if (!enable)     { LL_APB1_GRP2_DisableClock(periph_mask); }
        break;
      case STM32H7_LL_BUS_APB2_GRP1:
        if (enable)      { LL_APB2_GRP1_EnableClock(periph_mask); }
        if (pulse_reset) { LL_APB2_GRP1_ForceReset(periph_mask); LL_APB2_GRP1_ReleaseReset(periph_mask); }
        if (!enable)     { LL_APB2_GRP1_DisableClock(periph_mask); }
        break;
      case STM32H7_LL_BUS_APB3_GRP1:
        if (enable)      { LL_APB3_GRP1_EnableClock(periph_mask); }
        if (pulse_reset) { LL_APB3_GRP1_ForceReset(periph_mask); LL_APB3_GRP1_ReleaseReset(periph_mask); }
        if (!enable)     { LL_APB3_GRP1_DisableClock(periph_mask); }
        break;
      case STM32H7_LL_BUS_APB4_GRP1:
        if (enable)      { LL_APB4_GRP1_EnableClock(periph_mask); }
        if (pulse_reset) { LL_APB4_GRP1_ForceReset(periph_mask); LL_APB4_GRP1_ReleaseReset(periph_mask); }
        if (!enable)     { LL_APB4_GRP1_DisableClock(periph_mask); }
        break;
      default:
        ok = false;
        break;
    }

  spin_unlock_irqrestore(&g_bus_clk_lock, flags);
  return ok;
}

static uint32_t hal_pll2_q_hz(void)
{
  PLL2_ClocksTypeDef pll2;
  if (!__HAL_RCC_GET_FLAG(RCC_FLAG_PLL2RDY) ||
      !LL_RCC_PLL2Q_IsEnabled())
    {
      return 0u;
    }

  HAL_RCCEx_GetPLL2ClockFreq(&pll2);
  return pll2.PLL2_Q_Frequency;
}

static uint32_t hal_pll3_q_hz(void)
{
  PLL3_ClocksTypeDef pll3;
  if (!__HAL_RCC_GET_FLAG(RCC_FLAG_PLL3RDY) ||
      !LL_RCC_PLL3Q_IsEnabled())
    {
      return 0u;
    }

  HAL_RCCEx_GetPLL3ClockFreq(&pll3);
  return pll3.PLL3_Q_Frequency;
}

static uint32_t hal_hsi_ker_hz(void)
{
  if (!__HAL_RCC_GET_FLAG(RCC_FLAG_HSIRDY))
    {
      return 0u;
    }

  if (__HAL_RCC_GET_FLAG(RCC_FLAG_HSIDIV) != 0u)
    {
      return (uint32_t)(HSI_VALUE >> (__HAL_RCC_GET_HSI_DIVIDER() >> 3u));
    }

  return (uint32_t)HSI_VALUE;
}

static uint32_t hal_pll1_q_hz(void)
{
  PLL1_ClocksTypeDef pll1;
  if (!__HAL_RCC_GET_FLAG(RCC_FLAG_PLLRDY) ||
      !LL_RCC_PLL1Q_IsEnabled())
    {
      return 0u;
    }

  HAL_RCCEx_GetPLL1ClockFreq(&pll1);
  return pll1.PLL1_Q_Frequency;
}

static uint32_t hal_pll2_p_hz(void)
{
  PLL2_ClocksTypeDef pll2;
  if (!__HAL_RCC_GET_FLAG(RCC_FLAG_PLL2RDY) ||
      !LL_RCC_PLL2P_IsEnabled())
    {
      return 0u;
    }

  HAL_RCCEx_GetPLL2ClockFreq(&pll2);
  return pll2.PLL2_P_Frequency;
}

static uint32_t hal_pll2_r_hz(void)
{
  PLL2_ClocksTypeDef pll2;
  if (!__HAL_RCC_GET_FLAG(RCC_FLAG_PLL2RDY) ||
      !LL_RCC_PLL2R_IsEnabled())
    {
      return 0u;
    }

  HAL_RCCEx_GetPLL2ClockFreq(&pll2);
  return pll2.PLL2_R_Frequency;
}

static uint32_t hal_pll3_p_hz(void)
{
  PLL3_ClocksTypeDef pll3;
  if (!__HAL_RCC_GET_FLAG(RCC_FLAG_PLL3RDY) ||
      !LL_RCC_PLL3P_IsEnabled())
    {
      return 0u;
    }

  HAL_RCCEx_GetPLL3ClockFreq(&pll3);
  return pll3.PLL3_P_Frequency;
}

static uint32_t hal_pll3_r_hz(void)
{
  PLL3_ClocksTypeDef pll3;
  if (!__HAL_RCC_GET_FLAG(RCC_FLAG_PLL3RDY) ||
      !LL_RCC_PLL3R_IsEnabled())
    {
      return 0u;
    }

  HAL_RCCEx_GetPLL3ClockFreq(&pll3);
  return pll3.PLL3_R_Frequency;
}

static uint32_t hal_clkp_hz(void)
{
  switch (__HAL_RCC_GET_CLKP_SOURCE())
    {
      case RCC_CLKPSOURCE_HSI:
        return hal_hsi_ker_hz();
      case RCC_CLKPSOURCE_CSI:
        return __HAL_RCC_GET_FLAG(RCC_FLAG_CSIRDY) ?
               (uint32_t)CSI_VALUE : 0u;
      case RCC_CLKPSOURCE_HSE:
        return __HAL_RCC_GET_FLAG(RCC_FLAG_HSERDY) ?
               (uint32_t)HSE_VALUE : 0u;
      default:
        return 0u;
    }
}

uint32_t stm32h7_periph_clock_hz(uint64_t hal_periph_clk)
{
  if (hal_periph_clk == RCC_PERIPHCLK_USART16)
    {
      switch (__HAL_RCC_GET_USART1_SOURCE())
        {
          case RCC_USART16CLKSOURCE_D2PCLK2:
            return HAL_RCC_GetPCLK2Freq();
          case RCC_USART16CLKSOURCE_PLL2:
            return hal_pll2_q_hz();
          case RCC_USART16CLKSOURCE_PLL3:
            return hal_pll3_q_hz();
          case RCC_USART16CLKSOURCE_HSI:
            return hal_hsi_ker_hz();
          case RCC_USART16CLKSOURCE_CSI:
            return __HAL_RCC_GET_FLAG(RCC_FLAG_CSIRDY) ?
                   (uint32_t)CSI_VALUE : 0u;
          case RCC_USART16CLKSOURCE_LSE:
            return __HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY) ?
                   (uint32_t)LSE_VALUE : 0u;
          default:
            return 0u;
        }
    }

  if (hal_periph_clk == RCC_PERIPHCLK_USART234578)
    {
      switch (__HAL_RCC_GET_USART2_SOURCE())
        {
          case RCC_USART234578CLKSOURCE_D2PCLK1:
            return HAL_RCC_GetPCLK1Freq();
          case RCC_USART234578CLKSOURCE_PLL2:
            return hal_pll2_q_hz();
          case RCC_USART234578CLKSOURCE_PLL3:
            return hal_pll3_q_hz();
          case RCC_USART234578CLKSOURCE_HSI:
            return hal_hsi_ker_hz();
          case RCC_USART234578CLKSOURCE_CSI:
            return __HAL_RCC_GET_FLAG(RCC_FLAG_CSIRDY) ?
                   (uint32_t)CSI_VALUE : 0u;
          case RCC_USART234578CLKSOURCE_LSE:
            return __HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY) ?
                   (uint32_t)LSE_VALUE : 0u;
          default:
            return 0u;
        }
    }

  if (hal_periph_clk == RCC_PERIPHCLK_LPUART1)
    {
      switch (__HAL_RCC_GET_LPUART1_SOURCE())
        {
          case RCC_LPUART1CLKSOURCE_D3PCLK1:
            return HAL_RCCEx_GetD3PCLK1Freq();
          case RCC_LPUART1CLKSOURCE_PLL2:
            return hal_pll2_q_hz();
          case RCC_LPUART1CLKSOURCE_PLL3:
            return hal_pll3_q_hz();
          case RCC_LPUART1CLKSOURCE_HSI:
            return hal_hsi_ker_hz();
          case RCC_LPUART1CLKSOURCE_CSI:
            return __HAL_RCC_GET_FLAG(RCC_FLAG_CSIRDY) ?
                   (uint32_t)CSI_VALUE : 0u;
          case RCC_LPUART1CLKSOURCE_LSE:
            return __HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY) ?
                   (uint32_t)LSE_VALUE : 0u;
          default:
            return 0u;
        }
    }

  if (hal_periph_clk == RCC_PERIPHCLK_SPI123)
    {
      switch (__HAL_RCC_GET_SPI123_SOURCE())
        {
          case RCC_SPI123CLKSOURCE_PLL:
            return hal_pll1_q_hz();
          case RCC_SPI123CLKSOURCE_PLL2:
            return hal_pll2_p_hz();
          case RCC_SPI123CLKSOURCE_PLL3:
            return hal_pll3_p_hz();
          case RCC_SPI123CLKSOURCE_CLKP:
            return hal_clkp_hz();
          default:
            return 0u;
        }
    }

  /* Bypass upstream ST HAL bug in HAL_RCCEx_GetPeriphCLKFreq where
   * RCC_SPI45CLKSOURCE_D2PCLK2 mistakenly queries HAL_RCC_GetPCLK1Freq().
   */
  if (hal_periph_clk == RCC_PERIPHCLK_SPI45)
    {
      switch (__HAL_RCC_GET_SPI45_SOURCE())
        {
          case RCC_SPI45CLKSOURCE_D2PCLK2:
            return HAL_RCC_GetPCLK2Freq();
          case RCC_SPI45CLKSOURCE_PLL2:
            return hal_pll2_q_hz();
          case RCC_SPI45CLKSOURCE_PLL3:
            return hal_pll3_q_hz();
          case RCC_SPI45CLKSOURCE_HSI:
            return hal_hsi_ker_hz();
          case RCC_SPI45CLKSOURCE_CSI:
            return __HAL_RCC_GET_FLAG(RCC_FLAG_CSIRDY) ?
                   (uint32_t)CSI_VALUE : 0u;
          case RCC_SPI45CLKSOURCE_HSE:
            return __HAL_RCC_GET_FLAG(RCC_FLAG_HSERDY) ?
                   (uint32_t)HSE_VALUE : 0u;
          default:
            return 0u;
        }
    }

  if (hal_periph_clk == RCC_PERIPHCLK_SPI6)
    {
      switch (__HAL_RCC_GET_SPI6_SOURCE())
        {
          case RCC_SPI6CLKSOURCE_D3PCLK1:
            return HAL_RCCEx_GetD3PCLK1Freq();
          case RCC_SPI6CLKSOURCE_PLL2:
            return hal_pll2_q_hz();
          case RCC_SPI6CLKSOURCE_PLL3:
            return hal_pll3_q_hz();
          case RCC_SPI6CLKSOURCE_HSI:
            return hal_hsi_ker_hz();
          case RCC_SPI6CLKSOURCE_CSI:
            return __HAL_RCC_GET_FLAG(RCC_FLAG_CSIRDY) ?
                   (uint32_t)CSI_VALUE : 0u;
          case RCC_SPI6CLKSOURCE_HSE:
            return __HAL_RCC_GET_FLAG(RCC_FLAG_HSERDY) ?
                   (uint32_t)HSE_VALUE : 0u;
          default:
            return 0u;
        }
    }

  if (hal_periph_clk == RCC_PERIPHCLK_SDMMC)
    {
#ifdef CONFIG_TYPED_DRIVER_FRAMEWORK
      if (g_stm32h7_clock_config.sdmmc_source == STM32H7_SDMMC_CLK_NONE)
        {
          return 0u;
        }
#endif
      switch (__HAL_RCC_GET_SDMMC_SOURCE())
        {
          case RCC_SDMMCCLKSOURCE_PLL:
            return hal_pll1_q_hz();
          case RCC_SDMMCCLKSOURCE_PLL2:
            return hal_pll2_r_hz();
          default:
            return 0u;
        }
    }

  if (hal_periph_clk == RCC_PERIPHCLK_USB)
    {
#ifdef CONFIG_TYPED_DRIVER_FRAMEWORK
      if (g_stm32h7_clock_config.usb_source == STM32H7_USB_CLK_NONE)
        {
          return 0u;
        }
#endif
      switch (__HAL_RCC_GET_USB_SOURCE())
        {
          case RCC_USBCLKSOURCE_HSI48:
            return __HAL_RCC_GET_FLAG(RCC_FLAG_HSI48RDY) ?
                   (uint32_t)HSI48_VALUE : 0u;
          case RCC_USBCLKSOURCE_PLL3:
            return hal_pll3_q_hz();
          case RCC_USBCLKSOURCE_PLL:
            return hal_pll1_q_hz();
          default:
            return 0u;
        }
    }

  if (hal_periph_clk == RCC_PERIPHCLK_RNG)
    {
#ifdef CONFIG_TYPED_DRIVER_FRAMEWORK
      if (g_stm32h7_clock_config.rng_source == STM32H7_RNG_CLK_NONE)
        {
          return 0u;
        }
#endif
      switch (__HAL_RCC_GET_RNG_SOURCE())
        {
          case RCC_RNGCLKSOURCE_HSI48:
            return __HAL_RCC_GET_FLAG(RCC_FLAG_HSI48RDY) ?
                   (uint32_t)HSI48_VALUE : 0u;
          case RCC_RNGCLKSOURCE_PLL:
            return hal_pll1_q_hz();
          case RCC_RNGCLKSOURCE_LSE:
            return __HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY) ?
                   (uint32_t)LSE_VALUE : 0u;
          case RCC_RNGCLKSOURCE_LSI:
            return __HAL_RCC_GET_FLAG(RCC_FLAG_LSIRDY) ?
                   (uint32_t)LSI_VALUE : 0u;
          default:
            return 0u;
        }
    }

  if (hal_periph_clk == RCC_PERIPHCLK_FMC)
    {
      switch (__HAL_RCC_GET_FMC_SOURCE())
        {
          case RCC_FMCCLKSOURCE_D1HCLK:
            return HAL_RCC_GetHCLKFreq();
          case RCC_FMCCLKSOURCE_PLL:
            return hal_pll1_q_hz();
          case RCC_FMCCLKSOURCE_PLL2:
            return hal_pll2_r_hz();
          case RCC_FMCCLKSOURCE_CLKP:
            return hal_clkp_hz();
          default:
            return 0u;
        }
    }

#ifdef RCC_PERIPHCLK_OSPI
  if (hal_periph_clk == RCC_PERIPHCLK_OSPI)
    {
      switch (__HAL_RCC_GET_OSPI_SOURCE())
        {
          case RCC_OSPICLKSOURCE_D1HCLK:
            return HAL_RCC_GetHCLKFreq();
          case RCC_OSPICLKSOURCE_PLL:
            return hal_pll1_q_hz();
          case RCC_OSPICLKSOURCE_PLL2:
            return hal_pll2_r_hz();
          case RCC_OSPICLKSOURCE_CLKP:
            return hal_clkp_hz();
          default:
            return 0u;
        }
    }
#endif

#ifdef RCC_PERIPHCLK_QSPI
  if (hal_periph_clk == RCC_PERIPHCLK_QSPI)
    {
      switch (__HAL_RCC_GET_QSPI_SOURCE())
        {
          case RCC_QSPICLKSOURCE_D1HCLK:
            return HAL_RCC_GetHCLKFreq();
          case RCC_QSPICLKSOURCE_PLL:
            return hal_pll1_q_hz();
          case RCC_QSPICLKSOURCE_PLL2:
            return hal_pll2_r_hz();
          case RCC_QSPICLKSOURCE_CLKP:
            return hal_clkp_hz();
          default:
            return 0u;
        }
    }
#endif

#ifdef RCC_PERIPHCLK_LTDC
  if (hal_periph_clk == RCC_PERIPHCLK_LTDC)
    {
      return hal_pll3_r_hz();
    }
#endif

  if (hal_periph_clk == RCC_PERIPHCLK_I2C123)
    {
      switch (__HAL_RCC_GET_I2C123_SOURCE())
        {
          case RCC_I2C123CLKSOURCE_D2PCLK1:
            return HAL_RCC_GetPCLK1Freq();
          case RCC_I2C123CLKSOURCE_PLL3:
            return hal_pll3_r_hz();
          case RCC_I2C123CLKSOURCE_HSI:
            return hal_hsi_ker_hz();
          case RCC_I2C123CLKSOURCE_CSI:
            return __HAL_RCC_GET_FLAG(RCC_FLAG_CSIRDY) ?
                   (uint32_t)CSI_VALUE : 0u;
          default:
            return 0u;
        }
    }

  if (hal_periph_clk == RCC_PERIPHCLK_I2C4)
    {
      switch (__HAL_RCC_GET_I2C4_SOURCE())
        {
          case RCC_I2C4CLKSOURCE_D3PCLK1:
            return HAL_RCCEx_GetD3PCLK1Freq();
          case RCC_I2C4CLKSOURCE_PLL3:
            return hal_pll3_r_hz();
          case RCC_I2C4CLKSOURCE_HSI:
            return hal_hsi_ker_hz();
          case RCC_I2C4CLKSOURCE_CSI:
            return __HAL_RCC_GET_FLAG(RCC_FLAG_CSIRDY) ?
                   (uint32_t)CSI_VALUE : 0u;
          default:
            return 0u;
        }
    }

  if (hal_periph_clk == RCC_PERIPHCLK_ADC)
    {
#ifdef CONFIG_TYPED_DRIVER_FRAMEWORK
      if (g_stm32h7_clock_config.adc_source == STM32H7_ADC_CLK_NONE)
        {
          return 0u;
        }
#endif
      switch (__HAL_RCC_GET_ADC_SOURCE())
        {
          case RCC_ADCCLKSOURCE_PLL2:
            return hal_pll2_p_hz();
          case RCC_ADCCLKSOURCE_PLL3:
            return hal_pll3_r_hz();
          case RCC_ADCCLKSOURCE_CLKP:
            return hal_clkp_hz();
          default:
            return 0u;
        }
    }

  if (hal_periph_clk == RCC_PERIPHCLK_FDCAN)
    {
#ifdef CONFIG_TYPED_DRIVER_FRAMEWORK
      if (g_stm32h7_clock_config.fdcan_source == STM32H7_FDCAN_CLK_NONE)
        {
          return 0u;
        }
#endif
      switch (__HAL_RCC_GET_FDCAN_SOURCE())
        {
          case RCC_FDCANCLKSOURCE_HSE:
            return __HAL_RCC_GET_FLAG(RCC_FLAG_HSERDY) ?
                   (uint32_t)HSE_VALUE : 0u;
          case RCC_FDCANCLKSOURCE_PLL:
            return hal_pll1_q_hz();
          case RCC_FDCANCLKSOURCE_PLL2:
            return hal_pll2_q_hz();
          default:
            return 0u;
        }
    }

  return HAL_RCCEx_GetPeriphCLKFreq(hal_periph_clk);
}

uint32_t stm32h7_tim_clock_hz(uint8_t apb_bus)
{
  uint32_t pclk;
  uint32_t ppre;
  uint32_t timpre = LL_RCC_GetTIMPrescaler();

  if (apb_bus == 1u)
    {
      pclk = HAL_RCC_GetPCLK1Freq();
      ppre = LL_RCC_GetAPB1Prescaler();
      if (timpre == LL_RCC_TIM_PRESCALER_FOUR_TIMES)
        {
          if (ppre == LL_RCC_APB1_DIV_1 ||
              ppre == LL_RCC_APB1_DIV_2 ||
              ppre == LL_RCC_APB1_DIV_4)
            {
              return HAL_RCC_GetHCLKFreq();
            }

          return pclk * 4u;
        }

      return ppre == LL_RCC_APB1_DIV_1 ? pclk : (pclk * 2u);
    }

  if (apb_bus == 2u)
    {
      pclk = HAL_RCC_GetPCLK2Freq();
      ppre = LL_RCC_GetAPB2Prescaler();
      if (timpre == LL_RCC_TIM_PRESCALER_FOUR_TIMES)
        {
          if (ppre == LL_RCC_APB2_DIV_1 ||
              ppre == LL_RCC_APB2_DIV_2 ||
              ppre == LL_RCC_APB2_DIV_4)
            {
              return HAL_RCC_GetHCLKFreq();
            }

          return pclk * 4u;
        }

      return ppre == LL_RCC_APB2_DIV_1 ? pclk : (pclk * 2u);
    }

  return 0u;
}

uint32_t stm32h7_adc_clock_hz(void)
{
  return stm32h7_periph_clock_hz(RCC_PERIPHCLK_ADC);
}

uint32_t stm32h7_fdcan_clock_hz(void)
{
  return stm32h7_periph_clock_hz(RCC_PERIPHCLK_FDCAN);
}

#ifdef CONFIG_ARMV7M_SYSTICK
static struct timer_lowerhalf_s *g_systick_inner;
static tccb_t g_systick_cb;
static void *g_systick_cb_arg;

static bool stm32h7_systick_callback(uint32_t *next_interval, void *arg)
{
  (void)arg;
  (void)hal_advance_dwt();
  return g_systick_cb != NULL ?
         g_systick_cb(next_interval, g_systick_cb_arg) : false;
}

static int stm32h7_timer_start(struct timer_lowerhalf_s *lower)
{
  (void)lower;
  return g_systick_inner->ops->start(g_systick_inner);
}

static int stm32h7_timer_stop(struct timer_lowerhalf_s *lower)
{
  (void)lower;
  return g_systick_inner->ops->stop(g_systick_inner);
}

static int stm32h7_timer_getstatus(struct timer_lowerhalf_s *lower,
                                   struct timer_status_s *status)
{
  (void)lower;
  return g_systick_inner->ops->getstatus(g_systick_inner, status);
}

static int stm32h7_timer_settimeout(struct timer_lowerhalf_s *lower,
                                    uint32_t timeout)
{
  (void)lower;
  return g_systick_inner->ops->settimeout(g_systick_inner, timeout);
}

static void stm32h7_timer_setcallback(struct timer_lowerhalf_s *lower,
                                      tccb_t callback, void *arg)
{
  (void)lower;
  g_systick_cb = callback;
  g_systick_cb_arg = arg;
  g_systick_inner->ops->setcallback(
      g_systick_inner,
      callback != NULL ? stm32h7_systick_callback : NULL,
      NULL);
}

static int stm32h7_timer_ioctl(struct timer_lowerhalf_s *lower,
                               int cmd, unsigned long arg)
{
  (void)lower;
  return g_systick_inner->ops->ioctl != NULL ?
         g_systick_inner->ops->ioctl(g_systick_inner, cmd, arg) : -ENOTTY;
}

static int stm32h7_timer_maxtimeout(struct timer_lowerhalf_s *lower,
                                    uint32_t *maxtimeout)
{
  (void)lower;
  return g_systick_inner->ops->maxtimeout(g_systick_inner, maxtimeout);
}

/* Leave tick_* callbacks NULL to match arm_systick.c so NuttX's TIMER_TICK_*
 * macros invoke timer_tick_*() and convert ticks <-> microseconds via
 * TICK2USEC()/USEC2TICK() instead of passing raw tick counts as microseconds.
 */
static const struct timer_ops_s g_stm32h7_timer_ops =
{
  .start           = stm32h7_timer_start,
  .stop            = stm32h7_timer_stop,
  .getstatus       = stm32h7_timer_getstatus,
  .settimeout      = stm32h7_timer_settimeout,
  .setcallback     = stm32h7_timer_setcallback,
  .ioctl           = stm32h7_timer_ioctl,
  .maxtimeout      = stm32h7_timer_maxtimeout
};

static struct timer_lowerhalf_s g_stm32h7_timer_wrapper =
{
  .ops = &g_stm32h7_timer_ops
};
#endif /* CONFIG_ARMV7M_SYSTICK */

void up_timer_initialize(void)
{
#ifdef CONFIG_ARMV7M_SYSTICK
  g_systick_inner = systick_initialize(true, g_core_clock_hz, -1);
  up_timer_set_lowerhalf(&g_stm32h7_timer_wrapper);
#endif
}

HAL_StatusTypeDef HAL_InitTick(uint32_t TickPriority)
{
  irqstate_t flags = up_irq_save();

  hal_reanchor_clock_hz(SystemCoreClock);
  if (TickPriority < (1UL << __NVIC_PRIO_BITS))
    {
      uwTickPrio = TickPriority;
    }
  else
    {
      uwTickPrio = (uint32_t)(NVIC_SYSH_PRIORITY_DEFAULT >>
                              (8u - __NVIC_PRIO_BITS));
    }

  up_irq_restore(flags);
  return HAL_OK;
}

void HAL_SuspendTick(void)
{
}

void HAL_ResumeTick(void)
{
}

uint32_t HAL_GetTick(void)
{
  return hal_advance_dwt();
}
