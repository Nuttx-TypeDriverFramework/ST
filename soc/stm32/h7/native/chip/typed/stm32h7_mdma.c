/* Chip-wide shared STM32H7 MDMA 16-channel IRQ dispatcher (MDMA_IRQn = 122)
 *
 * Architecture & Concurrency Contract (designs/jpeg.md §5.2):
 *  - Serializes shared MDMA AHB3 clock gating, NVIC attachment via stm32h7_irq,
 *    and per-channel slot registration across all MDMA consumers.
 *  - Enforces strict NVIC priority equality across all active channels
 *    (OS_CONFIG_CONFLICT on mismatch) so peripheral IRQs (e.g. JPEG_IRQn) and
 *    MDMA_IRQn never preempt each other.
 *  - Releases g_mdma.lock before invoking per-channel pre_irq() and ST official
 *    HAL_MDMA_IRQHandler(); ISR exit __DSB() runs centrally in
 *    stm32h7_irq_trampoline() (ARM AN321).
 */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/provider.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_mdma.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stm32h7_cmsis.h>
#include <stm32h7_dwt_wait.h>
#include <stm32h7xx_ll_mdma.h>

#define MDMA_RES(c)                              ((os_result){ (c), OS_DOMAIN_PLATFORM, 0u, 0u })
#define STM32H7_MDMA_DISARM_THREAD_US            UINT32_C(2000)
#define STM32H7_MDMA_DISARM_ISR_US               UINT32_C(250)
#define STM32H7_MDMA_DISARM_THREAD_FALLBACK_ITERS UINT32_C(200000)
#define STM32H7_MDMA_DISARM_ISR_FALLBACK_ITERS    UINT32_C(25000)

typedef struct stm32h7_mdma_slot
{
  MDMA_HandleTypeDef     *hmdma;
  stm32h7_mdma_pre_irq_fn pre_irq;
} stm32h7_mdma_slot;

typedef struct stm32h7_mdma_state
{
  spinlock_t        lock;
  os_irq_listener   irq_listener;
  stm32h7_mdma_slot slots[STM32H7_MDMA_CHANNELS];
  uint16_t          faulted_mask;
  uint8_t           active_count;
  uint8_t           irq_prio;
} stm32h7_mdma_state;

static stm32h7_mdma_state g_mdma =
{
  .lock = SP_UNLOCKED
};

static MDMA_Channel_TypeDef *const k_mdma_channels[STM32H7_MDMA_CHANNELS] =
{
  MDMA_Channel0,  MDMA_Channel1,  MDMA_Channel2,  MDMA_Channel3,
  MDMA_Channel4,  MDMA_Channel5,  MDMA_Channel6,  MDMA_Channel7,
  MDMA_Channel8,  MDMA_Channel9,  MDMA_Channel10, MDMA_Channel11,
  MDMA_Channel12, MDMA_Channel13, MDMA_Channel14, MDMA_Channel15
};

static bool mdma_disarm_channel_locked(uint8_t ch,
                                       uint32_t timeout_us,
                                       uint32_t fallback_iters)
{
  uint32_t ll_ch = (uint32_t)ch;
  bool stopped;

  LL_MDMA_DisableIT_TE(MDMA, ll_ch);
  LL_MDMA_DisableIT_CTC(MDMA, ll_ch);
  LL_MDMA_DisableIT_BRT(MDMA, ll_ch);
  LL_MDMA_DisableIT_BT(MDMA, ll_ch);
  LL_MDMA_DisableIT_TC(MDMA, ll_ch);
  LL_MDMA_DisableChannel(MDMA, ll_ch);
  __DSB();

  if (LL_MDMA_IsEnabledChannel(MDMA, ll_ch) != 0u)
    {
      stm32h7_dwt_wait_t wait;

      stm32h7_dwt_wait_begin(&wait, stm32h7_variant_core_clock_hz(),
                             timeout_us, fallback_iters);
      while (LL_MDMA_IsEnabledChannel(MDMA, ll_ch) != 0u)
        {
          if (stm32h7_dwt_wait_expired(&wait))
            {
              break;
            }
        }
    }

  stopped = (LL_MDMA_IsEnabledChannel(MDMA, ll_ch) == 0u);
  LL_MDMA_ClearFlag_TE(MDMA, ll_ch);
  LL_MDMA_ClearFlag_CTC(MDMA, ll_ch);
  LL_MDMA_ClearFlag_BRT(MDMA, ll_ch);
  LL_MDMA_ClearFlag_BT(MDMA, ll_ch);
  LL_MDMA_ClearFlag_TC(MDMA, ll_ch);
  __DSB();
  return stopped;
}

MDMA_Channel_TypeDef *stm32h7_mdma_channel_instance(uint8_t ch)
{
  if (ch >= STM32H7_MDMA_CHANNELS)
    {
      return NULL;
    }

  return k_mdma_channels[ch];
}

static void stm32h7_mdma_isr(os_irq_listener *listener)
{
  uint32_t gisr = 0u;
  irqstate_t flags;

  (void)listener;

  /* Guard MDMA->GISR0 read against clock-gated state when active_count == 0. */
  flags = spin_lock_irqsave(&g_mdma.lock);
  if (g_mdma.active_count > 0u)
    {
      gisr = MDMA->GISR0 & UINT32_C(0xFFFF);
    }
  spin_unlock_irqrestore(&g_mdma.lock, flags);

  while (gisr != 0u)
    {
      uint8_t ch = (uint8_t)__builtin_ctz(gisr);
      MDMA_HandleTypeDef *hmdma;
      stm32h7_mdma_pre_irq_fn pre_irq;

      gisr &= (gisr - 1u);

      flags   = spin_lock_irqsave(&g_mdma.lock);
      hmdma   = g_mdma.slots[ch].hmdma;
      pre_irq = g_mdma.slots[ch].pre_irq;
      if (hmdma == NULL && g_mdma.active_count > 0u)
        {
          if (!mdma_disarm_channel_locked(ch,
                                          STM32H7_MDMA_DISARM_ISR_US,
                                          STM32H7_MDMA_DISARM_ISR_FALLBACK_ITERS))
            {
              g_mdma.faulted_mask |= (uint16_t)(UINT16_C(1) << ch);
            }
        }
      spin_unlock_irqrestore(&g_mdma.lock, flags);

      if (hmdma != NULL)
        {
          if (pre_irq != NULL)
            {
              pre_irq(hmdma);
            }
          HAL_MDMA_IRQHandler(hmdma);
        }
    }
}

os_result stm32h7_mdma_claim(uint8_t ch,
                             MDMA_HandleTypeDef *hmdma,
                             stm32h7_mdma_pre_irq_fn pre_irq,
                             uint8_t irq_prio)
{
  struct stm32h7_irq_config irq_cfg;
  os_result rc;
  irqstate_t flags;
  uint16_t ch_bit;
  bool first;

  if (ch >= STM32H7_MDMA_CHANNELS || hmdma == NULL ||
      irq_prio < STM32H7_IRQ_MIN_PRIORITY ||
      irq_prio > STM32H7_IRQ_MAX_PRIORITY)
    {
      return MDMA_RES(OS_INVALID_ARGUMENT);
    }

  ch_bit = (uint16_t)(UINT16_C(1) << ch);
  flags = spin_lock_irqsave(&g_mdma.lock);
  if ((g_mdma.faulted_mask & ch_bit) != 0u)
    {
      spin_unlock_irqrestore(&g_mdma.lock, flags);
      return MDMA_RES(OS_IO_ERROR);
    }

  if (g_mdma.slots[ch].hmdma != NULL)
    {
      spin_unlock_irqrestore(&g_mdma.lock, flags);
      return MDMA_RES(OS_BUSY);
    }

  if (g_mdma.active_count > 0u && g_mdma.irq_prio != irq_prio)
    {
      spin_unlock_irqrestore(&g_mdma.lock, flags);
      return MDMA_RES(OS_CONFIG_CONFLICT);
    }

  first = (g_mdma.active_count == 0u);
  if (first)
    {
      /* Ensure MDMA AHB3 clock is enabled before disarming or exposing slots. */
      if (!stm32h7_ll_bus_clock_control(STM32H7_LL_BUS_AHB3_GRP1,
                                        LL_AHB3_GRP1_PERIPH_MDMA,
                                        true, false))
        {
          spin_unlock_irqrestore(&g_mdma.lock, flags);
          return MDMA_RES(OS_IO_ERROR);
        }

      if (!mdma_disarm_channel_locked(ch,
                                      STM32H7_MDMA_DISARM_THREAD_US,
                                      STM32H7_MDMA_DISARM_THREAD_FALLBACK_ITERS))
        {
          g_mdma.faulted_mask |= ch_bit;
          spin_unlock_irqrestore(&g_mdma.lock, flags);
          return MDMA_RES(OS_IO_ERROR);
        }

      g_mdma.irq_listener.on_irq = stm32h7_mdma_isr;
      irq_cfg.irqn     = MDMA_IRQn;
      irq_cfg.priority = irq_prio;
      rc = stm32h7_irq.attach(&stm32h7_irq,
                              (const uint8_t *)&irq_cfg,
                              &g_mdma.irq_listener);
      if (rc.code == OS_OK)
        {
          rc = stm32h7_irq.enable(&stm32h7_irq, (const uint8_t *)&irq_cfg);
          if (rc.code != OS_OK)
            {
              stm32h7_irq_detach(MDMA_IRQn);
            }
        }

      if (rc.code != OS_OK)
        {
          if (g_mdma.faulted_mask == 0u)
            {
              (void)stm32h7_ll_bus_clock_control(STM32H7_LL_BUS_AHB3_GRP1,
                                                 LL_AHB3_GRP1_PERIPH_MDMA,
                                                 false, false);
            }
          spin_unlock_irqrestore(&g_mdma.lock, flags);
          return rc;
        }

      g_mdma.irq_prio = irq_prio;
    }
  else
    {
      if (!mdma_disarm_channel_locked(ch,
                                      STM32H7_MDMA_DISARM_THREAD_US,
                                      STM32H7_MDMA_DISARM_THREAD_FALLBACK_ITERS))
        {
          g_mdma.faulted_mask |= ch_bit;
          spin_unlock_irqrestore(&g_mdma.lock, flags);
          return MDMA_RES(OS_IO_ERROR);
        }
    }

  g_mdma.slots[ch].hmdma   = hmdma;
  g_mdma.slots[ch].pre_irq = pre_irq;
  g_mdma.active_count++;
  spin_unlock_irqrestore(&g_mdma.lock, flags);
  return OS_RESULT_OK;
}

void stm32h7_mdma_release(uint8_t ch, bool pulse_reset_if_last)
{
  irqstate_t flags;
  bool in_isr;

  if (ch >= STM32H7_MDMA_CHANNELS)
    {
      return;
    }

  in_isr = up_interrupt_context();
  flags = spin_lock_irqsave(&g_mdma.lock);
  if (g_mdma.slots[ch].hmdma == NULL)
    {
      spin_unlock_irqrestore(&g_mdma.lock, flags);
      return;
    }

  g_mdma.slots[ch].hmdma   = NULL;
  g_mdma.slots[ch].pre_irq = NULL;
  if (g_mdma.active_count > 0u)
    {
      g_mdma.active_count--;
    }

  /* Always disarm channel while MDMA AHB3 clock is still enabled so no stray
   * DMA/IRQ remains active on sibling channels or when pulse_reset_if_last is false.
   */
  if (!mdma_disarm_channel_locked(
          ch,
          in_isr ? STM32H7_MDMA_DISARM_ISR_US : STM32H7_MDMA_DISARM_THREAD_US,
          in_isr ? STM32H7_MDMA_DISARM_ISR_FALLBACK_ITERS
                 : STM32H7_MDMA_DISARM_THREAD_FALLBACK_ITERS))
    {
      g_mdma.faulted_mask |= (uint16_t)(UINT16_C(1) << ch);
    }

  if (g_mdma.active_count == 0u)
    {
      g_mdma.irq_prio = 0u;
      stm32h7_irq_detach(MDMA_IRQn);
      if (pulse_reset_if_last || g_mdma.faulted_mask != 0u)
        {
          if (stm32h7_ll_bus_clock_control(STM32H7_LL_BUS_AHB3_GRP1,
                                           LL_AHB3_GRP1_PERIPH_MDMA,
                                           true, true))
            {
              g_mdma.faulted_mask = 0u;
            }
          __DSB();
        }

      if (g_mdma.faulted_mask == 0u)
        {
          (void)stm32h7_ll_bus_clock_control(STM32H7_LL_BUS_AHB3_GRP1,
                                             LL_AHB3_GRP1_PERIPH_MDMA,
                                             false, false);
        }
    }

  spin_unlock_irqrestore(&g_mdma.lock, flags);
}
