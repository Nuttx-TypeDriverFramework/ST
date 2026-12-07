/* Chip-wide shared STM32H7 MDMA 16-channel IRQ dispatcher (MDMA_IRQn = 122)
 *
 * Architecture & Concurrency Contract (designs/jpeg.md §5.2):
 *  - Serializes shared MDMA AHB3 clock gating, NVIC attachment via stm32h7_irq,
 *    and per-channel slot registration across all MDMA consumers.
 *  - Enforces strict NVIC priority equality across all active channels
 *    (OS_CONFIG_CONFLICT on mismatch) so peripheral IRQs (e.g. JPEG_IRQn) and
 *    MDMA_IRQn never preempt each other.
 *  - Releases g_mdma.lock before invoking per-channel pre_irq() and ST official
 *    HAL_MDMA_IRQHandler(), and executes __DSB() before IRQ exit (ARM AN321).
 */
#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <nuttx/mutex.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/provider.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_mdma.h>
#include <arch/chip/stm32h7_variant.h>

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stm32h7_cmsis.h>

#define MDMA_RES(c) ((os_result){ (c), OS_DOMAIN_PLATFORM, 0u, 0u })

typedef struct stm32h7_mdma_slot
{
  MDMA_HandleTypeDef     *hmdma;
  stm32h7_mdma_pre_irq_fn pre_irq;
} stm32h7_mdma_slot;

typedef struct stm32h7_mdma_state
{
  mutex_t           ctrl_lock;
  spinlock_t        lock;
  os_irq_listener   irq_listener;
  stm32h7_mdma_slot slots[STM32H7_MDMA_CHANNELS];
  uint8_t           active_count;
  uint8_t           irq_prio;
} stm32h7_mdma_state;

static stm32h7_mdma_state g_mdma =
{
  .ctrl_lock = NXMUTEX_INITIALIZER,
  .lock      = SP_UNLOCKED
};

static MDMA_Channel_TypeDef *const k_mdma_channels[STM32H7_MDMA_CHANNELS] =
{
  MDMA_Channel0,  MDMA_Channel1,  MDMA_Channel2,  MDMA_Channel3,
  MDMA_Channel4,  MDMA_Channel5,  MDMA_Channel6,  MDMA_Channel7,
  MDMA_Channel8,  MDMA_Channel9,  MDMA_Channel10, MDMA_Channel11,
  MDMA_Channel12, MDMA_Channel13, MDMA_Channel14, MDMA_Channel15
};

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
  uint32_t gisr;

  (void)listener;
  gisr = MDMA->GISR0 & UINT32_C(0xFFFF);

  while (gisr != 0u)
    {
      uint8_t ch = (uint8_t)__builtin_ctz(gisr);
      MDMA_HandleTypeDef *hmdma;
      stm32h7_mdma_pre_irq_fn pre_irq;
      irqstate_t flags;

      gisr &= (gisr - 1u);

      flags   = spin_lock_irqsave(&g_mdma.lock);
      hmdma   = g_mdma.slots[ch].hmdma;
      pre_irq = g_mdma.slots[ch].pre_irq;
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

  /* ARM AN321 §4.2: ensure posted CIFCR clears complete before IRQ exit. */
  __DSB();
}

os_result stm32h7_mdma_claim(uint8_t ch,
                             MDMA_HandleTypeDef *hmdma,
                             stm32h7_mdma_pre_irq_fn pre_irq,
                             uint8_t irq_prio)
{
  struct stm32h7_irq_config irq_cfg;
  os_result rc;
  irqstate_t flags;
  bool first;
  int lret;

  if (ch >= STM32H7_MDMA_CHANNELS || hmdma == NULL ||
      irq_prio < 8u || irq_prio >= (1u << __NVIC_PRIO_BITS))
    {
      return MDMA_RES(OS_INVALID_ARGUMENT);
    }

  do
    {
      lret = nxmutex_lock(&g_mdma.ctrl_lock);
    }
  while (lret == -EINTR);
  if (lret < 0)
    {
      return MDMA_RES(OS_CANCELLED);
    }

  flags = spin_lock_irqsave(&g_mdma.lock);
  if (g_mdma.slots[ch].hmdma != NULL)
    {
      spin_unlock_irqrestore(&g_mdma.lock, flags);
      nxmutex_unlock(&g_mdma.ctrl_lock);
      return MDMA_RES(OS_BUSY);
    }

  if (g_mdma.active_count > 0u && g_mdma.irq_prio != irq_prio)
    {
      spin_unlock_irqrestore(&g_mdma.lock, flags);
      nxmutex_unlock(&g_mdma.ctrl_lock);
      return MDMA_RES(OS_CONFIG_CONFLICT);
    }

  first = (g_mdma.active_count == 0u);
  spin_unlock_irqrestore(&g_mdma.lock, flags);

  /* Ensure MDMA AHB3 clock is enabled before any channel slot is visible. */
  if (first && !stm32h7_ll_bus_clock_control(STM32H7_LL_BUS_AHB3_GRP1,
                                             LL_AHB3_GRP1_PERIPH_MDMA,
                                             true, false))
    {
      nxmutex_unlock(&g_mdma.ctrl_lock);
      return MDMA_RES(OS_IO_ERROR);
    }

  flags = spin_lock_irqsave(&g_mdma.lock);
  g_mdma.slots[ch].hmdma   = hmdma;
  g_mdma.slots[ch].pre_irq = pre_irq;
  if (first)
    {
      g_mdma.irq_prio            = irq_prio;
      g_mdma.irq_listener.on_irq = stm32h7_mdma_isr;
    }
  g_mdma.active_count++;
  spin_unlock_irqrestore(&g_mdma.lock, flags);

  if (!first)
    {
      nxmutex_unlock(&g_mdma.ctrl_lock);
      return OS_RESULT_OK;
    }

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
      flags = spin_lock_irqsave(&g_mdma.lock);
      g_mdma.slots[ch].hmdma   = NULL;
      g_mdma.slots[ch].pre_irq = NULL;
      if (g_mdma.active_count > 0u)
        {
          g_mdma.active_count--;
        }
      if (g_mdma.active_count == 0u)
        {
          g_mdma.irq_prio = 0u;
        }
      spin_unlock_irqrestore(&g_mdma.lock, flags);

      (void)stm32h7_ll_bus_clock_control(STM32H7_LL_BUS_AHB3_GRP1,
                                         LL_AHB3_GRP1_PERIPH_MDMA,
                                         false, false);
      nxmutex_unlock(&g_mdma.ctrl_lock);
      return rc;
    }

  nxmutex_unlock(&g_mdma.ctrl_lock);
  return OS_RESULT_OK;
}

void stm32h7_mdma_release(uint8_t ch, bool pulse_reset_if_last)
{
  irqstate_t flags;
  bool is_last = false;
  int lret;

  if (ch >= STM32H7_MDMA_CHANNELS)
    {
      return;
    }

  do
    {
      lret = nxmutex_lock(&g_mdma.ctrl_lock);
    }
  while (lret == -EINTR);

  flags = spin_lock_irqsave(&g_mdma.lock);
  if (g_mdma.slots[ch].hmdma == NULL)
    {
      spin_unlock_irqrestore(&g_mdma.lock, flags);
      if (lret >= 0)
        {
          nxmutex_unlock(&g_mdma.ctrl_lock);
        }
      return;
    }

  g_mdma.slots[ch].hmdma   = NULL;
  g_mdma.slots[ch].pre_irq = NULL;
  if (g_mdma.active_count > 0u)
    {
      g_mdma.active_count--;
    }
  if (g_mdma.active_count == 0u)
    {
      g_mdma.irq_prio = 0u;
      is_last         = true;
    }
  spin_unlock_irqrestore(&g_mdma.lock, flags);

  if (is_last)
    {
      stm32h7_irq_detach(MDMA_IRQn);
      if (pulse_reset_if_last)
        {
          (void)stm32h7_ll_bus_clock_control(STM32H7_LL_BUS_AHB3_GRP1,
                                             LL_AHB3_GRP1_PERIPH_MDMA,
                                             true, true);
          __DSB();
        }
      (void)stm32h7_ll_bus_clock_control(STM32H7_LL_BUS_AHB3_GRP1,
                                         LL_AHB3_GRP1_PERIPH_MDMA,
                                         false, false);
    }

  if (lret >= 0)
    {
      nxmutex_unlock(&g_mdma.ctrl_lock);
    }
}
