/* STM32H7 DWT CYCCNT HAL tick accumulator & IRQ-safe SysTick wrapper */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/irq.h>
#include <nuttx/timers/arch_timer.h>
#include <nuttx/timers/timer.h>
#include <arch/chip/irq.h>
#include <arch/chip/stm32h7_clock.h>

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stm32h7_cmsis.h>

#include "stm32h7_boot_internal.h"

#ifdef CONFIG_SCHED_TICKLESS
#  error "stm32h7_tick.c does not support CONFIG_SCHED_TICKLESS"
#endif
#ifndef CONFIG_ARMV7M_SYSTICK
#  error "stm32h7_tick.c requires CONFIG_ARMV7M_SYSTICK"
#endif

extern struct timer_lowerhalf_s *systick_initialize(bool coreclk,
                                                    unsigned int freq,
                                                    int minor);

static uint32_t g_hal_tick_ms;
static uint32_t g_hal_last_cyccnt;
static uint32_t g_hal_cyc_rem;
static uint32_t g_hal_cpms = 64000u;

static void tick_add_cycles_locked(uint64_t cycles)
{
  uint64_t total = (uint64_t)g_hal_cyc_rem + cycles;

  g_hal_tick_ms += (uint32_t)(total / g_hal_cpms);
  g_hal_cyc_rem = (uint32_t)(total % g_hal_cpms);
}

static uint32_t hal_advance_dwt(void)
{
  irqstate_t flags = up_irq_save();
  uint32_t cyc = DWT->CYCCNT;
  uint32_t delta = cyc - g_hal_last_cyccnt;
  uint32_t tick_ms;

  g_hal_last_cyccnt = cyc;
  if (delta > 0u)
    {
      tick_add_cycles_locked((uint64_t)delta);
    }

  tick_ms = g_hal_tick_ms;
  up_irq_restore(flags);
  return tick_ms;
}

void stm32h7_tick_reanchor_hz(uint32_t core_hz)
{
  irqstate_t flags = up_irq_save();
  uint32_t cyc = DWT->CYCCNT;
  uint32_t delta = cyc - g_hal_last_cyccnt;

  g_hal_last_cyccnt = cyc;
  if (delta > 0u)
    {
      tick_add_cycles_locked((uint64_t)delta);
    }

  g_hal_cyc_rem = 0u;
  g_hal_cpms = core_hz >= 1000u ? (core_hz / 1000u) : 64000u;
  up_irq_restore(flags);
}

void stm32h7_tick_advance_cycles(uint32_t start_cyccnt,
                                 uint32_t end_cyccnt,
                                 uint64_t elapsed_cyc)
{
  irqstate_t flags = up_irq_save();
  uint64_t pre_cycles =
      (uint64_t)(uint32_t)(start_cyccnt - g_hal_last_cyccnt);

  tick_add_cycles_locked(pre_cycles + elapsed_cyc);
  g_hal_last_cyccnt = end_cyccnt;
  up_irq_restore(flags);
}

#ifdef CONFIG_ARMV7M_SYSTICK
static struct timer_lowerhalf_s *g_systick_inner;
static tccb_t g_systick_cb;
static void *g_systick_cb_arg;

static bool stm32h7_systick_callback(uint32_t *next_interval, void *arg)
{
  irqstate_t flags;
  tccb_t cb;
  void *cb_arg;

  (void)arg;
  (void)hal_advance_dwt();

  flags = up_irq_save();
  cb = g_systick_cb;
  cb_arg = g_systick_cb_arg;
  up_irq_restore(flags);

  return cb != NULL ? cb(next_interval, cb_arg) : false;
}

static int stm32h7_timer_start(struct timer_lowerhalf_s *lower)
{
  (void)lower;
  return g_systick_inner != NULL ?
         g_systick_inner->ops->start(g_systick_inner) : -ENODEV;
}

static int stm32h7_timer_stop(struct timer_lowerhalf_s *lower)
{
  (void)lower;
  return g_systick_inner != NULL ?
         g_systick_inner->ops->stop(g_systick_inner) : -ENODEV;
}

static int stm32h7_timer_getstatus(struct timer_lowerhalf_s *lower,
                                   struct timer_status_s *status)
{
  (void)lower;
  return g_systick_inner != NULL ?
         g_systick_inner->ops->getstatus(g_systick_inner, status) : -ENODEV;
}

static int stm32h7_timer_settimeout(struct timer_lowerhalf_s *lower,
                                    uint32_t timeout)
{
  (void)lower;
  return g_systick_inner != NULL ?
         g_systick_inner->ops->settimeout(g_systick_inner, timeout) : -ENODEV;
}

static void stm32h7_timer_setcallback(struct timer_lowerhalf_s *lower,
                                      tccb_t callback, void *arg)
{
  irqstate_t flags;

  (void)lower;
  if (g_systick_inner == NULL)
    {
      return;
    }

  flags = up_irq_save();
  g_systick_cb = callback;
  g_systick_cb_arg = arg;
  g_systick_inner->ops->setcallback(
      g_systick_inner,
      callback != NULL ? stm32h7_systick_callback : NULL,
      NULL);
  up_irq_restore(flags);
}

static int stm32h7_timer_ioctl(struct timer_lowerhalf_s *lower,
                               int cmd, unsigned long arg)
{
  (void)lower;
  if (g_systick_inner == NULL)
    {
      return -ENODEV;
    }

  return g_systick_inner->ops->ioctl != NULL ?
         g_systick_inner->ops->ioctl(g_systick_inner, cmd, arg) : -ENOTTY;
}

static int stm32h7_timer_maxtimeout(struct timer_lowerhalf_s *lower,
                                    uint32_t *maxtimeout)
{
  (void)lower;
  return g_systick_inner != NULL ?
         g_systick_inner->ops->maxtimeout(g_systick_inner, maxtimeout) : -ENODEV;
}

/* Leave tick_* callbacks NULL to match arm_systick.c so NuttX's TIMER_TICK_*
 * macros invoke timer_tick_*() and convert ticks <-> microseconds via
 * TICK2USEC()/USEC2TICK() instead of passing raw tick counts as microseconds.
 */
static const struct timer_ops_s g_stm32h7_timer_ops =
{
  .start       = stm32h7_timer_start,
  .stop        = stm32h7_timer_stop,
  .getstatus   = stm32h7_timer_getstatus,
  .settimeout  = stm32h7_timer_settimeout,
  .setcallback = stm32h7_timer_setcallback,
  .ioctl       = stm32h7_timer_ioctl,
  .maxtimeout  = stm32h7_timer_maxtimeout
};

static struct timer_lowerhalf_s g_stm32h7_timer_wrapper =
{
  .ops = &g_stm32h7_timer_ops
};
#endif /* CONFIG_ARMV7M_SYSTICK */

void up_timer_initialize(void)
{
#ifdef CONFIG_ARMV7M_SYSTICK
  g_systick_inner = systick_initialize(true,
                                       stm32h7_variant_core_clock_hz(),
                                       -1);
  if (g_systick_inner != NULL)
    {
      up_timer_set_lowerhalf(&g_stm32h7_timer_wrapper);
    }
#endif
}

HAL_StatusTypeDef HAL_InitTick(uint32_t TickPriority)
{
  irqstate_t flags = up_irq_save();

  stm32h7_tick_reanchor_hz(SystemCoreClock);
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
