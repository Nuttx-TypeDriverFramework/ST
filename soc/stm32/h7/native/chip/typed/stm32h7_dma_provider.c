/* Chip-wide shared STM32H7 HAL/LL DMA1/DMA2 (DMAMUX1) + BDMA (DMAMUX2) provider
 *
 * Concurrency & Fault Contract:
 *  - Every channel slot transitions through an 8-state FSM under g_dma_state.lock:
 *      FREE -> INIT -> READY <-> ACTIVE -> DRAIN_PENDING | STOPPING -> READY | FAULT
 *      READY -> RELEASING -> FREE
 *  - controller_has_reserved_locked() checks (state != DMA_CH_FREE) so a peer
 *    release() never gates off the controller clock during INIT, DRAIN_PENDING,
 *    STOPPING, RELEASING, or while a stuck stream is quarantined in FAULT.
 *  - Single-thread HPWORK drain & generation-fence protects deferred listeners
 *    against stale delivery after concurrent thread stop_sync()/release().
 *  - ISR exit __DSB() (ARM AN321) lives centrally in stm32h7_irq_trampoline().
 */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/types.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/provider.h>
#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_dma.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_variant.h>

#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
#  if CONFIG_SCHED_HPNTHREADS != 1
#    error "stm32h7_dma_provider requires CONFIG_SCHED_HPNTHREADS == 1"
#  endif
#  include <assert.h>
#  include <nuttx/sched.h>
#  include <nuttx/wqueue.h>
#endif

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <stm32h7_cmsis.h>
#include <stm32h7_dwt_wait.h>
#include <stm32h7xx_ll_bdma.h>
#include <stm32h7xx_ll_bus.h>
#include <stm32h7xx_ll_dma.h>

#define DMA_RESULT(c)                         ((os_result){ (c), OS_DOMAIN_PLATFORM, 0u, 0u })
#define STM32H7_DMA_STREAMS                   24u /* DMA1 (8) + DMA2 (8) + BDMA (8) */
#define STM32H7_DMA_STOP_THREAD_US            UINT32_C(5000)
#define STM32H7_DMA_STOP_ISR_US               UINT32_C(250)
#define STM32H7_DMA_STOP_THREAD_FALLBACK_ITERS UINT32_C(500000)
#define STM32H7_DMA_STOP_ISR_FALLBACK_ITERS    UINT32_C(25000)
#define STM32H7_DMA_STOPPING_WAIT_MS          UINT32_C(20)
#define STM32H7_DMA_STOPPING_SLEEP_US         UINT32_C(100)

typedef enum stm32h7_dma_ch_state
{
  DMA_CH_FREE          = 0u,
  DMA_CH_INIT          = 1u,
  DMA_CH_READY         = 2u,
  DMA_CH_ACTIVE        = 3u,
  DMA_CH_STOPPING      = 4u,
  DMA_CH_RELEASING     = 5u,
  DMA_CH_FAULT         = 6u,
  DMA_CH_DRAIN_PENDING = 7u
} stm32h7_dma_ch_state;

typedef struct stm32h7_dma_channel
{
  const stm32h7_dma_route_hw_config *hw;
  DMA_HandleTypeDef                  hal;
  os_irq_listener                    irq_listener;
  stm32h7_dma_listener              *listener;
  stm32h7_dma_ch_state               state;
  uint32_t                           gen;
  uint32_t                           flag_ht;
  uint32_t                           flag_tc;
  uint32_t                           flag_te;
  uint32_t                           flag_dme;
  uint32_t                           flag_fe;
  uint32_t                           flag_all;
  bool                               circular;
#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
  struct work_s                      drain_work;
  bool                               drain_work_queued;
  bool                               drain_cb_active;
  uint32_t                           drain_cb_gen;
  uint32_t                           pending_ev;
  uint32_t                           deferred_gen;
#endif
} stm32h7_dma_channel;

typedef struct stm32h7_dma_inst_ref
{
  uintptr_t Instance;
} stm32h7_dma_inst_ref;

struct stm32h7_dma_provider_state
{
  spinlock_t          lock;
  stm32h7_dma_channel channels[STM32H7_DMA_STREAMS];
};

static struct stm32h7_dma_provider_state g_dma_state =
{
  .lock = SP_UNLOCKED
};

#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
static pid_t g_dma_active_drain_tid = INVALID_PROCESS_ID;
#endif

static DMA_Stream_TypeDef *const k_dma1_streams[8] =
{
  DMA1_Stream0, DMA1_Stream1, DMA1_Stream2, DMA1_Stream3,
  DMA1_Stream4, DMA1_Stream5, DMA1_Stream6, DMA1_Stream7
};

static DMA_Stream_TypeDef *const k_dma2_streams[8] =
{
  DMA2_Stream0, DMA2_Stream1, DMA2_Stream2, DMA2_Stream3,
  DMA2_Stream4, DMA2_Stream5, DMA2_Stream6, DMA2_Stream7
};

static BDMA_Channel_TypeDef *const k_bdma_channels[8] =
{
  BDMA_Channel0, BDMA_Channel1, BDMA_Channel2, BDMA_Channel3,
  BDMA_Channel4, BDMA_Channel5, BDMA_Channel6, BDMA_Channel7
};

static const IRQn_Type k_dma1_irqns[8] =
{
  DMA1_Stream0_IRQn, DMA1_Stream1_IRQn, DMA1_Stream2_IRQn, DMA1_Stream3_IRQn,
  DMA1_Stream4_IRQn, DMA1_Stream5_IRQn, DMA1_Stream6_IRQn, DMA1_Stream7_IRQn
};

static const IRQn_Type k_dma2_irqns[8] =
{
  DMA2_Stream0_IRQn, DMA2_Stream1_IRQn, DMA2_Stream2_IRQn, DMA2_Stream3_IRQn,
  DMA2_Stream4_IRQn, DMA2_Stream5_IRQn, DMA2_Stream6_IRQn, DMA2_Stream7_IRQn
};

static const IRQn_Type k_bdma_irqns[8] =
{
  BDMA_Channel0_IRQn, BDMA_Channel1_IRQn, BDMA_Channel2_IRQn, BDMA_Channel3_IRQn,
  BDMA_Channel4_IRQn, BDMA_Channel5_IRQn, BDMA_Channel6_IRQn, BDMA_Channel7_IRQn
};

/* [0]=DMA periph, [1]=DMA mem, [2]=BDMA periph, [3]=BDMA mem; [0]=1B,[1]=2B,[2]=4B */
static const uint32_t k_ll_width_align[4][3] =
{
  { LL_DMA_PDATAALIGN_BYTE,  LL_DMA_PDATAALIGN_HALFWORD,  LL_DMA_PDATAALIGN_WORD  },
  { LL_DMA_MDATAALIGN_BYTE,  LL_DMA_MDATAALIGN_HALFWORD,  LL_DMA_MDATAALIGN_WORD  },
  { LL_BDMA_PDATAALIGN_BYTE, LL_BDMA_PDATAALIGN_HALFWORD, LL_BDMA_PDATAALIGN_WORD },
  { LL_BDMA_MDATAALIGN_BYTE, LL_BDMA_MDATAALIGN_HALFWORD, LL_BDMA_MDATAALIGN_WORD }
};

#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
static void dma_drain_worker(FAR void *arg);
#endif

static bool controller_bus_info(const stm32h7_dma_route_hw_config *hw,
                                uint8_t *out_bus_group,
                                uint32_t *out_periph)
{
  if (hw == NULL || hw->stream_number >= 8u ||
      out_bus_group == NULL || out_periph == NULL)
    {
      return false;
    }

  if (hw->is_bdma)
    {
      if (hw->controller_base != (uintptr_t)BDMA_BASE ||
          hw->stream_base != (uintptr_t)k_bdma_channels[hw->stream_number] ||
          hw->master_id != STM32H7_BDMA_MASTER_ID ||
          hw->irqn != k_bdma_irqns[hw->stream_number])
        {
          return false;
        }

      *out_bus_group = STM32H7_LL_BUS_AHB4_GRP1;
      *out_periph = LL_AHB4_GRP1_PERIPH_BDMA;
      return true;
    }

  if (hw->controller_base == (uintptr_t)DMA1_BASE)
    {
      if (hw->stream_base != (uintptr_t)k_dma1_streams[hw->stream_number] ||
          hw->master_id != STM32H7_DMA1_MASTER_ID ||
          hw->irqn != k_dma1_irqns[hw->stream_number])
        {
          return false;
        }

      *out_bus_group = STM32H7_LL_BUS_AHB1_GRP1;
      *out_periph = LL_AHB1_GRP1_PERIPH_DMA1;
      return true;
    }

  if (hw->controller_base == (uintptr_t)DMA2_BASE)
    {
      if (hw->stream_base != (uintptr_t)k_dma2_streams[hw->stream_number] ||
          hw->master_id != STM32H7_DMA2_MASTER_ID ||
          hw->irqn != k_dma2_irqns[hw->stream_number])
        {
          return false;
        }

      *out_bus_group = STM32H7_LL_BUS_AHB1_GRP1;
      *out_periph = LL_AHB1_GRP1_PERIPH_DMA2;
      return true;
    }

  return false;
}

static bool controller_has_reserved_locked(uintptr_t ctrl_base)
{
  uint32_t i;

  for (i = 0u; i < STM32H7_DMA_STREAMS; i++)
    {
      if (g_dma_state.channels[i].state != DMA_CH_FREE &&
          g_dma_state.channels[i].hw != NULL &&
          g_dma_state.channels[i].hw->controller_base == ctrl_base)
        {
          return true;
        }
    }

  return false;
}

static bool dma_hw_is_enabled(const stm32h7_dma_route_hw_config *hw)
{
  if (hw->is_bdma)
    {
      return LL_BDMA_IsEnabledChannel((const BDMA_TypeDef *)hw->controller_base,
                                      hw->stream_number) != 0u;
    }

  return LL_DMA_IsEnabledStream((const DMA_TypeDef *)hw->controller_base,
                                hw->stream_number) != 0u;
}

static void dma_hw_disable(const stm32h7_dma_route_hw_config *hw)
{
  if (hw->is_bdma)
    {
      LL_BDMA_DisableChannel((BDMA_TypeDef *)hw->controller_base,
                             hw->stream_number);
    }
  else
    {
      LL_DMA_DisableStream((DMA_TypeDef *)hw->controller_base,
                           hw->stream_number);
    }
}

static uint32_t dma_hw_get_ndtr(const stm32h7_dma_route_hw_config *hw)
{
  if (hw->is_bdma)
    {
      return LL_BDMA_GetDataLength((const BDMA_TypeDef *)hw->controller_base,
                                   hw->stream_number);
    }

  return LL_DMA_GetDataLength((const DMA_TypeDef *)hw->controller_base,
                              hw->stream_number);
}

static bool dma_ch_needs_hw_stop_locked(const stm32h7_dma_channel *ch,
                                        const stm32h7_dma_route_hw_config *hw)
{
  return (ch->state == DMA_CH_ACTIVE) ||
         (ch->state == DMA_CH_DRAIN_PENDING) ||
         (ch->state == DMA_CH_READY && hw != NULL && dma_hw_is_enabled(hw));
}

static void dma_clear_slot_keep_gen_locked(stm32h7_dma_channel *ch)
{
  uint32_t saved_gen = ch->gen;

  memset(ch, 0, sizeof(*ch));
  ch->gen = saved_gen;
}

static void dma_clear_flag_mask(DMA_HandleTypeDef *hdma, uint32_t mask)
{
  __HAL_DMA_CLEAR_FLAG(hdma, mask);
}

static uint32_t dma_get_flag_mask(DMA_HandleTypeDef *hdma, uint32_t mask)
{
  return __HAL_DMA_GET_FLAG(hdma, mask);
}

static void dma_enable_it_mask(DMA_HandleTypeDef *hdma, uint32_t it)
{
  __HAL_DMA_ENABLE_IT(hdma, it);
}

static void dma_disable_it_mask(DMA_HandleTypeDef *hdma, uint32_t it)
{
  __HAL_DMA_DISABLE_IT(hdma, it);
}

static bool dma_is_it_enabled(DMA_HandleTypeDef *hdma, uint32_t it)
{
  return __HAL_DMA_GET_IT_SOURCE(hdma, it) != 0u;
}

static void dma_init_slot_flags(stm32h7_dma_channel *slot,
                                uint8_t stream_number,
                                bool is_bdma)
{
#define DMA_SET_SLOT_FLAGS(inst_expr, bdma_flag)                            \
  do                                                                        \
    {                                                                       \
      const stm32h7_dma_inst_ref _ref = { (uintptr_t)(inst_expr) };         \
      slot->flag_ht  = __HAL_DMA_GET_HT_FLAG_INDEX(&_ref);                  \
      slot->flag_tc  = __HAL_DMA_GET_TC_FLAG_INDEX(&_ref);                  \
      slot->flag_te  = __HAL_DMA_GET_TE_FLAG_INDEX(&_ref);                  \
      slot->flag_dme = (bdma_flag) ? 0u : __HAL_DMA_GET_DME_FLAG_INDEX(&_ref); \
      slot->flag_fe  = (bdma_flag) ? 0u : __HAL_DMA_GET_FE_FLAG_INDEX(&_ref);  \
      slot->flag_all = slot->flag_ht | slot->flag_tc | slot->flag_te |      \
                       slot->flag_dme | slot->flag_fe |                     \
                       ((bdma_flag) ? __HAL_BDMA_GET_GI_FLAG_INDEX(&_ref)   \
                                    : 0u);                                  \
    }                                                                       \
  while (0)

  if (is_bdma)
    {
      switch (stream_number & 7u)
        {
          case 0u: DMA_SET_SLOT_FLAGS(BDMA_Channel0, true); break;
          case 1u: DMA_SET_SLOT_FLAGS(BDMA_Channel1, true); break;
          case 2u: DMA_SET_SLOT_FLAGS(BDMA_Channel2, true); break;
          case 3u: DMA_SET_SLOT_FLAGS(BDMA_Channel3, true); break;
          case 4u: DMA_SET_SLOT_FLAGS(BDMA_Channel4, true); break;
          case 5u: DMA_SET_SLOT_FLAGS(BDMA_Channel5, true); break;
          case 6u: DMA_SET_SLOT_FLAGS(BDMA_Channel6, true); break;
          default: DMA_SET_SLOT_FLAGS(BDMA_Channel7, true); break;
        }
    }
  else
    {
      switch (stream_number & 3u)
        {
          case 0u: DMA_SET_SLOT_FLAGS(DMA1_Stream0, false); break;
          case 1u: DMA_SET_SLOT_FLAGS(DMA1_Stream1, false); break;
          case 2u: DMA_SET_SLOT_FLAGS(DMA1_Stream2, false); break;
          default: DMA_SET_SLOT_FLAGS(DMA1_Stream3, false); break;
        }
    }

#undef DMA_SET_SLOT_FLAGS
}

static void clear_all_stream_flags(stm32h7_dma_channel *ch)
{
  dma_clear_flag_mask(&ch->hal, ch->flag_all);
}

static void disable_all_stream_irqs(DMA_HandleTypeDef *hdma, bool is_bdma)
{
  if (is_bdma)
    {
      dma_disable_it_mask(hdma, DMA_IT_TC | DMA_IT_HT | DMA_IT_TE);
    }
  else
    {
      dma_disable_it_mask(hdma, DMA_IT_TC | DMA_IT_HT | DMA_IT_TE | DMA_IT_DME);
      dma_disable_it_mask(hdma, DMA_IT_FE);
    }
}

static bool dma_wait_hw_disabled(const stm32h7_dma_route_hw_config *hw,
                                 bool non_blocking)
{
  stm32h7_dwt_wait_t wait;

  if (!dma_hw_is_enabled(hw))
    {
      return true;
    }

  stm32h7_dwt_wait_begin(
      &wait,
      stm32h7_variant_core_clock_hz(),
      non_blocking ? STM32H7_DMA_STOP_ISR_US : STM32H7_DMA_STOP_THREAD_US,
      non_blocking ? STM32H7_DMA_STOP_ISR_FALLBACK_ITERS
                   : STM32H7_DMA_STOP_THREAD_FALLBACK_ITERS);
  while (dma_hw_is_enabled(hw))
    {
      if (stm32h7_dwt_wait_expired(&wait))
        {
          break;
        }
    }

  return !dma_hw_is_enabled(hw);
}

static uint32_t dma_collect_irq_events_locked(stm32h7_dma_channel *ch,
                                              bool is_bdma,
                                              bool circular)
{
  DMA_HandleTypeDef *hdma = &ch->hal;
  uint32_t events = 0u;
  uint32_t pending = dma_get_flag_mask(hdma, ch->flag_all);
  uint32_t clear_mask = 0u;
  /* Snapshot IT enables BEFORE any CR/CCR modification so oneshot completion
   * teardown cannot mask simultaneously pending TE/DME error sources.
   */
  bool ht_it  = dma_is_it_enabled(hdma, DMA_IT_HT);
  bool tc_it  = dma_is_it_enabled(hdma, DMA_IT_TC);
  bool te_it  = dma_is_it_enabled(hdma, DMA_IT_TE);
  bool dme_it = (!is_bdma) && dma_is_it_enabled(hdma, DMA_IT_DME);
  bool err_event = false;

  if ((pending & ch->flag_ht) != 0u)
    {
      clear_mask |= ch->flag_ht;
      if (ht_it && circular)
        {
          events |= STM32H7_DMA_EV_HT;
        }
    }

  if ((pending & ch->flag_tc) != 0u)
    {
      clear_mask |= ch->flag_tc;
      if (tc_it)
        {
          events |= STM32H7_DMA_EV_TC;
        }
    }

  if ((pending & ch->flag_te) != 0u)
    {
      clear_mask |= ch->flag_te;
      if (te_it)
        {
          err_event = true;
        }
    }

  if (!is_bdma)
    {
      if ((pending & ch->flag_dme) != 0u)
        {
          clear_mask |= ch->flag_dme;
          if (dme_it)
            {
              err_event = true;
            }
        }

      if ((pending & ch->flag_fe) != 0u)
        {
          clear_mask |= ch->flag_fe;
        }
    }

  if (clear_mask != 0u)
    {
      dma_clear_flag_mask(hdma, clear_mask);
    }

  if (err_event)
    {
      events |= STM32H7_DMA_EV_ERROR;
    }

  return events;
}

static void on_dma_stream_irq(os_irq_listener *irq_self)
{
  stm32h7_dma_channel *ch =
      OS_CONTAINER_OF(irq_self, stm32h7_dma_channel, irq_listener);
  DMA_HandleTypeDef *hdma = &ch->hal;
  const stm32h7_dma_route_hw_config *hw;
  stm32h7_dma_listener *listener = NULL;
  uint32_t events = 0u;
#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
  bool queue_drain = false;
#endif
  irqstate_t flags;

  flags = spin_lock_irqsave(&g_dma_state.lock);
  hw = ch->hw;
  if (hw == NULL || hdma->Instance == NULL)
    {
      spin_unlock_irqrestore(&g_dma_state.lock, flags);
      return;
    }

  if (ch->state != DMA_CH_ACTIVE)
    {
      disable_all_stream_irqs(hdma, hw->is_bdma);
      spin_unlock_irqrestore(&g_dma_state.lock, flags);
      return;
    }

  events = dma_collect_irq_events_locked(ch, hw->is_bdma, ch->circular);
  if (events == 0u)
    {
      spin_unlock_irqrestore(&g_dma_state.lock, flags);
      return;
    }

  if ((!ch->circular &&
       ((events & (STM32H7_DMA_EV_TC | STM32H7_DMA_EV_ERROR)) != 0u)) ||
      (ch->circular && ((events & STM32H7_DMA_EV_ERROR) != 0u)))
    {
      bool stopped;

      disable_all_stream_irqs(hdma, hw->is_bdma);
      dma_hw_disable(hw);
      __DSB();
      stopped = dma_wait_hw_disabled(hw, true);
      if (stopped)
        {
          clear_all_stream_flags(ch);
          listener = ch->listener;
          ch->listener = NULL;
          ch->state = DMA_CH_READY;
        }
      else
        {
          ch->state = DMA_CH_DRAIN_PENDING;
#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
          ch->deferred_gen = ch->gen;
#endif
          if (!ch->circular)
            {
#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
              ch->pending_ev |= events;
              if (!ch->drain_work_queued)
                {
                  ch->drain_work_queued = true;
                  queue_drain = true;
                }
#endif
              listener = NULL;
            }
          else
            {
              listener = ch->listener;
              ch->listener = NULL;
#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
              ch->pending_ev = 0u;
              if (!ch->drain_work_queued)
                {
                  ch->drain_work_queued = true;
                  queue_drain = true;
                }
#endif
            }
        }
    }
  else
    {
      listener = ch->listener;
    }

  spin_unlock_irqrestore(&g_dma_state.lock, flags);

#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
  if (queue_drain)
    {
      if (work_queue(HPWORK, &ch->drain_work, dma_drain_worker, ch, 0) < 0)
        {
          flags = spin_lock_irqsave(&g_dma_state.lock);
          ch->drain_work_queued = false;
          spin_unlock_irqrestore(&g_dma_state.lock, flags);
        }
    }
#endif

  /* AN321 ISR-exit __DSB() is issued centrally by stm32h7_irq_trampoline(). */
  if (listener != NULL && listener->on_dma_event != NULL)
    {
      listener->on_dma_event(listener, events);
    }
}

/* Shared thread/HPWORK-worker stop helper. Caller enters holding g_dma_state.lock
 * with `flags`, and this function always releases the lock before returning.
 */
static uint32_t dma_stop_channel_internal(stm32h7_dma_channel *ch,
                                          uint32_t total_length,
                                          bool from_worker,
                                          irqstate_t flags,
                                          stm32h7_dma_listener **out_listener,
                                          uint32_t *out_ev)
{
  const stm32h7_dma_route_hw_config *hw = NULL;
  bool was_active = false;
  bool stopped;
  uint32_t rem = total_length;
#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
  stm32h7_dma_listener *saved_listener = NULL;
  uint32_t saved_ev = 0u;
#else
  (void)from_worker;
  (void)out_listener;
  (void)out_ev;
#endif

#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
  if (from_worker)
    {
      ch->drain_work_queued = false;
      if (ch->state != DMA_CH_DRAIN_PENDING ||
          ch->gen != ch->deferred_gen ||
          ch->hw == NULL ||
          ch->hal.Instance == NULL)
        {
          if (out_listener != NULL)
            {
              *out_listener = NULL;
            }
          if (out_ev != NULL)
            {
              *out_ev = 0u;
            }
          spin_unlock_irqrestore(&g_dma_state.lock, flags);
          return 0u;
        }

      DEBUGASSERT(!ch->drain_cb_active);
      hw             = ch->hw;
      saved_listener = ch->listener;
      saved_ev       = ch->pending_ev;
      ch->pending_ev = 0u;
      ch->state      = DMA_CH_STOPPING;
      ch->gen++;
      spin_unlock_irqrestore(&g_dma_state.lock, flags);
    }
  else
#endif
    {
      hw = ch->hw;
      was_active = (ch->state == DMA_CH_ACTIVE) ||
                   (ch->state == DMA_CH_DRAIN_PENDING &&
                    !ch->circular && ch->listener != NULL);
      ch->state    = DMA_CH_STOPPING;
      ch->gen++;
      ch->listener = NULL;
#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
      ch->pending_ev = 0u;
#endif
      disable_all_stream_irqs(&ch->hal, hw->is_bdma);
      dma_hw_disable(hw);
      __DSB();
      spin_unlock_irqrestore(&g_dma_state.lock, flags);

#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
      work_cancel_sync(HPWORK, &ch->drain_work);
      flags = spin_lock_irqsave(&g_dma_state.lock);
      ch->drain_work_queued = false;
      spin_unlock_irqrestore(&g_dma_state.lock, flags);
#endif
    }

  stopped = dma_wait_hw_disabled(hw, false);

  flags = spin_lock_irqsave(&g_dma_state.lock);
  if (ch->state == DMA_CH_STOPPING && ch->hw == hw && ch->hal.Instance != NULL)
    {
      if (stopped)
        {
          rem = dma_hw_get_ndtr(hw);
          clear_all_stream_flags(ch);
          ch->state = DMA_CH_READY;
        }
      else
        {
          ch->state = DMA_CH_FAULT;
          rem = total_length;
        }

#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
      if (from_worker)
        {
          uint32_t ev = stopped ? (saved_ev | ch->pending_ev)
                                : STM32H7_DMA_EV_ERROR;
          if (out_listener != NULL)
            {
              *out_listener = saved_listener;
            }
          if (out_ev != NULL)
            {
              *out_ev = ev;
            }
        }
      ch->pending_ev = 0u;
#endif
      ch->listener = NULL;
      ch->gen++;

#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
      if (from_worker && out_listener != NULL && out_ev != NULL &&
          *out_listener != NULL && *out_ev != 0u)
        {
          ch->drain_cb_active = true;
          ch->drain_cb_gen    = ch->gen;
          __atomic_store_n(&g_dma_active_drain_tid,
                           nxsched_gettid(), __ATOMIC_RELEASE);
        }
#endif
    }
  else
    {
      stopped = false;
      rem = total_length;
#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
      if (from_worker)
        {
          if (out_listener != NULL)
            {
              *out_listener = NULL;
            }
          if (out_ev != NULL)
            {
              *out_ev = 0u;
            }
        }
#endif
    }

  spin_unlock_irqrestore(&g_dma_state.lock, flags);
  __DSB();

#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
  if (from_worker)
    {
      return 0u;
    }
#endif

  return (stopped && was_active && total_length > 0u && rem <= total_length)
           ? (total_length - rem)
           : 0u;
}

#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
static void dma_drain_worker(FAR void *arg)
{
  stm32h7_dma_channel *ch = (stm32h7_dma_channel *)arg;
  stm32h7_dma_listener *listener = NULL;
  uint32_t ev = 0u;
  irqstate_t flags;

  if (ch == NULL)
    {
      return;
    }

  flags = spin_lock_irqsave(&g_dma_state.lock);
  (void)dma_stop_channel_internal(ch, 0u, true, flags, &listener, &ev);

  if (listener != NULL && ev != 0u)
    {
      if (listener->on_dma_event != NULL)
        {
          listener->on_dma_event(listener, ev);
        }

      flags = spin_lock_irqsave(&g_dma_state.lock);
      ch->drain_cb_active = false;
      ch->drain_cb_gen    = 0u;
      __atomic_store_n(&g_dma_active_drain_tid,
                       INVALID_PROCESS_ID, __ATOMIC_RELEASE);
      spin_unlock_irqrestore(&g_dma_state.lock, flags);
    }
}
#endif

static stm32h7_dma_channel *resolve_token_channel(const os_dma_token *token)
{
  if (token == NULL ||
      token->provider != &stm32h7_dma.base ||
      token->slot >= STM32H7_DMA_STREAMS)
    {
      return NULL;
    }

  return &g_dma_state.channels[token->slot];
}

static void dma_init_slot_defaults(stm32h7_dma_channel *slot,
                                   const stm32h7_dma_route_hw_config *hw)
{
  dma_clear_slot_keep_gen_locked(slot);
  slot->hw = hw;
  slot->irq_listener.on_irq = on_dma_stream_irq;
  if (hw->is_bdma)
    {
      slot->hal.Instance = k_bdma_channels[hw->stream_number];
    }
  else
    {
      slot->hal.Instance = (hw->controller_base == (uintptr_t)DMA1_BASE) ?
                           k_dma1_streams[hw->stream_number] :
                           k_dma2_streams[hw->stream_number];
    }
  slot->hal.Init.Request = hw->request;
  slot->hal.Init.Direction = DMA_PERIPH_TO_MEMORY;
  slot->hal.Init.PeriphInc = DMA_PINC_DISABLE;
  slot->hal.Init.MemInc = DMA_MINC_ENABLE;
  slot->hal.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  slot->hal.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  slot->hal.Init.Mode = DMA_NORMAL;
  slot->hal.Init.Priority = hw->priority;
  slot->hal.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  dma_init_slot_flags(slot, hw->stream_number, hw->is_bdma);
  slot->state = DMA_CH_INIT;
}

static os_result dma_reserve(const stm32h7_dma_route_hw_config *hw,
                             os_dma_token *out_token)
{
  struct stm32h7_irq_config irq_cfg;
  stm32h7_dma_channel *slot = NULL;
  uint32_t slot_idx = 0u;
  uint8_t bus_group = 0u;
  uint32_t bus_periph = 0u;
  os_result rc;
  irqstate_t flags;
  uint32_t i;

  if (out_token != NULL)
    {
      out_token->provider = NULL;
      out_token->slot = 0u;
    }

  if (up_interrupt_context())
    {
      return DMA_RESULT(OS_INVALID_CONTEXT);
    }

  if (hw == NULL || out_token == NULL ||
      hw->controller_base == 0u || hw->stream_base == 0u ||
      hw->stream_number >= 8u)
    {
      return DMA_RESULT(OS_INVALID_ARGUMENT);
    }

  if (!controller_bus_info(hw, &bus_group, &bus_periph))
    {
      return DMA_RESULT(OS_CONFIG_CONFLICT);
    }

  if (hw->irq_priority < STM32H7_IRQ_MIN_PRIORITY ||
      hw->irq_priority > STM32H7_IRQ_MAX_PRIORITY ||
      !IS_DMA_PRIORITY(hw->priority) ||
      (hw->is_bdma ? !IS_BDMA_REQUEST(hw->request)
                   : !IS_DMA_REQUEST(hw->request)))
    {
      return DMA_RESULT(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&g_dma_state.lock);
  for (i = 0u; i < STM32H7_DMA_STREAMS; i++)
    {
      stm32h7_dma_channel *ch = &g_dma_state.channels[i];
      if (ch->state != DMA_CH_FREE)
        {
          if (ch->hw != NULL && ch->hw->stream_base == hw->stream_base)
            {
              rc = (ch->state == DMA_CH_FAULT) ?
                   DMA_RESULT(OS_IO_ERROR) : DMA_RESULT(OS_BUSY);
              spin_unlock_irqrestore(&g_dma_state.lock, flags);
              return rc;
            }
        }
      else if (slot == NULL)
        {
          slot = ch;
          slot_idx = i;
        }
    }

  if (slot == NULL)
    {
      spin_unlock_irqrestore(&g_dma_state.lock, flags);
      return DMA_RESULT(OS_NO_MEMORY);
    }

  if (!stm32h7_ll_bus_clock_control(bus_group, bus_periph, true, false))
    {
      spin_unlock_irqrestore(&g_dma_state.lock, flags);
      return DMA_RESULT(OS_IO_ERROR);
    }

  if (dma_hw_is_enabled(hw))
    {
      if (!controller_has_reserved_locked(hw->controller_base))
        {
          (void)stm32h7_ll_bus_clock_control(bus_group, bus_periph,
                                             false, false);
        }
      spin_unlock_irqrestore(&g_dma_state.lock, flags);
      return DMA_RESULT(OS_BUSY);
    }

  dma_init_slot_defaults(slot, hw);
  spin_unlock_irqrestore(&g_dma_state.lock, flags);

  if (HAL_DMA_Init(&slot->hal) != HAL_OK)
    {
      rc = DMA_RESULT(OS_IO_ERROR);
      goto err_slot;
    }

  disable_all_stream_irqs(&slot->hal, hw->is_bdma);
  clear_all_stream_flags(slot);

  irq_cfg.irqn = hw->irqn;
  irq_cfg.priority = hw->irq_priority;
  rc = stm32h7_irq_attach_internal(&irq_cfg, &slot->irq_listener);
  if (rc.code != OS_OK)
    {
      goto err_deinit;
    }

  rc = stm32h7_irq_enable_internal(&irq_cfg);
  if (rc.code != OS_OK)
    {
      goto err_detach;
    }

  flags = spin_lock_irqsave(&g_dma_state.lock);
  slot->state = DMA_CH_READY;
  spin_unlock_irqrestore(&g_dma_state.lock, flags);

  out_token->provider = &stm32h7_dma.base;
  out_token->slot = slot_idx;
  return OS_RESULT_OK;

err_detach:
  stm32h7_irq_detach(hw->irqn);
err_deinit:
  (void)HAL_DMA_DeInit(&slot->hal);
err_slot:
  flags = spin_lock_irqsave(&g_dma_state.lock);
  dma_clear_slot_keep_gen_locked(slot);
  if (!controller_has_reserved_locked(hw->controller_base))
    {
      (void)stm32h7_ll_bus_clock_control(bus_group, bus_periph, false, false);
    }
  spin_unlock_irqrestore(&g_dma_state.lock, flags);
  return rc;
}

static os_result dma_release(const os_dma_token *token)
{
  stm32h7_dma_channel *ch;
  const stm32h7_dma_route_hw_config *hw = NULL;
  uint8_t bus_group = 0u;
  uint32_t bus_periph = 0u;
  bool has_bus;
  bool need_stop = false;
  irqstate_t flags;

  if (up_interrupt_context())
    {
      return DMA_RESULT(OS_INVALID_CONTEXT);
    }

  ch = resolve_token_channel(token);
  if (ch == NULL)
    {
      return DMA_RESULT(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&g_dma_state.lock);
  if (ch->state == DMA_CH_FREE || ch->hw == NULL)
    {
      spin_unlock_irqrestore(&g_dma_state.lock, flags);
      return DMA_RESULT(OS_INVALID_CONTEXT);
    }

#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
  if (__atomic_load_n(&g_dma_active_drain_tid, __ATOMIC_ACQUIRE) ==
          nxsched_gettid())
    {
      DEBUGASSERT(false);
      if (ch->state == DMA_CH_INIT || ch->state == DMA_CH_STOPPING ||
          ch->state == DMA_CH_RELEASING)
        {
          spin_unlock_irqrestore(&g_dma_state.lock, flags);
          return DMA_RESULT(OS_BUSY);
        }

      ch->state = DMA_CH_FAULT;
      ch->gen++;
      spin_unlock_irqrestore(&g_dma_state.lock, flags);
      return DMA_RESULT(OS_IO_ERROR);
    }
#endif

  if (ch->state == DMA_CH_INIT || ch->state == DMA_CH_STOPPING ||
      ch->state == DMA_CH_RELEASING)
    {
      spin_unlock_irqrestore(&g_dma_state.lock, flags);
      return DMA_RESULT(OS_BUSY);
    }

  if (ch->state == DMA_CH_FAULT)
    {
      goto fault_exit_locked;
    }

  need_stop = dma_ch_needs_hw_stop_locked(ch, ch->hw);
  if (!need_stop)
    {
      hw = ch->hw;
      ch->state = DMA_CH_RELEASING;
      ch->gen++;
    }
  spin_unlock_irqrestore(&g_dma_state.lock, flags);

  if (need_stop)
    {
      (void)stm32h7_dma_stop_sync(token, 0u);
      flags = spin_lock_irqsave(&g_dma_state.lock);
      if (ch->state == DMA_CH_FREE || ch->hw == NULL)
        {
          spin_unlock_irqrestore(&g_dma_state.lock, flags);
          return DMA_RESULT(OS_INVALID_CONTEXT);
        }

      if (ch->state == DMA_CH_FAULT)
        {
          goto fault_exit_locked;
        }

      if (ch->state == DMA_CH_READY && dma_hw_is_enabled(ch->hw))
        {
          ch->state = DMA_CH_FAULT;
          ch->gen++;
          goto fault_exit_locked;
        }

      if (ch->state != DMA_CH_READY)
        {
          spin_unlock_irqrestore(&g_dma_state.lock, flags);
          return DMA_RESULT(OS_BUSY);
        }

      hw = ch->hw;
      ch->state = DMA_CH_RELEASING;
      ch->gen++;
      spin_unlock_irqrestore(&g_dma_state.lock, flags);
    }

  stm32h7_irq_detach(hw->irqn);
#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
  work_cancel_sync(HPWORK, &ch->drain_work);
#endif
  if (ch->hal.Instance != NULL)
    {
      (void)HAL_DMA_DeInit(&ch->hal);
    }

  has_bus = controller_bus_info(hw, &bus_group, &bus_periph);
  flags = spin_lock_irqsave(&g_dma_state.lock);
  dma_clear_slot_keep_gen_locked(ch);
  /* Gate off DMA/BDMA controller clock atomically under g_dma_state.lock when
   * no non-FREE slot (incl. INIT/DRAIN_PENDING/STOPPING/RELEASING/FAULT) remains.
   */
  if (has_bus && !controller_has_reserved_locked(hw->controller_base))
    {
      (void)stm32h7_ll_bus_clock_control(bus_group, bus_periph, false, false);
    }
  spin_unlock_irqrestore(&g_dma_state.lock, flags);
  return OS_RESULT_OK;

fault_exit_locked:
#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
  if (ch->drain_cb_active)
    {
      ch->gen++;
    }
  spin_unlock_irqrestore(&g_dma_state.lock, flags);
  work_cancel_sync(HPWORK, &ch->drain_work);
  flags = spin_lock_irqsave(&g_dma_state.lock);
  ch->drain_work_queued = false;
#endif
  spin_unlock_irqrestore(&g_dma_state.lock, flags);
  return DMA_RESULT(OS_IO_ERROR);
}

static bool dma_validate_config(const stm32h7_dma_route_hw_config *hw)
{
  uint8_t bus_group = 0u;
  uint32_t bus_periph = 0u;

  return hw != NULL &&
         hw->controller_base != 0u &&
         hw->stream_base != 0u &&
         hw->stream_number < 8u &&
         controller_bus_info(hw, &bus_group, &bus_periph) &&
         hw->irq_priority >= STM32H7_IRQ_MIN_PRIORITY &&
         hw->irq_priority <= STM32H7_IRQ_MAX_PRIORITY &&
         IS_DMA_PRIORITY(hw->priority) &&
         (hw->is_bdma ? IS_BDMA_REQUEST(hw->request)
                      : IS_DMA_REQUEST(hw->request));
}

static bool dma_conflicts(const stm32h7_dma_route_hw_config *a,
                          const stm32h7_dma_route_hw_config *b)
{
  if (a == NULL || b == NULL)
    {
      return false;
    }

  return (a->stream_base != 0u && a->stream_base == b->stream_base) ||
         (a->controller_base != 0u &&
          a->controller_base == b->controller_base &&
          a->stream_number == b->stream_number);
}

OS_DMA_PROVIDER_EX(stm32h7_dma, struct stm32h7_dma_route_hw_config,
                   dma_reserve, dma_release,
                   dma_validate_config, dma_conflicts);

static inline bool dma_addrs_aligned(uintptr_t periph_addr,
                                     uintptr_t mem_bus_addr,
                                     uint8_t width_bytes)
{
  uintptr_t mask = (uintptr_t)(width_bytes - 1u);
  return ((periph_addr & mask) == 0u) && ((mem_bus_addr & mask) == 0u);
}

static void dma_arm_stream_locked(stm32h7_dma_channel *ch,
                                  const stm32h7_dma_route_hw_config *hw,
                                  bool circular,
                                  bool mem_to_periph,
                                  bool mem_inc,
                                  uintptr_t periph_addr,
                                  uintptr_t mem_bus_addr,
                                  uint32_t length,
                                  uint8_t width_bytes)
{
  uint32_t src_addr = mem_to_periph ? (uint32_t)mem_bus_addr
                                    : (uint32_t)periph_addr;
  uint32_t dst_addr = mem_to_periph ? (uint32_t)periph_addr
                                    : (uint32_t)mem_bus_addr;
  uint32_t it_mask = (circular ? DMA_IT_HT : 0u) | DMA_IT_TC | DMA_IT_TE;
  uint32_t w_idx = (width_bytes == 4u) ? 2u : (width_bytes == 2u) ? 1u : 0u;

  disable_all_stream_irqs(&ch->hal, hw->is_bdma);
  clear_all_stream_flags(ch);

  if (hw->is_bdma)
    {
      BDMA_TypeDef *bdma = (BDMA_TypeDef *)hw->controller_base;
      uint32_t dir = mem_to_periph ? LL_BDMA_DIRECTION_MEMORY_TO_PERIPH :
                                     LL_BDMA_DIRECTION_PERIPH_TO_MEMORY;
      LL_BDMA_SetDataTransferDirection(bdma, hw->stream_number, dir);
      LL_BDMA_SetMode(bdma, hw->stream_number,
                      circular ? LL_BDMA_MODE_CIRCULAR : LL_BDMA_MODE_NORMAL);
      LL_BDMA_SetPeriphSize(bdma, hw->stream_number, k_ll_width_align[2][w_idx]);
      LL_BDMA_SetMemorySize(bdma, hw->stream_number, k_ll_width_align[3][w_idx]);
      LL_BDMA_SetMemoryIncMode(bdma, hw->stream_number,
                               mem_inc ? LL_BDMA_MEMORY_INCREMENT :
                                         LL_BDMA_MEMORY_NOINCREMENT);
      LL_BDMA_ConfigAddresses(bdma, hw->stream_number, src_addr, dst_addr, dir);
      LL_BDMA_SetDataLength(bdma, hw->stream_number, length);
      dma_enable_it_mask(&ch->hal, it_mask);
      LL_BDMA_EnableChannel(bdma, hw->stream_number);
    }
  else
    {
      DMA_TypeDef *dma = (DMA_TypeDef *)hw->controller_base;
      uint32_t dir = mem_to_periph ? LL_DMA_DIRECTION_MEMORY_TO_PERIPH :
                                     LL_DMA_DIRECTION_PERIPH_TO_MEMORY;
      LL_DMA_SetDataTransferDirection(dma, hw->stream_number, dir);
      LL_DMA_SetMode(dma, hw->stream_number,
                     circular ? LL_DMA_MODE_CIRCULAR : LL_DMA_MODE_NORMAL);
      LL_DMA_SetPeriphSize(dma, hw->stream_number, k_ll_width_align[0][w_idx]);
      LL_DMA_SetMemorySize(dma, hw->stream_number, k_ll_width_align[1][w_idx]);
      LL_DMA_SetMemoryIncMode(dma, hw->stream_number,
                              mem_inc ? LL_DMA_MEMORY_INCREMENT :
                                        LL_DMA_MEMORY_NOINCREMENT);
      LL_DMA_ConfigAddresses(dma, hw->stream_number, src_addr, dst_addr, dir);
      LL_DMA_SetDataLength(dma, hw->stream_number, length);
      dma_enable_it_mask(&ch->hal, it_mask | DMA_IT_DME);
      LL_DMA_EnableStream(dma, hw->stream_number);
    }
}

static os_result dma_start_transfer(const os_dma_token *token,
                                    bool circular,
                                    bool mem_to_periph,
                                    bool mem_inc,
                                    uintptr_t periph_addr,
                                    uintptr_t mem_bus_addr,
                                    uint32_t length,
                                    uint8_t width_bytes,
                                    stm32h7_dma_listener *listener)
{
  stm32h7_dma_channel *ch = resolve_token_channel(token);
  const stm32h7_dma_route_hw_config *hw;
  bool can_start;
  irqstate_t flags;

  if (ch == NULL || length == 0u || length > UINT16_MAX ||
      (width_bytes != 1u && width_bytes != 2u && width_bytes != 4u))
    {
      return DMA_RESULT(OS_INVALID_ARGUMENT);
    }

  if (!dma_addrs_aligned(periph_addr, mem_bus_addr, width_bytes))
    {
      return DMA_RESULT(OS_ALIGNMENT_ERROR);
    }

  flags = spin_lock_irqsave(&g_dma_state.lock);
  hw = ch->hw;
  if (ch->state == DMA_CH_FAULT)
    {
      spin_unlock_irqrestore(&g_dma_state.lock, flags);
      return DMA_RESULT(OS_IO_ERROR);
    }

  /* Gate both READY and DRAIN_PENDING strictly on !drain_work_queued && !EN
   * (never !drain_cb_active, avoiding spurious OS_BUSY when a high-priority
   * thread preempts HPWORK right after nxsem_post()).
   */
  can_start = (ch->state == DMA_CH_READY ||
               ch->state == DMA_CH_DRAIN_PENDING) &&
              hw != NULL && !dma_hw_is_enabled(hw);
#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
  if (ch->drain_work_queued)
    {
      can_start = false;
    }
#endif
  if (!can_start)
    {
      spin_unlock_irqrestore(&g_dma_state.lock, flags);
      return DMA_RESULT(OS_BUSY);
    }

#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
  ch->pending_ev = 0u;
#endif
  ch->listener = listener;
  ch->circular = circular;
  ch->state    = DMA_CH_ACTIVE;
  ch->gen++;

  dma_arm_stream_locked(ch, hw, circular, mem_to_periph, mem_inc,
                        periph_addr, mem_bus_addr, length, width_bytes);

  spin_unlock_irqrestore(&g_dma_state.lock, flags);
  return OS_RESULT_OK;
}

os_result stm32h7_dma_start_circular_rx(const os_dma_token *token,
                                        uintptr_t periph_addr,
                                        uintptr_t mem_bus_addr,
                                        uint32_t length,
                                        stm32h7_dma_listener *listener)
{
  return dma_start_transfer(token, true, false, true, periph_addr,
                            mem_bus_addr, length, 1u, listener);
}

os_result stm32h7_dma_start_circular_rx_u16(const os_dma_token *token,
                                            uintptr_t periph_addr,
                                            uintptr_t mem_bus_addr,
                                            uint32_t count_u16,
                                            stm32h7_dma_listener *listener)
{
  return dma_start_transfer(token, true, false, true, periph_addr,
                            mem_bus_addr, count_u16, 2u, listener);
}

os_result stm32h7_dma_start_circular_tx_u16(const os_dma_token *token,
                                            uintptr_t periph_addr,
                                            uintptr_t mem_bus_addr,
                                            uint32_t count_u16,
                                            stm32h7_dma_listener *listener)
{
  return dma_start_transfer(token, true, true, true, periph_addr,
                            mem_bus_addr, count_u16, 2u, listener);
}

os_result stm32h7_dma_start_circular_tx_u32(const os_dma_token *token,
                                            uintptr_t periph_addr,
                                            uintptr_t mem_bus_addr,
                                            uint32_t count_u32,
                                            stm32h7_dma_listener *listener)
{
  return dma_start_transfer(token, true, true, true, periph_addr,
                            mem_bus_addr, count_u32, 4u, listener);
}

os_result stm32h7_dma_start_oneshot(const os_dma_token *token,
                                    bool mem_to_periph,
                                    bool mem_inc,
                                    uintptr_t periph_addr,
                                    uintptr_t mem_bus_addr,
                                    uint32_t length,
                                    stm32h7_dma_listener *listener)
{
  return dma_start_transfer(token, false, mem_to_periph, mem_inc, periph_addr,
                            mem_bus_addr, length, 1u, listener);
}

os_result stm32h7_dma_start_oneshot_u16(const os_dma_token *token,
                                        bool mem_to_periph,
                                        bool mem_inc,
                                        uintptr_t periph_addr,
                                        uintptr_t mem_bus_addr,
                                        uint32_t count_u16,
                                        stm32h7_dma_listener *listener)
{
  return dma_start_transfer(token, false, mem_to_periph, mem_inc, periph_addr,
                            mem_bus_addr, count_u16, 2u, listener);
}

os_result stm32h7_dma_start_oneshot_u32(const os_dma_token *token,
                                        bool mem_to_periph,
                                        bool mem_inc,
                                        uintptr_t periph_addr,
                                        uintptr_t mem_bus_addr,
                                        uint32_t count_u32,
                                        stm32h7_dma_listener *listener)
{
  return dma_start_transfer(token, false, mem_to_periph, mem_inc, periph_addr,
                            mem_bus_addr, count_u32, 4u, listener);
}

static uint32_t dma_stop_nonblocking(stm32h7_dma_channel *ch,
                                     uint32_t total_length,
                                     bool is_hpwork_drain_cb)
{
  const stm32h7_dma_route_hw_config *hw;
  uint32_t transferred = 0u;
#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
  bool queue_drain = false;
#else
  (void)is_hpwork_drain_cb;
#endif
  irqstate_t flags;

#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
  if (is_hpwork_drain_cb)
    {
      sched_lock();
    }
#endif

  flags = spin_lock_irqsave(&g_dma_state.lock);
  hw = ch->hw;

  if (hw != NULL && ch->hal.Instance != NULL &&
      dma_ch_needs_hw_stop_locked(ch, hw))
    {
      bool was_active = (ch->state == DMA_CH_ACTIVE) ||
                        (ch->state == DMA_CH_DRAIN_PENDING &&
                         !ch->circular && ch->listener != NULL);
      bool stopped;

      disable_all_stream_irqs(&ch->hal, hw->is_bdma);
      dma_hw_disable(hw);
      __DSB();
      stopped = dma_wait_hw_disabled(hw, true);
      if (stopped)
        {
          uint32_t rem = dma_hw_get_ndtr(hw);

          clear_all_stream_flags(ch);
#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
          ch->pending_ev = 0u;
#endif
          ch->listener = NULL;
          ch->state    = DMA_CH_READY;
          ch->gen++;
          transferred  = (was_active && total_length > 0u && rem <= total_length)
                           ? (total_length - rem)
                           : 0u;
        }
      else
        {
          ch->state = DMA_CH_DRAIN_PENDING;
#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
          ch->deferred_gen = ch->gen;
#endif
          if (!ch->circular && was_active && ch->listener != NULL)
            {
#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
              ch->pending_ev |= STM32H7_DMA_EV_ERROR;
#endif
            }
          else
            {
#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
              ch->pending_ev = 0u;
#endif
              ch->listener = NULL;
            }

#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
          if (!ch->drain_work_queued)
            {
              ch->drain_work_queued = true;
              queue_drain = true;
            }
#endif
          transferred = 0u;
        }
    }
  else if (ch->state == DMA_CH_STOPPING)
    {
#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
      ch->pending_ev |= STM32H7_DMA_EV_ERROR;
#endif
      transferred = 0u;
    }
  else if ((ch->state == DMA_CH_READY &&
            (hw == NULL || !dma_hw_is_enabled(hw))) ||
           ch->state == DMA_CH_FAULT)
    {
#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
      if (ch->drain_cb_active)
        {
          ch->gen++;
        }
#endif
      if (ch->state == DMA_CH_READY && hw != NULL && total_length > 0u)
        {
          uint32_t rem = dma_hw_get_ndtr(hw);
          transferred = (rem <= total_length) ? (total_length - rem) : 0u;
        }
    }

  spin_unlock_irqrestore(&g_dma_state.lock, flags);

#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
  if (queue_drain)
    {
      if (work_queue(HPWORK, &ch->drain_work, dma_drain_worker, ch, 0) < 0)
        {
          flags = spin_lock_irqsave(&g_dma_state.lock);
          ch->drain_work_queued = false;
          spin_unlock_irqrestore(&g_dma_state.lock, flags);
        }
    }

  if (is_hpwork_drain_cb)
    {
      sched_unlock();
    }
#endif

  return transferred;
}

uint32_t stm32h7_dma_stop_sync(const os_dma_token *token, uint32_t total_length)
{
  stm32h7_dma_channel *ch = resolve_token_channel(token);
  const stm32h7_dma_route_hw_config *hw;
  bool in_isr;
  bool is_hpwork_drain_cb = false;
  bool waited = false;
  uint32_t expected_done_gen = 0u;
  irqstate_t flags;

  if (ch == NULL)
    {
      return 0u;
    }

  in_isr = up_interrupt_context();
#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
  is_hpwork_drain_cb =
      !in_isr &&
      (__atomic_load_n(&g_dma_active_drain_tid, __ATOMIC_ACQUIRE) ==
       nxsched_gettid());
#endif

  if (in_isr || is_hpwork_drain_cb)
    {
      return dma_stop_nonblocking(ch, total_length, is_hpwork_drain_cb);
    }

  flags = spin_lock_irqsave(&g_dma_state.lock);
  hw = ch->hw;

  /* Branch (a): channel needs hardware stop */
  if (hw != NULL && ch->hal.Instance != NULL &&
      dma_ch_needs_hw_stop_locked(ch, hw))
    {
      return dma_stop_channel_internal(ch, total_length, false, flags,
                                       NULL, NULL);
    }

  /* Branch (b): wait for peer DMA_CH_STOPPING transition */
  if (ch->state == DMA_CH_STOPPING)
    {
      uint32_t entry_gen = ch->gen;
      os_deadline deadline;

      expected_done_gen = (uint32_t)(entry_gen + 1u);
      spin_unlock_irqrestore(&g_dma_state.lock, flags);
      deadline = OS_DEADLINE_MS(STM32H7_DMA_STOPPING_WAIT_MS);

      for (;;)
        {
          flags = spin_lock_irqsave(&g_dma_state.lock);
          if (ch->state != DMA_CH_STOPPING)
            {
              break;
            }
          spin_unlock_irqrestore(&g_dma_state.lock, flags);
          if (os_typed_deadline_expired(deadline))
            {
              return 0u;
            }
          os_typed_sleep_us(STM32H7_DMA_STOPPING_SLEEP_US);
        }

      hw = ch->hw;
      /* (i) FREE / INIT / RELEASING / ACTIVE -> return 0u */
      if (ch->state == DMA_CH_FREE || ch->state == DMA_CH_INIT ||
          ch->state == DMA_CH_RELEASING || ch->state == DMA_CH_ACTIVE)
        {
          spin_unlock_irqrestore(&g_dma_state.lock, flags);
          return 0u;
        }

      /* (ii) Needs stop again -> single pass of Branch (a) iff gen matches */
      if (hw != NULL && ch->hal.Instance != NULL &&
          dma_ch_needs_hw_stop_locked(ch, hw))
        {
          if (ch->gen == expected_done_gen)
            {
              return dma_stop_channel_internal(ch, total_length, false, flags,
                                               NULL, NULL);
            }

          spin_unlock_irqrestore(&g_dma_state.lock, flags);
          return 0u;
        }

      /* (iii) Proceed to Branch (c) with waited = true */
      waited = true;
    }

  /* Branch (c): READY && !EN or FAULT */
  if ((ch->state == DMA_CH_READY && (hw == NULL || !dma_hw_is_enabled(hw))) ||
      ch->state == DMA_CH_FAULT)
    {
      bool has_rem = (!waited || ch->gen == expected_done_gen) &&
                     (ch->state == DMA_CH_READY && hw != NULL &&
                      !dma_hw_is_enabled(hw) && total_length > 0u);
      uint32_t rem = has_rem ? dma_hw_get_ndtr(hw) : 0u;

#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
      if (ch->drain_work_queued || ch->drain_cb_active)
        {
          if (ch->state == DMA_CH_READY)
            {
              ch->state = DMA_CH_STOPPING;
              ch->gen++;
              spin_unlock_irqrestore(&g_dma_state.lock, flags);

              work_cancel_sync(HPWORK, &ch->drain_work);

              flags = spin_lock_irqsave(&g_dma_state.lock);
              ch->pending_ev        = 0u;
              ch->drain_work_queued = false;
              ch->state             = DMA_CH_READY;
              ch->gen++;
            }
          else
            {
              /* DMA_CH_FAULT: terminal, keep monotonic, fence callback */
              ch->gen++;
              spin_unlock_irqrestore(&g_dma_state.lock, flags);

              work_cancel_sync(HPWORK, &ch->drain_work);

              flags = spin_lock_irqsave(&g_dma_state.lock);
              ch->drain_work_queued = false;
            }
        }
#endif

      spin_unlock_irqrestore(&g_dma_state.lock, flags);
      return (has_rem && rem <= total_length) ? (total_length - rem) : 0u;
    }

  spin_unlock_irqrestore(&g_dma_state.lock, flags);
  return 0u;
}

uint32_t stm32h7_dma_get_ndtr(const os_dma_token *token)
{
  stm32h7_dma_channel *ch = resolve_token_channel(token);
  const stm32h7_dma_route_hw_config *hw;
  uint32_t ndtr = 0u;
  irqstate_t flags;

  if (ch == NULL)
    {
      return 0u;
    }

  flags = spin_lock_irqsave(&g_dma_state.lock);
  hw = ch->hw;
  if ((ch->state == DMA_CH_READY ||
       ch->state == DMA_CH_ACTIVE ||
       ch->state == DMA_CH_DRAIN_PENDING) &&
      hw != NULL)
    {
      ndtr = dma_hw_get_ndtr(hw);
    }
  spin_unlock_irqrestore(&g_dma_state.lock, flags);
  return ndtr;
}

bool stm32h7_dma_is_drain_pending(const os_dma_token *token)
{
  stm32h7_dma_channel *ch = resolve_token_channel(token);
  irqstate_t flags;
  bool pending;

  if (ch == NULL)
    {
      return false;
    }

  flags = spin_lock_irqsave(&g_dma_state.lock);
  pending = (ch->state == DMA_CH_DRAIN_PENDING ||
             ch->state == DMA_CH_STOPPING);
  spin_unlock_irqrestore(&g_dma_state.lock, flags);
  return pending;
}

bool stm32h7_dma_is_faulted(const os_dma_token *token)
{
  stm32h7_dma_channel *ch = resolve_token_channel(token);
  irqstate_t flags;
  bool faulted;

  if (ch == NULL)
    {
      return false;
    }

  flags = spin_lock_irqsave(&g_dma_state.lock);
  faulted = (ch->state == DMA_CH_FAULT);
  spin_unlock_irqrestore(&g_dma_state.lock, flags);
  return faulted;
}

bool stm32h7_dma_is_event_stale(const os_dma_token *token)
{
#if !defined(__NuttX__) || !defined(CONFIG_SCHED_HPWORK)
  (void)token;
  return false;
#else
  stm32h7_dma_channel *ch;
  irqstate_t flags;
  bool stale;

  if (up_interrupt_context())
    {
      return false;
    }

  ch = resolve_token_channel(token);
  if (ch == NULL)
    {
      return true;
    }

  flags = spin_lock_irqsave(&g_dma_state.lock);
  stale = ch->drain_cb_active &&
          (__atomic_load_n(&g_dma_active_drain_tid,
                           __ATOMIC_ACQUIRE) == nxsched_gettid()) &&
          (ch->gen != ch->drain_cb_gen);
  spin_unlock_irqrestore(&g_dma_state.lock, flags);
  return stale;
#endif
}
