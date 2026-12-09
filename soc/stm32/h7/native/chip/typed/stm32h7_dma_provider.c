/* Chip-wide shared STM32H7 HAL/LL DMA1/DMA2 (DMAMUX1) + BDMA (DMAMUX2) provider */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/types.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/provider.h>
#include <arch/chip/stm32h7_dma.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_bdma.h>
#include <stm32h7xx_ll_bus.h>
#include <stm32h7xx_ll_dma.h>

#define DMA_RESULT(c)       ((os_result){ (c), OS_DOMAIN_PLATFORM, 0u, 0u })
#define STM32H7_DMA_STREAMS 24u /* DMA1 (8) + DMA2 (8) + BDMA (8) */

typedef struct stm32h7_dma_channel
{
  const stm32h7_dma_route_hw_config *hw;
  DMA_HandleTypeDef                  hal;
  os_irq_listener                    irq_listener;
  stm32h7_dma_listener              *listener;
  uint32_t                           configured_len;
  bool                               circular;
  bool                               reserved;
  bool                               active;
} stm32h7_dma_channel;

struct stm32h7_dma_provider_state
{
  spinlock_t          lock;
  stm32h7_dma_channel channels[STM32H7_DMA_STREAMS];
};

static struct stm32h7_dma_provider_state g_dma_state =
{
  .lock = SP_UNLOCKED
};

static bool controller_bus_info(const stm32h7_dma_route_hw_config *hw,
                                uint8_t *out_bus_group,
                                uint32_t *out_periph)
{
  uintptr_t expected_stream;

  if (hw == NULL || hw->stream_number >= 8u ||
      out_bus_group == NULL || out_periph == NULL)
    {
      return false;
    }

  if (hw->is_bdma)
    {
      expected_stream = (uintptr_t)BDMA_BASE + UINT32_C(0x08) +
                        (uintptr_t)hw->stream_number * UINT32_C(0x14);
      if (hw->controller_base != (uintptr_t)BDMA_BASE ||
          hw->stream_base != expected_stream ||
          hw->master_id != STM32H7_BDMA_MASTER_ID)
        {
          return false;
        }

      *out_bus_group = STM32H7_LL_BUS_AHB4_GRP1;
      *out_periph = LL_AHB4_GRP1_PERIPH_BDMA;
      return true;
    }

  if (hw->controller_base == (uintptr_t)DMA1_BASE)
    {
      expected_stream = (uintptr_t)DMA1_BASE + UINT32_C(0x10) +
                        (uintptr_t)hw->stream_number * UINT32_C(0x18);
      if (hw->stream_base != expected_stream ||
          hw->master_id != STM32H7_DMA1_MASTER_ID)
        {
          return false;
        }

      *out_bus_group = STM32H7_LL_BUS_AHB1_GRP1;
      *out_periph = LL_AHB1_GRP1_PERIPH_DMA1;
      return true;
    }

  if (hw->controller_base == (uintptr_t)DMA2_BASE)
    {
      expected_stream = (uintptr_t)DMA2_BASE + UINT32_C(0x10) +
                        (uintptr_t)hw->stream_number * UINT32_C(0x18);
      if (hw->stream_base != expected_stream ||
          hw->master_id != STM32H7_DMA2_MASTER_ID)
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
      if (g_dma_state.channels[i].reserved &&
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

static void clear_all_stream_flags(DMA_HandleTypeDef *hdma, bool is_bdma)
{
  if (is_bdma)
    {
      __HAL_DMA_CLEAR_FLAG(hdma,
                           __HAL_BDMA_GET_GI_FLAG_INDEX(hdma) |
                           __HAL_DMA_GET_TC_FLAG_INDEX(hdma) |
                           __HAL_DMA_GET_HT_FLAG_INDEX(hdma) |
                           __HAL_DMA_GET_TE_FLAG_INDEX(hdma));
    }
  else
    {
      __HAL_DMA_CLEAR_FLAG(hdma,
                           __HAL_DMA_GET_TC_FLAG_INDEX(hdma) |
                           __HAL_DMA_GET_HT_FLAG_INDEX(hdma) |
                           __HAL_DMA_GET_TE_FLAG_INDEX(hdma) |
                           __HAL_DMA_GET_DME_FLAG_INDEX(hdma) |
                           __HAL_DMA_GET_FE_FLAG_INDEX(hdma));
    }
}

static void disable_all_stream_irqs(DMA_HandleTypeDef *hdma, bool is_bdma)
{
  if (is_bdma)
    {
      __HAL_DMA_DISABLE_IT(hdma, DMA_IT_TC | DMA_IT_HT | DMA_IT_TE);
    }
  else
    {
      __HAL_DMA_DISABLE_IT(hdma, DMA_IT_TC | DMA_IT_HT | DMA_IT_TE | DMA_IT_DME);
      __HAL_DMA_DISABLE_IT(hdma, DMA_IT_FE);
    }
}

static void on_dma_stream_irq(os_irq_listener *irq_self)
{
  stm32h7_dma_channel *ch =
      OS_CONTAINER_OF(irq_self, stm32h7_dma_channel, irq_listener);
  DMA_HandleTypeDef *hdma = &ch->hal;
  const stm32h7_dma_route_hw_config *hw;
  stm32h7_dma_listener *listener = NULL;
  uint32_t events = 0u;
  uint32_t ht_flag;
  uint32_t tc_flag;
  uint32_t te_flag;
  bool ht_it;
  bool tc_it;
  bool te_it;
  bool dme_it;
  bool err_event = false;
  irqstate_t flags;

  flags = spin_lock_irqsave(&g_dma_state.lock);
  hw = ch->hw;
  if (!ch->reserved || hw == NULL || hdma->Instance == NULL)
    {
      spin_unlock_irqrestore(&g_dma_state.lock, flags);
      return;
    }

  /* Snapshot interrupt enable bits BEFORE any CR/CCR modification so that
   * oneshot completion teardown cannot mask simultaneously pending TE/DME
   * error sources.
   */
  ht_it  = (__HAL_DMA_GET_IT_SOURCE(hdma, DMA_IT_HT) != 0u);
  tc_it  = (__HAL_DMA_GET_IT_SOURCE(hdma, DMA_IT_TC) != 0u);
  te_it  = (__HAL_DMA_GET_IT_SOURCE(hdma, DMA_IT_TE) != 0u);
  dme_it = (!hw->is_bdma) &&
           (__HAL_DMA_GET_IT_SOURCE(hdma, DMA_IT_DME) != 0u);

  ht_flag = __HAL_DMA_GET_HT_FLAG_INDEX(hdma);
  tc_flag = __HAL_DMA_GET_TC_FLAG_INDEX(hdma);
  te_flag = __HAL_DMA_GET_TE_FLAG_INDEX(hdma);

  if (__HAL_DMA_GET_FLAG(hdma, ht_flag) != 0u)
    {
      __HAL_DMA_CLEAR_FLAG(hdma, ht_flag);
      if (ht_it && ch->circular)
        {
          events |= STM32H7_DMA_EV_HT;
        }
    }

  if (__HAL_DMA_GET_FLAG(hdma, tc_flag) != 0u)
    {
      __HAL_DMA_CLEAR_FLAG(hdma, tc_flag);
      if (tc_it)
        {
          events |= STM32H7_DMA_EV_TC;
        }
    }

  if (__HAL_DMA_GET_FLAG(hdma, te_flag) != 0u)
    {
      __HAL_DMA_CLEAR_FLAG(hdma, te_flag);
      if (te_it)
        {
          err_event = true;
        }
    }

  if (!hw->is_bdma)
    {
      uint32_t dme_flag = __HAL_DMA_GET_DME_FLAG_INDEX(hdma);
      uint32_t fe_flag  = __HAL_DMA_GET_FE_FLAG_INDEX(hdma);

      if (__HAL_DMA_GET_FLAG(hdma, dme_flag) != 0u)
        {
          __HAL_DMA_CLEAR_FLAG(hdma, dme_flag);
          if (dme_it)
            {
              err_event = true;
            }
        }

      if (__HAL_DMA_GET_FLAG(hdma, fe_flag) != 0u)
        {
          __HAL_DMA_CLEAR_FLAG(hdma, fe_flag);
        }
    }

  if (err_event)
    {
      events |= STM32H7_DMA_EV_ERROR;
    }

  if (!ch->circular &&
      ((events & (STM32H7_DMA_EV_TC | STM32H7_DMA_EV_ERROR)) != 0u))
    {
      disable_all_stream_irqs(hdma, hw->is_bdma);
      /* RM0468 §16.4.3 / RM0433 §15.3.19: BDMA Normal mode does NOT
       * auto-clear BDMA_CCRx.EN when CNDTR reaches 0 on TC, and DMA1/2
       * Direct Mode Error does not auto-disable the stream. Explicitly
       * disable the stream/channel once all pending flags have been
       * evaluated so CNDTR/PAR/M0AR can be reprogrammed cleanly.
       */
      dma_hw_disable(hw);
      ch->active = false;
    }

  if (events != 0u && ch->listener != NULL)
    {
      listener = ch->listener;
    }

  spin_unlock_irqrestore(&g_dma_state.lock, flags);

  if (listener != NULL && listener->on_dma_event != NULL)
    {
      listener->on_dma_event(listener, events);
    }
}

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

  if (hw->irq_priority < 8u || hw->irq_priority >= (1u << __NVIC_PRIO_BITS))
    {
      return DMA_RESULT(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&g_dma_state.lock);
  (void)stm32h7_ll_bus_clock_control(bus_group, bus_periph, true, false);
  for (i = 0u; i < STM32H7_DMA_STREAMS; i++)
    {
      stm32h7_dma_channel *ch = &g_dma_state.channels[i];
      if (ch->reserved)
        {
          if (ch->hw != NULL && ch->hw->stream_base == hw->stream_base)
            {
              if (!controller_has_reserved_locked(hw->controller_base))
                {
                  (void)stm32h7_ll_bus_clock_control(bus_group, bus_periph,
                                                     false, false);
                }
              spin_unlock_irqrestore(&g_dma_state.lock, flags);
              return DMA_RESULT(OS_BUSY);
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
      if (!controller_has_reserved_locked(hw->controller_base))
        {
          (void)stm32h7_ll_bus_clock_control(bus_group, bus_periph,
                                             false, false);
        }
      spin_unlock_irqrestore(&g_dma_state.lock, flags);
      return DMA_RESULT(OS_NO_MEMORY);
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

  memset(slot, 0, sizeof(*slot));
  slot->hw = hw;
  slot->irq_listener.on_irq = on_dma_stream_irq;
  if (hw->is_bdma)
    {
      slot->hal.Instance = (BDMA_Channel_TypeDef *)hw->stream_base;
    }
  else
    {
      slot->hal.Instance = (DMA_Stream_TypeDef *)hw->stream_base;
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
  slot->reserved = true;
  spin_unlock_irqrestore(&g_dma_state.lock, flags);

  if (HAL_DMA_Init(&slot->hal) != HAL_OK)
    {
      flags = spin_lock_irqsave(&g_dma_state.lock);
      memset(slot, 0, sizeof(*slot));
      if (!controller_has_reserved_locked(hw->controller_base))
        {
          (void)stm32h7_ll_bus_clock_control(bus_group, bus_periph,
                                             false, false);
        }
      spin_unlock_irqrestore(&g_dma_state.lock, flags);
      return DMA_RESULT(OS_IO_ERROR);
    }

  disable_all_stream_irqs(&slot->hal, hw->is_bdma);
  clear_all_stream_flags(&slot->hal, hw->is_bdma);

  /* §6.2: Attach and enable DMA stream/channel interrupt through IRQ Provider */
  irq_cfg.irqn = hw->irqn;
  irq_cfg.priority = hw->irq_priority;
  rc = stm32h7_irq.attach(&stm32h7_irq, (const uint8_t *)&irq_cfg,
                          &slot->irq_listener);
  if (rc.code != OS_OK)
    {
      (void)HAL_DMA_DeInit(&slot->hal);
      flags = spin_lock_irqsave(&g_dma_state.lock);
      memset(slot, 0, sizeof(*slot));
      if (!controller_has_reserved_locked(hw->controller_base))
        {
          (void)stm32h7_ll_bus_clock_control(bus_group, bus_periph,
                                             false, false);
        }
      spin_unlock_irqrestore(&g_dma_state.lock, flags);
      return rc;
    }

  rc = stm32h7_irq.enable(&stm32h7_irq, (const uint8_t *)&irq_cfg);
  if (rc.code != OS_OK)
    {
      stm32h7_irq_detach(hw->irqn);
      (void)HAL_DMA_DeInit(&slot->hal);
      flags = spin_lock_irqsave(&g_dma_state.lock);
      memset(slot, 0, sizeof(*slot));
      if (!controller_has_reserved_locked(hw->controller_base))
        {
          (void)stm32h7_ll_bus_clock_control(bus_group, bus_periph,
                                             false, false);
        }
      spin_unlock_irqrestore(&g_dma_state.lock, flags);
      return rc;
    }

  out_token->provider = &stm32h7_dma.base;
  out_token->slot = slot_idx;
  return OS_RESULT_OK;
}

static os_result dma_release(const os_dma_token *token)
{
  stm32h7_dma_channel *ch = resolve_token_channel(token);
  const stm32h7_dma_route_hw_config *hw;
  uint8_t bus_group = 0u;
  uint32_t bus_periph = 0u;
  bool has_bus;
  irqstate_t flags;

  if (ch == NULL)
    {
      return DMA_RESULT(OS_INVALID_ARGUMENT);
    }

  (void)stm32h7_dma_stop_sync(token, 0u);

  flags = spin_lock_irqsave(&g_dma_state.lock);
  if (!ch->reserved || ch->hw == NULL)
    {
      spin_unlock_irqrestore(&g_dma_state.lock, flags);
      return DMA_RESULT(OS_INVALID_CONTEXT);
    }

  hw = ch->hw;
  spin_unlock_irqrestore(&g_dma_state.lock, flags);

  stm32h7_irq_detach(hw->irqn);
  if (ch->hal.Instance != NULL)
    {
      (void)HAL_DMA_DeInit(&ch->hal);
    }

  has_bus = controller_bus_info(hw, &bus_group, &bus_periph);
  flags = spin_lock_irqsave(&g_dma_state.lock);
  memset(ch, 0, sizeof(*ch));
  /* H8: Gate off DMA/BDMA controller clock atomically under g_dma_state.lock
   * when last channel on it is released, serializing with dma_reserve().
   */
  if (has_bus && !controller_has_reserved_locked(hw->controller_base))
    {
      (void)stm32h7_ll_bus_clock_control(bus_group, bus_periph, false, false);
    }
  spin_unlock_irqrestore(&g_dma_state.lock, flags);

  return OS_RESULT_OK;
}

OS_DMA_PROVIDER(stm32h7_dma, struct stm32h7_dma_route_hw_config,
                dma_reserve, dma_release);

static inline uint32_t dma_ll_periph_size(uint8_t width_bytes)
{
  if (width_bytes == 4u)
    {
      return LL_DMA_PDATAALIGN_WORD;
    }

  return (width_bytes == 2u) ? LL_DMA_PDATAALIGN_HALFWORD :
                               LL_DMA_PDATAALIGN_BYTE;
}

static inline uint32_t dma_ll_mem_size(uint8_t width_bytes)
{
  if (width_bytes == 4u)
    {
      return LL_DMA_MDATAALIGN_WORD;
    }

  return (width_bytes == 2u) ? LL_DMA_MDATAALIGN_HALFWORD :
                               LL_DMA_MDATAALIGN_BYTE;
}

static inline uint32_t bdma_ll_periph_size(uint8_t width_bytes)
{
  if (width_bytes == 4u)
    {
      return LL_BDMA_PDATAALIGN_WORD;
    }

  return (width_bytes == 2u) ? LL_BDMA_PDATAALIGN_HALFWORD :
                               LL_BDMA_PDATAALIGN_BYTE;
}

static inline uint32_t bdma_ll_mem_size(uint8_t width_bytes)
{
  if (width_bytes == 4u)
    {
      return LL_BDMA_MDATAALIGN_WORD;
    }

  return (width_bytes == 2u) ? LL_BDMA_MDATAALIGN_HALFWORD :
                               LL_BDMA_MDATAALIGN_BYTE;
}

static inline bool dma_addrs_aligned(uintptr_t periph_addr,
                                     uintptr_t mem_bus_addr,
                                     uint8_t width_bytes)
{
  uintptr_t mask = (uintptr_t)(width_bytes - 1u);
  return ((periph_addr & mask) == 0u) && ((mem_bus_addr & mask) == 0u);
}

static os_result dma_start_circular_width(const os_dma_token *token,
                                          bool mem_to_periph,
                                          uintptr_t periph_addr,
                                          uintptr_t mem_bus_addr,
                                          uint32_t length,
                                          uint8_t width_bytes,
                                          stm32h7_dma_listener *listener)
{
  stm32h7_dma_channel *ch = resolve_token_channel(token);
  const stm32h7_dma_route_hw_config *hw;
  uint32_t src_addr;
  uint32_t dst_addr;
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
  /* Hardware requires EN == 0 (DMA_SxCR.EN / BDMA_CCRx.EN) before writing
   * address and transfer-length registers; reject if still active or enabled.
   */
  if (!ch->reserved || hw == NULL || ch->active || dma_hw_is_enabled(hw))
    {
      spin_unlock_irqrestore(&g_dma_state.lock, flags);
      return DMA_RESULT(OS_BUSY);
    }

  src_addr = mem_to_periph ? (uint32_t)mem_bus_addr : (uint32_t)periph_addr;
  dst_addr = mem_to_periph ? (uint32_t)periph_addr : (uint32_t)mem_bus_addr;

  disable_all_stream_irqs(&ch->hal, hw->is_bdma);
  clear_all_stream_flags(&ch->hal, hw->is_bdma);

  if (hw->is_bdma)
    {
      BDMA_TypeDef *bdma = (BDMA_TypeDef *)hw->controller_base;
      uint32_t dir = mem_to_periph ? LL_BDMA_DIRECTION_MEMORY_TO_PERIPH :
                                     LL_BDMA_DIRECTION_PERIPH_TO_MEMORY;
      LL_BDMA_SetDataTransferDirection(bdma, hw->stream_number, dir);
      LL_BDMA_SetMode(bdma, hw->stream_number, LL_BDMA_MODE_CIRCULAR);
      LL_BDMA_SetPeriphSize(bdma, hw->stream_number,
                            bdma_ll_periph_size(width_bytes));
      LL_BDMA_SetMemorySize(bdma, hw->stream_number,
                            bdma_ll_mem_size(width_bytes));
      LL_BDMA_SetMemoryIncMode(bdma, hw->stream_number,
                               LL_BDMA_MEMORY_INCREMENT);
      LL_BDMA_ConfigAddresses(bdma, hw->stream_number, src_addr, dst_addr, dir);
      LL_BDMA_SetDataLength(bdma, hw->stream_number, length);
    }
  else
    {
      DMA_TypeDef *dma = (DMA_TypeDef *)hw->controller_base;
      uint32_t dir = mem_to_periph ? LL_DMA_DIRECTION_MEMORY_TO_PERIPH :
                                     LL_DMA_DIRECTION_PERIPH_TO_MEMORY;
      LL_DMA_SetDataTransferDirection(dma, hw->stream_number, dir);
      LL_DMA_SetMode(dma, hw->stream_number, LL_DMA_MODE_CIRCULAR);
      LL_DMA_SetPeriphSize(dma, hw->stream_number,
                           dma_ll_periph_size(width_bytes));
      LL_DMA_SetMemorySize(dma, hw->stream_number,
                           dma_ll_mem_size(width_bytes));
      LL_DMA_SetMemoryIncMode(dma, hw->stream_number,
                              LL_DMA_MEMORY_INCREMENT);
      LL_DMA_ConfigAddresses(dma, hw->stream_number, src_addr, dst_addr, dir);
      LL_DMA_SetDataLength(dma, hw->stream_number, length);
    }

  ch->listener = listener;
  ch->configured_len = length;
  ch->circular = true;
  ch->active = true;

  if (hw->is_bdma)
    {
      __HAL_DMA_ENABLE_IT(&ch->hal, DMA_IT_HT | DMA_IT_TC | DMA_IT_TE);
      LL_BDMA_EnableChannel((BDMA_TypeDef *)hw->controller_base,
                            hw->stream_number);
    }
  else
    {
      __HAL_DMA_ENABLE_IT(&ch->hal, DMA_IT_HT | DMA_IT_TC | DMA_IT_TE | DMA_IT_DME);
      LL_DMA_EnableStream((DMA_TypeDef *)hw->controller_base,
                          hw->stream_number);
    }
  spin_unlock_irqrestore(&g_dma_state.lock, flags);
  return OS_RESULT_OK;
}

os_result stm32h7_dma_start_circular_rx(const os_dma_token *token,
                                        uintptr_t periph_addr,
                                        uintptr_t mem_bus_addr,
                                        uint32_t length,
                                        stm32h7_dma_listener *listener)
{
  return dma_start_circular_width(token, false, periph_addr, mem_bus_addr,
                                  length, 1u, listener);
}

os_result stm32h7_dma_start_circular_rx_u16(const os_dma_token *token,
                                            uintptr_t periph_addr,
                                            uintptr_t mem_bus_addr,
                                            uint32_t count_u16,
                                            stm32h7_dma_listener *listener)
{
  return dma_start_circular_width(token, false, periph_addr, mem_bus_addr,
                                  count_u16, 2u, listener);
}

os_result stm32h7_dma_start_circular_tx_u16(const os_dma_token *token,
                                            uintptr_t periph_addr,
                                            uintptr_t mem_bus_addr,
                                            uint32_t count_u16,
                                            stm32h7_dma_listener *listener)
{
  return dma_start_circular_width(token, true, periph_addr, mem_bus_addr,
                                  count_u16, 2u, listener);
}

os_result stm32h7_dma_start_circular_tx_u32(const os_dma_token *token,
                                            uintptr_t periph_addr,
                                            uintptr_t mem_bus_addr,
                                            uint32_t count_u32,
                                            stm32h7_dma_listener *listener)
{
  return dma_start_circular_width(token, true, periph_addr, mem_bus_addr,
                                  count_u32, 4u, listener);
}

static os_result dma_start_oneshot_width(const os_dma_token *token,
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
  uint32_t src_addr;
  uint32_t dst_addr;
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
  /* Hardware requires EN == 0 (DMA_SxCR.EN / BDMA_CCRx.EN) before writing
   * address and transfer-length registers; reject if still active or enabled.
   */
  if (!ch->reserved || hw == NULL || ch->active || dma_hw_is_enabled(hw))
    {
      spin_unlock_irqrestore(&g_dma_state.lock, flags);
      return DMA_RESULT(OS_BUSY);
    }

  src_addr = mem_to_periph ? (uint32_t)mem_bus_addr : (uint32_t)periph_addr;
  dst_addr = mem_to_periph ? (uint32_t)periph_addr : (uint32_t)mem_bus_addr;

  disable_all_stream_irqs(&ch->hal, hw->is_bdma);
  clear_all_stream_flags(&ch->hal, hw->is_bdma);

  if (hw->is_bdma)
    {
      BDMA_TypeDef *bdma = (BDMA_TypeDef *)hw->controller_base;
      uint32_t dir = mem_to_periph ? LL_BDMA_DIRECTION_MEMORY_TO_PERIPH :
                                     LL_BDMA_DIRECTION_PERIPH_TO_MEMORY;
      LL_BDMA_SetDataTransferDirection(bdma, hw->stream_number, dir);
      LL_BDMA_SetMode(bdma, hw->stream_number, LL_BDMA_MODE_NORMAL);
      LL_BDMA_SetPeriphSize(bdma, hw->stream_number,
                            bdma_ll_periph_size(width_bytes));
      LL_BDMA_SetMemorySize(bdma, hw->stream_number,
                            bdma_ll_mem_size(width_bytes));
      LL_BDMA_SetMemoryIncMode(bdma, hw->stream_number,
                               mem_inc ? LL_BDMA_MEMORY_INCREMENT :
                                         LL_BDMA_MEMORY_NOINCREMENT);
      LL_BDMA_ConfigAddresses(bdma, hw->stream_number, src_addr, dst_addr, dir);
      LL_BDMA_SetDataLength(bdma, hw->stream_number, length);
    }
  else
    {
      DMA_TypeDef *dma = (DMA_TypeDef *)hw->controller_base;
      uint32_t dir = mem_to_periph ? LL_DMA_DIRECTION_MEMORY_TO_PERIPH :
                                     LL_DMA_DIRECTION_PERIPH_TO_MEMORY;
      LL_DMA_SetDataTransferDirection(dma, hw->stream_number, dir);
      LL_DMA_SetMode(dma, hw->stream_number, LL_DMA_MODE_NORMAL);
      LL_DMA_SetPeriphSize(dma, hw->stream_number,
                           dma_ll_periph_size(width_bytes));
      LL_DMA_SetMemorySize(dma, hw->stream_number,
                           dma_ll_mem_size(width_bytes));
      LL_DMA_SetMemoryIncMode(dma, hw->stream_number,
                              mem_inc ? LL_DMA_MEMORY_INCREMENT :
                                        LL_DMA_MEMORY_NOINCREMENT);
      LL_DMA_ConfigAddresses(dma, hw->stream_number, src_addr, dst_addr, dir);
      LL_DMA_SetDataLength(dma, hw->stream_number, length);
    }

  ch->listener = listener;
  ch->configured_len = length;
  ch->circular = false;
  ch->active = true;

  if (hw->is_bdma)
    {
      __HAL_DMA_ENABLE_IT(&ch->hal, DMA_IT_TC | DMA_IT_TE);
      LL_BDMA_EnableChannel((BDMA_TypeDef *)hw->controller_base,
                            hw->stream_number);
    }
  else
    {
      __HAL_DMA_ENABLE_IT(&ch->hal, DMA_IT_TC | DMA_IT_TE | DMA_IT_DME);
      LL_DMA_EnableStream((DMA_TypeDef *)hw->controller_base,
                          hw->stream_number);
    }
  spin_unlock_irqrestore(&g_dma_state.lock, flags);
  return OS_RESULT_OK;
}

os_result stm32h7_dma_start_oneshot(const os_dma_token *token,
                                    bool mem_to_periph,
                                    bool mem_inc,
                                    uintptr_t periph_addr,
                                    uintptr_t mem_bus_addr,
                                    uint32_t length,
                                    stm32h7_dma_listener *listener)
{
  return dma_start_oneshot_width(token, mem_to_periph, mem_inc, periph_addr,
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
  return dma_start_oneshot_width(token, mem_to_periph, mem_inc, periph_addr,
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
  return dma_start_oneshot_width(token, mem_to_periph, mem_inc, periph_addr,
                                 mem_bus_addr, count_u32, 4u, listener);
}

uint32_t stm32h7_dma_stop_sync(const os_dma_token *token, uint32_t total_length)
{
  stm32h7_dma_channel *ch = resolve_token_channel(token);
  const stm32h7_dma_route_hw_config *hw;
  uint32_t budget = 100000u;
  uint32_t rem;
  irqstate_t flags;

  if (ch == NULL)
    {
      return 0u;
    }

  flags = spin_lock_irqsave(&g_dma_state.lock);
  hw = ch->hw;
  if (!ch->reserved || hw == NULL)
    {
      spin_unlock_irqrestore(&g_dma_state.lock, flags);
      return 0u;
    }

  ch->listener = NULL;
  disable_all_stream_irqs(&ch->hal, hw->is_bdma);
  dma_hw_disable(hw);
  spin_unlock_irqrestore(&g_dma_state.lock, flags);

  while (dma_hw_is_enabled(hw) && budget > 0u)
    {
      budget--;
    }

  flags = spin_lock_irqsave(&g_dma_state.lock);
  if (ch->reserved && ch->hw == hw && ch->hal.Instance != NULL)
    {
      rem = dma_hw_get_ndtr(hw);
      clear_all_stream_flags(&ch->hal, hw->is_bdma);
      ch->active = false;
      ch->listener = NULL;
    }
  else
    {
      rem = total_length;
    }
  spin_unlock_irqrestore(&g_dma_state.lock, flags);

  if (total_length == 0u || rem > total_length)
    {
      return 0u;
    }

  return total_length - rem;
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
  if (ch->reserved && hw != NULL)
    {
      ndtr = dma_hw_get_ndtr(hw);
    }
  spin_unlock_irqrestore(&g_dma_state.lock, flags);
  return ndtr;
}
