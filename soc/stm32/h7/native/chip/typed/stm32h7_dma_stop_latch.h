#ifndef __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_DMA_STOP_LATCH_H
#define __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_DMA_STOP_LATCH_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct stm32h7_dma_stop_latch_t
{
  uint8_t  pending_mask;
  bool     notify;
  uint16_t gen;
} stm32h7_dma_stop_latch_t;

static inline void stm32h7_dma_stop_latch_begin(
    stm32h7_dma_stop_latch_t *latch,
    bool notify)
{
  latch->pending_mask = 0u;
  latch->notify       = notify;
  latch->gen          = (uint16_t)(latch->gen + 1u);
}

static inline void stm32h7_dma_stop_latch_suppress(
    stm32h7_dma_stop_latch_t *latch)
{
  latch->notify = false;
}

static inline void stm32h7_dma_stop_latch_arm(
    stm32h7_dma_stop_latch_t *latch,
    uint8_t bit)
{
  latch->pending_mask |= bit;
}

static inline bool stm32h7_dma_stop_latch_is_armed(
    const stm32h7_dma_stop_latch_t *latch)
{
  return latch->pending_mask != 0u;
}

static inline bool stm32h7_dma_stop_latch_complete_bit(
    stm32h7_dma_stop_latch_t *latch,
    uint8_t bit)
{
  if ((latch->pending_mask & bit) == 0u)
    {
      return false;
    }

  latch->pending_mask = (uint8_t)(latch->pending_mask & (uint8_t)(~bit));
  return latch->pending_mask == 0u;
}

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_DMA_STOP_LATCH_H */
