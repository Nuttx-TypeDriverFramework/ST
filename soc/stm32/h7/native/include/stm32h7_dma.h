#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_DMA_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_DMA_H

#include <arch/chip/stm32h7_variant.h>
#include <nuttx/typed/provider.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef USE_HAL_DRIVER

typedef struct stm32h7_dma_route_hw_config
{
  uintptr_t controller_base;
  uintptr_t stream_base;
  uint32_t  stream_number;
  uint32_t  master_id;
  uint32_t  request;
  uint32_t  priority;
  IRQn_Type irqn;
  uint8_t   irq_priority;
  bool      is_bdma;
} stm32h7_dma_route_hw_config;

OS_DMA_PROVIDER_DECLARE(stm32h7_dma, struct stm32h7_dma_route_hw_config);

typedef enum stm32h7_dma_ev_flags
{
  STM32H7_DMA_EV_HT    = 1u << 0,
  STM32H7_DMA_EV_TC    = 1u << 1,
  STM32H7_DMA_EV_ERROR = 1u << 2
} stm32h7_dma_ev_flags;

typedef struct stm32h7_dma_listener
{
  void (*on_dma_event)(struct stm32h7_dma_listener *self, uint32_t events);
} stm32h7_dma_listener;

os_result stm32h7_dma_start_circular_rx(const os_dma_token *token,
                                        uintptr_t periph_addr,
                                        uintptr_t mem_bus_addr,
                                        uint32_t length,
                                        stm32h7_dma_listener *listener);

os_result stm32h7_dma_start_circular_rx_u16(const os_dma_token *token,
                                            uintptr_t periph_addr,
                                            uintptr_t mem_bus_addr,
                                            uint32_t count_u16,
                                            stm32h7_dma_listener *listener);

os_result stm32h7_dma_start_circular_tx_u16(const os_dma_token *token,
                                            uintptr_t periph_addr,
                                            uintptr_t mem_bus_addr,
                                            uint32_t count_u16,
                                            stm32h7_dma_listener *listener);

os_result stm32h7_dma_start_circular_tx_u32(const os_dma_token *token,
                                            uintptr_t periph_addr,
                                            uintptr_t mem_bus_addr,
                                            uint32_t count_u32,
                                            stm32h7_dma_listener *listener);

os_result stm32h7_dma_start_oneshot(const os_dma_token *token,
                                    bool mem_to_periph,
                                    bool mem_inc,
                                    uintptr_t periph_addr,
                                    uintptr_t mem_bus_addr,
                                    uint32_t length,
                                    stm32h7_dma_listener *listener);

os_result stm32h7_dma_start_oneshot_u16(const os_dma_token *token,
                                        bool mem_to_periph,
                                        bool mem_inc,
                                        uintptr_t periph_addr,
                                        uintptr_t mem_bus_addr,
                                        uint32_t count_u16,
                                        stm32h7_dma_listener *listener);

os_result stm32h7_dma_start_oneshot_u32(const os_dma_token *token,
                                        bool mem_to_periph,
                                        bool mem_inc,
                                        uintptr_t periph_addr,
                                        uintptr_t mem_bus_addr,
                                        uint32_t count_u32,
                                        stm32h7_dma_listener *listener);

uint32_t stm32h7_dma_stop_sync(const os_dma_token *token,
                               uint32_t total_length);

uint32_t stm32h7_dma_get_ndtr(const os_dma_token *token);

bool stm32h7_dma_is_drain_pending(const os_dma_token *token);

bool stm32h7_dma_is_faulted(const os_dma_token *token);

bool stm32h7_dma_is_event_stale(const os_dma_token *token);

static inline os_status_code stm32h7_dma_pair_status(const os_dma_token *rx,
                                                     const os_dma_token *tx)
{
  if ((rx != NULL && stm32h7_dma_is_drain_pending(rx)) ||
      (tx != NULL && stm32h7_dma_is_drain_pending(tx)))
    {
      return OS_BUSY;
    }

  if ((rx != NULL && stm32h7_dma_is_faulted(rx)) ||
      (tx != NULL && stm32h7_dma_is_faulted(tx)))
    {
      return OS_IO_ERROR;
    }

  return OS_OK;
}

#endif /* USE_HAL_DRIVER */

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_DMA_H */
