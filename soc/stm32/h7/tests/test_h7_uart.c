#include "h7_test_common.h"

#include <arch/chip/stm32h7_dma.h>
#include <string.h>

static os_result uart_mock_dma_start_circ_rx(const os_dma_token *tok,
                                             uintptr_t periph,
                                             uintptr_t mem,
                                             uint32_t len,
                                             stm32h7_dma_listener *listener)
{
  (void)tok; (void)periph; (void)mem; (void)len; (void)listener;
  return OS_RESULT_OK;
}

static uint32_t uart_mock_dma_get_ndtr(const os_dma_token *tok)
{
  (void)tok;
  return 100u;
}

static uint32_t uart_mock_dma_stop_sync(const os_dma_token *tok, uint32_t total)
{
  (void)tok; (void)total;
  return 0u;
}

#define stm32h7_dma_start_circular_rx uart_mock_dma_start_circ_rx
#define stm32h7_dma_get_ndtr          uart_mock_dma_get_ndtr
#define stm32h7_dma_stop_sync         uart_mock_dma_stop_sync
#include <stm32h7_uart.c>
#undef stm32h7_dma_start_circular_rx
#undef stm32h7_dma_get_ndtr
#undef stm32h7_dma_stop_sync

typedef struct uart_race_ctx
{
  os_uart_backend   *backend;
  volatile bool     *stop_flag;
  volatile uint32_t *bad_idx;
} uart_race_ctx;

static void uart_idx_reader_thread(void *arg)
{
  uart_race_ctx *ctx = (uart_race_ctx *)arg;

  while (!__atomic_load_n(ctx->stop_flag, __ATOMIC_ACQUIRE))
    {
      uint32_t idx = uart_rx_write_index(ctx->backend);
      if (idx >= 256u)
        {
          __atomic_fetch_add(ctx->bad_idx, 1u, __ATOMIC_SEQ_CST);
        }
    }
}

int test_s3_bug5_uart_rx_write_index_vs_stop_race(void)
{
  static stm32h7_uart_port port;
  static USART_TypeDef mock_usart;
  static struct stm32h7_uart_driver_config hw_cfg;
  uart_race_ctx ctx;
  h7_thread reader;
  volatile bool stop_flag = false;
  volatile uint32_t bad_idx = 0u;
  uint32_t i;

  h7_mock_env_reset();
  memset(&port, 0, sizeof(port));
  memset(&mock_usart, 0, sizeof(mock_usart));
  memset(&hw_cfg, 0, sizeof(hw_cfg));

  hw_cfg.instance    = &mock_usart;
  hw_cfg.enable_fifo = true;

  spin_lock_init(&port.lock);
  port.hw_cfg       = &hw_cfg;
  port.hal.Instance = &mock_usart;
  port.configured   = true;
  port.has_rx_dma   = true;

  ctx.backend   = &port.backend;
  ctx.stop_flag = &stop_flag;
  ctx.bad_idx   = &bad_idx;

  TEST_CHECK(h7_thread_start(&reader, uart_idx_reader_thread, &ctx));

  for (i = 0u; i < 3000u; i++)
    {
      os_result rc = uart_rx_start_dma(&port.backend, UINT32_C(0x24000000), 256u);
      TEST_CHECK(rc.code == OS_OK);
      rc = uart_rx_stop(&port.backend);
      TEST_CHECK(rc.code == OS_OK);
    }

  __atomic_store_n(&stop_flag, true, __ATOMIC_RELEASE);
  h7_thread_join(&reader);

  TEST_CHECK(bad_idx == 0u);
  return 0;
}
