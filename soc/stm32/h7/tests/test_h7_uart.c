#define H7_MOCK_CUSTOM_LL_USART 1

#include "h7_test_common.h"

#include <arch/chip/stm32h7_dma.h>
#include <arch/chip/stm32h7_irq.h>
#include <nuttx/typed/backend/uart.h>
#include <stm32h7xx_ll_usart.h>
#include <string.h>

static USART_TypeDef g_mock_usart1;
static USART_TypeDef g_mock_lpuart1;

#define USART1       (&g_mock_usart1)
#define LPUART1      (&g_mock_lpuart1)
#define USART1_IRQn  ((IRQn_Type)37)
#define LPUART1_IRQn ((IRQn_Type)149)

#define IS_UART_INSTANCE(inst) ((inst) == USART1)

/* Configurable mock LL_USART hooks */
static uint32_t g_uart_rx_avail;
static uint32_t g_uart_txe_ready_budget;
static bool     g_uart_txe_use_budget;
static bool     g_uart_tc_ready = true;
static uint32_t g_uart_rx_push_calls;
static uint32_t g_uart_rx_push_bytes;
static uint32_t g_uart_rx_event_calls;
static uint32_t g_uart_rx_event_last_flags;
static uint32_t g_uart_tx_done_calls;
static uint32_t g_uart_tx_error_calls;
static uint32_t g_uart_tx_error_last_sent;
static uint32_t g_uart_tx_bytes_written;
static uint32_t g_uart_last_init_presc;
static bool     g_uart_dma_rx_drain_pending;
static bool     g_uart_dma_tx_drain_pending;
static bool     g_uart_dma_rx_faulted;
static bool     g_uart_dma_tx_faulted;
static bool     g_uart_dma_event_stale;
static uint32_t g_uart_dma_ndtr = 100u;
static uint32_t g_uart_dma_stop_calls;

static inline uint32_t LL_USART_IsActiveFlag_TEACK(const USART_TypeDef *u)
{
  (void)u;
  return 1u;
}
static inline uint32_t LL_USART_IsActiveFlag_REACK(const USART_TypeDef *u)
{
  (void)u;
  return 1u;
}
static inline uint32_t LL_USART_IsActiveFlag_RXNE_RXFNE(const USART_TypeDef *u)
{
  (void)u;
  return g_uart_rx_avail > 0u ? 1u : 0u;
}
static inline uint32_t LL_USART_IsActiveFlag_TXE_TXFNF(const USART_TypeDef *u)
{
  (void)u;
  if (!g_uart_txe_use_budget)
    {
      return 1u;
    }
  return g_uart_txe_ready_budget > 0u ? 1u : 0u;
}
static inline uint32_t LL_USART_IsActiveFlag_BUSY(const USART_TypeDef *u)
{
  (void)u;
  return 0u;
}
static inline uint32_t LL_USART_IsActiveFlag_IDLE(const USART_TypeDef *u)
{
  (void)u;
  return 0u;
}
static inline uint32_t LL_USART_IsActiveFlag_TC(const USART_TypeDef *u)
{
  (void)u;
  return g_uart_tc_ready ? 1u : 0u;
}
static inline void LL_USART_ClearFlag_IDLE(USART_TypeDef *u) { (void)u; }
static inline void LL_USART_ClearFlag_TC(USART_TypeDef *u) { (void)u; }
static inline uint8_t LL_USART_ReceiveData8(USART_TypeDef *u)
{
  if (g_uart_rx_avail > 0u)
    {
      g_uart_rx_avail--;
    }
  return (uint8_t)u->RDR;
}
static inline void LL_USART_TransmitData8(USART_TypeDef *u, uint8_t b)
{
  u->TDR = b;
  g_uart_tx_bytes_written++;
  if (g_uart_txe_use_budget && g_uart_txe_ready_budget > 0u)
    {
      g_uart_txe_ready_budget--;
    }
}
static inline void LL_USART_EnableDMAReq_RX(USART_TypeDef *u) { u->CR3 |= 1u; }
static inline void LL_USART_DisableDMAReq_RX(USART_TypeDef *u) { u->CR3 &= ~1u; }
static inline void LL_USART_EnableDMAReq_TX(USART_TypeDef *u) { u->CR3 |= 2u; }
static inline void LL_USART_DisableDMAReq_TX(USART_TypeDef *u) { u->CR3 &= ~2u; }
static inline uintptr_t LL_USART_DMA_GetRegAddr(const USART_TypeDef *u, uint32_t dir)
{
  return (dir == LL_USART_DMA_REG_DATA_RECEIVE) ? (uintptr_t)&u->RDR
                                                : (uintptr_t)&u->TDR;
}

static HAL_StatusTypeDef uart_mock_hal_init(UART_HandleTypeDef *h)
{
  if (h != NULL)
    {
      g_uart_last_init_presc = h->Init.ClockPrescaler;
    }
  return HAL_OK;
}

static void uart_mock_rx_push(os_uart_port *p, const uint8_t *b,
                              uint32_t n, uint32_t f)
{
  (void)p; (void)b; (void)f;
  g_uart_rx_push_calls++;
  g_uart_rx_push_bytes += n;
}

static void uart_mock_rx_event(os_uart_port *p, uint32_t f)
{
  (void)p;
  g_uart_rx_event_calls++;
  g_uart_rx_event_last_flags = f;
}

static void uart_mock_tx_done(os_uart_port *p)
{
  (void)p;
  g_uart_tx_done_calls++;
}

static void uart_mock_tx_error(os_uart_port *p, uint32_t sent_bytes)
{
  (void)p;
  g_uart_tx_error_calls++;
  g_uart_tx_error_last_sent = sent_bytes;
}

static os_result uart_mock_dma_start_circ_rx(const os_dma_token *tok,
                                             uintptr_t periph,
                                             uintptr_t mem,
                                             uint32_t len,
                                             stm32h7_dma_listener *listener)
{
  (void)tok; (void)periph; (void)mem; (void)len; (void)listener;
  return OS_RESULT_OK;
}

static os_result uart_mock_dma_start_oneshot(const os_dma_token *tok,
                                             bool mem_to_periph,
                                             bool mem_inc,
                                             uintptr_t periph,
                                             uintptr_t mem,
                                             uint32_t len,
                                             stm32h7_dma_listener *listener)
{
  (void)tok; (void)mem_to_periph; (void)mem_inc;
  (void)periph; (void)mem; (void)len; (void)listener;
  return OS_RESULT_OK;
}

static uint32_t uart_mock_dma_get_ndtr(const os_dma_token *tok)
{
  (void)tok;
  return g_uart_dma_ndtr;
}

static uint32_t uart_mock_dma_stop_sync(const os_dma_token *tok, uint32_t total)
{
  (void)tok; (void)total;
  g_uart_dma_stop_calls++;
  return 0u;
}

static bool uart_mock_dma_is_drain_pending(const os_dma_token *tok)
{
  if (tok == NULL || tok->provider == NULL)
    {
      return false;
    }
  return (tok->slot == 1u) ? g_uart_dma_rx_drain_pending
                           : g_uart_dma_tx_drain_pending;
}

static bool uart_mock_dma_is_faulted(const os_dma_token *tok)
{
  if (tok == NULL || tok->provider == NULL)
    {
      return false;
    }
  return (tok->slot == 1u) ? g_uart_dma_rx_faulted
                           : g_uart_dma_tx_faulted;
}

static bool uart_mock_dma_is_event_stale(const os_dma_token *tok)
{
  (void)tok;
  return g_uart_dma_event_stale;
}

static os_status_code uart_mock_dma_pair_status(const os_dma_token *rx,
                                                const os_dma_token *tx)
{
  if (uart_mock_dma_is_drain_pending(rx) || uart_mock_dma_is_drain_pending(tx))
    {
      return OS_BUSY;
    }
  if (uart_mock_dma_is_faulted(rx) || uart_mock_dma_is_faulted(tx))
    {
      return OS_IO_ERROR;
    }
  return OS_OK;
}

#define HAL_UART_Init                 uart_mock_hal_init
#define os_uart_backend_rx_push       uart_mock_rx_push
#define os_uart_backend_rx_event      uart_mock_rx_event
#define os_uart_backend_tx_done       uart_mock_tx_done
#define os_uart_backend_tx_error      uart_mock_tx_error
#define stm32h7_dma_start_circular_rx uart_mock_dma_start_circ_rx
#define stm32h7_dma_start_oneshot     uart_mock_dma_start_oneshot
#define stm32h7_dma_get_ndtr          uart_mock_dma_get_ndtr
#define stm32h7_dma_stop_sync         uart_mock_dma_stop_sync
#define stm32h7_dma_is_drain_pending  uart_mock_dma_is_drain_pending
#define stm32h7_dma_is_faulted        uart_mock_dma_is_faulted
#define stm32h7_dma_is_event_stale    uart_mock_dma_is_event_stale
#define stm32h7_dma_pair_status       uart_mock_dma_pair_status
#include <stm32h7_uart.c>
#undef stm32h7_dma_pair_status
#undef stm32h7_dma_is_event_stale
#undef stm32h7_dma_is_faulted
#undef stm32h7_dma_is_drain_pending
#undef stm32h7_dma_start_circular_rx
#undef stm32h7_dma_start_oneshot
#undef stm32h7_dma_get_ndtr
#undef stm32h7_dma_stop_sync
#undef os_uart_backend_tx_error
#undef os_uart_backend_tx_done
#undef os_uart_backend_rx_event
#undef os_uart_backend_rx_push
#undef HAL_UART_Init

static void uart_test_reset(void)
{
  h7_mock_env_reset();
  memset(&g_mock_usart1, 0, sizeof(g_mock_usart1));
  memset(&g_mock_lpuart1, 0, sizeof(g_mock_lpuart1));
  g_mock_lpuart1.is_lpuart     = true;
  g_uart_rx_avail              = 0u;
  g_uart_txe_ready_budget      = 0u;
  g_uart_txe_use_budget        = false;
  g_uart_tc_ready              = true;
  g_uart_rx_push_calls         = 0u;
  g_uart_rx_push_bytes         = 0u;
  g_uart_rx_event_calls        = 0u;
  g_uart_rx_event_last_flags   = 0u;
  g_uart_tx_done_calls         = 0u;
  g_uart_tx_error_calls        = 0u;
  g_uart_tx_error_last_sent    = 0u;
  g_uart_tx_bytes_written      = 0u;
  g_uart_last_init_presc       = 0xFFu;
  g_uart_dma_rx_drain_pending  = false;
  g_uart_dma_tx_drain_pending  = false;
  g_uart_dma_rx_faulted        = false;
  g_uart_dma_tx_faulted        = false;
  g_uart_dma_event_stale       = false;
  g_uart_dma_ndtr              = 100u;
  g_uart_dma_stop_calls        = 0u;
}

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
  static struct stm32h7_uart_driver_config hw_cfg;
  uart_race_ctx ctx;
  h7_thread reader;
  volatile bool stop_flag = false;
  volatile uint32_t bad_idx = 0u;
  uint32_t i;

  uart_test_reset();
  memset(&port, 0, sizeof(port));
  memset(&hw_cfg, 0, sizeof(hw_cfg));

  hw_cfg.instance    = USART1;
  hw_cfg.enable_fifo = true;

  spin_lock_init(&port.lock);
  port.hw_cfg       = &hw_cfg;
  port.hal.Instance = USART1;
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

static int uart_rejects_bogus_instance(void)
{
  static stm32h7_uart_priv_storage priv;
  static USART_TypeDef bogus;
  static os_uart_family_config_t fam;
  struct stm32h7_uart_driver_config hw_cfg;
  os_device_desc dev;
  os_result rc;

  uart_test_reset();
  memset(&priv, 0, sizeof(priv));
  memset(&bogus, 0, sizeof(bogus));
  memset(&fam, 0, sizeof(fam));
  memset(&dev, 0, sizeof(dev));

  fam.dma.tx_mode = OS_TRANSPORT_POLL;
  fam.dma.rx_mode = OS_TRANSPORT_POLL;
  fam.rx_mode     = OS_UART_RX_RAW;

  dev.family        = OS_FAMILY_UART;
  dev.family_config = (uint8_t *)&fam;
  dev.drv_priv      = (uintptr_t)&priv;

  /* UART-P1-1: bogus register base rejected before touching CR1/IRQ */
  bogus.CR1          = UINT32_C(0xDEADBEEF);
  hw_cfg.instance    = &bogus;
  hw_cfg.enable_fifo = true;
  rc = stm32h7_uart_probe(&dev, &hw_cfg);
  TEST_CHECK(rc.code == OS_INVALID_ARGUMENT);
  TEST_CHECK(bogus.CR1 == UINT32_C(0xDEADBEEF));

  /* Valid USART1 in Poll mode succeeds without OS_RESOURCE_IRQ */
  hw_cfg.instance = USART1;
  rc = stm32h7_uart_probe(&dev, &hw_cfg);
  TEST_CHECK(rc.code == OS_OK);

  /* Poll mode with spurious OS_RESOURCE_IRQ rejected with OS_CONFIG_CONFLICT */
  {
    struct stm32h7_irq_config extra_irq = { .irqn = USART1_IRQn, .priority = 8u };
    os_resource poll_res[1] =
    {
      {
        .kind        = OS_RESOURCE_IRQ,
        .config      = (const uint8_t *)&extra_irq,
        .config_size = sizeof(extra_irq)
      }
    };
    dev.resources      = poll_res;
    dev.resource_count = 1u;
    rc = stm32h7_uart_probe(&dev, &hw_cfg);
    TEST_CHECK(rc.code == OS_CONFIG_CONFLICT);
    dev.resources      = NULL;
    dev.resource_count = 0u;
  }

  /* IRQ mode with wrong IRQn rejected via stm32h7_probe_check_irq */
  {
    struct stm32h7_irq_config bad_irq = { .irqn = LPUART1_IRQn, .priority = 8u };
    os_resource res_list[1] =
    {
      {
        .kind        = OS_RESOURCE_IRQ,
        .config      = (const uint8_t *)&bad_irq,
        .config_size = sizeof(bad_irq)
      }
    };
    fam.dma.tx_mode    = OS_TRANSPORT_IRQ;
    dev.resources      = res_list;
    dev.resource_count = 1u;
    rc = stm32h7_uart_probe(&dev, &hw_cfg);
    TEST_CHECK(rc.code == OS_CONFIG_CONFLICT);
  }

  return 0;
}

static int uart_isr_rx_loop_bounded(void)
{
  static stm32h7_uart_port port;
  static struct stm32h7_uart_driver_config hw_cfg;

  uart_test_reset();
  memset(&port, 0, sizeof(port));
  hw_cfg.instance    = USART1;
  hw_cfg.enable_fifo = true;

  spin_lock_init(&port.lock);
  port.hw_cfg        = &hw_cfg;
  port.hal.Instance  = USART1;
  port.backend.owner = (os_uart_port *)(uintptr_t)0x1u;
  port.data_bits     = 8u;
  port.configured    = true;
  port.rx_state      = UART_RX_IRQ;

  /* 500 bytes continuously ready -> single ISR caps at 4 * 32 = 128 B */
  g_uart_rx_avail = 500u;
  USART1->RDR     = 0x5Au;
  on_uart_irq(&port.irq_listener);

  TEST_CHECK(g_uart_rx_push_calls == STM32H7_RX_IRQ_MAX_BATCHES);
  TEST_CHECK(g_uart_rx_push_bytes ==
             STM32H7_RX_IRQ_MAX_BATCHES * STM32H7_RX_IRQ_BATCH);
  TEST_CHECK(g_uart_rx_avail == 500u - 128u);
  return 0;
}

static int uart_tx_poll_sent_accounting(void)
{
  static stm32h7_uart_port port;
  static struct stm32h7_uart_driver_config hw_cfg;
  const uint8_t payload[6] = { 1u, 2u, 3u, 4u, 5u, 6u };
  volatile bool abort_flag = false;
  uint32_t sent = 99u;
  os_result rc;

  uart_test_reset();
  memset(&port, 0, sizeof(port));
  spin_lock_init(&port.lock);
  hw_cfg.instance    = USART1;
  hw_cfg.enable_fifo = true;
  port.hw_cfg        = &hw_cfg;
  port.hal.Instance  = USART1;
  port.configured    = true;

  /* Case 1: 3 bytes accepted into TX FIFO before immediate timeout */
  g_uart_txe_use_budget   = true;
  g_uart_txe_ready_budget = 3u;
  g_uart_tc_ready         = false;
  rc = uart_tx_poll(&port.backend, payload, 6u, OS_DEADLINE_IMMEDIATE,
                    &abort_flag, &sent);
  TEST_CHECK(rc.code == OS_TIMEOUT);
  TEST_CHECK(sent == 3u);
  TEST_CHECK(g_uart_tx_bytes_written == 3u);

  /* Case 2: all 6 bytes written, cancelled while waiting for TC */
  g_uart_txe_use_budget   = false;
  g_uart_tx_bytes_written = 0u;
  g_uart_tc_ready         = false;
  abort_flag              = true;
  rc = uart_tx_poll(&port.backend, payload, 6u, OS_DEADLINE_INFINITE,
                    &abort_flag, &sent);
  TEST_CHECK(rc.code == OS_CANCELLED);
  TEST_CHECK(sent == 6u);
  TEST_CHECK(g_uart_tx_bytes_written == 6u);
  return 0;
}

static int uart_usart_low_baud_presc_and_dma_state(void)
{
  static stm32h7_uart_port port;
  static struct stm32h7_uart_driver_config hw_cfg;
  static os_uart_family_config_t fam;
  os_device_desc dev;
  os_uart_line req;
  os_uart_line actual;
  const uint8_t b = 0xAAu;
  os_result rc;

  uart_test_reset();
  memset(&port, 0, sizeof(port));
  memset(&fam, 0, sizeof(fam));
  memset(&dev, 0, sizeof(dev));

  g_h7_mock.clk_rate_hz = UINT64_C(120000000);
  hw_cfg.instance       = USART1;
  hw_cfg.enable_fifo    = true;
  dev.family            = OS_FAMILY_UART;
  dev.family_config     = (uint8_t *)&fam;

  spin_lock_init(&port.lock);
  port.dev           = &dev;
  port.hw_cfg        = &hw_cfg;
  port.hal.Instance  = USART1;
  port.backend.owner = (os_uart_port *)(uintptr_t)0x1u;
  port.has_tx_dma    = true;

  /* UART-P2-3: 300 bps @ 120 MHz fails without PRESC (120M/300=400000 > 65535);
   * with shared stm32h7_uart_baud.h it selects PRESC DIV8 (code 4: 15M/300=50000).
   */
  req.baudrate       = 300u;
  req.data_bits      = 8u;
  req.parity         = OS_UART_PARITY_NONE;
  req.stop_half_bits = 2u;
  memset(&actual, 0, sizeof(actual));

  rc = uart_configure(&port.backend, &req, &actual);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_uart_last_init_presc == UART_PRESCALER_DIV8);
  TEST_CHECK(actual.baudrate == 300u);

  /* UART-P3-1 / P3-4: normal TX DMA completion clears state to UART_TX_IDLE */
  rc = uart_tx_dma(&port.backend, UINT32_C(0x24000000), 16u, true);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(port.tx_state == UART_TX_DMA_LAST);
  USART1->ISR = UART_FLAG_TC;

  /* R1-UART-P3-1: non-terminal DMA events (0 / HT) leave TX DMA active */
  on_tx_dma_event(&port.tx_dma_listener, 0u);
  on_tx_dma_event(&port.tx_dma_listener, STM32H7_DMA_EV_HT);
  TEST_CHECK(port.tx_state == UART_TX_DMA_LAST);
  TEST_CHECK(g_uart_tx_done_calls == 0u);

  on_tx_dma_event(&port.tx_dma_listener, STM32H7_DMA_EV_TC);
  TEST_CHECK(port.tx_state == UART_TX_IDLE);
  TEST_CHECK(g_uart_tx_done_calls == 1u);

  rc = uart_tx_irq(&port.backend, &b, 1u);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(port.tx_state == UART_TX_IRQ);
  return 0;
}

static int uart_v3_stopping_freeze_and_shutdown_regressions(void)
{
  static stm32h7_uart_port port;
  static struct stm32h7_uart_driver_config hw_cfg;
  os_device_desc dev;
  uint8_t dummy_prov = 1u;
  os_result rc;

  uart_test_reset();
  memset(&port, 0, sizeof(port));
  memset(&hw_cfg, 0, sizeof(hw_cfg));
  memset(&dev, 0, sizeof(dev));

  hw_cfg.instance    = USART1;
  hw_cfg.enable_fifo = true;
  spin_lock_init(&port.lock);
  port.dev                    = &dev;
  port.hw_cfg                 = &hw_cfg;
  port.hal.Instance           = USART1;
  port.backend.owner          = (os_uart_port *)(uintptr_t)0x1u;
  port.configured             = true;
  port.has_rx_dma             = true;
  port.has_tx_dma             = true;
  port.rx_dma_tok.provider    = (const os_provider *)(void *)&dummy_prov;
  port.rx_dma_tok.slot        = 1u;
  port.tx_dma_tok.provider    = (const os_provider *)(void *)&dummy_prov;
  port.tx_dma_tok.slot        = 2u;

  /* 1) Circular RX DMA ERROR freezes RX ring index & clears DMAR */
  port.rx_state      = UART_RX_DMA;
  port.rx_ring_bytes = 256u;
  USART1->CR3        = 1u;
  g_uart_dma_ndtr    = 200u; /* write index = 256 - 200 = 56 */
  on_rx_dma_event(&port.rx_dma_listener, STM32H7_DMA_EV_ERROR);
  TEST_CHECK(port.rx_state == UART_RX_DMA_FROZEN);
  TEST_CHECK((USART1->CR3 & 1u) == 0u);
  TEST_CHECK(uart_rx_write_index(&port.backend) == 56u);
  TEST_CHECK(g_uart_rx_event_calls == 1u);
  TEST_CHECK(g_uart_rx_event_last_flags == (OS_UART_RX_ERROR | OS_UART_RX_DROPPED));

  /* 2) uart_rx_stop() keeps UART_RX_DMA_FROZEN while drain stays pending, clears when ready */
  g_uart_dma_rx_drain_pending = true;
  rc = uart_rx_stop(&port.backend);
  TEST_CHECK(rc.code == OS_BUSY);
  TEST_CHECK(port.rx_state == UART_RX_DMA_FROZEN);
  TEST_CHECK(uart_rx_write_index(&port.backend) == 56u);

  g_uart_dma_rx_drain_pending = false;
  rc = uart_rx_stop(&port.backend);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(port.rx_state == UART_RX_IDLE);
  TEST_CHECK(port.rx_ring_bytes == 0u);

  /* 3) TX DMA ERROR with drain pending latches UART_TX_STOPPING, deferred callback emits tx_error */
  port.tx_state = UART_TX_DMA_LAST;
  port.tx_len   = 64u;
  g_uart_dma_ndtr = 24u;
  g_uart_dma_tx_drain_pending = true;
  on_tx_dma_event(&port.tx_dma_listener, STM32H7_DMA_EV_ERROR);
  TEST_CHECK(port.tx_state == UART_TX_STOPPING);
  TEST_CHECK(stm32h7_dma_stop_latch_is_armed(&port.tx_stop_latch));
  TEST_CHECK(g_uart_tx_error_calls == 0u);

  /* Shutdown while draining returns OS_BUSY without destroying cached tokens */
  rc = uart_shutdown(&port.backend);
  TEST_CHECK(rc.code == OS_BUSY);
  TEST_CHECK(port.tx_state == UART_TX_STOPPING);
  TEST_CHECK(port.tx_dma_tok.provider != NULL);
  TEST_CHECK(port.configured);

  /* Stale event is ignored */
  g_uart_dma_event_stale = true;
  on_tx_dma_event(&port.tx_dma_listener, STM32H7_DMA_EV_ERROR);
  TEST_CHECK(port.tx_state == UART_TX_STOPPING);
  g_uart_dma_event_stale = false;

  /* Deferred callback clears latch, transitions to IDLE, and emits tx_error (suppressed by shutdown) */
  g_uart_dma_tx_drain_pending = false;
  on_tx_dma_event(&port.tx_dma_listener, STM32H7_DMA_EV_ERROR);
  TEST_CHECK(port.tx_state == UART_TX_IDLE);
  TEST_CHECK(g_uart_tx_error_calls == 0u); /* suppressed by prior shutdown() */

  /* Repeat TX DMA ERROR without suppression -> deferred event emits tx_error(40) */
  port.tx_state = UART_TX_DMA_LAST;
  port.tx_len   = 64u;
  g_uart_dma_ndtr = 24u;
  g_uart_dma_tx_drain_pending = true;
  on_tx_dma_event(&port.tx_dma_listener, STM32H7_DMA_EV_ERROR);
  TEST_CHECK(port.tx_state == UART_TX_STOPPING);
  g_uart_dma_tx_drain_pending = false;
  on_tx_dma_event(&port.tx_dma_listener, STM32H7_DMA_EV_ERROR);
  TEST_CHECK(port.tx_state == UART_TX_IDLE);
  TEST_CHECK(g_uart_tx_error_calls == 1u);
  TEST_CHECK(g_uart_tx_error_last_sent == 40u);

  /* Clean shutdown returns OS_OK and zeroes cached DMA tokens */
  rc = uart_shutdown(&port.backend);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(port.rx_dma_tok.provider == NULL);
  TEST_CHECK(port.tx_dma_tok.provider == NULL);
  return 0;
}

int test_w3_uart_regressions(void)
{
  TEST_CHECK(uart_rejects_bogus_instance() == 0);
  TEST_CHECK(uart_isr_rx_loop_bounded() == 0);
  TEST_CHECK(uart_tx_poll_sent_accounting() == 0);
  TEST_CHECK(uart_usart_low_baud_presc_and_dma_state() == 0);
  TEST_CHECK(uart_v3_stopping_freeze_and_shutdown_regressions() == 0);
  return 0;
}
