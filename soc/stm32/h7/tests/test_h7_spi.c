#include "h7_test_common.h"

#include <arch/chip/stm32h7_dma.h>
#include <arch/chip/stm32h7_irq.h>
#include <stm32h7xx_ll_spi.h>
#include <string.h>

static SPI_TypeDef g_mock_spi1;
static SPI_TypeDef g_mock_spi6;

#define SPI1      (&g_mock_spi1)
#define SPI6      (&g_mock_spi6)
#define SPI1_IRQn ((IRQn_Type)35)
#define SPI6_IRQn ((IRQn_Type)86)
#define IS_SPI_ALL_INSTANCE(inst) ((inst) == SPI1 || (inst) == SPI6)

/* Wave 3 mock hooks for CSUSP, MODF, and HAL_SPI_Init fault injection */
static uint32_t          g_spi_cstart_polls;
static uint32_t          g_spi_csusp_calls;
static uint32_t          g_spi_susp_clear_calls;
static uint32_t          g_spi_disable_calls;
static bool              g_spi_csusp_before_disable_ok;
static bool              g_spi_modf_active;
static HAL_StatusTypeDef g_spi_init_rc = HAL_OK;
static bool              g_spi_dma_rx_drain_pending;
static bool              g_spi_dma_tx_drain_pending;
static bool              g_spi_dma_rx_faulted;
static bool              g_spi_dma_tx_faulted;
static bool              g_spi_dma_event_stale;
static uint32_t          g_spi_dma_stop_calls;

static uint32_t spi_mock_core_clock_hz(void)
{
  return UINT32_C(480000000);
}

static uint32_t spi_mock_dma_stop_sync(const os_dma_token *tok, uint32_t total)
{
  (void)tok;
  (void)total;
  g_spi_dma_stop_calls++;
  return 0u;
}

static bool spi_mock_dma_is_drain_pending(const os_dma_token *tok)
{
  if (tok == NULL || tok->provider == NULL)
    {
      return false;
    }
  return (tok->slot == 1u) ? g_spi_dma_rx_drain_pending
                           : g_spi_dma_tx_drain_pending;
}

static bool spi_mock_dma_is_faulted(const os_dma_token *tok)
{
  if (tok == NULL || tok->provider == NULL)
    {
      return false;
    }
  return (tok->slot == 1u) ? g_spi_dma_rx_faulted
                           : g_spi_dma_tx_faulted;
}

static bool spi_mock_dma_is_event_stale(const os_dma_token *tok)
{
  (void)tok;
  return g_spi_dma_event_stale;
}

static os_status_code spi_mock_dma_pair_status(const os_dma_token *rx,
                                               const os_dma_token *tx)
{
  if (spi_mock_dma_is_drain_pending(rx) || spi_mock_dma_is_drain_pending(tx))
    {
      return OS_BUSY;
    }
  if (spi_mock_dma_is_faulted(rx) || spi_mock_dma_is_faulted(tx))
    {
      return OS_IO_ERROR;
    }
  return OS_OK;
}

static uint32_t spi_mock_is_active_master(const SPI_TypeDef *spix)
{
  (void)spix;
  if (g_spi_cstart_polls > 0u)
    {
      if (g_spi_csusp_calls > 0u)
        {
          g_spi_cstart_polls--;
        }
      return 1u;
    }
  return 0u;
}

static void spi_mock_suspend_master(SPI_TypeDef *spix)
{
  (void)spix;
  g_spi_csusp_calls++;
}

static void spi_mock_clear_susp(SPI_TypeDef *spix)
{
  (void)spix;
  g_spi_susp_clear_calls++;
}

static void spi_mock_disable_wrap(SPI_TypeDef *spix)
{
  g_spi_disable_calls++;
  if (g_spi_csusp_calls > 0u && g_spi_susp_clear_calls > 0u &&
      g_spi_cstart_polls == 0u)
    {
      g_spi_csusp_before_disable_ok = true;
    }
  LL_SPI_Disable(spix);
}

static uint32_t spi_mock_is_modf(const SPI_TypeDef *spix)
{
  (void)spix;
  return g_spi_modf_active ? 1u : 0u;
}

static HAL_StatusTypeDef spi_mock_hal_init(SPI_HandleTypeDef *hspi)
{
  (void)hspi;
  return g_spi_init_rc;
}

#define stm32h7_variant_core_clock_hz spi_mock_core_clock_hz
#define stm32h7_dma_stop_sync         spi_mock_dma_stop_sync
#define stm32h7_dma_is_drain_pending  spi_mock_dma_is_drain_pending
#define stm32h7_dma_is_faulted        spi_mock_dma_is_faulted
#define stm32h7_dma_is_event_stale    spi_mock_dma_is_event_stale
#define stm32h7_dma_pair_status       spi_mock_dma_pair_status
#define LL_SPI_IsActiveMasterTransfer spi_mock_is_active_master
#define LL_SPI_SuspendMasterTransfer  spi_mock_suspend_master
#define LL_SPI_ClearFlag_SUSP         spi_mock_clear_susp
#define LL_SPI_Disable                spi_mock_disable_wrap
#define LL_SPI_IsActiveFlag_MODF      spi_mock_is_modf
#define HAL_SPI_Init                  spi_mock_hal_init
#include <stm32h7_spi.c>
#undef HAL_SPI_Init
#undef LL_SPI_IsActiveFlag_MODF
#undef LL_SPI_Disable
#undef LL_SPI_ClearFlag_SUSP
#undef LL_SPI_SuspendMasterTransfer
#undef LL_SPI_IsActiveMasterTransfer
#undef stm32h7_dma_pair_status
#undef stm32h7_dma_is_event_stale
#undef stm32h7_dma_is_faulted
#undef stm32h7_dma_is_drain_pending
#undef stm32h7_dma_stop_sync
#undef stm32h7_variant_core_clock_hz

static void spi_w3_hooks_reset(void)
{
  g_spi_cstart_polls            = 0u;
  g_spi_csusp_calls             = 0u;
  g_spi_susp_clear_calls        = 0u;
  g_spi_disable_calls           = 0u;
  g_spi_csusp_before_disable_ok = false;
  g_spi_modf_active             = false;
  g_spi_init_rc                 = HAL_OK;
  g_spi_dma_rx_drain_pending    = false;
  g_spi_dma_tx_drain_pending    = false;
  g_spi_dma_rx_faulted          = false;
  g_spi_dma_tx_faulted          = false;
  g_spi_dma_event_stale         = false;
  g_spi_dma_stop_calls          = 0u;
  memset(&g_mock_spi1, 0, sizeof(g_mock_spi1));
  memset(&g_mock_spi6, 0, sizeof(g_mock_spi6));
}

/* Realistic STM32H7 SPI1 16-byte TX/RX FIFO simulator:
 * TXP remains 1 whenever tx_fifo_count < 16 (even when SW lead == 8)!
 */
typedef struct spi1_16b_fifo_sim
{
  uint8_t  tx_fifo[16];
  uint32_t tx_head;
  uint32_t tx_tail;
  uint32_t tx_count;

  uint8_t  rx_fifo[16];
  uint32_t rx_head;
  uint32_t rx_tail;
  uint32_t rx_count;

  uint32_t tsize;
  uint32_t shifted;
  bool     enabled;
  bool     started;
  bool     flag_eot;
  bool     ie_txp;
  bool     ie_rxp;
  bool     ie_eot;
} spi1_16b_fifo_sim;

static spi1_16b_fifo_sim g_spi1_sim;

static void sim_spi_enable(SPI_TypeDef *spix, bool en)
{
  (void)spix;
  g_spi1_sim.enabled = en;
  if (!en)
    {
      g_spi1_sim.started  = false;
      g_spi1_sim.tx_head  = 0u;
      g_spi1_sim.tx_tail  = 0u;
      g_spi1_sim.tx_count = 0u;
      g_spi1_sim.rx_head  = 0u;
      g_spi1_sim.rx_tail  = 0u;
      g_spi1_sim.rx_count = 0u;
      g_spi1_sim.shifted  = 0u;
    }
}

static void sim_spi_start_master(SPI_TypeDef *spix)
{
  (void)spix;
  g_spi1_sim.started = true;
}

static void sim_spi_set_tsize(SPI_TypeDef *spix, uint32_t tsize)
{
  (void)spix;
  g_spi1_sim.tsize = tsize;
}

static void sim_spi_tx8(SPI_TypeDef *spix, uint8_t b)
{
  (void)spix;
  if (g_spi1_sim.tx_count < 16u)
    {
      g_spi1_sim.tx_fifo[g_spi1_sim.tx_tail] = b;
      g_spi1_sim.tx_tail = (g_spi1_sim.tx_tail + 1u) & 15u;
      g_spi1_sim.tx_count++;
    }
}

static uint8_t sim_spi_rx8(SPI_TypeDef *spix)
{
  uint8_t b = 0u;
  (void)spix;
  if (g_spi1_sim.rx_count > 0u)
    {
      b = g_spi1_sim.rx_fifo[g_spi1_sim.rx_head];
      g_spi1_sim.rx_head = (g_spi1_sim.rx_head + 1u) & 15u;
      g_spi1_sim.rx_count--;
    }
  return b;
}

static uint32_t sim_spi_is_txp(const SPI_TypeDef *spix)
{
  (void)spix;
  /* SPI1 16-byte FIFO: TXP == 1 whenever < 16 bytes are buffered in TX FIFO */
  return g_spi1_sim.tx_count < 16u ? 1u : 0u;
}

static uint32_t sim_spi_is_rxp(const SPI_TypeDef *spix)
{
  (void)spix;
  return g_spi1_sim.rx_count > 0u ? 1u : 0u;
}

static uint32_t sim_spi_is_eot(const SPI_TypeDef *spix)
{
  (void)spix;
  return g_spi1_sim.flag_eot ? 1u : 0u;
}

static void sim_spi_clear_eot(SPI_TypeDef *spix)
{
  (void)spix;
  g_spi1_sim.flag_eot = false;
}

static void sim_spi_set_it_txp(SPI_TypeDef *spix, bool en) { (void)spix; g_spi1_sim.ie_txp = en; }
static void sim_spi_set_it_rxp(SPI_TypeDef *spix, bool en) { (void)spix; g_spi1_sim.ie_rxp = en; }
static void sim_spi_set_it_eot(SPI_TypeDef *spix, bool en) { (void)spix; g_spi1_sim.ie_eot = en; }

static bool sim_spi_irq_pending(void)
{
  return (g_spi1_sim.ie_txp && (g_spi1_sim.tx_count < 16u)) ||
         (g_spi1_sim.ie_rxp && (g_spi1_sim.rx_count > 0u))  ||
         (g_spi1_sim.ie_eot && g_spi1_sim.flag_eot);
}

static const h7_spi_sim_ops g_spi1_sim_ops =
{
  .enable       = sim_spi_enable,
  .start_master = sim_spi_start_master,
  .set_tsize    = sim_spi_set_tsize,
  .tx8          = sim_spi_tx8,
  .rx8          = sim_spi_rx8,
  .is_txp       = sim_spi_is_txp,
  .is_rxp       = sim_spi_is_rxp,
  .is_eot       = sim_spi_is_eot,
  .clear_eot    = sim_spi_clear_eot,
  .set_it_txp   = sim_spi_set_it_txp,
  .set_it_rxp   = sim_spi_set_it_rxp,
  .set_it_eot   = sim_spi_set_it_eot
};

int test_s3_bug6_spi_16b_fifo_txpie_throttle(void)
{
  static stm32h7_spi_port port;
  uint8_t tx[32];
  uint8_t rx[32];
  uint32_t i;
  uint32_t total_isrs = 0u;
  os_result rc;

  h7_mock_env_reset();
  spi_w3_hooks_reset();
  memset(&g_spi1_sim, 0, sizeof(g_spi1_sim));
  memset(&port, 0, sizeof(port));
  memset(rx, 0, sizeof(rx));

  for (i = 0u; i < 32u; i++)
    {
      tx[i] = (uint8_t)(0x20u + i);
    }

  g_h7_mock.spi_ops = &g_spi1_sim_ops;

  spin_lock_init(&port.lock);
  port.hal.Instance = SPI1;
  port.backend.owner = (os_spi_bus *)(uintptr_t)0x1u;
  port.configured   = true;

  rc = stm32h7_spi_xfer_irq(&port.backend, tx, rx, 32u);
  TEST_CHECK(rc.code == OS_OK);

  /* Immediately after start_next_irq_chunk_locked(): 8 bytes primed -> TXPIE MUST be OFF */
  TEST_CHECK(port.irq_tx_idx == 8u);
  TEST_CHECK(port.irq_rx_idx == 0u);
  TEST_CHECK(!g_spi1_sim.ie_txp);

  TEST_CHECK(port.phase == SPI_XFER_IRQ);
  for (i = 0u; i < 64u && port.phase != SPI_XFER_IDLE; i++)
    {
      uint32_t burst = 0u;

      while (port.phase != SPI_XFER_IDLE && sim_spi_irq_pending())
        {
          stm32h7_spi_irq_handler(&port.irq_listener);
          total_isrs++;
          burst++;

          if (port.phase != SPI_XFER_IDLE &&
              ((port.irq_tx_idx - port.irq_rx_idx) >= 8u ||
               port.irq_tx_idx >= 32u))
            {
              TEST_CHECK(!g_spi1_sim.ie_txp);
            }

          TEST_CHECK(burst <= 8u);
          TEST_CHECK(total_isrs <= 100u);
        }

      if (port.phase == SPI_XFER_IDLE)
        {
          break;
        }

      TEST_CHECK(g_spi1_sim.enabled && g_spi1_sim.started);
      TEST_CHECK(g_spi1_sim.tx_count > 0u);
      {
        uint8_t out_b = g_spi1_sim.tx_fifo[g_spi1_sim.tx_head];
        g_spi1_sim.tx_head = (g_spi1_sim.tx_head + 1u) & 15u;
        g_spi1_sim.tx_count--;

        g_spi1_sim.rx_fifo[g_spi1_sim.rx_tail] = (uint8_t)(out_b ^ 0x5Au);
        g_spi1_sim.rx_tail = (g_spi1_sim.rx_tail + 1u) & 15u;
        g_spi1_sim.rx_count++;
        g_spi1_sim.shifted++;
        if (g_spi1_sim.shifted >= g_spi1_sim.tsize)
          {
            g_spi1_sim.flag_eot = true;
          }
      }
    }

  TEST_CHECK(port.phase == SPI_XFER_IDLE);
  TEST_CHECK(g_h7_mock.spi_done_called);
  TEST_CHECK(g_h7_mock.spi_done_status.code == OS_OK);
  TEST_CHECK(total_isrs > 0u && total_isrs <= 64u);

  for (i = 0u; i < 32u; i++)
    {
      TEST_CHECK(rx[i] == (uint8_t)(tx[i] ^ 0x5Au));
    }

  return 0;
}

static int spi_rejects_bogus_instance(void)
{
  static stm32h7_spi_priv_storage priv;
  static SPI_TypeDef bogus;
  static os_spi_family_config_t fam;
  struct stm32h7_spi_driver_config cfg;
  os_device_desc dev;
  os_result rc;

  h7_mock_env_reset();
  spi_w3_hooks_reset();
  memset(&priv, 0, sizeof(priv));
  memset(&bogus, 0, sizeof(bogus));
  memset(&fam, 0, sizeof(fam));
  memset(&dev, 0, sizeof(dev));

  fam.dma.tx_mode   = OS_TRANSPORT_POLL;
  fam.dma.rx_mode   = OS_TRANSPORT_POLL;
  dev.family        = OS_FAMILY_SPI;
  dev.family_config = (uint8_t *)&fam;
  dev.drv_priv      = (uintptr_t)&priv;

  /* SPI-P1-1: bogus instance rejected before touching priv or HW */
  cfg.instance = &bogus;
  rc = stm32h7_spi_probe(&dev, &cfg);
  TEST_CHECK(rc.code == OS_INVALID_ARGUMENT);

  /* Valid SPI1 in Poll mode succeeds without IRQ resource */
  cfg.instance = SPI1;
  rc = stm32h7_spi_probe(&dev, &cfg);
  TEST_CHECK(rc.code == OS_OK);
  return 0;
}

static int spi_failed_reconfig_and_busy_check(void)
{
  static stm32h7_spi_port port;
  static struct stm32h7_spi_driver_config cfg;
  static os_spi_family_config_t fam;
  os_device_desc dev;
  os_spi_slave_config slave;
  uint8_t b = 0x55u;
  os_result rc;

  h7_mock_env_reset();
  spi_w3_hooks_reset();
  memset(&port, 0, sizeof(port));
  memset(&fam, 0, sizeof(fam));
  memset(&dev, 0, sizeof(dev));
  memset(&slave, 0, sizeof(slave));

  cfg.instance        = SPI1;
  dev.family          = OS_FAMILY_SPI;
  dev.family_config   = (uint8_t *)&fam;
  slave.bits_per_word = 8u;
  slave.max_hz        = 10000000u;

  spin_lock_init(&port.lock);
  port.dev          = &dev;
  port.hw_cfg       = &cfg;
  port.hal.Instance = SPI1;
  port.configured   = true;
  port.phase        = SPI_XFER_IRQ;

  /* SPI-P1-2: active transfer rejects reconfig with OS_BUSY */
  rc = stm32h7_spi_configure(&port.backend, &slave, NULL);
  TEST_CHECK(rc.code == OS_BUSY);
  TEST_CHECK(port.configured);

  /* SPI-P1-2: failed HAL_SPI_Init leaves port->configured == false */
  port.phase       = SPI_XFER_IDLE;
  g_spi_init_rc    = HAL_ERROR;
  rc = stm32h7_spi_configure(&port.backend, &slave, NULL);
  TEST_CHECK(rc.code == OS_IO_ERROR);
  TEST_CHECK(!port.configured);

  /* SPI-P3-3: unified OS_INVALID_CONTEXT when !configured */
  rc = stm32h7_spi_xfer_irq(&port.backend, &b, NULL, 1u);
  TEST_CHECK(rc.code == OS_INVALID_CONTEXT);
  return 0;
}

static int spi_csusp_and_modf_regressions(void)
{
  static stm32h7_spi_port port;
  uint8_t b = 0x11u;
  os_result rc;

  h7_mock_env_reset();
  spi_w3_hooks_reset();
  memset(&port, 0, sizeof(port));

  spin_lock_init(&port.lock);
  port.hal.Instance = SPI1;
  port.backend.owner = (os_spi_bus *)(uintptr_t)0x1u;
  port.configured   = true;
  port.phase        = SPI_XFER_IRQ;

  /* SPI-P2-1: abort issues CSUSP -> polls !CSTART -> clears SUSP -> Disable */
  g_spi_cstart_polls = 3u;
  stm32h7_spi_abort(&port.backend);
  TEST_CHECK(port.phase == SPI_XFER_IDLE);
  TEST_CHECK(g_spi_csusp_calls == 1u);
  TEST_CHECK(g_spi_susp_clear_calls >= 1u);
  TEST_CHECK(g_spi_csusp_before_disable_ok);

  /* SPI-P2-2: MODF clears port->configured in IRQ handler */
  spi_w3_hooks_reset();
  g_spi_modf_active = true;
  port.configured   = true;
  port.phase        = SPI_XFER_IRQ;
  stm32h7_spi_irq_handler(&port.irq_listener);
  TEST_CHECK(port.phase == SPI_XFER_IDLE);
  TEST_CHECK(!port.configured);
  TEST_CHECK(g_h7_mock.spi_done_called);
  TEST_CHECK(g_h7_mock.spi_done_status.code == OS_IO_ERROR);

  /* SPI-P2-2: MODF clears port->configured in poll handler */
  spi_w3_hooks_reset();
  g_spi_modf_active = true;
  port.configured   = true;
  rc = stm32h7_spi_xfer_poll(&port.backend, &b, NULL, 1u,
                             OS_DEADLINE_INFINITE, NULL);
  TEST_CHECK(rc.code == OS_IO_ERROR);
  TEST_CHECK(!port.configured);

  return 0;
}

static int spi_v3_baud_stopping_and_shutdown_regressions(void)
{
  static stm32h7_spi_port port;
  static struct stm32h7_spi_driver_config cfg;
  static os_spi_family_config_t fam;
  os_device_desc dev;
  os_spi_slave_config slave;
  uint8_t dummy_prov = 1u;
  os_result rc;

  h7_mock_env_reset();
  spi_w3_hooks_reset();
  memset(&port, 0, sizeof(port));
  memset(&cfg, 0, sizeof(cfg));
  memset(&fam, 0, sizeof(fam));
  memset(&dev, 0, sizeof(dev));
  memset(&slave, 0, sizeof(slave));

  g_h7_mock.clk_rate_hz = UINT64_C(100000000);
  cfg.instance          = SPI1;
  dev.family            = OS_FAMILY_SPI;
  dev.family_config     = (uint8_t *)&fam;

  spin_lock_init(&port.lock);
  port.dev                 = &dev;
  port.hw_cfg              = &cfg;
  port.hal.Instance        = SPI1;
  port.backend.owner       = (os_spi_bus *)(uintptr_t)0x1u;
  port.rx_dma_tok.provider = (const os_provider *)(void *)&dummy_prov;
  port.rx_dma_tok.slot     = 1u;
  port.tx_dma_tok.provider = (const os_provider *)(void *)&dummy_prov;
  port.tx_dma_tok.slot     = 2u;

  /* 1) Baud prescaler cannot satisfy 100 kHz from 100 MHz (100M / 256 > 100k) -> OS_UNSUPPORTED */
  slave.bits_per_word = 8u;
  slave.max_hz        = 100000u;
  rc = stm32h7_spi_configure(&port.backend, &slave, NULL);
  TEST_CHECK(rc.code == OS_UNSUPPORTED);
  TEST_CHECK(!port.configured);

  /* Valid 1 MHz config succeeds and caches actual_hz */
  slave.max_hz = 1000000u;
  rc = stm32h7_spi_configure(&port.backend, &slave, NULL);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(port.configured);
  TEST_CHECK(port.actual_hz > 0u && port.actual_hz <= slave.max_hz);

  /* 2) Dual-stream DMA error -> SPI_XFER_STOPPING until BOTH RX and TX bits clear */
  g_h7_mock.spi_done_called = false;
  port.phase = SPI_XFER_DMA_BOTH;
  g_spi_dma_rx_drain_pending = true;
  g_spi_dma_tx_drain_pending = true;
  on_spi_rx_dma_event(&port.rx_dma_listener, STM32H7_DMA_EV_ERROR);
  TEST_CHECK(port.phase == SPI_XFER_STOPPING);
  TEST_CHECK(port.stop_latch.pending_mask == (SPI_STOP_RX_BIT | SPI_STOP_TX_BIT));
  TEST_CHECK(!g_h7_mock.spi_done_called);

  /* Clearing only RX bit keeps SPI_XFER_STOPPING without firing transfer_done */
  g_spi_dma_rx_drain_pending = false;
  on_spi_rx_dma_event(&port.rx_dma_listener, STM32H7_DMA_EV_ERROR);
  TEST_CHECK(port.phase == SPI_XFER_STOPPING);
  TEST_CHECK(port.stop_latch.pending_mask == SPI_STOP_TX_BIT);
  TEST_CHECK(!g_h7_mock.spi_done_called);

  /* Stale TX event is ignored */
  g_spi_dma_event_stale = true;
  on_spi_tx_dma_event(&port.tx_dma_listener, STM32H7_DMA_EV_ERROR);
  TEST_CHECK(port.phase == SPI_XFER_STOPPING);
  g_spi_dma_event_stale = false;

  /* Final TX bit 1->0 edge finalizes to IDLE and emits transfer_done(OS_IO_ERROR) */
  g_spi_dma_tx_drain_pending = false;
  on_spi_tx_dma_event(&port.tx_dma_listener, STM32H7_DMA_EV_ERROR);
  TEST_CHECK(port.phase == SPI_XFER_IDLE);
  TEST_CHECK(g_h7_mock.spi_done_called);
  TEST_CHECK(g_h7_mock.spi_done_status.code == OS_IO_ERROR);

  /* 3) shutdown() returns OS_BUSY while SPI_XFER_STOPPING drain remains pending */
  port.phase = SPI_XFER_DMA_BOTH;
  g_spi_dma_rx_drain_pending = true;
  g_spi_dma_tx_drain_pending = false;
  stm32h7_spi_abort(&port.backend);
  TEST_CHECK(port.phase == SPI_XFER_STOPPING);

  rc = stm32h7_spi_shutdown(&port.backend);
  TEST_CHECK(rc.code == OS_BUSY);
  TEST_CHECK(port.phase == SPI_XFER_STOPPING);
  TEST_CHECK(port.configured);
  TEST_CHECK(port.rx_dma_tok.provider != NULL);

  /* Once drain completes, shutdown() prunes latch, returns OS_OK, and zeroes tokens */
  g_spi_dma_rx_drain_pending = false;
  rc = stm32h7_spi_shutdown(&port.backend);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(port.phase == SPI_XFER_IDLE);
  TEST_CHECK(port.rx_dma_tok.provider == NULL);
  TEST_CHECK(port.tx_dma_tok.provider == NULL);
  return 0;
}

int test_w3_spi_regressions(void)
{
  TEST_CHECK(spi_rejects_bogus_instance() == 0);
  TEST_CHECK(spi_failed_reconfig_and_busy_check() == 0);
  TEST_CHECK(spi_csusp_and_modf_regressions() == 0);
  TEST_CHECK(spi_v3_baud_stopping_and_shutdown_regressions() == 0);
  return 0;
}
