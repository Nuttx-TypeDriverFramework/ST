#include "h7_test_common.h"

#include <string.h>

#include <stm32h7_spi.c>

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
  static SPI_TypeDef mock_spi1;
  uint8_t tx[32];
  uint8_t rx[32];
  uint32_t i;
  uint32_t total_isrs = 0u;
  os_result rc;

  h7_mock_env_reset();
  memset(&g_spi1_sim, 0, sizeof(g_spi1_sim));
  memset(&port, 0, sizeof(port));
  memset(&mock_spi1, 0, sizeof(mock_spi1));
  memset(rx, 0, sizeof(rx));

  for (i = 0u; i < 32u; i++)
    {
      tx[i] = (uint8_t)(0x20u + i);
    }

  g_h7_mock.spi_ops = &g_spi1_sim_ops;

  spin_lock_init(&port.lock);
  port.hal.Instance = &mock_spi1;
  port.family_bus   = (os_spi_bus *)(uintptr_t)0x1u;
  port.configured   = true;

  rc = stm32h7_spi_xfer_irq(&port.backend, tx, rx, 32u);
  TEST_CHECK(rc.code == OS_OK);

  /* Immediately after start_next_irq_chunk_locked(): 8 bytes primed -> TXPIE MUST be OFF */
  TEST_CHECK(port.irq_tx_idx == 8u);
  TEST_CHECK(port.irq_rx_idx == 0u);
  TEST_CHECK(!g_spi1_sim.ie_txp);

  for (i = 0u; i < 64u && port.xfer_active; i++)
    {
      uint32_t burst = 0u;

      /* Drain any pending level-triggered interrupts BEFORE advancing SPI clock.
       * If TXPIE were left enabled while TXP==1 and lead==8, this bursts past
       * the storm ceiling immediately and fails!
       */
      while (port.xfer_active && sim_spi_irq_pending())
        {
          stm32h7_spi_irq_handler(&port.irq_listener);
          total_isrs++;
          burst++;

          /* Core S3-BUG-6 invariant: whenever lead >= 8 or all TX pushed, TXPIE MUST be 0 */
          if (port.xfer_active &&
              ((port.irq_tx_idx - port.irq_rx_idx) >= 8u ||
               port.irq_tx_idx >= 32u))
            {
              TEST_CHECK(!g_spi1_sim.ie_txp);
            }

          TEST_CHECK(burst <= 8u);
          TEST_CHECK(total_isrs <= 100u);
        }

      if (!port.xfer_active)
        {
          break;
        }

      /* Advance hardware SPI shift register by 1 byte */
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

  TEST_CHECK(!port.xfer_active);
  TEST_CHECK(g_h7_mock.spi_done_called);
  TEST_CHECK(g_h7_mock.spi_done_status.code == OS_OK);
  TEST_CHECK(total_isrs > 0u && total_isrs <= 64u);

  for (i = 0u; i < 32u; i++)
    {
      TEST_CHECK(rx[i] == (uint8_t)(tx[i] ^ 0x5Au));
    }

  return 0;
}
