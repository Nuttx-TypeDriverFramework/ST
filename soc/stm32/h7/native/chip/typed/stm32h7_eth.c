/* STM32H7 Typed Ethernet MAC Driver (HAL Control Plane + 32B DSL_128BIT Ring Data Plane)
 *
 * Serialization contract:
 *  - All non-ISR backend callbacks (ifup, ifdown, set_link, tx_*, rx_*, mdio_*,
 *    addmac/rmmac, shutdown) are externally serialized by OS_FAMILY_ETH /
 *    netdev_bridge.
 *  - stm32h7_eth_isr() only touches DMACSR/DMACIER and observes `st->running`
 *    with acquire/release atomic semantics. ifdown() disables ETH_IRQn (with
 *    AN321 barrier), clears `st->running`, and drains DMA via
 *    stm32h7_eth_stop_dma_sync() BEFORE freeing the D2_SRAM DMA slab.
 */
#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <nuttx/typed/backend/eth.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_cache.h>
#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_eth.h>
#include <arch/chip/stm32h7_syscfg.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <stm32h7_dwt_wait.h>
#include <stm32h7xx_ll_bus.h>

#include "stm32h7_res_helpers.h"

#define STM32H7_ETH_DESC_STRIDE   32u
#define STM32H7_ETH_BUF_SIZE      1536u /* 48 * 32B cache lines, >= 1522B + pad */
#define STM32H7_ETH_MIN_DESC      2u
#define STM32H7_ETH_EQOS_MAX_DESC 1024u /* DW EQOS 10-bit ring length register */
#define STM32H7_ETH_MIN_FRAME     14u
#define STM32H7_ETH_MAX_FRAME     1518u /* 1514B standard + optional 4B 802.1Q */

#define STM32H7_ETH_DMACSR_MASK \
  (ETH_DMACSR_NIS | ETH_DMACSR_AIS | ETH_DMACSR_FBE | \
   ETH_DMACSR_RBU | ETH_DMACSR_RI  | ETH_DMACSR_TI  | \
   ETH_DMACSR_TBU | ETH_DMACSR_TPS | ETH_DMACSR_RPS)

#define ETH_RES(c) ((os_result){ (c), OS_DOMAIN_NET, 0u, 0u })

/* Cache-line-isolated 32B hardware descriptor (16B DW EQOS + 16B DSL_128BIT skip) */
typedef struct stm32h7_eth_desc
{
  volatile uint32_t desc0;
  volatile uint32_t desc1;
  volatile uint32_t desc2;
  volatile uint32_t desc3;
  uint32_t          pad[4];
} stm32h7_eth_desc;

_Static_assert(sizeof(stm32h7_eth_desc) == STM32H7_ETH_DESC_STRIDE,
               "stm32h7_eth_desc must be exactly 32 bytes (1 Cortex-M7 cache line)");
_Static_assert((size_t)ETH_TX_DESC_CNT * sizeof(ETH_DMADescTypeDef) <=
               (size_t)STM32H7_ETH_MIN_DESC * STM32H7_ETH_DESC_STRIDE,
               "ETH_TX_DESC_CNT HAL descriptors exceed minimum D2_SRAM TX ring");
_Static_assert((size_t)ETH_RX_DESC_CNT * sizeof(ETH_DMADescTypeDef) <=
               (size_t)STM32H7_ETH_MIN_DESC * STM32H7_ETH_DESC_STRIDE,
               "ETH_RX_DESC_CNT HAL descriptors exceed minimum D2_SRAM RX ring");

typedef struct stm32h7_eth_state
{
  os_eth_backend                          backend;
  os_irq_listener                         irq_listener;
  const os_device_desc                   *dev;
  const struct stm32h7_eth_driver_config *cfg;

  /* Control-plane ST HAL handle and scratch MAC config.
   * HAL_ETH_Init() temporarily uses the D2_SRAM slab rings directly before
   * 32B DSL_128BIT takeover.
   */
  ETH_HandleTypeDef                       heth;
  ETH_MACConfigTypeDef                    mac_cfg;

  /* Dynamic D2_SRAM slab owned between ifup() and ifdown() */
  uint8_t                                *dma_slab_cpu;
  uintptr_t                               dma_slab_dma;

  stm32h7_eth_desc                       *tx_descs;
  uintptr_t                               tx_descs_dma;
  stm32h7_eth_desc                       *rx_descs;
  uintptr_t                               rx_descs_dma;
  uint8_t                                *tx_bufs;
  uintptr_t                               tx_bufs_dma;
  uint8_t                                *rx_bufs;
  uintptr_t                               rx_bufs_dma;

  uint8_t                                 mac[6];
  uint8_t                                 tx_desc_count;
  uint8_t                                 rx_desc_count;

  /* Ring cursors (serialized by OS_FAMILY_ETH caller contract) */
  uint8_t                                 tx_head;
  uint8_t                                 tx_tail;
  uint8_t                                 tx_inflight;
  bool                                    tx_reserved;
  uint8_t                                 tx_reserved_idx;
  uint8_t                                 rx_head;
  bool                                    rx_peeked;
  uint8_t                                 rx_peeked_idx;

#ifdef CONFIG_NET_MCASTGROUP
  uint8_t                                 mcast_hash_ref[64];
#endif

  bool                                    irq_attached;
  bool                                    running;
  bool                                    dma_faulted;
  bool                                    slab_leaked;
} stm32h7_eth_state;

_Static_assert(sizeof(stm32h7_eth_state) <= sizeof(stm32h7_eth_priv_storage),
               "stm32h7_eth_priv_storage too small");
_Static_assert(_Alignof(stm32h7_eth_state) <= _Alignof(stm32h7_eth_priv_storage),
               "stm32h7_eth_priv_storage alignment insufficient");

static inline os_eth_dev *eth_owner(const stm32h7_eth_state *st)
{
  return __atomic_load_n(&st->backend.owner, __ATOMIC_ACQUIRE);
}

static inline bool eth_is_running(const stm32h7_eth_state *st)
{
  return __atomic_load_n(&st->running, __ATOMIC_ACQUIRE);
}

static inline void eth_set_running(stm32h7_eth_state *st, bool running)
{
  __atomic_store_n(&st->running, running, __ATOMIC_RELEASE);
}

static inline bool eth_is_dma_faulted(const stm32h7_eth_state *st)
{
  return __atomic_load_n(&st->dma_faulted, __ATOMIC_ACQUIRE);
}

static inline void eth_set_dma_faulted(stm32h7_eth_state *st, bool faulted)
{
  __atomic_store_n(&st->dma_faulted, faulted, __ATOMIC_RELEASE);
}

static bool eth_compute_slab_bytes(uint32_t tx_cnt,
                                   uint32_t rx_cnt,
                                   size_t *out_tx_descs_bytes,
                                   size_t *out_rx_descs_bytes,
                                   size_t *out_tx_bufs_bytes,
                                   size_t *out_total_bytes)
{
  uint64_t tx_descs;
  uint64_t rx_descs;
  uint64_t tx_bufs;
  uint64_t rx_bufs;
  uint64_t total;

  if (tx_cnt < STM32H7_ETH_MIN_DESC || tx_cnt > STM32H7_ETH_EQOS_MAX_DESC ||
      rx_cnt < STM32H7_ETH_MIN_DESC || rx_cnt > STM32H7_ETH_EQOS_MAX_DESC)
    {
      return false;
    }

  tx_descs = (uint64_t)tx_cnt * (uint64_t)STM32H7_ETH_DESC_STRIDE;
  rx_descs = (uint64_t)rx_cnt * (uint64_t)STM32H7_ETH_DESC_STRIDE;
  tx_bufs  = (uint64_t)tx_cnt * (uint64_t)STM32H7_ETH_BUF_SIZE;
  rx_bufs  = (uint64_t)rx_cnt * (uint64_t)STM32H7_ETH_BUF_SIZE;
  total    = tx_descs + rx_descs + tx_bufs + rx_bufs;

  if (total == 0u || total > (uint64_t)SIZE_MAX || total > (uint64_t)UINT32_MAX)
    {
      return false;
    }

  if (out_tx_descs_bytes != NULL)
    {
      *out_tx_descs_bytes = (size_t)tx_descs;
    }
  if (out_rx_descs_bytes != NULL)
    {
      *out_rx_descs_bytes = (size_t)rx_descs;
    }
  if (out_tx_bufs_bytes != NULL)
    {
      *out_tx_bufs_bytes = (size_t)tx_bufs;
    }
  if (out_total_bytes != NULL)
    {
      *out_total_bytes = (size_t)total;
    }

  return true;
}

static inline size_t align_up_32(size_t n)
{
  return (n + (STM32H7_DCACHE_LINE_BYTES - 1u)) &
         ~(size_t)(STM32H7_DCACHE_LINE_BYTES - 1u);
}

static void derive_laa_mac_from_uid(uint8_t out_mac[6])
{
  const volatile uint32_t *uid = (const volatile uint32_t *)(uintptr_t)UID_BASE;
  uint32_t words[3];
  uint32_t h1 = UINT32_C(0x811C9DC5);
  uint32_t h2 = UINT32_C(0x9E3779B9);
  uint32_t i;

  words[0] = uid[0];
  words[1] = uid[1];
  words[2] = uid[2];

  for (i = 0u; i < 3u; i++)
    {
      uint32_t w = words[i];
      uint32_t b;
      for (b = 0u; b < 4u; b++)
        {
          uint8_t octet = (uint8_t)((w >> (b * 8u)) & 0xFFu);
          h1 ^= (uint32_t)octet;
          h1 *= UINT32_C(0x01000193);
          h2 ^= (uint32_t)octet + (i * 17u) + b;
          h2 = (h2 << 5) | (h2 >> 27);
          h2 *= UINT32_C(0x85EBCA6B);
        }
    }

  out_mac[0] = (uint8_t)(((h1 >> 24) & 0xFEu) | 0x02u); /* LAA unicast */
  out_mac[1] = (uint8_t)((h1 >> 16) & 0xFFu);
  out_mac[2] = (uint8_t)((h1 >> 8) & 0xFFu);
  out_mac[3] = (uint8_t)(h1 & 0xFFu);
  out_mac[4] = (uint8_t)((h2 >> 8) & 0xFFu);
  out_mac[5] = (uint8_t)(h2 & 0xFFu);

  if ((out_mac[1] | out_mac[2] | out_mac[3] | out_mac[4] | out_mac[5]) == 0u)
    {
      out_mac[5] = 0x01u;
    }
}

#ifdef CONFIG_NET_MCASTGROUP
static void eth_update_mcast_hash_regs(stm32h7_eth_state *st);
#endif

static void eth_reset_ring_cursors(stm32h7_eth_state *st)
{
  st->tx_head         = 0u;
  st->tx_tail         = 0u;
  st->tx_inflight     = 0u;
  st->tx_reserved     = false;
  st->tx_reserved_idx = 0u;
  st->rx_head         = 0u;
  st->rx_peeked       = false;
  st->rx_peeked_idx   = 0u;
}

static void eth_free_dma_slab(stm32h7_eth_state *st)
{
  uint8_t *slab = st->dma_slab_cpu;

  st->dma_slab_cpu = NULL;
  st->dma_slab_dma = 0u;
  st->tx_descs     = NULL;
  st->tx_descs_dma = 0u;
  st->rx_descs     = NULL;
  st->rx_descs_dma = 0u;
  st->tx_bufs      = NULL;
  st->tx_bufs_dma  = 0u;
  st->rx_bufs      = NULL;
  st->rx_bufs_dma  = 0u;

  if (slab != NULL)
    {
      (void)os_dma_free(slab);
    }
}

static os_result eth_alloc_dma_slab(stm32h7_eth_state *st,
                                    size_t *out_tx_descs_bytes,
                                    size_t *out_rx_descs_bytes)
{
  size_t tx_descs_bytes = 0u;
  size_t rx_descs_bytes = 0u;
  size_t tx_bufs_bytes  = 0u;
  size_t total_bytes    = 0u;
  os_result rc;

  if (!eth_compute_slab_bytes(st->tx_desc_count, st->rx_desc_count,
                              &tx_descs_bytes, &rx_descs_bytes,
                              &tx_bufs_bytes, &total_bytes))
    {
      return ETH_RES(OS_CONFIG_CONFLICT);
    }

  rc = os_dma_alloc((uint8_t)st->cfg->dma_master_id,
                    OS_DMA_ALLOC_FAST,
                    total_bytes,
                    STM32H7_DCACHE_LINE_BYTES,
                    &st->dma_slab_cpu,
                    &st->dma_slab_dma);
  if (rc.code != OS_OK)
    {
      st->dma_slab_cpu = NULL;
      st->dma_slab_dma = 0u;
      return rc;
    }

  st->tx_descs     = (stm32h7_eth_desc *)(uintptr_t)st->dma_slab_cpu;
  st->tx_descs_dma = st->dma_slab_dma;
  st->rx_descs     = (stm32h7_eth_desc *)(uintptr_t)(st->dma_slab_cpu + tx_descs_bytes);
  st->rx_descs_dma = st->dma_slab_dma + (uintptr_t)tx_descs_bytes;
  st->tx_bufs      = st->dma_slab_cpu + tx_descs_bytes + rx_descs_bytes;
  st->tx_bufs_dma  = st->dma_slab_dma + (uintptr_t)(tx_descs_bytes + rx_descs_bytes);
  st->rx_bufs      = st->tx_bufs + tx_bufs_bytes;
  st->rx_bufs_dma  = st->tx_bufs_dma + (uintptr_t)tx_bufs_bytes;

  *out_tx_descs_bytes = tx_descs_bytes;
  *out_rx_descs_bytes = rx_descs_bytes;
  return OS_RESULT_OK;
}

static void arm_rx_desc(stm32h7_eth_state *st, uint8_t idx)
{
  stm32h7_eth_desc *rdesc = &st->rx_descs[idx];
  uint8_t *buf_cpu = st->rx_bufs + (size_t)idx * STM32H7_ETH_BUF_SIZE;
  uintptr_t buf_dma = st->rx_bufs_dma + (uintptr_t)idx * STM32H7_ETH_BUF_SIZE;

  /* Invalidate RX buffer BEFORE transferring ownership to ETH DMA */
  g_stm32h7_cache_ops.invalidate((uintptr_t)buf_cpu, STM32H7_ETH_BUF_SIZE);

  rdesc->desc0 = (uint32_t)buf_dma;
  rdesc->desc1 = 0u;
  rdesc->desc2 = 0u;
  __DMB();
  rdesc->desc3 = ETH_DMARXNDESCRF_OWN | ETH_DMARXNDESCRF_IOC |
                 ETH_DMARXNDESCRF_BUF1V;

  g_stm32h7_cache_ops.clean((uintptr_t)rdesc, STM32H7_ETH_DESC_STRIDE);
}

static bool stm32h7_eth_stop_dma_sync(ETH_TypeDef *eth)
{
  stm32h7_dwt_wait_t wait;

  WRITE_REG(eth->DMACIER, 0u);
  CLEAR_BIT(eth->DMACTCR, ETH_DMACTCR_ST);
  CLEAR_BIT(eth->DMACRCR, ETH_DMACRCR_SR);
  CLEAR_BIT(eth->MACCR, ETH_MACCR_RE);
  SET_BIT(eth->MTLTQOMR, ETH_MTLTQOMR_FTQ);

  stm32h7_dwt_wait_begin(&wait, stm32h7_variant_core_clock_hz(),
                         2000u, 8192u);
  while ((READ_BIT(eth->MTLTQOMR, ETH_MTLTQOMR_FTQ) != 0u) &&
         !stm32h7_dwt_wait_expired(&wait))
    {
      __NOP();
    }

  CLEAR_BIT(eth->MACCR, ETH_MACCR_TE);

  stm32h7_dwt_wait_begin(&wait, stm32h7_variant_core_clock_hz(),
                         5000u, 16384u);
  while (((READ_REG(eth->DMADSR) & (ETH_DMADSR_TPS | ETH_DMADSR_RPS)) != 0u) &&
         !stm32h7_dwt_wait_expired(&wait))
    {
      __NOP();
    }

  WRITE_REG(eth->DMACSR, STM32H7_ETH_DMACSR_MASK);
  __DSB();
  return (READ_REG(eth->DMADSR) & (ETH_DMADSR_TPS | ETH_DMADSR_RPS)) == 0u;
}

static void eth_stop_and_release_slab(stm32h7_eth_state *st)
{
  ETH_TypeDef *eth = st->cfg->instance;
  bool stopped = stm32h7_eth_stop_dma_sync(eth);

  if (!stopped || eth_is_dma_faulted(st))
    {
      bool pulse_ok = stm32h7_ll_bus_clock_control(
          STM32H7_LL_BUS_AHB1_GRP1,
          LL_AHB1_GRP1_PERIPH_ETH1MAC,
          true, true);
      st->heth.Instance = eth;
      HAL_ETH_SetMDIOClockRange(&st->heth);
      stopped = pulse_ok &&
                ((READ_REG(eth->DMADSR) &
                  (ETH_DMADSR_TPS | ETH_DMADSR_RPS)) == 0u);
    }

  if (stopped && !st->slab_leaked)
    {
      eth_free_dma_slab(st);
      eth_set_dma_faulted(st, false);
    }
  else
    {
      st->slab_leaked = true;
    }
}

static void kick_rx_dma(stm32h7_eth_state *st)
{
  ETH_TypeDef *eth = st->cfg->instance;

  __DSB();
  if ((READ_REG(eth->DMACSR) & ETH_DMACSR_RBU) != 0u)
    {
      WRITE_REG(eth->DMACSR, ETH_DMACSR_RBU | ETH_DMACSR_AIS);
    }

  WRITE_REG(eth->DMACRDTPR,
            (uint32_t)(st->rx_descs_dma +
                       (uintptr_t)st->rx_desc_count * STM32H7_ETH_DESC_STRIDE));
}

static void stm32h7_eth_isr(os_irq_listener *self)
{
  stm32h7_eth_state *st = OS_CONTAINER_OF(self, stm32h7_eth_state, irq_listener);
  os_eth_dev *owner;
  ETH_TypeDef *eth;
  uint32_t dmacsr;
  uint32_t ack;

  if (st->cfg == NULL || st->cfg->instance == NULL)
    {
      return;
    }

  eth = st->cfg->instance;
  if (!eth_is_running(st))
    {
      WRITE_REG(eth->DMACIER, 0u);
      WRITE_REG(eth->DMACSR, STM32H7_ETH_DMACSR_MASK);
      return;
    }

  dmacsr = READ_REG(eth->DMACSR);
  ack = dmacsr & (ETH_DMACSR_RI | ETH_DMACSR_TI | ETH_DMACSR_RBU |
                  ETH_DMACSR_FBE | ETH_DMACSR_NIS | ETH_DMACSR_AIS);

  if (ack != 0u)
    {
      WRITE_REG(eth->DMACSR, ack);
    }

  owner = eth_owner(st);
  if ((dmacsr & ETH_DMACSR_FBE) != 0u)
    {
      CLEAR_BIT(eth->DMACIER, ETH_DMACIER_FBEE);
      eth_set_dma_faulted(st, true);
      if (owner != NULL)
        {
          os_eth_backend_record_tx_error(owner);
          os_eth_backend_record_rx_drop(owner);
        }
    }

  if ((dmacsr & (ETH_DMACSR_RI | ETH_DMACSR_RBU)) != 0u && owner != NULL)
    {
      os_eth_backend_notify_rx(owner);
    }

  if ((dmacsr & ETH_DMACSR_TI) != 0u && owner != NULL)
    {
      os_eth_backend_notify_tx_done(owner, 0u);
    }
}

static void eth_program_dsl128_rings(stm32h7_eth_state *st,
                                     size_t tx_descs_bytes,
                                     size_t rx_descs_bytes)
{
  ETH_TypeDef *eth = st->cfg->instance;
  uint8_t i;

  /* Override HAL_ETH's hardcoded DSL_64BIT (24 B) with DSL_128BIT (32 B = 1
   * Cortex-M7 D-Cache line) before programming self-managed D2_SRAM rings.
   */
  MODIFY_REG(eth->DMACCR, ETH_DMACCR_DSL, ETH_DMACCR_DSL_128BIT);

  memset(st->tx_descs, 0, tx_descs_bytes);
  g_stm32h7_cache_ops.clean((uintptr_t)st->tx_descs, tx_descs_bytes);
  WRITE_REG(eth->DMACTDRLR, (uint32_t)(st->tx_desc_count - 1u));
  WRITE_REG(eth->DMACTDLAR, (uint32_t)st->tx_descs_dma);
  WRITE_REG(eth->DMACTDTPR, (uint32_t)st->tx_descs_dma);

  memset(st->rx_descs, 0, rx_descs_bytes);
  for (i = 0u; i < st->rx_desc_count; i++)
    {
      arm_rx_desc(st, i);
    }

  __DSB();
  WRITE_REG(eth->DMACRDRLR, (uint32_t)(st->rx_desc_count - 1u));
  WRITE_REG(eth->DMACRDLAR, (uint32_t)st->rx_descs_dma);
  WRITE_REG(eth->DMACRDTPR,
            (uint32_t)(st->rx_descs_dma +
                       (uintptr_t)st->rx_desc_count * STM32H7_ETH_DESC_STRIDE));
  eth_reset_ring_cursors(st);
}

static os_result eth_init_hal_mac(stm32h7_eth_state *st,
                                  size_t tx_descs_bytes,
                                  size_t rx_descs_bytes)
{
  ETH_TypeDef *eth = st->cfg->instance;

  memset(&st->heth, 0, sizeof(st->heth));
  memset(st->tx_descs, 0, tx_descs_bytes);
  memset(st->rx_descs, 0, rx_descs_bytes);
  st->heth.Instance            = eth;
  st->heth.Init.MACAddr        = st->mac;
  st->heth.Init.MediaInterface = HAL_ETH_RMII_MODE;
  st->heth.Init.TxDesc         = (ETH_DMADescTypeDef *)(uintptr_t)st->tx_descs;
  st->heth.Init.RxDesc         = (ETH_DMADescTypeDef *)(uintptr_t)st->rx_descs;
  st->heth.Init.RxBuffLen      = STM32H7_ETH_BUF_SIZE;

  if (HAL_ETH_Init(&st->heth) != HAL_OK)
    {
      st->heth.Instance = eth;
      HAL_ETH_SetMDIOClockRange(&st->heth);
      return ETH_RES(OS_TIMEOUT);
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_eth_ifup(os_eth_backend *hw)
{
  stm32h7_eth_state *st = OS_CONTAINER_OF(hw, stm32h7_eth_state, backend);
  ETH_TypeDef *eth = st->cfg->instance;
  size_t tx_descs_bytes = 0u;
  size_t rx_descs_bytes = 0u;
  os_result rc;

  if (st->slab_leaked)
    {
      return ETH_RES(OS_IO_ERROR);
    }

  if (eth_is_running(st))
    {
      return OS_RESULT_OK;
    }

  rc = eth_alloc_dma_slab(st, &tx_descs_bytes, &rx_descs_bytes);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  rc = eth_init_hal_mac(st, tx_descs_bytes, rx_descs_bytes);
  if (rc.code != OS_OK)
    {
      eth_free_dma_slab(st);
      return rc;
    }

  eth_program_dsl128_rings(st, tx_descs_bytes, rx_descs_bytes);

#ifdef CONFIG_NET_MCASTGROUP
  eth_update_mcast_hash_regs(st);
#endif

  eth_set_dma_faulted(st, false);
  WRITE_REG(eth->DMACSR, STM32H7_ETH_DMACSR_MASK);
  WRITE_REG(eth->DMACIER,
            ETH_DMACIER_NIE | ETH_DMACIER_AIE | ETH_DMACIER_RIE |
            ETH_DMACIER_TIE | ETH_DMACIER_RBUE | ETH_DMACIER_FBEE);

  /* Arm DMA engines only; MACCR.TE|RE stay disabled until set_link(true) */
  SET_BIT(eth->DMACTCR, ETH_DMACTCR_ST);
  SET_BIT(eth->DMACRCR, ETH_DMACRCR_SR);
  eth_set_running(st, true);

  rc = os_device_irq_enable(st->dev);
  if (rc.code != OS_OK)
    {
      eth_set_running(st, false);
      eth_reset_ring_cursors(st);
      eth_stop_and_release_slab(st);
      return rc;
    }

  return OS_RESULT_OK;
}

static void stm32h7_eth_ifdown(os_eth_backend *hw)
{
  stm32h7_eth_state *st = OS_CONTAINER_OF(hw, stm32h7_eth_state, backend);

  os_device_irq_disable(st->dev);
  eth_set_running(st, false);
  eth_reset_ring_cursors(st);

  /* Quiesce TX+RX DMA and MAC cleanly before returning D2_SRAM to DMA heap */
  eth_stop_and_release_slab(st);
}

static os_result stm32h7_eth_set_link(os_eth_backend *hw,
                                      const os_phy_link_status *status)
{
  stm32h7_eth_state *st = OS_CONTAINER_OF(hw, stm32h7_eth_state, backend);
  ETH_TypeDef *eth = st->cfg->instance;

  if (status == NULL)
    {
      return ETH_RES(OS_INVALID_ARGUMENT);
    }

  if (!eth_is_running(st))
    {
      return OS_RESULT_OK;
    }

  if (status->link_up)
    {
      uint32_t prev_te_re = READ_BIT(eth->MACCR, ETH_MACCR_TE | ETH_MACCR_RE);
      stm32h7_dwt_wait_t wait;

      CLEAR_BIT(eth->MACCR, ETH_MACCR_TE | ETH_MACCR_RE);
      if (HAL_ETH_GetMACConfig(&st->heth, &st->mac_cfg) != HAL_OK)
        {
          SET_BIT(eth->MACCR, prev_te_re);
          return ETH_RES(OS_IO_ERROR);
        }

      st->mac_cfg.Speed      = (status->speed_mbps >= 100u) ?
                               ETH_SPEED_100M : ETH_SPEED_10M;
      st->mac_cfg.DuplexMode = status->full_duplex ?
                               ETH_FULLDUPLEX_MODE : ETH_HALFDUPLEX_MODE;

      if (HAL_ETH_SetMACConfig(&st->heth, &st->mac_cfg) != HAL_OK)
        {
          SET_BIT(eth->MACCR, prev_te_re);
          return ETH_RES(OS_IO_ERROR);
        }

      SET_BIT(eth->MTLTQOMR, ETH_MTLTQOMR_FTQ);
      stm32h7_dwt_wait_begin(&wait, stm32h7_variant_core_clock_hz(),
                             2000u, 8192u);
      while ((READ_BIT(eth->MTLTQOMR, ETH_MTLTQOMR_FTQ) != 0u) &&
             !stm32h7_dwt_wait_expired(&wait))
        {
          __NOP();
        }
      SET_BIT(eth->MACCR, ETH_MACCR_TE | ETH_MACCR_RE);
    }
  else
    {
      CLEAR_BIT(eth->MACCR, ETH_MACCR_TE | ETH_MACCR_RE);
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_eth_tx_begin(os_eth_backend *hw,
                                      uint32_t frame_len,
                                      uint8_t **out_dst,
                                      uint32_t *out_token)
{
  stm32h7_eth_state *st = OS_CONTAINER_OF(hw, stm32h7_eth_state, backend);
  uint8_t idx;

  if (out_dst == NULL || out_token == NULL ||
      frame_len == 0u || frame_len > STM32H7_ETH_BUF_SIZE)
    {
      return ETH_RES(OS_INVALID_ARGUMENT);
    }

  if (!eth_is_running(st) || st->tx_descs == NULL || st->tx_bufs == NULL)
    {
      return ETH_RES(OS_UNAVAILABLE);
    }

  if (eth_is_dma_faulted(st))
    {
      return ETH_RES(OS_IO_ERROR);
    }

  if (st->tx_reserved || st->tx_inflight >= st->tx_desc_count)
    {
      return ETH_RES(OS_BUSY);
    }

  idx = st->tx_head;
  g_stm32h7_cache_ops.invalidate((uintptr_t)&st->tx_descs[idx],
                                 STM32H7_ETH_DESC_STRIDE);
  if ((st->tx_descs[idx].desc3 & ETH_DMATXNDESCWBF_OWN) != 0u)
    {
      return ETH_RES(OS_BUSY);
    }

  st->tx_reserved     = true;
  st->tx_reserved_idx = idx;
  *out_dst            = st->tx_bufs + (size_t)idx * STM32H7_ETH_BUF_SIZE;
  *out_token          = (uint32_t)idx;
  return OS_RESULT_OK;
}

static os_result stm32h7_eth_tx_commit(os_eth_backend *hw,
                                       uint32_t frame_len,
                                       uint32_t token)
{
  stm32h7_eth_state *st = OS_CONTAINER_OF(hw, stm32h7_eth_state, backend);
  ETH_TypeDef *eth = st->cfg->instance;
  stm32h7_eth_desc *tdesc;
  uint8_t *buf_cpu;
  uintptr_t buf_dma;
  uint8_t idx;
  uint8_t next_idx;
  uintptr_t tail_dma;

  if (!eth_is_running(st) || !st->tx_reserved ||
      token != (uint32_t)st->tx_reserved_idx ||
      frame_len == 0u || frame_len > STM32H7_ETH_BUF_SIZE)
    {
      if (st->tx_reserved && token == (uint32_t)st->tx_reserved_idx)
        {
          st->tx_reserved = false;
        }
      return ETH_RES(OS_INVALID_ARGUMENT);
    }

  if (eth_is_dma_faulted(st))
    {
      st->tx_reserved = false;
      return ETH_RES(OS_IO_ERROR);
    }

  idx     = (uint8_t)token;
  tdesc   = &st->tx_descs[idx];
  buf_cpu = st->tx_bufs + (size_t)idx * STM32H7_ETH_BUF_SIZE;
  buf_dma = st->tx_bufs_dma + (uintptr_t)idx * STM32H7_ETH_BUF_SIZE;

  g_stm32h7_cache_ops.clean((uintptr_t)buf_cpu, align_up_32(frame_len));

  tdesc->desc0 = (uint32_t)buf_dma;
  tdesc->desc1 = 0u;
  tdesc->desc2 = ETH_DMATXNDESCRF_IOC | (frame_len & ETH_DMATXNDESCRF_B1L);
  __DMB();
  tdesc->desc3 = ETH_DMATXNDESCRF_OWN | ETH_DMATXNDESCRF_FD |
                 ETH_DMATXNDESCRF_LD | (frame_len & ETH_DMATXNDESCRF_FL);

  g_stm32h7_cache_ops.clean((uintptr_t)tdesc, STM32H7_ETH_DESC_STRIDE);
  __DSB();

  next_idx = (uint8_t)((idx + 1u) % st->tx_desc_count);
  st->tx_head     = next_idx;
  st->tx_inflight++;
  st->tx_reserved = false;

  tail_dma = st->tx_descs_dma +
             (uintptr_t)(st->tx_inflight >= st->tx_desc_count ?
                         st->tx_desc_count : next_idx) *
             STM32H7_ETH_DESC_STRIDE;

  WRITE_REG(eth->DMACTDTPR, (uint32_t)tail_dma);
  return OS_RESULT_OK;
}

static void stm32h7_eth_tx_abort(os_eth_backend *hw, uint32_t token)
{
  stm32h7_eth_state *st = OS_CONTAINER_OF(hw, stm32h7_eth_state, backend);

  if (st->tx_reserved && token == (uint32_t)st->tx_reserved_idx)
    {
      st->tx_reserved = false;
    }
}

static uint32_t stm32h7_eth_tx_reclaim_poll(os_eth_backend *hw)
{
  stm32h7_eth_state *st = OS_CONTAINER_OF(hw, stm32h7_eth_state, backend);
  uint32_t completed = 0u;

  if (!eth_is_running(st) || st->tx_descs == NULL)
    {
      return 0u;
    }

  while (st->tx_inflight > 0u)
    {
      stm32h7_eth_desc *tdesc = &st->tx_descs[st->tx_tail];
      uint32_t desc3;

      g_stm32h7_cache_ops.invalidate((uintptr_t)tdesc, STM32H7_ETH_DESC_STRIDE);
      desc3 = tdesc->desc3;
      if ((desc3 & ETH_DMATXNDESCWBF_OWN) != 0u)
        {
          break;
        }

      if ((desc3 & ETH_DMATXNDESCWBF_ES) != 0u)
        {
          os_eth_dev *owner = eth_owner(st);
          if (owner != NULL)
            {
              os_eth_backend_record_tx_error(owner);
            }
        }

      st->tx_tail = (uint8_t)((st->tx_tail + 1u) % st->tx_desc_count);
      st->tx_inflight--;
      completed++;
    }

  return completed;
}

static bool stm32h7_eth_rx_peek(os_eth_backend *hw,
                                const uint8_t **out_frame,
                                uint16_t *out_len,
                                uint32_t *out_token)
{
  stm32h7_eth_state *st = OS_CONTAINER_OF(hw, stm32h7_eth_state, backend);
  uint8_t scanned;

  if (out_frame == NULL || out_len == NULL || out_token == NULL ||
      !eth_is_running(st) || eth_is_dma_faulted(st) ||
      st->rx_descs == NULL || st->rx_bufs == NULL ||
      st->rx_peeked)
    {
      return false;
    }

  for (scanned = 0u; scanned < st->rx_desc_count; scanned++)
    {
      uint8_t idx = st->rx_head;
      stm32h7_eth_desc *rdesc = &st->rx_descs[idx];
      uint32_t desc3;
      uint16_t frame_len;
      bool valid;

      g_stm32h7_cache_ops.invalidate((uintptr_t)rdesc, STM32H7_ETH_DESC_STRIDE);
      desc3 = rdesc->desc3;
      if ((desc3 & ETH_DMARXNDESCWBF_OWN) != 0u)
        {
          return false;
        }

      frame_len = (uint16_t)(desc3 & ETH_DMARXNDESCWBF_PL);
      valid = ((desc3 & ETH_DMARXNDESCWBF_CTXT) == 0u) &&
              ((desc3 & (ETH_DMARXNDESCWBF_FD | ETH_DMARXNDESCWBF_LD)) ==
               (ETH_DMARXNDESCWBF_FD | ETH_DMARXNDESCWBF_LD)) &&
              ((desc3 & ETH_DMARXNDESCWBF_ES) == 0u) &&
              (frame_len >= STM32H7_ETH_MIN_FRAME) &&
              (frame_len <= STM32H7_ETH_MAX_FRAME) &&
              (frame_len <= STM32H7_ETH_BUF_SIZE);

      if (valid)
        {
          uint8_t *buf_cpu = st->rx_bufs + (size_t)idx * STM32H7_ETH_BUF_SIZE;
          size_t inv_bytes = align_up_32((size_t)frame_len);
          if (inv_bytes > STM32H7_ETH_BUF_SIZE)
            {
              inv_bytes = STM32H7_ETH_BUF_SIZE;
            }

          g_stm32h7_cache_ops.invalidate((uintptr_t)buf_cpu, inv_bytes);
          st->rx_peeked     = true;
          st->rx_peeked_idx = idx;
          *out_frame        = buf_cpu;
          *out_len          = frame_len;
          *out_token        = (uint32_t)idx;
          return true;
        }

      arm_rx_desc(st, idx);
      st->rx_head = (uint8_t)((idx + 1u) % st->rx_desc_count);
      kick_rx_dma(st);
      {
        os_eth_dev *owner = eth_owner(st);
        if (owner != NULL)
          {
            os_eth_backend_record_rx_drop(owner);
          }
      }
    }

  return false;
}

static void stm32h7_eth_rx_consume(os_eth_backend *hw,
                                   uint32_t token,
                                   bool delivered)
{
  stm32h7_eth_state *st = OS_CONTAINER_OF(hw, stm32h7_eth_state, backend);

  (void)delivered;

  if (!eth_is_running(st) || st->rx_descs == NULL || token >= st->rx_desc_count ||
      !st->rx_peeked || token != (uint32_t)st->rx_peeked_idx)
    {
      return;
    }

  if (eth_is_dma_faulted(st))
    {
      st->rx_peeked = false;
      return;
    }

  arm_rx_desc(st, (uint8_t)token);
  st->rx_head   = (uint8_t)((token + 1u) % st->rx_desc_count);
  st->rx_peeked = false;
  kick_rx_dma(st);
}

static os_result stm32h7_eth_mdio_read(os_eth_backend *hw,
                                       uint8_t phy_addr,
                                       uint8_t reg,
                                       uint16_t *out_val)
{
  stm32h7_eth_state *st = OS_CONTAINER_OF(hw, stm32h7_eth_state, backend);
  uint32_t reg_val = 0u;

  if (out_val == NULL || phy_addr > 31u || reg > 31u)
    {
      return ETH_RES(OS_INVALID_ARGUMENT);
    }

  if (HAL_ETH_ReadPHYRegister(&st->heth, phy_addr, reg, &reg_val) != HAL_OK)
    {
      return ETH_RES(OS_TIMEOUT);
    }

  *out_val = (uint16_t)(reg_val & 0xFFFFu);
  return OS_RESULT_OK;
}

static os_result stm32h7_eth_mdio_write(os_eth_backend *hw,
                                        uint8_t phy_addr,
                                        uint8_t reg,
                                        uint16_t val)
{
  stm32h7_eth_state *st = OS_CONTAINER_OF(hw, stm32h7_eth_state, backend);

  if (phy_addr > 31u || reg > 31u)
    {
      return ETH_RES(OS_INVALID_ARGUMENT);
    }

  if (HAL_ETH_WritePHYRegister(&st->heth, phy_addr, reg, (uint32_t)val) != HAL_OK)
    {
      return ETH_RES(OS_TIMEOUT);
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_eth_get_mac(os_eth_backend *hw, uint8_t out_mac[6])
{
  stm32h7_eth_state *st = OS_CONTAINER_OF(hw, stm32h7_eth_state, backend);

  if (out_mac == NULL)
    {
      return ETH_RES(OS_INVALID_ARGUMENT);
    }

  memcpy(out_mac, st->mac, 6u);
  return OS_RESULT_OK;
}

#ifdef CONFIG_NET_MCASTGROUP
static uint8_t eth_mcast_hash_bit(const uint8_t mac[6])
{
  uint32_t crc = UINT32_C(0xFFFFFFFF);
  uint32_t i;
  uint32_t b;
  uint8_t rev = 0u;

  for (i = 0u; i < 6u; i++)
    {
      uint8_t data = mac[i];
      for (b = 0u; b < 8u; b++)
        {
          if (((crc ^ (uint32_t)data) & 1u) != 0u)
            {
              crc = (crc >> 1) ^ UINT32_C(0xEDB88320);
            }
          else
            {
              crc >>= 1;
            }
          data >>= 1;
        }
    }

  crc = ~crc;
  for (b = 0u; b < 6u; b++)
    {
      rev = (uint8_t)((rev << 1) | ((crc >> b) & 1u));
    }

  return (uint8_t)(rev & 0x3Fu);
}

static void eth_update_mcast_hash_regs(stm32h7_eth_state *st)
{
  ETH_MACFilterConfigTypeDef filter_cfg;
  uint32_t ht[2] = { 0u, 0u };
  uint32_t i;

  for (i = 0u; i < 64u; i++)
    {
      if (st->mcast_hash_ref[i] > 0u)
        {
          ht[i >> 5] |= UINT32_C(1) << (i & 31u);
        }
    }

  (void)HAL_ETH_SetHashTable(&st->heth, ht);
  if (HAL_ETH_GetMACFilterConfig(&st->heth, &filter_cfg) == HAL_OK)
    {
      filter_cfg.HashMulticast = ((ht[0] | ht[1]) != 0u) ? ENABLE : DISABLE;
      (void)HAL_ETH_SetMACFilterConfig(&st->heth, &filter_cfg);
    }
}

static os_result stm32h7_eth_addmac(os_eth_backend *hw, const uint8_t mac[6])
{
  stm32h7_eth_state *st = OS_CONTAINER_OF(hw, stm32h7_eth_state, backend);
  uint8_t bit;

  if (mac == NULL)
    {
      return ETH_RES(OS_INVALID_ARGUMENT);
    }

  bit = eth_mcast_hash_bit(mac);
  if (st->mcast_hash_ref[bit] < UINT8_MAX)
    {
      st->mcast_hash_ref[bit]++;
    }

  if (eth_is_running(st))
    {
      eth_update_mcast_hash_regs(st);
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_eth_rmmac(os_eth_backend *hw, const uint8_t mac[6])
{
  stm32h7_eth_state *st = OS_CONTAINER_OF(hw, stm32h7_eth_state, backend);
  uint8_t bit;

  if (mac == NULL)
    {
      return ETH_RES(OS_INVALID_ARGUMENT);
    }

  bit = eth_mcast_hash_bit(mac);
  if (st->mcast_hash_ref[bit] > 0u)
    {
      st->mcast_hash_ref[bit]--;
    }

  if (eth_is_running(st))
    {
      eth_update_mcast_hash_regs(st);
    }

  return OS_RESULT_OK;
}
#endif

static os_result stm32h7_eth_shutdown(os_eth_backend *hw)
{
  stm32h7_eth_state *st = OS_CONTAINER_OF(hw, stm32h7_eth_state, backend);

  stm32h7_eth_ifdown(hw);

  if (st->irq_attached)
    {
      (void)os_device_irq_detach(st->dev, 0u);
      st->irq_attached = false;
    }

  return st->slab_leaked ? ETH_RES(OS_BUSY) : OS_RESULT_OK;
}

static const os_eth_backend_ops g_stm32h7_eth_ops =
{
  .ifup            = stm32h7_eth_ifup,
  .ifdown          = stm32h7_eth_ifdown,
  .set_link        = stm32h7_eth_set_link,
  .tx_begin        = stm32h7_eth_tx_begin,
  .tx_commit       = stm32h7_eth_tx_commit,
  .tx_abort        = stm32h7_eth_tx_abort,
  .tx_reclaim_poll = stm32h7_eth_tx_reclaim_poll,
  .rx_peek         = stm32h7_eth_rx_peek,
  .rx_consume      = stm32h7_eth_rx_consume,
  .mdio_read       = stm32h7_eth_mdio_read,
  .mdio_write      = stm32h7_eth_mdio_write,
  .get_mac         = stm32h7_eth_get_mac,
#ifdef CONFIG_NET_MCASTGROUP
  .addmac          = stm32h7_eth_addmac,
  .rmmac           = stm32h7_eth_rmmac,
#endif
  .shutdown        = stm32h7_eth_shutdown
};

static os_result stm32h7_eth_probe(
    const os_device_desc *dev,
    const struct stm32h7_eth_driver_config *cfg)
{
  const os_eth_family_config_t *fcfg;
  stm32h7_eth_state *st;
  os_result rc;

  if (dev == NULL || cfg == NULL || cfg->instance == NULL ||
      dev->family_config == NULL)
    {
      return ETH_RES(OS_INVALID_ARGUMENT);
    }

  if (dev->drv_priv == 0u)
    {
      return ETH_RES(OS_UNAVAILABLE);
    }

  fcfg = (const os_eth_family_config_t *)(uintptr_t)dev->family_config;
  if (dev->family != OS_FAMILY_ETH ||
      cfg->instance != ETH ||
      cfg->dma_master_id != STM32H7_ETH_DMA_MASTER_ID ||
      !cfg->rmii ||
      !fcfg->rmii ||
      !eth_compute_slab_bytes(fcfg->tx_desc_count, fcfg->rx_desc_count,
                              NULL, NULL, NULL, NULL) ||
      stm32h7_count_resources(dev, OS_RESOURCE_IRQ) != 1u ||
      !stm32h7_probe_check_irq(dev, 0u, ETH_IRQn))
    {
      return ETH_RES(OS_CONFIG_CONFLICT);
    }

  st = (stm32h7_eth_state *)dev->drv_priv;
  memset(st, 0, sizeof(*st));
  st->backend.ops         = &g_stm32h7_eth_ops;
  st->irq_listener.on_irq = stm32h7_eth_isr;
  st->dev                 = dev;
  st->cfg                 = cfg;
  st->tx_desc_count       = fcfg->tx_desc_count;
  st->rx_desc_count       = fcfg->rx_desc_count;

  stm32h7_syscfg_eth_interface_select(SYSCFG_ETH_RMII);
  rc = stm32h7_enable_io_compensation();
  if (rc.code != OS_OK)
    {
      goto fail;
    }

  /* Prepare MDIO CSR clock range for Stage 40 PHY probe WITHOUT DMAMR.SWR */
  st->heth.Instance = cfg->instance;
  HAL_ETH_SetMDIOClockRange(&st->heth);

  /* MAC unicast/multicast validation is owned by OS_FAMILY_ETH (eth.c) */
  if (fcfg->has_mac && fcfg->mac.data != NULL && fcfg->mac.len == 6u)
    {
      memcpy(st->mac, fcfg->mac.data, 6u);
    }
  else
    {
      derive_laa_mac_from_uid(st->mac);
    }

  WRITE_REG(cfg->instance->DMACIER, 0u);
  WRITE_REG(cfg->instance->DMACSR, STM32H7_ETH_DMACSR_MASK);
  __DSB();

  rc = os_device_irq_attach(dev, 0u, &st->irq_listener);
  if (rc.code != OS_OK)
    {
      goto fail;
    }
  st->irq_attached = true;

  rc = os_device_irq_enable(dev);
  if (rc.code != OS_OK)
    {
      goto fail;
    }

  rc = os_eth_register_device(dev, &st->backend);
  if (rc.code != OS_OK)
    {
      os_device_irq_disable(dev);
      goto fail;
    }

  return OS_RESULT_OK;

fail:
  if (st->irq_attached)
    {
      (void)os_device_irq_detach(dev, 0u);
    }
  memset(st, 0, sizeof(*st));
  return rc;
}

static uintptr_t stm32h7_eth_exclusive_mmio(
    const struct stm32h7_eth_driver_config *cfg)
{
  return (uintptr_t)cfg->instance;
}

OS_DRIVER_WITH_PRIV_EX(stm32h7_eth_driver,
                       struct stm32h7_eth_driver_config,
                       stm32h7_eth_priv_storage,
                       stm32h7_eth_probe,
                       0u,
                       1u,
                       stm32h7_eth_exclusive_mmio);
