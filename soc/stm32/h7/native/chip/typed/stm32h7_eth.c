/* STM32H7 Typed Ethernet MAC Driver (HAL Control Plane + 32B DSL_128BIT Ring Data Plane)
 *
 * Architecture & Silicon Contract (RM0433 / RM0468, designs/eth.md §1.2 & §3):
 *  - Stage 30 probe(): SYSCFG RMII/MII select + IO compensation +
 *    HAL_ETH_SetMDIOClockRange() + MAC derivation (DTB or deterministic LAA
 *    from 96-bit UID) + IRQ attach (masked) + os_eth_backend_register().
 *    NEVER runs DMAMR.SWR before Stage 40 PHY reset establishes 50 MHz RMII
 *    REF_CLK.
 *  - Control plane uses ST official HAL_ETH_* (HAL_ETH_Init,
 *    HAL_ETH_SetMDIOClockRange, HAL_ETH_ReadPHYRegister,
 *    HAL_ETH_WritePHYRegister, HAL_ETH_GetMACConfig, HAL_ETH_SetMACConfig,
 *    HAL_ETH_GetMACFilterConfig, HAL_ETH_SetMACFilterConfig,
 *    HAL_ETH_SetHashTable) for clarity and vendor silicon alignment.
 *  - Data-plane takeover in ifup(): allocates single contiguous 32B-aligned
 *    D2_SRAM slab via os_dma_alloc(STM32H7_ETH_DMA_MASTER_ID, ...), calls
 *    HAL_ETH_Init() using small static dummy descriptor arrays in drv_priv,
 *    then IMMEDIATELY overrides DMACCR.DSL = ETH_DMACCR_DSL_128BIT (16B DW
 *    EQOS descriptor + 16B pad = 32B = 1 Cortex-M7 D-Cache line) and programs
 *    our self-managed D2_SRAM descriptor rings, then starts DMA engines and
 *    unmasks ETH_IRQn. This minimal takeover is required because ST's HAL_ETH
 *    hardcodes 24B ETH_DMADescTypeDef (16B HW + 8B SW, DSL_64BIT) which
 *    straddles 32B Cortex-M7 D-Cache lines.
 *  - Runtime data path NEVER calls HAL_ETH_Transmit*, HAL_ETH_ReadData,
 *    HAL_ETH_ReleaseRxPacket, HAL_ETH_Start*, or HAL_ETH_IRQHandler.
 *  - ifdown(): masks ETH_IRQn, stops MAC/DMA cleanly, and frees the entire
 *    D2_SRAM slab via os_dma_free().
 */
#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/eth.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_cache.h>
#include <arch/chip/stm32h7_eth.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define STM32H7_ETH_DESC_STRIDE   32u
#define STM32H7_ETH_BUF_SIZE      1536u /* 48 * 32B cache lines, >= 1522B + pad */
#define STM32H7_ETH_MIN_DESC      2u
#define STM32H7_ETH_MAX_DESC      16u
#define STM32H7_ETH_MIN_FRAME     14u
#define STM32H7_ETH_MAX_FRAME     1518u /* 1514B standard + optional 4B 802.1Q */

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

typedef struct stm32h7_eth_state
{
  os_eth_backend                    backend;
  os_irq_listener                   irq_listener;
  const os_device_desc             *dev;
  const struct stm32h7_eth_driver_config *cfg;
  os_eth_dev                       *eth_dev;

  /* Control-plane ST HAL handle, scratch MAC config, and tiny dummy descriptor
   * arrays used solely during HAL_ETH_Init() before the data plane takes over
   * with 32B cache-line-aligned DSL_128BIT rings in D2_SRAM.
   */
  ETH_HandleTypeDef                 heth;
  ETH_MACConfigTypeDef              mac_cfg;
  ETH_DMADescTypeDef                hal_dummy_tx[ETH_TX_DESC_CNT];
  ETH_DMADescTypeDef                hal_dummy_rx[ETH_RX_DESC_CNT];

  /* Dynamic D2_SRAM slab owned between ifup() and ifdown() */
  uint8_t                          *dma_slab_cpu;
  uintptr_t                         dma_slab_dma;
  size_t                            dma_slab_bytes;

  stm32h7_eth_desc                 *tx_descs;
  uintptr_t                         tx_descs_dma;
  stm32h7_eth_desc                 *rx_descs;
  uintptr_t                         rx_descs_dma;
  uint8_t                          *tx_bufs;
  uintptr_t                         tx_bufs_dma;
  uint8_t                          *rx_bufs;
  uintptr_t                         rx_bufs_dma;

  uint8_t                           mac[6];
  uint16_t                          mtu;
  uint8_t                           tx_desc_count;
  uint8_t                           rx_desc_count;
  bool                              rmii;

  /* Ring cursors */
  uint8_t                           tx_head;
  uint8_t                           tx_tail;
  uint8_t                           tx_inflight;
  bool                              tx_reserved;
  uint8_t                           tx_reserved_idx;
  uint8_t                           rx_head;
  bool                              rx_peeked;
  uint8_t                           rx_peeked_idx;

#ifdef CONFIG_NET_MCASTGROUP
  uint8_t                           mcast_hash_ref[64];
#endif

  bool                              probed;
  bool                              irq_attached;
  bool                              running;
  bool                              link_up;
  spinlock_t                        lock;
} stm32h7_eth_state;

_Static_assert(sizeof(stm32h7_eth_state) <= sizeof(stm32h7_eth_priv_storage),
               "stm32h7_eth_priv_storage too small");
_Static_assert(_Alignof(stm32h7_eth_state) <= _Alignof(stm32h7_eth_priv_storage),
               "stm32h7_eth_priv_storage alignment insufficient");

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

static void arm_rx_desc_locked(stm32h7_eth_state *st, uint8_t idx)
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

static void stm32h7_eth_stop_dma_sync(ETH_TypeDef *eth)
{
  uint32_t start_ms;

  WRITE_REG(eth->DMACIER, 0u);
  CLEAR_BIT(eth->DMACTCR, ETH_DMACTCR_ST);
  CLEAR_BIT(eth->DMACRCR, ETH_DMACRCR_SR);
  CLEAR_BIT(eth->MACCR, ETH_MACCR_RE);
  SET_BIT(eth->MTLTQOMR, ETH_MTLTQOMR_FTQ);
  CLEAR_BIT(eth->MACCR, ETH_MACCR_TE);

  /* Poll live DMA Debug Status Register until both TX and RX engines stop */
  start_ms = HAL_GetTick();
  while (((READ_REG(eth->DMADSR) & (ETH_DMADSR_TPS | ETH_DMADSR_RPS)) != 0u) &&
         ((HAL_GetTick() - start_ms) < 5u))
    {
    }

  WRITE_REG(eth->DMACSR,
            ETH_DMACSR_NIS | ETH_DMACSR_AIS | ETH_DMACSR_FBE |
            ETH_DMACSR_RBU | ETH_DMACSR_RI | ETH_DMACSR_TI |
            ETH_DMACSR_TBU | ETH_DMACSR_TPS | ETH_DMACSR_RPS);
  __DSB();
}

static void kick_rx_dma(stm32h7_eth_state *st)
{
  ETH_TypeDef *eth = st->cfg->instance;

  __DSB();
  if ((READ_REG(eth->DMACSR) & ETH_DMACSR_RBU) != 0u)
    {
      /* Self-heal RX Buffer Unavailable suspend state before tail poll */
      WRITE_REG(eth->DMACSR, ETH_DMACSR_RBU | ETH_DMACSR_AIS);
    }

  /* Tail pointer one slot past end of ring lets DW EQOS use all rx_desc_count
   * descriptors without false curr==tail stop, and every write triggers poll.
   */
  WRITE_REG(eth->DMACRDTPR,
            (uint32_t)(st->rx_descs_dma +
                       (uintptr_t)st->rx_desc_count * STM32H7_ETH_DESC_STRIDE));
}

static void stm32h7_eth_isr(os_irq_listener *self)
{
  stm32h7_eth_state *st = OS_CONTAINER_OF(self, stm32h7_eth_state, irq_listener);
  ETH_TypeDef *eth;
  uint32_t dmacsr;
  uint32_t ack;

  if (!st->running || st->cfg == NULL || st->cfg->instance == NULL)
    {
      return;
    }

  eth = st->cfg->instance;
  dmacsr = READ_REG(eth->DMACSR);
  ack = dmacsr & (ETH_DMACSR_RI | ETH_DMACSR_TI | ETH_DMACSR_RBU |
                  ETH_DMACSR_FBE | ETH_DMACSR_NIS | ETH_DMACSR_AIS);

  if (ack != 0u)
    {
      WRITE_REG(eth->DMACSR, ack);
    }

  if ((dmacsr & ETH_DMACSR_FBE) != 0u)
    {
      /* Prevent fatal bus error IRQ storm and surface error counters */
      CLEAR_BIT(eth->DMACIER, ETH_DMACIER_FBEE);
      if (st->eth_dev != NULL)
        {
          os_eth_backend_record_tx_error(st->eth_dev);
          os_eth_backend_record_rx_drop(st->eth_dev);
        }
    }

  if ((dmacsr & (ETH_DMACSR_RI | ETH_DMACSR_RBU)) != 0u)
    {
      if (st->eth_dev != NULL)
        {
          os_eth_backend_notify_rx(st->eth_dev);
        }
    }

  if ((dmacsr & ETH_DMACSR_TI) != 0u)
    {
      if (st->eth_dev != NULL)
        {
          /* Trigger thread-context bridge_reclaim -> tx_reclaim_poll() */
          os_eth_backend_notify_tx_done(st->eth_dev, 0u);
        }
    }
}

static os_result stm32h7_eth_ifup(os_eth_backend *hw)
{
  stm32h7_eth_state *st = OS_CONTAINER_OF(hw, stm32h7_eth_state, backend);
  ETH_TypeDef *eth = st->cfg->instance;
  size_t total_bytes;
  size_t tx_descs_bytes;
  size_t rx_descs_bytes;
  size_t tx_bufs_bytes;
  os_result rc;
  uint8_t i;

  if (st->running)
    {
      return OS_RESULT_OK;
    }

  tx_descs_bytes = (size_t)st->tx_desc_count * STM32H7_ETH_DESC_STRIDE;
  rx_descs_bytes = (size_t)st->rx_desc_count * STM32H7_ETH_DESC_STRIDE;
  tx_bufs_bytes  = (size_t)st->tx_desc_count * STM32H7_ETH_BUF_SIZE;
  total_bytes    = tx_descs_bytes + rx_descs_bytes +
                   tx_bufs_bytes +
                   (size_t)st->rx_desc_count * STM32H7_ETH_BUF_SIZE;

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
      st->dma_slab_bytes = 0u;
      return rc;
    }

  st->dma_slab_bytes = total_bytes;
  st->tx_descs       = (stm32h7_eth_desc *)st->dma_slab_cpu;
  st->tx_descs_dma   = st->dma_slab_dma;
  st->rx_descs       = (stm32h7_eth_desc *)(st->dma_slab_cpu + tx_descs_bytes);
  st->rx_descs_dma   = st->dma_slab_dma + (uintptr_t)tx_descs_bytes;
  st->tx_bufs        = st->dma_slab_cpu + tx_descs_bytes + rx_descs_bytes;
  st->tx_bufs_dma    = st->dma_slab_dma + (uintptr_t)(tx_descs_bytes + rx_descs_bytes);
  st->rx_bufs        = st->tx_bufs + tx_bufs_bytes;
  st->rx_bufs_dma    = st->tx_bufs_dma + (uintptr_t)tx_bufs_bytes;

  /* Control-plane HAL_ETH_Init() runs DMAMR.SWR (50 MHz REF_CLK is live after
   * Stage 40 PHY reset), sets RMII/MII + MAC/MTL/DMA defaults, ACS+CST FCS
   * strip, and programs MACA0HR/MACA0LR. Uses small dummy descriptor arrays in
   * drv_priv so HAL's hardcoded 24B-stride init never touches our 32B D2_SRAM
   * rings (DMA engines remain stopped throughout HAL_ETH_Init).
   */
  memset(&st->heth, 0, sizeof(st->heth));
  memset(st->hal_dummy_tx, 0, sizeof(st->hal_dummy_tx));
  memset(st->hal_dummy_rx, 0, sizeof(st->hal_dummy_rx));
  st->heth.Instance            = eth;
  st->heth.Init.MACAddr        = st->mac;
  st->heth.Init.MediaInterface = st->rmii ? HAL_ETH_RMII_MODE : HAL_ETH_MII_MODE;
  st->heth.Init.TxDesc         = st->hal_dummy_tx;
  st->heth.Init.RxDesc         = st->hal_dummy_rx;
  st->heth.Init.RxBuffLen      = STM32H7_ETH_BUF_SIZE;

  if (HAL_ETH_Init(&st->heth) != HAL_OK)
    {
      st->heth.Instance = eth;
      HAL_ETH_SetMDIOClockRange(&st->heth);
      (void)os_dma_free(st->dma_slab_cpu);
      st->dma_slab_cpu   = NULL;
      st->dma_slab_dma   = 0u;
      st->dma_slab_bytes = 0u;
      st->tx_descs       = NULL;
      st->rx_descs       = NULL;
      st->tx_bufs        = NULL;
      st->rx_bufs        = NULL;
      return ETH_RES(OS_TIMEOUT);
    }

  /* Data-plane takeover: override HAL_ETH's hardcoded DSL_64BIT (24B stride)
   * with DSL_128BIT (16B DW EQOS descriptor + 16B skip = 32B = 1 Cortex-M7
   * D-Cache line) before programming our dynamically allocated D2_SRAM rings.
   */
  MODIFY_REG(eth->DMACCR, ETH_DMACCR_DSL, ETH_DMACCR_DSL_128BIT);

  /* Zero and clean TX descriptor ring */
  memset(st->tx_descs, 0, tx_descs_bytes);
  g_stm32h7_cache_ops.clean((uintptr_t)st->tx_descs, tx_descs_bytes);

  WRITE_REG(eth->DMACTDRLR, (uint32_t)(st->tx_desc_count - 1u));
  WRITE_REG(eth->DMACTDLAR, (uint32_t)st->tx_descs_dma);
  WRITE_REG(eth->DMACTDTPR, (uint32_t)st->tx_descs_dma);

  /* Arm all RX descriptors with invalidated D2_SRAM buffers */
  memset(st->rx_descs, 0, rx_descs_bytes);
  for (i = 0u; i < st->rx_desc_count; i++)
    {
      arm_rx_desc_locked(st, i);
    }

  __DSB();
  WRITE_REG(eth->DMACRDRLR, (uint32_t)(st->rx_desc_count - 1u));
  WRITE_REG(eth->DMACRDLAR, (uint32_t)st->rx_descs_dma);
  WRITE_REG(eth->DMACRDTPR,
            (uint32_t)(st->rx_descs_dma +
                       (uintptr_t)st->rx_desc_count * STM32H7_ETH_DESC_STRIDE));

  st->tx_head         = 0u;
  st->tx_tail         = 0u;
  st->tx_inflight     = 0u;
  st->tx_reserved     = false;
  st->tx_reserved_idx = 0u;
  st->rx_head         = 0u;
  st->rx_peeked       = false;
  st->rx_peeked_idx   = 0u;
  st->link_up         = false;

#ifdef CONFIG_NET_MCASTGROUP
  /* Preserve and reprogram any previously registered multicast filters */
  eth_update_mcast_hash_regs(st);
#endif

  /* Clear stale DMA status and enable normal + abnormal summary interrupts */
  WRITE_REG(eth->DMACSR,
            ETH_DMACSR_NIS | ETH_DMACSR_AIS | ETH_DMACSR_FBE |
            ETH_DMACSR_RBU | ETH_DMACSR_RI | ETH_DMACSR_TI |
            ETH_DMACSR_TBU | ETH_DMACSR_TPS | ETH_DMACSR_RPS);
  WRITE_REG(eth->DMACIER,
            ETH_DMACIER_NIE | ETH_DMACIER_AIE | ETH_DMACIER_RIE |
            ETH_DMACIER_TIE | ETH_DMACIER_RBUE | ETH_DMACIER_FBEE);

  /* Arm DMA engines only; MACCR.TE|RE stay disabled until set_link(true) */
  SET_BIT(eth->DMACTCR, ETH_DMACTCR_ST);
  SET_BIT(eth->DMACRCR, ETH_DMACRCR_SR);

  st->running = true;

  rc = os_device_irq_enable(st->dev);
  if (rc.code != OS_OK)
    {
      st->running = false;
      stm32h7_eth_stop_dma_sync(eth);
      (void)os_dma_free(st->dma_slab_cpu);
      st->dma_slab_cpu   = NULL;
      st->dma_slab_dma   = 0u;
      st->dma_slab_bytes = 0u;
      st->tx_descs       = NULL;
      st->rx_descs       = NULL;
      st->tx_bufs        = NULL;
      st->rx_bufs        = NULL;
      return rc;
    }

  return OS_RESULT_OK;
}

static void stm32h7_eth_ifdown(os_eth_backend *hw)
{
  stm32h7_eth_state *st = OS_CONTAINER_OF(hw, stm32h7_eth_state, backend);
  ETH_TypeDef *eth = st->cfg->instance;
  uint8_t *slab_to_free;
  irqstate_t flags;

  os_device_irq_disable(st->dev);

  flags = spin_lock_irqsave(&st->lock);
  st->running     = false;
  st->link_up     = false;
  st->tx_reserved = false;
  st->rx_peeked   = false;
  st->tx_inflight = 0u;
  st->tx_head     = 0u;
  st->tx_tail     = 0u;
  st->rx_head     = 0u;
  slab_to_free    = st->dma_slab_cpu;
  st->dma_slab_cpu   = NULL;
  st->dma_slab_dma   = 0u;
  st->dma_slab_bytes = 0u;
  st->tx_descs       = NULL;
  st->rx_descs       = NULL;
  st->tx_bufs        = NULL;
  st->rx_bufs        = NULL;
  spin_unlock_irqrestore(&st->lock, flags);

  /* Quiesce TX+RX DMA and MAC cleanly before returning D2_SRAM to DMA heap */
  stm32h7_eth_stop_dma_sync(eth);

  if (slab_to_free != NULL)
    {
      (void)os_dma_free(slab_to_free);
    }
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

  if (!st->running)
    {
      st->link_up = status->link_up;
      return OS_RESULT_OK;
    }

  if (status->link_up)
    {
      /* Pause MAC TX/RX before changing speed/duplex per RM0433 / RM0468 */
      CLEAR_BIT(eth->MACCR, ETH_MACCR_TE | ETH_MACCR_RE);

      if (HAL_ETH_GetMACConfig(&st->heth, &st->mac_cfg) != HAL_OK)
        {
          st->link_up = false;
          return ETH_RES(OS_IO_ERROR);
        }

      st->mac_cfg.Speed      = (status->speed_mbps >= 100u) ?
                               ETH_SPEED_100M : ETH_SPEED_10M;
      st->mac_cfg.DuplexMode = status->full_duplex ?
                               ETH_FULLDUPLEX_MODE : ETH_HALFDUPLEX_MODE;

      if (HAL_ETH_SetMACConfig(&st->heth, &st->mac_cfg) != HAL_OK)
        {
          st->link_up = false;
          return ETH_RES(OS_IO_ERROR);
        }

      SET_BIT(eth->MTLTQOMR, ETH_MTLTQOMR_FTQ);
      {
        uint32_t ftq_start = HAL_GetTick();
        while ((READ_BIT(eth->MTLTQOMR, ETH_MTLTQOMR_FTQ) != 0u) &&
               ((HAL_GetTick() - ftq_start) < 2u))
          {
          }
      }
      SET_BIT(eth->MACCR, ETH_MACCR_TE | ETH_MACCR_RE);
      st->link_up = true;
    }
  else
    {
      CLEAR_BIT(eth->MACCR, ETH_MACCR_TE | ETH_MACCR_RE);
      st->link_up = false;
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

  if (!st->running || st->tx_descs == NULL || st->tx_bufs == NULL)
    {
      return ETH_RES(OS_UNAVAILABLE);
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

  if (!st->running || !st->tx_reserved || token != (uint32_t)st->tx_reserved_idx ||
      frame_len == 0u || frame_len > STM32H7_ETH_BUF_SIZE)
    {
      if (st->tx_reserved && token == (uint32_t)st->tx_reserved_idx)
        {
          st->tx_reserved = false;
        }

      return ETH_RES(OS_INVALID_ARGUMENT);
    }

  idx     = (uint8_t)token;
  tdesc   = &st->tx_descs[idx];
  buf_cpu = st->tx_bufs + (size_t)idx * STM32H7_ETH_BUF_SIZE;
  buf_dma = st->tx_bufs_dma + (uintptr_t)idx * STM32H7_ETH_BUF_SIZE;

  /* 1. Clean TX frame buffer cache lines */
  g_stm32h7_cache_ops.clean((uintptr_t)buf_cpu, align_up_32(frame_len));

  /* 2. Populate 32B TX normal descriptor (CRC+Pad auto-inserted by MAC, CIC=0) */
  tdesc->desc0 = (uint32_t)buf_dma;
  tdesc->desc1 = 0u;
  tdesc->desc2 = ETH_DMATXNDESCRF_IOC | (frame_len & ETH_DMATXNDESCRF_B1L);
  __DMB();
  tdesc->desc3 = ETH_DMATXNDESCRF_OWN | ETH_DMATXNDESCRF_FD |
                 ETH_DMATXNDESCRF_LD | (frame_len & ETH_DMATXNDESCRF_FL);

  /* 3. Clean 32B descriptor cache line and issue memory barrier */
  g_stm32h7_cache_ops.clean((uintptr_t)tdesc, STM32H7_ETH_DESC_STRIDE);
  __DSB();

  next_idx = (uint8_t)((idx + 1u) % st->tx_desc_count);
  st->tx_head     = next_idx;
  st->tx_inflight++;
  st->tx_reserved = false;

  /* Avoid curr==tail stall when all TX slots are simultaneously queued */
  if (st->tx_inflight >= st->tx_desc_count)
    {
      tail_dma = st->tx_descs_dma +
                 (uintptr_t)st->tx_desc_count * STM32H7_ETH_DESC_STRIDE;
    }
  else
    {
      tail_dma = st->tx_descs_dma +
                 (uintptr_t)next_idx * STM32H7_ETH_DESC_STRIDE;
    }

  /* 4. Kick TX DMA tail pointer */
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

  if (!st->running || st->tx_descs == NULL)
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

      if ((desc3 & ETH_DMATXNDESCWBF_ES) != 0u && st->eth_dev != NULL)
        {
          os_eth_backend_record_tx_error(st->eth_dev);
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
      !st->running || st->rx_descs == NULL || st->rx_bufs == NULL)
    {
      return false;
    }

  if (st->rx_peeked)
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

      /* MACCR.ACS and MACCR.CST are both enabled by HAL_ETH_Init(), so the
       * hardware strips the 4-byte FCS before writing Packet Length to RDES3.
       */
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

      /* Drop malformed/fragmented/error descriptor in place and rearm */
      arm_rx_desc_locked(st, idx);
      st->rx_head = (uint8_t)((idx + 1u) % st->rx_desc_count);
      kick_rx_dma(st);
      if (st->eth_dev != NULL)
        {
          os_eth_backend_record_rx_drop(st->eth_dev);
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

  if (!st->running || st->rx_descs == NULL || token >= st->rx_desc_count ||
      !st->rx_peeked || token != (uint32_t)st->rx_peeked_idx)
    {
      return;
    }

  arm_rx_desc_locked(st, (uint8_t)token);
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
  /* DW EQOS uses upper 6 bits of bit-reversed CRC32 */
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

  if (st->running)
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

  if (st->running)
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

  st->eth_dev = NULL;
  st->probed  = false;
  return OS_RESULT_OK;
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

  fcfg = (const os_eth_family_config_t *)dev->family_config;
  if (fcfg->tx_desc_count < STM32H7_ETH_MIN_DESC ||
      fcfg->tx_desc_count > STM32H7_ETH_MAX_DESC ||
      fcfg->rx_desc_count < STM32H7_ETH_MIN_DESC ||
      fcfg->rx_desc_count > STM32H7_ETH_MAX_DESC)
    {
      return ETH_RES(OS_CONFIG_CONFLICT);
    }

  st = (stm32h7_eth_state *)dev->drv_priv;
  memset(st, 0, sizeof(*st));
  st->lock                  = SP_UNLOCKED;
  st->backend.ops           = &g_stm32h7_eth_ops;
  st->irq_listener.on_irq   = stm32h7_eth_isr;
  st->dev                   = dev;
  st->cfg                   = cfg;
  st->rmii                  = cfg->rmii;
  st->mtu                   = fcfg->mtu;
  st->tx_desc_count         = fcfg->tx_desc_count;
  st->rx_desc_count         = fcfg->rx_desc_count;

  /* 1. SYSCFG PHY interface selection (RMII) + high-speed IO compensation.
   *    RCC AHB1ENR (ETH1MAC|ETH1TX|ETH1RX = 0x00038000) is already enabled by
   *    boot.c RCC resources and kept alive (OS_FAMILY_ETH is resident).
   */
  stm32h7_syscfg_eth_interface_select(
      st->rmii ? SYSCFG_ETH_RMII : SYSCFG_ETH_MII);
  stm32h7_enable_io_compensation();

  /* 2. Prepare MDIO CSR clock range for Stage 40 PHY probe WITHOUT running
   *    DMAMR.SWR (50 MHz REF_CLK arrives after Stage 40 PHY hardware reset).
   */
  st->heth.Instance = cfg->instance;
  HAL_ETH_SetMDIOClockRange(&st->heth);

  /* 3. Resolve MAC address (explicit DTB unicast or deterministic UID LAA) */
  if (fcfg->has_mac && fcfg->mac.data != NULL && fcfg->mac.len == 6u)
    {
      memcpy(st->mac, fcfg->mac.data, 6u);
      if ((st->mac[0] & 0x01u) != 0u)
        {
          return ETH_RES(OS_CONFIG_CONFLICT);
        }
    }
  else
    {
      derive_laa_mac_from_uid(st->mac);
    }

  /* 4. Attach ETH_IRQn = 61 via shared IRQ Provider (remains masked until ifup) */
  rc = os_device_irq_attach(dev, 0u, &st->irq_listener);
  if (rc.code != OS_OK)
    {
      memset(st, 0, sizeof(*st));
      return rc;
    }
  st->irq_attached = true;

  /* 5. Register MAC backend with OS_FAMILY_ETH (exposes MDIO to Stage 40 PHY;
   *    netdev registration is deferred until Stage 40 os_eth_attach_phy()).
   */
  st->eth_dev = os_eth_backend_register(dev, &st->backend);
  if (st->eth_dev == NULL)
    {
      (void)os_device_irq_detach(dev, 0u);
      memset(st, 0, sizeof(*st));
      return ETH_RES(OS_CONFIG_CONFLICT);
    }

  st->probed = true;
  return OS_RESULT_OK;
}

OS_DRIVER_WITH_PRIV(stm32h7_eth_driver,
                    struct stm32h7_eth_driver_config,
                    stm32h7_eth_priv_storage,
                    stm32h7_eth_probe);
