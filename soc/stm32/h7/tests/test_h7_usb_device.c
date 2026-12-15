/* STM32H7 USB OTG Device Backend (ST LL Plan A) — Faithful DWC2 Silicon Mock
 * and White-Box Regression Suite (Waves 3 + Silicon Audit A1-A10 / B1-B4).
 *
 * Exports: void run_h7_usb_device_tests(void);
 */

#include "h7_test_common.h"

#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <nuttx/typed/backend/usb_dev.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/provider.h>
#include <nuttx/typed/types.h>
#include <nuttx/typed/usb_spec.h>
#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_usb_device.h>
#include <arch/chip/stm32h7_variant.h>

#define H7_MOCK_CUSTOM_LL_USB 1
#include <stm32h7xx_ll_usb.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Exported entrypoint called by run_h7_bus_net_usb_tests() */
void run_h7_usb_device_tests(void);

/* Dual H743 controller instances (HS + FS) so both H723 and H743 paths compile */
static USB_OTG_GlobalTypeDef g_usb_regs[2];
static USB_OTG_GlobalTypeDef g_usb_bogus;

#define USB_OTG_HS   (&g_usb_regs[0])
#define USB2_OTG_FS  (&g_usb_regs[1])
#define USB_OTG_FS   USB2_OTG_FS

static uint8_t g_usb_port_sentinel;
static _Alignas(32) uint8_t g_usb_heap_pool[4][1024];

#define USB_MOCK_RX_QUEUE_CAP 8u
#define USB_MOCK_TX_LOG_CAP   256u

typedef struct usb_mock_rx_entry
{
  uint32_t grxstsp;
  uint8_t  data[64];
  uint16_t len;
} usb_mock_rx_entry;

typedef void (*usb_mock_cb_reset_t)(os_usb_speed speed);
typedef void (*usb_mock_cb_ep_t)(uint8_t ep_addr, uint32_t xferred);
typedef void (*usb_mock_cb_void_t)(void);

static struct
{
  /* LL call counters & sequencing */
  uint32_t            clear_stall_calls;
  uint32_t            deactivate_ep_calls;
  uint32_t            ep0_out_start_xfer_calls;
  uint8_t             last_dev_addr;
  uint32_t            rx_flush_writes;
  uint32_t            tx_flush_writes;
  uint32_t            last_tx_flush_num;
  uint32_t            csrst_writes;
  bool                csrst_saw_sdis;
  bool                csrst_saw_pwrdwn_zero;
  bool                csrst_saw_gint_off;
  bool                sdis_before_dev_init;
  bool                sdis_during_fifo_prog;
  bool                sdis_during_irq_attach;
  bool                act_ep_saw_clean_epint;
  bool                act_ep_saw_clean_empmsk;
  uint32_t            sgonak_writes;
  uint32_t            cgonak_writes;
  uint32_t            in_sd0pid_writes[9];
  uint32_t            in_soddfrm_writes[9];
  uint32_t            out_sd0pid_writes[9];
  uint32_t            in_epdis_with_stall_writes[9];
  uint32_t            grstctl_reads_after_csrst;

  /* Silicon write discipline violation counters (MUST remain 0) */
  uint32_t            epctl_rmw_violations;
  uint32_t            epena_echo_violations;
  uint32_t            flush_while_ep_active_violations;
  uint32_t            dp_pullup_glitch_violations;

  /* Fault injection switches */
  bool                usb33_rdy_timeout;
  bool                stuck_tx_flush;
  bool                stuck_ahbidl;
  bool                stuck_epdis;
  bool                stuck_epdis_sets_epdisd;
  bool                latch_in_xfrc_on_epdis;
  uint32_t            epdis_delay_polls;
  uint32_t            in_epdis_pending_polls[2][9];
  bool                stuck_in_nak;
  bool                stuck_boutnakeff;
  bool                defer_boutnakeff_until_rx_empty;
  bool                clear_out_epena_on_sgonak;
  uint8_t             clear_out_epena_epnum;
  bool                sgonak_pending[2];
  bool                core_init_fail;
  bool                resolve_fail;
  bool                alloc_bad_dma_addr;
  uintptr_t           alloc_override_dma_addr;
  bool                irq_attach_fail;

  /* DMA & NVIC tracking */
  uint32_t            dma_alloc_calls;
  uint32_t            dma_free_calls;
  uint32_t            dma_sync_calls;
  uint32_t            nvic_pend_calls;
  IRQn_Type           nvic_pend_last_irqn;
  bool                nvic_pending_flag;

  /* Upcall tracking & optional hooks */
  uint32_t            on_reset_calls;
  os_usb_speed        last_reset_speed;
  uint32_t            on_disconnect_calls;
  uint32_t            on_suspend_calls;
  uint32_t            on_resume_calls;
  uint32_t            on_setup_calls;
  uint8_t             last_slave_setup[8];
  uint32_t            on_setup_dma_calls;
  uintptr_t           last_setup_bus_addr;
  uint32_t            on_ep_in_done_calls;
  uint8_t             last_ep_in_addr;
  uint32_t            last_ep_in_xferred;
  uint32_t            on_ep_out_done_calls;
  uint8_t             last_ep_out_addr;
  uint32_t            last_ep_out_xferred;
  usb_mock_cb_reset_t cb_on_reset;
  usb_mock_cb_ep_t    cb_on_ep_in_done;
  usb_mock_cb_void_t  cb_on_disconnect;

  /* Slave FIFO queues */
  usb_mock_rx_entry   rx_q[USB_MOCK_RX_QUEUE_CAP];
  uint32_t            rx_q_head;
  uint32_t            rx_q_count;
  uint8_t             rx_cur_pkt[64];
  uint16_t            rx_cur_off;
  uint16_t            rx_cur_len;
  uint8_t             tx_log[USB_MOCK_TX_LOG_CAP];
  uint32_t            tx_log_len;

  /* Clock / speed / registration */
  uint32_t            usb_clk_source;
  uint32_t            crs_sync_calls;
  uint32_t            crs_sync_last_src;
  uint8_t             dev_speed;
  os_usb_udc_backend *registered_hw;
} g_usb_mock;

#define USB_MOCK_CLK_HSI48 0u
#define USB_MOCK_CLK_PLL3  2u

static void usb_mock_reset(void)
{
  h7_mock_env_reset();
  g_h7_mock.clk_rate_hz = UINT64_C(48000000);
  memset(g_usb_regs, 0, sizeof(g_usb_regs));
  memset(&g_usb_bogus, 0, sizeof(g_usb_bogus));
  memset(&g_usb_mock, 0, sizeof(g_usb_mock));
  g_usb_mock.usb_clk_source = USB_MOCK_CLK_HSI48;
  g_usb_mock.dev_speed      = USBD_FS_SPEED;
  g_usb_regs[0].GRSTCTL     = USB_OTG_GRSTCTL_AHBIDL;
  g_usb_regs[1].GRSTCTL     = USB_OTG_GRSTCTL_AHBIDL;
}

static void usb_mock_push_rx_pkt(USB_OTG_GlobalTypeDef *u,
                                 uint8_t epnum,
                                 uint32_t pktsts,
                                 const uint8_t *data,
                                 uint16_t len)
{
  uint32_t slot;
  usb_mock_rx_entry *e;

  if (g_usb_mock.rx_q_count >= USB_MOCK_RX_QUEUE_CAP || len > 64u)
    {
      return;
    }

  slot = (g_usb_mock.rx_q_head + g_usb_mock.rx_q_count) % USB_MOCK_RX_QUEUE_CAP;
  e = &g_usb_mock.rx_q[slot];
  e->grxstsp = ((uint32_t)epnum & USB_OTG_GRXSTSP_EPNUM) |
               (((uint32_t)len << USB_OTG_GRXSTSP_BCNT_Pos) & USB_OTG_GRXSTSP_BCNT) |
               ((pktsts << USB_OTG_GRXSTSP_PKTSTS_Pos) & USB_OTG_GRXSTSP_PKTSTS);
  e->len = len;
  if (len > 0u && data != NULL)
    {
      memcpy(e->data, data, len);
    }
  g_usb_mock.rx_q_count++;
  u->GINTSTS |= USB_OTG_GINTSTS_RXFLVL;
}

static int usb_mock_inst_index(uintptr_t a)
{
  int k;

  for (k = 0; k < 2; k++)
    {
      uintptr_t base = (uintptr_t)&g_usb_regs[k];
      if (a >= base && a < base + sizeof(USB_OTG_GlobalTypeDef))
        {
          return k;
        }
    }
  return -1;
}

static uint32_t usb_mock_on_read_reg(const volatile uint32_t *reg)
{
  int idx = usb_mock_inst_index((uintptr_t)reg);

  if (idx >= 0)
    {
      USB_OTG_GlobalTypeDef *u = &g_usb_regs[idx];
      uint32_t i;

      if (reg == &u->GRXSTSP)
        {
          if (g_usb_mock.rx_q_count > 0u)
            {
              usb_mock_rx_entry *e = &g_usb_mock.rx_q[g_usb_mock.rx_q_head];
              uint32_t val = e->grxstsp;
              g_usb_mock.rx_cur_len = e->len;
              g_usb_mock.rx_cur_off = 0u;
              if (e->len > 0u)
                {
                  memcpy(g_usb_mock.rx_cur_pkt, e->data, e->len);
                }
              g_usb_mock.rx_q_head = (g_usb_mock.rx_q_head + 1u) % USB_MOCK_RX_QUEUE_CAP;
              g_usb_mock.rx_q_count--;
              if (g_usb_mock.rx_q_count == 0u)
                {
                  u->GINTSTS &= ~USB_OTG_GINTSTS_RXFLVL;
                  if (g_usb_mock.sgonak_pending[idx] && !g_usb_mock.stuck_boutnakeff)
                    {
                      g_usb_mock.sgonak_pending[idx] = false;
                      u->GINTSTS |= USB_OTG_GINTSTS_BOUTNAKEFF;
                    }
                }
              return val;
            }
        }

      if (reg == &u->GRSTCTL)
        {
          if (g_usb_mock.csrst_writes > 0u)
            {
              g_usb_mock.grstctl_reads_after_csrst++;
            }
          return *reg;
        }

      for (i = 1u; i < 9u; i++)
        {
          if (reg == &u->mock_inep[i].DIEPCTL &&
              g_usb_mock.in_epdis_pending_polls[idx][i] > 0u)
            {
              g_usb_mock.in_epdis_pending_polls[idx][i]--;
              if (g_usb_mock.in_epdis_pending_polls[idx][i] == 0u)
                {
                  u->mock_inep[i].DIEPCTL &= ~USB_OTG_DIEPCTL_EPENA;
                  u->mock_inep[i].DIEPINT |= USB_OTG_DIEPINT_EPDISD;
                  if (g_usb_mock.latch_in_xfrc_on_epdis)
                    {
                      u->mock_inep[i].DIEPINT |= USB_OTG_DIEPINT_XFRC;
                    }
                }
              break;
            }
        }
    }
  return *reg;
}

static void usb_mock_epctl_write(volatile uint32_t *reg,
                                 uint32_t val,
                                 bool explicit_enable)
{
  int idx = usb_mock_inst_index((uintptr_t)reg);

  if (idx >= 0)
    {
      USB_OTG_GlobalTypeDef *u = &g_usb_regs[idx];
      uint32_t i;

      for (i = 0u; i < 9u; i++)
        {
          if (reg == &u->mock_inep[i].DIEPCTL)
            {
              uint32_t prev = *reg;
              uint32_t next;
              bool is_isoc_arm =
                  (i >= 1u &&
                   (prev & USB_OTG_DIEPCTL_EPENA) == 0u &&
                   (val & (USB_OTG_DIEPCTL_EPENA | USB_OTG_DIEPCTL_CNAK)) ==
                     (USB_OTG_DIEPCTL_EPENA | USB_OTG_DIEPCTL_CNAK) &&
                   (val & (USB_OTG_DIEPCTL_SODDFRM |
                           USB_OTG_DIEPCTL_SD0PID_SEVNFRM)) != 0u &&
                   (val & (USB_OTG_DIEPCTL_SNAK | USB_OTG_DIEPCTL_EPDIS)) == 0u &&
                   ((val ^ prev) & USB_OTG_DIEPCTL_STALL) == 0u);

              /* A2/A5/F1 invariant: ONLY USB_EPStartXfer() or idle Slave ISOC IN
               * single-write arming may write DIEPCTL.EPENA=1.
               */
              if ((val & USB_OTG_DIEPCTL_EPENA) != 0u &&
                  !explicit_enable && !is_isoc_arm)
                {
                  g_usb_mock.epena_echo_violations++;
                }

              if ((val & USB_OTG_DIEPCTL_SD0PID_SEVNFRM) != 0u)
                {
                  g_usb_mock.in_sd0pid_writes[i]++;
                }
              if ((val & USB_OTG_DIEPCTL_SODDFRM) != 0u)
                {
                  g_usb_mock.in_soddfrm_writes[i]++;
                }
              if ((val & (USB_OTG_DIEPCTL_STALL | USB_OTG_DIEPCTL_EPDIS)) ==
                  (USB_OTG_DIEPCTL_STALL | USB_OTG_DIEPCTL_EPDIS))
                {
                  g_usb_mock.in_epdis_with_stall_writes[i]++;
                }

              next = (val & ~(USB_OTG_DIEPCTL_SNAK | USB_OTG_DIEPCTL_CNAK |
                              USB_OTG_DIEPCTL_EPDIS | USB_OTG_DIEPCTL_NAKSTS |
                              USB_OTG_DIEPCTL_SD0PID_SEVNFRM |
                              USB_OTG_DIEPCTL_SODDFRM)) |
                     (prev & (USB_OTG_DIEPCTL_EPENA | USB_OTG_DIEPCTL_NAKSTS));
              if ((val & USB_OTG_DIEPCTL_EPENA) != 0u)
                {
                  next |= USB_OTG_DIEPCTL_EPENA;
                }
              if ((val & USB_OTG_DIEPCTL_CNAK) != 0u)
                {
                  next &= ~USB_OTG_DIEPCTL_NAKSTS;
                }
              if ((val & USB_OTG_DIEPCTL_SNAK) != 0u)
                {
                  if (!g_usb_mock.stuck_in_nak)
                    {
                      next |= USB_OTG_DIEPCTL_NAKSTS;
                      if ((prev & USB_OTG_DIEPCTL_EPENA) != 0u &&
                          (prev & USB_OTG_DIEPCTL_NAKSTS) == 0u)
                        {
                          u->mock_inep[i].DIEPINT |= USB_OTG_DIEPINT_INEPNE;
                        }
                    }
                }
              if ((val & USB_OTG_DIEPCTL_EPDIS) != 0u &&
                  (next & USB_OTG_DIEPCTL_EPENA) != 0u)
                {
                  if (!g_usb_mock.stuck_epdis)
                    {
                      if (g_usb_mock.epdis_delay_polls > 0u && i >= 1u)
                        {
                          g_usb_mock.in_epdis_pending_polls[idx][i] =
                              g_usb_mock.epdis_delay_polls;
                        }
                      else
                        {
                          next &= ~USB_OTG_DIEPCTL_EPENA;
                          u->mock_inep[i].DIEPINT |= USB_OTG_DIEPINT_EPDISD;
                          if (g_usb_mock.latch_in_xfrc_on_epdis)
                            {
                              u->mock_inep[i].DIEPINT |= USB_OTG_DIEPINT_XFRC;
                            }
                        }
                    }
                  else if (g_usb_mock.stuck_epdis_sets_epdisd)
                    {
                      u->mock_inep[i].DIEPINT |= USB_OTG_DIEPINT_EPDISD;
                    }
                }
              *reg = next;
              return;
            }

          if (reg == &u->mock_outep[i].DOEPCTL)
            {
              uint32_t prev = *reg;
              uint32_t next;
              bool is_ep0_setup_arm =
                  (i == 0u &&
                   (val & USB_OTG_DOEPCTL_USBAEP) != 0u &&
                   (val & (USB_OTG_DOEPCTL_SNAK | USB_OTG_DOEPCTL_EPDIS |
                           USB_OTG_DOEPCTL_SD0PID_SEVNFRM)) == 0u &&
                   ((val ^ prev) & USB_OTG_DOEPCTL_STALL) == 0u);

              /* A2/A5 invariant: ONLY USB_EPStartXfer() or ep0_arm_setup()
               * may write DOEPCTL.EPENA=1.
               */
              if ((val & USB_OTG_DOEPCTL_EPENA) != 0u &&
                  !explicit_enable && !is_ep0_setup_arm)
                {
                  g_usb_mock.epena_echo_violations++;
                }

              if ((val & USB_OTG_DOEPCTL_SD0PID_SEVNFRM) != 0u)
                {
                  g_usb_mock.out_sd0pid_writes[i]++;
                }

              next = (val & ~(USB_OTG_DOEPCTL_SNAK | USB_OTG_DOEPCTL_CNAK |
                              USB_OTG_DOEPCTL_EPDIS | USB_OTG_DOEPCTL_NAKSTS |
                              USB_OTG_DOEPCTL_SD0PID_SEVNFRM |
                              USB_OTG_DOEPCTL_SODDFRM)) |
                     (prev & (USB_OTG_DOEPCTL_EPENA | USB_OTG_DOEPCTL_NAKSTS));
              if ((val & USB_OTG_DOEPCTL_EPENA) != 0u)
                {
                  next |= USB_OTG_DOEPCTL_EPENA;
                }
              if ((val & USB_OTG_DOEPCTL_CNAK) != 0u)
                {
                  next &= ~USB_OTG_DOEPCTL_NAKSTS;
                }
              if ((val & USB_OTG_DOEPCTL_SNAK) != 0u)
                {
                  next |= USB_OTG_DOEPCTL_NAKSTS;
                }
              if ((val & USB_OTG_DOEPCTL_EPDIS) != 0u &&
                  (next & USB_OTG_DOEPCTL_EPENA) != 0u)
                {
                  if (!g_usb_mock.stuck_epdis)
                    {
                      next &= ~USB_OTG_DOEPCTL_EPENA;
                      u->mock_outep[i].DOEPINT |= USB_OTG_DOEPINT_EPDISD;
                    }
                  else if (g_usb_mock.stuck_epdis_sets_epdisd)
                    {
                      u->mock_outep[i].DOEPINT |= USB_OTG_DOEPINT_EPDISD;
                    }
                }
              *reg = next;
              return;
            }
        }
    }

  *reg = val;
}

static void usb_mock_check_dp_glitch(const USB_OTG_GlobalTypeDef *u)
{
  if ((u->GCCFG & USB_OTG_GCCFG_PWRDWN) != 0u &&
      (u->GCCFG & USB_OTG_GCCFG_VBDEN) != 0u &&
      (u->mock_dev.DCTL & USB_OTG_DCTL_SDIS) == 0u)
    {
      g_usb_mock.dp_pullup_glitch_violations++;
    }
}

static void usb_mock_on_write_reg(volatile uint32_t *reg, uint32_t val)
{
  int idx = usb_mock_inst_index((uintptr_t)reg);

  if (idx >= 0)
    {
      USB_OTG_GlobalTypeDef *u = &g_usb_regs[idx];
      uint32_t i;

      if (reg == &u->GOTGINT)
        {
          /* DWC2 GOTGINT is rc_w1: writing 1 clears latched bits. */
          *reg &= ~val;
          return;
        }

      if (reg == &u->GRXFSIZ)
        {
          g_usb_mock.sdis_during_fifo_prog =
              (u->mock_dev.DCTL & USB_OTG_DCTL_SDIS) != 0u;
          *reg = val;
          return;
        }

      if (reg == &u->GRSTCTL)
        {
          *reg = val;
          if ((val & USB_OTG_GRSTCTL_RXFFLSH) != 0u)
            {
              g_usb_mock.rx_flush_writes++;
              *reg &= ~USB_OTG_GRSTCTL_RXFFLSH;
              g_usb_mock.rx_q_count = 0u;
              u->GINTSTS &= ~USB_OTG_GINTSTS_RXFLVL;
            }
          if ((val & USB_OTG_GRSTCTL_TXFFLSH) != 0u)
            {
              uint32_t txfnum = (val >> USB_OTG_GRSTCTL_TXFNUM_Pos) & UINT32_C(0x1F);

              g_usb_mock.tx_flush_writes++;
              g_usb_mock.last_tx_flush_num = txfnum;

              /* A3/F5 silicon invariant: never flush a TxFIFO while its non-EP0 IN
               * endpoint is enabled (EPENA == 1) or while EP0 IN is enabled & not NAK.
               */
              if (txfnum == 0u || txfnum == UINT32_C(0x10))
                {
                  uint32_t ep0ctl = u->mock_inep[0].DIEPCTL;
                  if ((ep0ctl & USB_OTG_DIEPCTL_EPENA) != 0u &&
                      (ep0ctl & USB_OTG_DIEPCTL_NAKSTS) == 0u)
                    {
                      g_usb_mock.flush_while_ep_active_violations++;
                    }
                }
              if (txfnum == UINT32_C(0x10))
                {
                  for (i = 1u; i < 9u; i++)
                    {
                      if ((u->mock_inep[i].DIEPCTL & USB_OTG_DIEPCTL_EPENA) != 0u)
                        {
                          g_usb_mock.flush_while_ep_active_violations++;
                        }
                    }
                }
              else if (txfnum >= 1u && txfnum < 9u &&
                       (u->mock_inep[txfnum].DIEPCTL & USB_OTG_DIEPCTL_EPENA) != 0u)
                {
                  g_usb_mock.flush_while_ep_active_violations++;
                }

              if (!g_usb_mock.stuck_tx_flush)
                {
                  *reg &= ~USB_OTG_GRSTCTL_TXFFLSH;
                }
            }
          if ((val & USB_OTG_GRSTCTL_CSRST) != 0u)
            {
              g_usb_mock.csrst_writes++;
              g_usb_mock.grstctl_reads_after_csrst = 0u;
              g_usb_mock.csrst_saw_sdis =
                  (u->mock_dev.DCTL & USB_OTG_DCTL_SDIS) != 0u;
              g_usb_mock.csrst_saw_pwrdwn_zero =
                  (u->GCCFG & USB_OTG_GCCFG_PWRDWN) == 0u;
              g_usb_mock.csrst_saw_gint_off =
                  (u->GAHBCFG & USB_OTG_GAHBCFG_GINT) == 0u;
              /* Real DWC2 CSRST resets SDIS, DAD, DMAEN, GINT, GINTMSK, FDMOD,
               * while GCCFG (including VBDEN & PWRDWN) persists across CSRST.
               */
              u->mock_dev.DCTL &= ~USB_OTG_DCTL_SDIS;
              u->mock_dev.DCFG &= ~USB_OTG_DCFG_DAD;
              u->GAHBCFG       &= ~(USB_OTG_GAHBCFG_DMAEN | USB_OTG_GAHBCFG_GINT);
              u->GINTMSK        = 0u;
              u->GUSBCFG       &= ~USB_OTG_GUSBCFG_FDMOD;
              *reg &= ~USB_OTG_GRSTCTL_CSRST;
              usb_mock_check_dp_glitch(u);
            }
          if (!g_usb_mock.stuck_ahbidl)
            {
              *reg |= USB_OTG_GRSTCTL_AHBIDL;
            }
          return;
        }

      for (i = 0u; i < 9u; i++)
        {
          if (reg == &u->mock_inep[i].DIEPCTL || reg == &u->mock_outep[i].DOEPCTL)
            {
              usb_mock_epctl_write(reg, val, false);
              return;
            }
        }
    }

  *reg = val;
}

static void usb_mock_on_set_bit(volatile uint32_t *reg, uint32_t bit)
{
  int idx = usb_mock_inst_index((uintptr_t)reg);

  if (idx >= 0)
    {
      USB_OTG_GlobalTypeDef *u = &g_usb_regs[idx];
      uint32_t i;

      if (reg == &u->mock_dev.DCTL)
        {
          /* CGINAK, SGONAK, CGONAK are write-only pulse bits in DWC2 DCTL. */
          *reg = (*reg | bit) &
                 ~(USB_OTG_DCTL_CGINAK | USB_OTG_DCTL_SGONAK | USB_OTG_DCTL_CGONAK);
          if ((bit & USB_OTG_DCTL_SGONAK) != 0u)
            {
              g_usb_mock.sgonak_writes++;
              if (g_usb_mock.clear_out_epena_on_sgonak)
                {
                  u->mock_outep[g_usb_mock.clear_out_epena_epnum].DOEPCTL &=
                      ~USB_OTG_DOEPCTL_EPENA;
                }
              if (!g_usb_mock.stuck_boutnakeff)
                {
                  if (g_usb_mock.defer_boutnakeff_until_rx_empty &&
                      (u->GINTSTS & USB_OTG_GINTSTS_RXFLVL) != 0u)
                    {
                      g_usb_mock.sgonak_pending[idx] = true;
                    }
                  else
                    {
                      u->GINTSTS |= USB_OTG_GINTSTS_BOUTNAKEFF;
                    }
                }
            }
          if ((bit & USB_OTG_DCTL_CGONAK) != 0u)
            {
              g_usb_mock.cgonak_writes++;
              g_usb_mock.sgonak_pending[idx] = false;
              u->GINTSTS &= ~USB_OTG_GINTSTS_BOUTNAKEFF;
            }
          return;
        }

      for (i = 0u; i < 9u; i++)
        {
          if (reg == &u->mock_inep[i].DIEPCTL || reg == &u->mock_outep[i].DOEPCTL)
            {
              /* A2/A5 invariant: never bare-RMW DIEPCTL/DOEPCTL */
              g_usb_mock.epctl_rmw_violations++;
              usb_mock_epctl_write(reg, *reg | bit, false);
              return;
            }
        }
    }

  *reg |= bit;
}

static void usb_mock_on_clear_bit(volatile uint32_t *reg, uint32_t bit)
{
  int idx = usb_mock_inst_index((uintptr_t)reg);

  if (idx >= 0)
    {
      USB_OTG_GlobalTypeDef *u = &g_usb_regs[idx];
      uint32_t i;

      for (i = 0u; i < 9u; i++)
        {
          if (reg == &u->mock_inep[i].DIEPCTL || reg == &u->mock_outep[i].DOEPCTL)
            {
              /* A2/A5 invariant: never bare-RMW DIEPCTL/DOEPCTL */
              g_usb_mock.epctl_rmw_violations++;
              usb_mock_epctl_write(reg, *reg & ~bit, false);
              return;
            }
        }
    }

  *reg &= ~bit;
}

/* ---------- Faithful ST LL USB Mock Implementations (zero macro sprawl) ---------- */

static void HAL_PWREx_EnableUSBVoltageDetector(void) {}

static HAL_StatusTypeDef USB_CoreInit(USB_OTG_GlobalTypeDef *u, USB_OTG_CfgTypeDef c)
{
  if (g_usb_mock.core_init_fail)
    {
      return HAL_ERROR;
    }
  /* Real ST LL USB_CoreInit() executes CSRST (which clears DCTL.SDIS while
   * leaving GCCFG.VBDEN intact) and then enables PWRDWN for embedded FS PHY.
   */
  u->mock_dev.DCTL &= ~USB_OTG_DCTL_SDIS;
  if (c.dma_enable != 0u)
    {
      u->GAHBCFG |= USB_OTG_GAHBCFG_DMAEN;
    }
  else
    {
      u->GAHBCFG &= ~USB_OTG_GAHBCFG_DMAEN;
    }
  if (c.phy_itface == USB_OTG_EMBEDDED_PHY)
    {
      u->GCCFG |= USB_OTG_GCCFG_PWRDWN;
    }
  else
    {
      u->GCCFG &= ~USB_OTG_GCCFG_PWRDWN;
    }
  usb_mock_check_dp_glitch(u);
  return HAL_OK;
}

static HAL_StatusTypeDef USB_EnableGlobalInt(USB_OTG_GlobalTypeDef *u)
{
  u->GAHBCFG |= USB_OTG_GAHBCFG_GINT;
  return HAL_OK;
}

static HAL_StatusTypeDef USB_DisableGlobalInt(USB_OTG_GlobalTypeDef *u)
{
  u->GAHBCFG &= ~USB_OTG_GAHBCFG_GINT;
  return HAL_OK;
}

static HAL_StatusTypeDef USB_SetCurrentMode(USB_OTG_GlobalTypeDef *u,
                                            USB_OTG_ModeTypeDef m)
{
  if (m == USB_DEVICE_MODE)
    {
      u->GUSBCFG |= USB_OTG_GUSBCFG_FDMOD;
    }
  /* Real ST LL delays >= 10 ms here: any live PWRDWN && VBDEN && !SDIS glitches D+ */
  usb_mock_check_dp_glitch(u);
  return HAL_OK;
}

static uint32_t USB_GetMode(const USB_OTG_GlobalTypeDef *u)
{
  (void)u;
  return USB_OTG_MODE_DEVICE;
}

static HAL_StatusTypeDef USB_DevInit(USB_OTG_GlobalTypeDef *u, USB_OTG_CfgTypeDef c)
{
  uint32_t i;

  g_usb_mock.sdis_before_dev_init =
      (u->mock_dev.DCTL & USB_OTG_DCTL_SDIS) != 0u;

  /* Mirrors real stm32h7xx_ll_usb.c:311-327:
   * - vbus_sensing_enable == 0: sets DCTL.SDIS and clears GCCFG.VBDEN.
   * - vbus_sensing_enable != 0: sets GCCFG.VBDEN without touching DCTL.SDIS.
   */
  if (c.vbus_sensing_enable == 0u)
    {
      u->mock_dev.DCTL |= USB_OTG_DCTL_SDIS;
      u->GCCFG         &= ~USB_OTG_GCCFG_VBDEN;
    }
  else
    {
      u->GCCFG |= USB_OTG_GCCFG_VBDEN;
      usb_mock_check_dp_glitch(u);
    }

  u->mock_dev.DIEPMSK    = 0u;
  u->mock_dev.DOEPMSK    = 0u;
  u->mock_dev.DAINTMSK   = 0u;
  u->mock_dev.DIEPEMPMSK = 0u;
  for (i = 0u; i < c.dev_endpoints && i < 16u; i++)
    {
      /* DWC2 hardwires USBAEP=1 on EP0 IN and EP0 OUT */
      uint32_t ep0_usbaep = (i == 0u) ? USB_OTG_DIEPCTL_USBAEP : 0u;
      u->mock_inep[i].DIEPCTL  = ep0_usbaep | USB_OTG_DIEPCTL_NAKSTS;
      u->mock_inep[i].DIEPINT  = 0u;
      u->mock_outep[i].DOEPCTL = ep0_usbaep | USB_OTG_DOEPCTL_NAKSTS;
      u->mock_outep[i].DOEPINT = 0u;
    }

  u->GINTSTS = 0u;
  u->GINTMSK = USB_OTG_GINTMSK_USBSUSPM | USB_OTG_GINTMSK_USBRST |
               USB_OTG_GINTMSK_ENUMDNEM | USB_OTG_GINTMSK_IEPINT |
               USB_OTG_GINTMSK_OEPINT   | USB_OTG_GINTMSK_IISOIXFRM |
               USB_OTG_GINTMSK_PXFRM_IISOOXFRM | USB_OTG_GINTMSK_WUIM;
  if (c.dma_enable == 0u)
    {
      u->GINTMSK |= USB_OTG_GINTMSK_RXFLVLM;
    }
  if (c.vbus_sensing_enable != 0u)
    {
      u->GINTMSK |= (USB_OTG_GINTMSK_SRQIM | USB_OTG_GINTMSK_OTGINT);
    }
  return HAL_OK;
}

static HAL_StatusTypeDef USB_DevConnect(const USB_OTG_GlobalTypeDef *cu)
{
  USB_OTG_GlobalTypeDef *u = (USB_OTG_GlobalTypeDef *)(uintptr_t)cu;
  u->mock_dev.DCTL &= ~USB_OTG_DCTL_SDIS;
  return HAL_OK;
}

static HAL_StatusTypeDef USB_DevDisconnect(const USB_OTG_GlobalTypeDef *cu)
{
  USB_OTG_GlobalTypeDef *u = (USB_OTG_GlobalTypeDef *)(uintptr_t)cu;
  u->mock_dev.DCTL |= USB_OTG_DCTL_SDIS;
  return HAL_OK;
}

static HAL_StatusTypeDef USB_SetDevAddress(const USB_OTG_GlobalTypeDef *cu,
                                           uint8_t addr)
{
  USB_OTG_GlobalTypeDef *u = (USB_OTG_GlobalTypeDef *)(uintptr_t)cu;
  g_usb_mock.last_dev_addr = addr;
  u->mock_dev.DCFG = (u->mock_dev.DCFG & ~UINT32_C(0x7F0)) | ((uint32_t)addr << 4);
  return HAL_OK;
}

static HAL_StatusTypeDef USB_SetTurnaroundTime(USB_OTG_GlobalTypeDef *u,
                                               uint32_t h,
                                               uint8_t s)
{
  (void)u;
  (void)h;
  (void)s;
  return HAL_OK;
}

static uint8_t USB_GetDevSpeed(const USB_OTG_GlobalTypeDef *u)
{
  (void)u;
  return g_usb_mock.dev_speed;
}

static HAL_StatusTypeDef USB_WritePacket(const USB_OTG_GlobalTypeDef *u,
                                         uint8_t *src,
                                         uint8_t epnum,
                                         uint16_t len,
                                         uint8_t dma);

static HAL_StatusTypeDef USB_ActivateSetup(const USB_OTG_GlobalTypeDef *cu)
{
  USB_OTG_GlobalTypeDef *u = (USB_OTG_GlobalTypeDef *)(uintptr_t)cu;
  /* Mirrors ST LL USB_ActivateSetup() bare RMW so any caller trips monitor if EPENA==1 */
  usb_mock_on_clear_bit(&u->mock_inep[0].DIEPCTL, USB_OTG_DIEPCTL_MPSIZ);
  u->mock_dev.DCTL |= USB_OTG_DCTL_CGINAK;
  return HAL_OK;
}

static HAL_StatusTypeDef USB_EP0_OutStart(const USB_OTG_GlobalTypeDef *cu,
                                          uint8_t d,
                                          const uint8_t *p)
{
  USB_OTG_GlobalTypeDef *u = (USB_OTG_GlobalTypeDef *)(uintptr_t)cu;
  /* Mirrors STM32H7 GSNPSID > 3.00a early-return guard when EPENA == 1 */
  if ((u->mock_outep[0].DOEPCTL & USB_OTG_DOEPCTL_EPENA) != 0u)
    {
      return HAL_OK;
    }
  u->mock_outep[0].DOEPTSIZ = (UINT32_C(1) << USB_OTG_DOEPTSIZ_PKTCNT_Pos) |
                              (3u * 8u) | USB_OTG_DOEPTSIZ_STUPCNT;
  if (d != 0u)
    {
      u->mock_outep[0].DOEPDMA = (uint32_t)(uintptr_t)p;
      usb_mock_epctl_write(&u->mock_outep[0].DOEPCTL,
                           u->mock_outep[0].DOEPCTL |
                             USB_OTG_DOEPCTL_EPENA | USB_OTG_DOEPCTL_USBAEP,
                           true);
    }
  return HAL_OK;
}

static HAL_StatusTypeDef USB_ActivateEndpoint(const USB_OTG_GlobalTypeDef *cu,
                                              const USB_OTG_EPTypeDef *ep)
{
  USB_OTG_GlobalTypeDef *u = (USB_OTG_GlobalTypeDef *)(uintptr_t)cu;
  uint8_t n = ep->num & EP_ADDR_MSK;

  if (ep->is_in != 0u)
    {
      g_usb_mock.act_ep_saw_clean_epint  = (u->mock_inep[n].DIEPINT == 0u);
      g_usb_mock.act_ep_saw_clean_empmsk =
          (u->mock_dev.DIEPEMPMSK & (UINT32_C(1) << n)) == 0u;
      u->mock_dev.DAINTMSK |= (UINT32_C(1) << n);
      if ((u->mock_inep[n].DIEPCTL & USB_OTG_DIEPCTL_USBAEP) == 0u)
        {
          uint32_t add = (ep->maxpacket & USB_OTG_DIEPCTL_MPSIZ) |
                         ((uint32_t)ep->type << 18u) | ((uint32_t)n << 22u) |
                         USB_OTG_DIEPCTL_SD0PID_SEVNFRM |
                         USB_OTG_DIEPCTL_USBAEP;
          usb_mock_epctl_write(&u->mock_inep[n].DIEPCTL,
                               u->mock_inep[n].DIEPCTL | add,
                               false);
        }
    }
  else
    {
      g_usb_mock.act_ep_saw_clean_epint  = (u->mock_outep[n].DOEPINT == 0u);
      g_usb_mock.act_ep_saw_clean_empmsk = true;
      u->mock_dev.DAINTMSK |= (UINT32_C(1) << (16u + n));
      if ((u->mock_outep[n].DOEPCTL & USB_OTG_DOEPCTL_USBAEP) == 0u)
        {
          uint32_t add = (ep->maxpacket & USB_OTG_DOEPCTL_MPSIZ) |
                         ((uint32_t)ep->type << 18u) |
                         USB_OTG_DOEPCTL_SD0PID_SEVNFRM |
                         USB_OTG_DOEPCTL_USBAEP;
          usb_mock_epctl_write(&u->mock_outep[n].DOEPCTL,
                               u->mock_outep[n].DOEPCTL | add,
                               false);
        }
    }
  /* Intentionally does NOT clear *EPINT or DIEPEMPMSK (matches ST LL). */
  return HAL_OK;
}

static HAL_StatusTypeDef USB_DeactivateEndpoint(const USB_OTG_GlobalTypeDef *cu,
                                                const USB_OTG_EPTypeDef *ep)
{
  USB_OTG_GlobalTypeDef *u = (USB_OTG_GlobalTypeDef *)(uintptr_t)cu;
  uint8_t n = ep->num & EP_ADDR_MSK;

  g_usb_mock.deactivate_ep_calls++;
  /* Mirrors real ST LL bare RMWs so any caller trips A2/A5 violation monitor */
  if (ep->is_in != 0u)
    {
      if ((u->mock_inep[n].DIEPCTL & USB_OTG_DIEPCTL_EPENA) != 0u)
        {
          usb_mock_on_set_bit(&u->mock_inep[n].DIEPCTL, USB_OTG_DIEPCTL_SNAK);
          usb_mock_on_set_bit(&u->mock_inep[n].DIEPCTL, USB_OTG_DIEPCTL_EPDIS);
        }
      u->mock_dev.DAINTMSK &= ~(UINT32_C(1) << n);
      usb_mock_on_clear_bit(&u->mock_inep[n].DIEPCTL,
                            USB_OTG_DIEPCTL_USBAEP | USB_OTG_DIEPCTL_MPSIZ |
                              USB_OTG_DIEPCTL_TXFNUM | USB_OTG_DIEPCTL_EPTYP);
    }
  else
    {
      if ((u->mock_outep[n].DOEPCTL & USB_OTG_DOEPCTL_EPENA) != 0u)
        {
          usb_mock_on_set_bit(&u->mock_outep[n].DOEPCTL, USB_OTG_DOEPCTL_SNAK);
          usb_mock_on_set_bit(&u->mock_outep[n].DOEPCTL, USB_OTG_DOEPCTL_EPDIS);
        }
      u->mock_dev.DAINTMSK &= ~(UINT32_C(1) << (16u + n));
      usb_mock_on_clear_bit(&u->mock_outep[n].DOEPCTL,
                            USB_OTG_DOEPCTL_USBAEP | USB_OTG_DOEPCTL_MPSIZ |
                              USB_OTG_DOEPCTL_EPTYP);
    }
  return HAL_OK;
}

static HAL_StatusTypeDef USB_EPStartXfer(USB_OTG_GlobalTypeDef *u,
                                         USB_OTG_EPTypeDef *ep,
                                         uint8_t dma)
{
  uint8_t n = ep->num & EP_ADDR_MSK;
  uint16_t pktcnt;

  if (ep->is_in != 0u)
    {
      if (ep->xfer_len == 0u)
        {
          /* Mirrors real stm32h7xx_ll_usb.c:753-758: RMW preserves MULCNT! */
          u->mock_inep[n].DIEPTSIZ &= ~(USB_OTG_DIEPTSIZ_PKTCNT |
                                        USB_OTG_DIEPTSIZ_XFRSIZ);
          u->mock_inep[n].DIEPTSIZ |= (UINT32_C(1) << USB_OTG_DIEPTSIZ_PKTCNT_Pos);
        }
      else
        {
          if (n == 0u)
            {
              if (ep->xfer_len > ep->maxpacket)
                {
                  ep->xfer_len = ep->maxpacket;
                }
              pktcnt = 1u;
            }
          else
            {
              pktcnt = (uint16_t)((ep->xfer_len + ep->maxpacket - 1u) / ep->maxpacket);
            }
          u->mock_inep[n].DIEPTSIZ &= ~(USB_OTG_DIEPTSIZ_XFRSIZ |
                                        USB_OTG_DIEPTSIZ_PKTCNT);
          u->mock_inep[n].DIEPTSIZ |=
              ((uint32_t)pktcnt << USB_OTG_DIEPTSIZ_PKTCNT_Pos) |
              (ep->xfer_len & USB_OTG_DIEPTSIZ_XFRSIZ);
          if (n != 0u && ep->type == EP_TYPE_ISOC)
            {
              u->mock_inep[n].DIEPTSIZ &= ~USB_OTG_DIEPTSIZ_MULCNT;
              u->mock_inep[n].DIEPTSIZ |=
                  (USB_OTG_DIEPTSIZ_MULCNT &
                   ((uint32_t)pktcnt << USB_OTG_DIEPTSIZ_MULCNT_Pos));
            }
        }
      if (dma != 0u && ep->dma_addr != 0u)
        {
          u->mock_inep[n].DIEPDMA = ep->dma_addr;
        }
      usb_mock_epctl_write(&u->mock_inep[n].DIEPCTL,
                           u->mock_inep[n].DIEPCTL |
                             USB_OTG_DIEPCTL_CNAK | USB_OTG_DIEPCTL_EPENA,
                           true);
      if (dma == 0u)
        {
          if (ep->type != EP_TYPE_ISOC)
            {
              if (ep->xfer_len > 0u)
                {
                  u->mock_dev.DIEPEMPMSK |= (UINT32_C(1) << n);
                }
            }
          else
            {
              /* Mirrors real stm32h7xx_ll_usb.c:830-839 bare RMW while EPENA==1
               * so any Slave ISOC IN caller trips epctl_rmw & epena_echo monitors.
               */
              if ((u->mock_dev.DSTS & (UINT32_C(1) << USB_OTG_DSTS_FNSOF_Pos)) == 0u)
                {
                  usb_mock_on_set_bit(&u->mock_inep[n].DIEPCTL,
                                      USB_OTG_DIEPCTL_SODDFRM);
                }
              else
                {
                  usb_mock_on_set_bit(&u->mock_inep[n].DIEPCTL,
                                      USB_OTG_DIEPCTL_SD0PID_SEVNFRM);
                }
              (void)USB_WritePacket(u, ep->xfer_buff, ep->num,
                                    (uint16_t)ep->xfer_len, dma);
            }
        }
    }
  else
    {
      uint32_t xfersiz;
      if (n == 0u)
        {
          g_usb_mock.ep0_out_start_xfer_calls++;
          if (ep->xfer_len > 0u)
            {
              ep->xfer_len = ep->maxpacket;
            }
          ep->xfer_size = ep->maxpacket;
          pktcnt        = 1u;
          xfersiz       = ep->xfer_size;
        }
      else if (ep->xfer_len == 0u)
        {
          pktcnt  = 1u;
          xfersiz = ep->maxpacket;
        }
      else
        {
          pktcnt        = (uint16_t)((ep->xfer_len + ep->maxpacket - 1u) / ep->maxpacket);
          ep->xfer_size = (uint32_t)ep->maxpacket * (uint32_t)pktcnt;
          xfersiz       = ep->xfer_size;
        }
      /* Preserve STUPCNT bits [30:29] just like real ST LL USB_EPStartXfer */
      u->mock_outep[n].DOEPTSIZ =
          (u->mock_outep[n].DOEPTSIZ & ~(USB_OTG_DOEPTSIZ_XFRSIZ | USB_OTG_DOEPTSIZ_PKTCNT)) |
          (xfersiz & USB_OTG_DOEPTSIZ_XFRSIZ) |
          (((uint32_t)pktcnt << USB_OTG_DOEPTSIZ_PKTCNT_Pos) & USB_OTG_DOEPTSIZ_PKTCNT);
      if (dma != 0u && ep->xfer_buff != NULL)
        {
          u->mock_outep[n].DOEPDMA = (uint32_t)(uintptr_t)ep->xfer_buff;
        }
      usb_mock_epctl_write(&u->mock_outep[n].DOEPCTL,
                           u->mock_outep[n].DOEPCTL |
                             USB_OTG_DOEPCTL_CNAK | USB_OTG_DOEPCTL_EPENA,
                           true);
    }
  return HAL_OK;
}

static HAL_StatusTypeDef USB_EPSetStall(const USB_OTG_GlobalTypeDef *cu,
                                        const USB_OTG_EPTypeDef *ep)
{
  USB_OTG_GlobalTypeDef *u = (USB_OTG_GlobalTypeDef *)(uintptr_t)cu;
  /* Mirrors ST LL bare RMW so any caller trips A2/A5 violation monitor */
  if (ep->is_in != 0u)
    {
      usb_mock_on_set_bit(&u->mock_inep[ep->num].DIEPCTL, USB_OTG_DIEPCTL_STALL);
    }
  else
    {
      usb_mock_on_set_bit(&u->mock_outep[ep->num].DOEPCTL, USB_OTG_DOEPCTL_STALL);
    }
  return HAL_OK;
}

static HAL_StatusTypeDef USB_EPClearStall(const USB_OTG_GlobalTypeDef *cu,
                                          const USB_OTG_EPTypeDef *ep)
{
  USB_OTG_GlobalTypeDef *u = (USB_OTG_GlobalTypeDef *)(uintptr_t)cu;
  /* Mirrors ST LL bare RMWs so any caller trips A2/A5 violation monitor */
  g_usb_mock.clear_stall_calls++;
  if (ep->is_in != 0u)
    {
      usb_mock_on_clear_bit(&u->mock_inep[ep->num].DIEPCTL, USB_OTG_DIEPCTL_STALL);
      if (ep->type == EP_TYPE_BULK || ep->type == EP_TYPE_INTR)
        {
          usb_mock_on_set_bit(&u->mock_inep[ep->num].DIEPCTL,
                              USB_OTG_DIEPCTL_SD0PID_SEVNFRM);
        }
    }
  else
    {
      usb_mock_on_clear_bit(&u->mock_outep[ep->num].DOEPCTL, USB_OTG_DOEPCTL_STALL);
      if (ep->type == EP_TYPE_BULK || ep->type == EP_TYPE_INTR)
        {
          usb_mock_on_set_bit(&u->mock_outep[ep->num].DOEPCTL,
                              USB_OTG_DOEPCTL_SD0PID_SEVNFRM);
        }
    }
  return HAL_OK;
}

static HAL_StatusTypeDef USB_WritePacket(const USB_OTG_GlobalTypeDef *u,
                                         uint8_t *src,
                                         uint8_t epnum,
                                         uint16_t len,
                                         uint8_t dma)
{
  if (dma == 0u && u != NULL && epnum < 16u)
    {
      USB_OTG_GlobalTypeDef *u_mut = (USB_OTG_GlobalTypeDef *)(uintptr_t)u;
      uint32_t words = ((uint32_t)len + 3u) / 4u;
      uint32_t avail = u_mut->mock_inep[epnum].DTXFSTS;
      u_mut->mock_inep[epnum].DTXFSTS = (avail > words) ? (avail - words) : 0u;
    }
  if (src != NULL && g_usb_mock.tx_log_len + len <= USB_MOCK_TX_LOG_CAP)
    {
      memcpy(&g_usb_mock.tx_log[g_usb_mock.tx_log_len], src, len);
      g_usb_mock.tx_log_len += len;
    }
  return HAL_OK;
}

static void *USB_ReadPacket(const USB_OTG_GlobalTypeDef *u,
                            uint8_t *dest,
                            uint16_t len)
{
  uint16_t avail;
  uint16_t copy;

  (void)u;
  avail = (g_usb_mock.rx_cur_off <= g_usb_mock.rx_cur_len)
            ? (uint16_t)(g_usb_mock.rx_cur_len - g_usb_mock.rx_cur_off)
            : 0u;
  copy = (len < avail) ? len : avail;
  if (dest != NULL && copy > 0u)
    {
      memcpy(dest, &g_usb_mock.rx_cur_pkt[g_usb_mock.rx_cur_off], copy);
      g_usb_mock.rx_cur_off = (uint16_t)(g_usb_mock.rx_cur_off + copy);
    }
  return dest;
}

static uint32_t USB_ReadInterrupts(const USB_OTG_GlobalTypeDef *u)
{
  /* Matches real stm32h7xx_ll_usb.c:1202-1210 (does NOT gate on GAHBCFG.GINT). */
  return u->GINTSTS & u->GINTMSK;
}

static void USB_ClearInterrupts(USB_OTG_GlobalTypeDef *u, uint32_t fl)
{
  u->GINTSTS &= ~fl;
}

static uint32_t USB_ReadDevInEPInterrupt(const USB_OTG_GlobalTypeDef *u,
                                         uint8_t epnum)
{
  uint32_t msk = u->mock_dev.DIEPMSK;
  uint32_t emp = u->mock_dev.DIEPEMPMSK;

  msk |= ((emp >> (epnum & EP_ADDR_MSK)) & 1u) << 7u;
  return u->mock_inep[epnum].DIEPINT & msk;
}

static uint32_t USB_ReadDevOutEPInterrupt(const USB_OTG_GlobalTypeDef *u,
                                          uint8_t epnum)
{
  return u->mock_outep[epnum].DOEPINT & u->mock_dev.DOEPMSK;
}

static uint32_t USB_ReadDevAllInEpInterrupt(const USB_OTG_GlobalTypeDef *u)
{
  uint32_t mask = 0u;
  uint8_t i;

  for (i = 0u; i < 9u; i++)
    {
      if (USB_ReadDevInEPInterrupt(u, i) != 0u)
        {
          mask |= (UINT32_C(1) << i);
        }
    }
  return mask & (u->mock_dev.DAINTMSK & UINT32_C(0xFFFF));
}

static uint32_t USB_ReadDevAllOutEpInterrupt(const USB_OTG_GlobalTypeDef *u)
{
  uint32_t mask = 0u;
  uint8_t i;

  for (i = 0u; i < 9u; i++)
    {
      if (USB_ReadDevOutEPInterrupt(u, i) != 0u)
        {
          mask |= (UINT32_C(1) << i);
        }
    }
  return mask & ((u->mock_dev.DAINTMSK >> 16u) & UINT32_C(0xFFFF));
}

static HAL_StatusTypeDef USB_DeActivateRemoteWakeup(const USB_OTG_GlobalTypeDef *u)
{
  (void)u;
  return HAL_OK;
}

/* ---------- Platform / UDC / DMA / NVIC Hooks ---------- */

static uint32_t usb_mock_core_clock_hz(void) { return UINT32_C(480000000); }
static uint32_t usb_mock_pwr_flag(uint32_t f)
{
  (void)f;
  return g_usb_mock.usb33_rdy_timeout ? 0u : 1u;
}
static uint32_t usb_mock_get_clk_src(void) { return g_usb_mock.usb_clk_source; }

static void usb_mock_select_crs_sync(uint32_t src)
{
  g_usb_mock.crs_sync_calls++;
  g_usb_mock.crs_sync_last_src = src;
}

static void usb_mock_nvic_set_pending(IRQn_Type irqn)
{
  g_usb_mock.nvic_pend_calls++;
  g_usb_mock.nvic_pend_last_irqn = irqn;
  g_usb_mock.nvic_pending_flag   = true;
}

static os_result usb_mock_irq_attach(const os_device_desc *dev,
                                     uint32_t idx,
                                     os_irq_listener *l)
{
  const struct stm32h7_usb_device_driver_config *cfg =
      (const struct stm32h7_usb_device_driver_config *)(uintptr_t)dev->hw_config;
  if (cfg != NULL && cfg->instance != NULL)
    {
      g_usb_mock.sdis_during_irq_attach =
          (cfg->instance->mock_dev.DCTL & USB_OTG_DCTL_SDIS) != 0u;
    }
  if (g_usb_mock.irq_attach_fail)
    {
      return (os_result){ OS_IO_ERROR, OS_DOMAIN_PLATFORM, 0u, 0u };
    }
  return os_device_irq_attach(dev, idx, l);
}

static os_result usb_mock_register(const os_device_desc *dev,
                                   os_usb_udc_backend *hw)
{
  (void)dev;
  g_usb_mock.registered_hw = hw;
  __atomic_store_n(&hw->owner,
                   (os_usb_dev_port *)(uintptr_t)&g_usb_port_sentinel,
                   __ATOMIC_RELEASE);
  return OS_RESULT_OK;
}

static void usb_mock_on_reset(os_usb_dev_port *p, os_usb_speed s)
{
  (void)p;
  g_usb_mock.on_reset_calls++;
  g_usb_mock.last_reset_speed = s;
  if (g_usb_mock.cb_on_reset != NULL)
    {
      g_usb_mock.cb_on_reset(s);
    }
}

static void usb_mock_on_disconnect(os_usb_dev_port *p)
{
  (void)p;
  g_usb_mock.on_disconnect_calls++;
  if (g_usb_mock.cb_on_disconnect != NULL)
    {
      g_usb_mock.cb_on_disconnect();
    }
}

static void usb_mock_on_suspend(os_usb_dev_port *p)
{
  (void)p;
  g_usb_mock.on_suspend_calls++;
}

static void usb_mock_on_resume(os_usb_dev_port *p)
{
  (void)p;
  g_usb_mock.on_resume_calls++;
}

static void usb_mock_on_setup(os_usb_dev_port *p, const uint8_t *s)
{
  (void)p;
  g_usb_mock.on_setup_calls++;
  if (s != NULL)
    {
      memcpy(g_usb_mock.last_slave_setup, s, 8u);
    }
}

static void usb_mock_on_setup_dma(os_usb_dev_port *p, uintptr_t setup_bus_addr)
{
  (void)p;
  g_usb_mock.on_setup_dma_calls++;
  g_usb_mock.last_setup_bus_addr = setup_bus_addr;
}

static void usb_mock_on_ep_in_done(os_usb_dev_port *p, uint8_t e, uint32_t x)
{
  (void)p;
  g_usb_mock.on_ep_in_done_calls++;
  g_usb_mock.last_ep_in_addr    = e;
  g_usb_mock.last_ep_in_xferred = x;
  if (g_usb_mock.cb_on_ep_in_done != NULL)
    {
      g_usb_mock.cb_on_ep_in_done(e, x);
    }
}

static void usb_mock_on_ep_out_done(os_usb_dev_port *p, uint8_t e, uint32_t x)
{
  (void)p;
  g_usb_mock.on_ep_out_done_calls++;
  g_usb_mock.last_ep_out_addr    = e;
  g_usb_mock.last_ep_out_xferred = x;
}

static os_result usb_mock_dma_resolve(uint8_t master_id,
                                      uintptr_t cpu_addr,
                                      size_t len,
                                      uint8_t req_access,
                                      uintptr_t *out_dma)
{
  (void)master_id;
  (void)cpu_addr;
  (void)len;
  (void)req_access;
  if (g_usb_mock.resolve_fail)
    {
      return (os_result){ OS_UNSUPPORTED, OS_DOMAIN_PLATFORM, 0u, 0u };
    }
  if (out_dma != NULL)
    {
      *out_dma = UINT32_C(0x24001000);
    }
  return OS_RESULT_OK;
}

static os_result usb_mock_dma_alloc(uint8_t master_id,
                                    os_dma_alloc_policy policy,
                                    size_t bytes,
                                    size_t align,
                                    uint8_t **out_cpu,
                                    uintptr_t *out_dma)
{
  uint32_t slot = g_usb_mock.dma_alloc_calls++;
  (void)master_id;
  (void)policy;
  (void)bytes;
  (void)align;
  if (out_cpu != NULL)
    {
      *out_cpu = g_usb_heap_pool[slot & 3u];
    }
  if (out_dma != NULL)
    {
      if (g_usb_mock.alloc_bad_dma_addr)
        {
          *out_dma = g_usb_mock.alloc_override_dma_addr;
        }
      else
        {
          *out_dma = UINT32_C(0x30000000) + ((slot & 3u) * 1024u);
        }
    }
  return OS_RESULT_OK;
}

static os_result usb_mock_dma_free(uint8_t *cpu)
{
  (void)cpu;
  g_usb_mock.dma_free_calls++;
  return OS_RESULT_OK;
}

static os_result usb_mock_dma_sync(uintptr_t addr, size_t len, os_dma_sync_op op)
{
  (void)addr;
  (void)len;
  (void)op;
  g_usb_mock.dma_sync_calls++;
  return OS_RESULT_OK;
}

#define IS_PCD_ALL_INSTANCE(inst)         ((inst) == USB_OTG_HS || (inst) == USB2_OTG_FS)
#define RCC_USBCLKSOURCE_HSI48            USB_MOCK_CLK_HSI48
#define __HAL_RCC_GET_USB_SOURCE()        usb_mock_get_clk_src()
#define stm32h7_clock_select_usb_crs_sync usb_mock_select_crs_sync
#define stm32h7_variant_core_clock_hz     usb_mock_core_clock_hz
#define h7_mock_pwr_get_flag              usb_mock_pwr_flag
#define NVIC_SetPendingIRQ                usb_mock_nvic_set_pending
#define os_device_irq_attach              usb_mock_irq_attach
#define os_usb_dev_register_device        usb_mock_register
#define os_usb_udc_on_reset               usb_mock_on_reset
#define os_usb_udc_on_disconnect          usb_mock_on_disconnect
#define os_usb_udc_on_suspend             usb_mock_on_suspend
#define os_usb_udc_on_resume              usb_mock_on_resume
#define os_usb_udc_on_setup               usb_mock_on_setup
#define os_usb_udc_on_setup_dma           usb_mock_on_setup_dma
#define os_usb_udc_on_ep_in_done          usb_mock_on_ep_in_done
#define os_usb_udc_on_ep_out_done         usb_mock_on_ep_out_done
#define os_dma_resolve_range              usb_mock_dma_resolve
#define os_dma_alloc                      usb_mock_dma_alloc
#define os_dma_free                       usb_mock_dma_free
#define os_dma_sync_range                 usb_mock_dma_sync

#undef READ_REG
#undef WRITE_REG
#undef SET_BIT
#undef CLEAR_BIT
#define READ_REG(REG)                     usb_mock_on_read_reg(&(REG))
#define WRITE_REG(REG, VAL)               usb_mock_on_write_reg(&(REG), (VAL))
#define SET_BIT(REG, BIT)                 usb_mock_on_set_bit(&(REG), (BIT))
#define CLEAR_BIT(REG, BIT)               usb_mock_on_clear_bit(&(REG), (BIT))

#include <stm32h7_usb_device.c>

#undef READ_REG
#undef WRITE_REG
#undef SET_BIT
#undef CLEAR_BIT
#define READ_REG(REG)                     ((REG))
#define WRITE_REG(REG, VAL)               ((REG) = (VAL))
#define SET_BIT(REG, BIT)                 ((REG) |= (BIT))
#define CLEAR_BIT(REG, BIT)               ((REG) &= ~(BIT))

/* =========================================================================
 * Reusable Test Fixture (B4: zero copy-pasted boilerplate)
 * ========================================================================= */

typedef struct usb_fixture_t
{
  stm32h7_usb_device_priv_storage        priv_store;
  stm32h7_usb_device_port               *priv;
  struct stm32h7_usb_device_driver_config cfg;
  os_usb_dev_family_config_t             fam;
  struct stm32h7_irq_config              irq_cfg;
  os_resource                            res[1];
  os_device_desc                         dev;
  USB_OTG_GlobalTypeDef                 *inst;
} usb_fixture_t;

static const uint16_t k_usb_fifos[4] = { 32u, 64u, 64u, 64u };

static void usb_fixture_init(usb_fixture_t *fx,
                             USB_OTG_GlobalTypeDef *inst,
                             IRQn_Type irqn,
                             bool dma_mode,
                             bool vbus_sense)
{
  memset(fx, 0, sizeof(*fx));
  fx->priv = (stm32h7_usb_device_port *)(uintptr_t)&fx->priv_store;
  fx->inst = inst;

  fx->cfg.instance            = inst;
  fx->cfg.tx_fifo_words       = k_usb_fifos;
  fx->cfg.tx_fifo_count       = 4u;
  fx->cfg.rx_fifo_words       = 128u;
  fx->cfg.phy_itface          = USB_OTG_EMBEDDED_PHY;
  fx->cfg.speed               = USBD_FS_SPEED;
  fx->cfg.dev_endpoints       = 6u;
  fx->cfg.vbus_sensing_enable = vbus_sense;
  fx->cfg.dma_enable          = dma_mode;

  fx->fam.dma.tx_mode         = dma_mode ? OS_TRANSPORT_DMA : OS_TRANSPORT_IRQ;
  fx->fam.dma.rx_mode         = dma_mode ? OS_TRANSPORT_DMA : OS_TRANSPORT_IRQ;
  fx->fam.max_endpoints       = 4u;
  fx->fam.hs_capable          = false;

  fx->irq_cfg.irqn            = irqn;
  fx->irq_cfg.priority        = 10u;
  fx->res[0].kind             = OS_RESOURCE_IRQ;
  fx->res[0].provider         = NULL;
  fx->res[0].config           = (const uint8_t *)&fx->irq_cfg;
  fx->res[0].config_size      = (uint32_t)sizeof(fx->irq_cfg);

  fx->dev.name                = "usb0";
  fx->dev.family              = OS_FAMILY_USB_DEV;
  fx->dev.family_config       = (uint8_t *)&fx->fam;
  fx->dev.hw_config           = (uint8_t *)&fx->cfg;
  fx->dev.drv_priv            = (uintptr_t)&fx->priv_store;
  fx->dev.resources           = fx->res;
  fx->dev.resource_count      = 1u;
}

static bool usb_fixture_probe_start(usb_fixture_t *fx, uintptr_t setup_dma)
{
  if (stm32h7_usb_device_probe(&fx->dev, &fx->cfg).code != OS_OK)
    {
      return false;
    }
  return stm32h7_usb_start(&fx->priv->hw, setup_dma).code == OS_OK;
}

static void usb_fixture_deliver_bus_reset(usb_fixture_t *fx)
{
  fx->inst->GINTSTS |= USB_OTG_GINTSTS_USBRST;
  on_usb_irq(&fx->priv->irq_listener);
  fx->inst->GINTSTS |= USB_OTG_GINTSTS_ENUMDNE;
  on_usb_irq(&fx->priv->irq_listener);
}

static void usb_fixture_deliver_pending_nvic(usb_fixture_t *fx)
{
  if (g_usb_mock.nvic_pending_flag)
    {
      g_usb_mock.nvic_pending_flag = false;
      on_usb_irq(&fx->priv->irq_listener);
    }
}

/* =========================================================================
 * Test 1: Probe Gate 6, Split Ops, CRS Sync & H743 USB2_OTG_FS
 * ========================================================================= */

static int test_usb_probe_gate6_split_ops_and_h743_fs(void)
{
  usb_fixture_t fx;
  os_result rc;

  usb_mock_reset();
  usb_fixture_init(&fx, USB_OTG_HS, OTG_HS_IRQn, true, false);

  /* Invalid speed */
  fx.cfg.speed = 1u;
  TEST_CHECK(stm32h7_usb_device_probe(&fx.dev, &fx.cfg).code != OS_OK);
  fx.cfg.speed = USBD_FS_SPEED;

  /* Embedded PHY cannot run HS speed */
  fx.cfg.speed      = USBD_HS_SPEED;
  fx.fam.hs_capable = true;
  TEST_CHECK(stm32h7_usb_device_probe(&fx.dev, &fx.cfg).code != OS_OK);
  fx.cfg.speed      = USBD_FS_SPEED;
  fx.fam.hs_capable = false;

  /* NULL family_config */
  fx.dev.family_config = NULL;
  TEST_CHECK(stm32h7_usb_device_probe(&fx.dev, &fx.cfg).code != OS_OK);
  fx.dev.family_config = (uint8_t *)&fx.fam;

  /* DMA mismatch */
  fx.fam.dma.tx_mode = OS_TRANSPORT_IRQ;
  fx.fam.dma.rx_mode = OS_TRANSPORT_IRQ;
  TEST_CHECK(stm32h7_usb_device_probe(&fx.dev, &fx.cfg).code != OS_OK);
  fx.fam.dma.tx_mode = OS_TRANSPORT_DMA;
  fx.fam.dma.rx_mode = OS_TRANSPORT_DMA;

  /* hs_capable mismatch */
  fx.fam.hs_capable = true;
  TEST_CHECK(stm32h7_usb_device_probe(&fx.dev, &fx.cfg).code != OS_OK);
  fx.fam.hs_capable = false;

  /* max_endpoints > dev_endpoints */
  fx.fam.max_endpoints = 7u;
  TEST_CHECK(stm32h7_usb_device_probe(&fx.dev, &fx.cfg).code != OS_OK);
  fx.fam.max_endpoints = 4u;

  /* Bogus instance */
  fx.cfg.instance = &g_usb_bogus;
  TEST_CHECK(stm32h7_usb_device_probe(&fx.dev, &fx.cfg).code != OS_OK);
  fx.cfg.instance = USB_OTG_HS;

  /* Wrong IRQn */
  fx.irq_cfg.irqn = (IRQn_Type)11;
  TEST_CHECK(stm32h7_usb_device_probe(&fx.dev, &fx.cfg).code != OS_OK);
  fx.irq_cfg.irqn = OTG_HS_IRQn;

  /* Valid DMA probe on USB_OTG_HS selects USB1 CRS and binds DMA split ops */
  rc = stm32h7_usb_device_probe(&fx.dev, &fx.cfg);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(fx.priv->irqn == OTG_HS_IRQn);
  TEST_CHECK(g_usb_mock.crs_sync_calls == 1u);
  TEST_CHECK(g_usb_mock.crs_sync_last_src == RCC_CRS_SYNC_SOURCE_USB1);
  TEST_CHECK(g_usb_mock.registered_hw->ops == &g_stm32h7_usb_ops_dma);
  TEST_CHECK(g_usb_mock.registered_hw->ops->ep_tx_dma != NULL);
  TEST_CHECK(g_usb_mock.registered_hw->ops->ep_tx_irq == NULL);

  /* Non-HSI48 clock skips CRS sync */
  usb_mock_reset();
  g_usb_mock.usb_clk_source = USB_MOCK_CLK_PLL3;
  usb_fixture_init(&fx, USB_OTG_HS, OTG_HS_IRQn, false, false);
  TEST_CHECK(stm32h7_usb_device_probe(&fx.dev, &fx.cfg).code == OS_OK);
  TEST_CHECK(g_usb_mock.crs_sync_calls == 0u);
  TEST_CHECK(g_usb_mock.registered_hw->ops == &g_stm32h7_usb_ops_irq);
  TEST_CHECK(g_usb_mock.registered_hw->ops->ep_tx_irq != NULL);
  TEST_CHECK(g_usb_mock.registered_hw->ops->ep_tx_dma == NULL);

  /* ULPI PHY on USB_OTG_HS skips CRS sync */
  usb_mock_reset();
  usb_fixture_init(&fx, USB_OTG_HS, OTG_HS_IRQn, false, false);
  fx.cfg.phy_itface = USB_OTG_ULPI_PHY;
  fx.cfg.speed      = USBD_HS_SPEED;
  fx.fam.hs_capable = true;
  TEST_CHECK(stm32h7_usb_device_probe(&fx.dev, &fx.cfg).code == OS_OK);
  TEST_CHECK(g_usb_mock.crs_sync_calls == 0u);

  /* H743 USB2_OTG_FS: ULPI rejected; embedded PHY selects RCC_CRS_SYNC_SOURCE_USB2 */
  usb_mock_reset();
  usb_fixture_init(&fx, USB2_OTG_FS, OTG_FS_IRQn, true, false);
  fx.cfg.phy_itface = USB_OTG_ULPI_PHY;
  fx.cfg.speed      = USBD_HS_SPEED;
  fx.fam.hs_capable = true;
  TEST_CHECK(stm32h7_usb_device_probe(&fx.dev, &fx.cfg).code == OS_CONFIG_CONFLICT);

  fx.cfg.phy_itface = USB_OTG_EMBEDDED_PHY;
  fx.cfg.speed      = USBD_FS_SPEED;
  fx.fam.hs_capable = false;
  TEST_CHECK(stm32h7_usb_device_probe(&fx.dev, &fx.cfg).code == OS_OK);
  TEST_CHECK(fx.priv->irqn == OTG_FS_IRQn);
  TEST_CHECK(g_usb_mock.crs_sync_calls == 1u);
  TEST_CHECK(g_usb_mock.crs_sync_last_src == RCC_CRS_SYNC_SOURCE_USB2);
  TEST_CHECK(g_usb_mock.epctl_rmw_violations == 0u);
  TEST_CHECK(g_usb_mock.epena_echo_violations == 0u);
  return 0;
}

/* =========================================================================
 * Test 2: ep_open / ep_close Clear Sticky STALL, Stale *EPINT & DIEPEMPMSK (A3)
 * ========================================================================= */

static int test_usb_ep_open_close_clears_stall_epint_and_empmsk(void)
{
  usb_fixture_t fx;

  usb_mock_reset();
  usb_fixture_init(&fx, USB_OTG_HS, OTG_HS_IRQn, false, false);
  TEST_CHECK(usb_fixture_probe_start(&fx, 0u));

  /* ep_open rejects EP0 and non-EP0 CONTROL, enforces FS/HS MPS & FIFO limits */
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x00u, OS_USB_EP_TYPE_CONTROL, 64u).code == OS_INVALID_ARGUMENT);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x80u, OS_USB_EP_TYPE_CONTROL, 64u).code == OS_INVALID_ARGUMENT);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x81u, OS_USB_EP_TYPE_CONTROL, 64u).code == OS_UNSUPPORTED);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x81u, OS_USB_EP_TYPE_BULK, 128u).code == OS_INVALID_ARGUMENT);

  fx.cfg.speed         = USBD_HS_SPEED;
  g_usb_mock.dev_speed = USBD_HS_SPEED;
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x01u, OS_USB_EP_TYPE_INTERRUPT, 1024u).code == OS_CONFIG_CONFLICT);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x01u, OS_USB_EP_TYPE_BULK, 512u).code == OS_OK);
  fx.cfg.speed         = USBD_FS_SPEED;
  g_usb_mock.dev_speed = USBD_FS_SPEED;

  /* Zeroed in_ep[2] slot: ep_close(0x82) aborts active EPENA==1 IN EP cleanly,
   * clears DAINTMSK/USBAEP/STALL via dwc2_modify_epctl (zero bare RMW / EPENA echo),
   * does NOT touch EP0, and clears stale DIEPINT2 + DIEPEMPMSK[2].
   */
  memset(&fx.priv->in_ep[2], 0, sizeof(fx.priv->in_ep[2]));
  fx.inst->mock_outep[0].DOEPCTL = USB_OTG_DOEPCTL_STALL;
  fx.inst->mock_dev.DAINTMSK     = (UINT32_C(1) << 2) | (UINT32_C(1) << 1);
  fx.inst->mock_inep[2].DIEPCTL  = USB_OTG_DIEPCTL_USBAEP | USB_OTG_DIEPCTL_STALL |
                                   USB_OTG_DIEPCTL_EPENA | 64u;
  fx.inst->mock_inep[2].DIEPINT  = USB_OTG_DIEPINT_XFRC | USB_OTG_DIEPINT_TOC;
  fx.inst->mock_dev.DIEPEMPMSK   = (UINT32_C(1) << 2) | (UINT32_C(1) << 1);
  stm32h7_usb_ep_close(&fx.priv->hw, 0x82u);
  TEST_CHECK(!usb_is_faulted(fx.priv));
  TEST_CHECK((fx.inst->mock_inep[2].DIEPCTL &
              (USB_OTG_DIEPCTL_EPENA | USB_OTG_DIEPCTL_USBAEP |
               USB_OTG_DIEPCTL_STALL | USB_OTG_DIEPCTL_MPSIZ)) == 0u);
  TEST_CHECK((fx.inst->mock_dev.DAINTMSK & (UINT32_C(1) << 2)) == 0u);
  TEST_CHECK((fx.inst->mock_dev.DAINTMSK & (UINT32_C(1) << 1)) != 0u);
  TEST_CHECK((fx.inst->mock_outep[0].DOEPCTL & USB_OTG_DOEPCTL_STALL) != 0u);
  TEST_CHECK(fx.inst->mock_inep[2].DIEPINT == 0u);
  TEST_CHECK((fx.inst->mock_dev.DIEPEMPMSK & (UINT32_C(1) << 2)) == 0u);
  TEST_CHECK((fx.inst->mock_dev.DIEPEMPMSK & (UINT32_C(1) << 1)) != 0u);

  /* Zeroed out_ep[3] slot: ep_close(0x03) aborts active EPENA==1 OUT EP cleanly
   * and clears DOEPCTL3.STALL/USBAEP + DAINTMSK + stale DOEPINT3.
   */
  memset(&fx.priv->out_ep[3], 0, sizeof(fx.priv->out_ep[3]));
  fx.inst->mock_dev.DAINTMSK    |= (UINT32_C(1) << 19);
  fx.inst->mock_outep[3].DOEPCTL = USB_OTG_DOEPCTL_USBAEP | USB_OTG_DOEPCTL_STALL |
                                   USB_OTG_DOEPCTL_EPENA | 64u;
  fx.inst->mock_outep[3].DOEPINT = USB_OTG_DOEPINT_XFRC | USB_OTG_DOEPINT_OTEPSPR;
  stm32h7_usb_ep_close(&fx.priv->hw, 0x03u);
  TEST_CHECK(!usb_is_faulted(fx.priv));
  TEST_CHECK((fx.inst->mock_outep[3].DOEPCTL &
              (USB_OTG_DOEPCTL_EPENA | USB_OTG_DOEPCTL_USBAEP |
               USB_OTG_DOEPCTL_STALL | USB_OTG_DOEPCTL_MPSIZ)) == 0u);
  TEST_CHECK((fx.inst->mock_dev.DAINTMSK & (UINT32_C(1) << 19)) == 0u);
  TEST_CHECK(fx.inst->mock_outep[3].DOEPINT == 0u);

  /* A3: ep_open clears sticky STALL + stale *EPINT + DIEPEMPMSK strictly BEFORE USB_ActivateEndpoint */
  fx.inst->mock_inep[2].DIEPCTL = USB_OTG_DIEPCTL_STALL;
  fx.inst->mock_inep[2].DIEPINT = USB_OTG_DIEPINT_XFRC | USB_OTG_DIEPINT_EPDISD;
  fx.inst->mock_dev.DIEPEMPMSK  = (UINT32_C(1) << 2);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x82u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);
  TEST_CHECK((fx.inst->mock_inep[2].DIEPCTL & USB_OTG_DIEPCTL_STALL) == 0u);
  TEST_CHECK(g_usb_mock.act_ep_saw_clean_epint);
  TEST_CHECK(g_usb_mock.act_ep_saw_clean_empmsk);

  fx.inst->mock_outep[3].DOEPCTL = USB_OTG_DOEPCTL_STALL;
  fx.inst->mock_outep[3].DOEPINT = USB_OTG_DOEPINT_XFRC | USB_OTG_DOEPINT_EPDISD;
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x03u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);
  TEST_CHECK((fx.inst->mock_outep[3].DOEPCTL & USB_OTG_DOEPCTL_STALL) == 0u);
  TEST_CHECK(g_usb_mock.act_ep_saw_clean_epint);

  /* A2: Non-faulted ep_stall(true/false) on EP0 & active non-EP0 IN/OUT/ISOC */
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x81u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x83u, OS_USB_EP_TYPE_ISOCHRONOUS, 64u).code == OS_OK);

  /* EP0 IN & OUT stall / clear: no EPDIS, no SD0PID, zero EPENA echo */
  fx.inst->mock_inep[0].DIEPCTL  = USB_OTG_DIEPCTL_USBAEP | USB_OTG_DIEPCTL_EPENA;
  fx.inst->mock_outep[0].DOEPCTL = USB_OTG_DOEPCTL_USBAEP | USB_OTG_DOEPCTL_EPENA;
  g_usb_mock.in_sd0pid_writes[0] = 0u;
  g_usb_mock.out_sd0pid_writes[0] = 0u;
  g_usb_mock.in_epdis_with_stall_writes[0] = 0u;
  TEST_CHECK(stm32h7_usb_ep_stall(&fx.priv->hw, 0x80u, true).code == OS_OK);
  TEST_CHECK(stm32h7_usb_ep_is_stalled(&fx.priv->hw, 0x80u));
  TEST_CHECK(g_usb_mock.in_epdis_with_stall_writes[0] == 0u);
  TEST_CHECK(stm32h7_usb_ep_stall(&fx.priv->hw, 0x80u, false).code == OS_OK);
  TEST_CHECK(!stm32h7_usb_ep_is_stalled(&fx.priv->hw, 0x80u));
  TEST_CHECK(g_usb_mock.in_sd0pid_writes[0] == 0u);
  TEST_CHECK(stm32h7_usb_ep_stall(&fx.priv->hw, 0x00u, true).code == OS_OK);
  TEST_CHECK(stm32h7_usb_ep_is_stalled(&fx.priv->hw, 0x00u));
  TEST_CHECK(stm32h7_usb_ep_stall(&fx.priv->hw, 0x00u, false).code == OS_OK);
  TEST_CHECK(g_usb_mock.out_sd0pid_writes[0] == 0u);

  /* Active non-EP0 Bulk IN (EPENA==1): stall sets STALL|EPDIS (RM0433 s57.17.6),
   * clear stall sets SD0PID_SEVNFRM — all with ZERO EPENA echo.
   */
  fx.inst->mock_inep[1].DIEPCTL = USB_OTG_DIEPCTL_USBAEP | USB_OTG_DIEPCTL_EPENA;
  g_usb_mock.in_epdis_with_stall_writes[1] = 0u;
  g_usb_mock.in_sd0pid_writes[1]           = 0u;
  TEST_CHECK(stm32h7_usb_ep_stall(&fx.priv->hw, 0x81u, true).code == OS_OK);
  TEST_CHECK(g_usb_mock.in_epdis_with_stall_writes[1] == 1u);
  TEST_CHECK((fx.inst->mock_inep[1].DIEPCTL & USB_OTG_DIEPCTL_EPENA) == 0u);
  TEST_CHECK(stm32h7_usb_ep_is_stalled(&fx.priv->hw, 0x81u));
  TEST_CHECK(stm32h7_usb_ep_stall(&fx.priv->hw, 0x81u, false).code == OS_OK);
  TEST_CHECK(!stm32h7_usb_ep_is_stalled(&fx.priv->hw, 0x81u));
  TEST_CHECK(g_usb_mock.in_sd0pid_writes[1] == 1u);

  /* Idle non-EP0 Bulk IN (EPENA==0): stall does NOT set EPDIS */
  g_usb_mock.in_epdis_with_stall_writes[1] = 0u;
  TEST_CHECK(stm32h7_usb_ep_stall(&fx.priv->hw, 0x81u, true).code == OS_OK);
  TEST_CHECK(g_usb_mock.in_epdis_with_stall_writes[1] == 0u);
  TEST_CHECK(stm32h7_usb_ep_stall(&fx.priv->hw, 0x81u, false).code == OS_OK);

  /* Active non-EP0 Bulk OUT (EPENA==1): stall & clear (SD0PID) with ZERO EPENA echo */
  fx.inst->mock_outep[3].DOEPCTL  = USB_OTG_DOEPCTL_USBAEP | USB_OTG_DOEPCTL_EPENA;
  g_usb_mock.out_sd0pid_writes[3] = 0u;
  TEST_CHECK(stm32h7_usb_ep_stall(&fx.priv->hw, 0x03u, true).code == OS_OK);
  TEST_CHECK(stm32h7_usb_ep_is_stalled(&fx.priv->hw, 0x03u));
  TEST_CHECK(stm32h7_usb_ep_stall(&fx.priv->hw, 0x03u, false).code == OS_OK);
  TEST_CHECK(!stm32h7_usb_ep_is_stalled(&fx.priv->hw, 0x03u));
  TEST_CHECK(g_usb_mock.out_sd0pid_writes[3] == 1u);

  /* Non-EP0 ISOC clear stall does NOT set SD0PID_SEVNFRM */
  g_usb_mock.in_sd0pid_writes[3] = 0u;
  TEST_CHECK(stm32h7_usb_ep_stall(&fx.priv->hw, 0x83u, true).code == OS_OK);
  TEST_CHECK(stm32h7_usb_ep_stall(&fx.priv->hw, 0x83u, false).code == OS_OK);
  TEST_CHECK(g_usb_mock.in_sd0pid_writes[3] == 0u);

  TEST_CHECK(g_usb_mock.clear_stall_calls == 0u);
  TEST_CHECK(g_usb_mock.deactivate_ep_calls == 0u);
  TEST_CHECK(g_usb_mock.epctl_rmw_violations == 0u);
  TEST_CHECK(g_usb_mock.epena_echo_violations == 0u);
  TEST_CHECK(g_usb_mock.flush_while_ep_active_violations == 0u);

  /* B1/B3 self-test: prove mock LL bare-RMW monitor & GSNPSID > 3.00a guard are live */
  {
    USB_OTG_EPTypeDef probe_ep;
    memset(&probe_ep, 0, sizeof(probe_ep));
    probe_ep.num   = 1u;
    probe_ep.is_in = 1u;
    probe_ep.type  = EP_TYPE_BULK;
    fx.inst->mock_inep[1].DIEPCTL = USB_OTG_DIEPCTL_USBAEP | USB_OTG_DIEPCTL_EPENA;
    (void)USB_EPSetStall(fx.inst, &probe_ep);
    (void)USB_EPClearStall(fx.inst, &probe_ep);
    (void)USB_DeactivateEndpoint(fx.inst, &probe_ep);
    (void)USB_ActivateSetup(fx.inst);
    TEST_CHECK(g_usb_mock.epctl_rmw_violations >= 4u);
    TEST_CHECK(g_usb_mock.epena_echo_violations >= 2u);
    fx.inst->mock_outep[0].DOEPCTL  = USB_OTG_DOEPCTL_EPENA;
    fx.inst->mock_outep[0].DOEPTSIZ = 0u;
    (void)USB_EP0_OutStart(fx.inst, 0u, NULL);
    TEST_CHECK(fx.inst->mock_outep[0].DOEPTSIZ == 0u); /* GSNPSID > 3.00a skips reload */
    g_usb_mock.epctl_rmw_violations  = 0u;
    g_usb_mock.epena_echo_violations = 0u;
  }

  stm32h7_usb_stop(&fx.priv->hw);
  TEST_CHECK(g_usb_mock.epctl_rmw_violations == 0u);
  TEST_CHECK(g_usb_mock.epena_echo_violations == 0u);
  return 0;
}

/* =========================================================================
 * Test 3: IN & OUT EP Abort Silicon Contracts (A1, A5, A8, B2)
 * ========================================================================= */

static int test_usb_in_and_out_ep_abort_silicon_contracts(void)
{
  usb_fixture_t fx;
  uint32_t before_tx;

  usb_mock_reset();
  usb_fixture_init(&fx, USB_OTG_HS, OTG_HS_IRQn, true, false);
  TEST_CHECK(usb_fixture_probe_start(&fx, UINT32_C(0x30002000)));
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x81u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x01u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);

  /* IN EP0 idle (EPENA==0, NAKSTS==1 and NAKSTS==0): no fault, TxFIFO 0 flushed */
  fx.inst->mock_inep[0].DIEPCTL = USB_OTG_DIEPCTL_NAKSTS;
  fx.inst->mock_inep[0].DIEPINT = USB_OTG_DIEPINT_XFRC;
  before_tx = g_usb_mock.tx_flush_writes;
  stm32h7_usb_ep_abort(&fx.priv->hw, 0x80u);
  TEST_CHECK(!usb_is_faulted(fx.priv));
  TEST_CHECK(g_usb_mock.tx_flush_writes == before_tx + 1u);
  TEST_CHECK(g_usb_mock.last_tx_flush_num == 0u);
  TEST_CHECK((fx.inst->mock_inep[0].DIEPINT &
              (USB_OTG_DIEPINT_INEPNE | USB_OTG_DIEPINT_XFRC)) == 0u);

  fx.inst->mock_inep[0].DIEPCTL = 0u;
  fx.inst->mock_inep[0].DIEPINT = 0u;
  before_tx = g_usb_mock.tx_flush_writes;
  stm32h7_usb_ep_abort(&fx.priv->hw, 0x80u);
  TEST_CHECK(!usb_is_faulted(fx.priv));
  TEST_CHECK(g_usb_mock.tx_flush_writes == before_tx + 1u);
  TEST_CHECK(g_usb_mock.last_tx_flush_num == 0u);

  /* IN EP0 active + already NAK: no fault even without INEPNE firing */
  fx.inst->mock_inep[0].DIEPCTL = USB_OTG_DIEPCTL_EPENA | USB_OTG_DIEPCTL_NAKSTS;
  fx.inst->mock_inep[0].DIEPINT = 0u;
  before_tx = g_usb_mock.tx_flush_writes;
  stm32h7_usb_ep_abort(&fx.priv->hw, 0x80u);
  TEST_CHECK(!usb_is_faulted(fx.priv));
  TEST_CHECK(g_usb_mock.tx_flush_writes == before_tx + 1u);

  /* IN EP0 active + NAKSTS==0 (healthy): sets NAKSTS, clears INEPNE & XFRC, flushes */
  fx.inst->mock_inep[0].DIEPCTL = USB_OTG_DIEPCTL_EPENA;
  fx.inst->mock_inep[0].DIEPINT = USB_OTG_DIEPINT_XFRC;
  before_tx = g_usb_mock.tx_flush_writes;
  stm32h7_usb_ep_abort(&fx.priv->hw, 0x80u);
  TEST_CHECK(!usb_is_faulted(fx.priv));
  TEST_CHECK((fx.inst->mock_inep[0].DIEPCTL & USB_OTG_DIEPCTL_NAKSTS) != 0u);
  TEST_CHECK(fx.inst->mock_inep[0].DIEPINT == 0u);
  TEST_CHECK(g_usb_mock.tx_flush_writes == before_tx + 1u);

  /* IN EP1 active + already NAK with stuck_in_nak: NAKSTS fast-path disables EP1 & flushes */
  g_usb_mock.stuck_in_nak       = true;
  fx.inst->mock_inep[1].DIEPCTL = USB_OTG_DIEPCTL_EPENA | USB_OTG_DIEPCTL_NAKSTS;
  fx.inst->mock_inep[1].DIEPINT = USB_OTG_DIEPINT_XFRC;
  before_tx = g_usb_mock.tx_flush_writes;
  stm32h7_usb_ep_abort(&fx.priv->hw, 0x81u);
  TEST_CHECK(!usb_is_faulted(fx.priv));
  TEST_CHECK((fx.inst->mock_inep[1].DIEPCTL & USB_OTG_DIEPCTL_EPENA) == 0u);
  TEST_CHECK(fx.inst->mock_inep[1].DIEPINT == 0u);
  TEST_CHECK(g_usb_mock.tx_flush_writes == before_tx + 1u);
  TEST_CHECK(g_usb_mock.last_tx_flush_num == 1u);
  g_usb_mock.stuck_in_nak = false;

  /* A1: IN EP1 active with STALE EPDISD==1 and stuck_epdis==true MUST fault
   * (must clear EPDISD before EPDIS and wait strictly for EPENA == 0).
   */
  g_usb_mock.stuck_epdis        = true;
  fx.inst->mock_inep[1].DIEPCTL = USB_OTG_DIEPCTL_EPENA;
  fx.inst->mock_inep[1].DIEPINT = USB_OTG_DIEPINT_EPDISD;
  before_tx = g_usb_mock.tx_flush_writes;
  stm32h7_usb_ep_abort(&fx.priv->hw, 0x81u);
  TEST_CHECK(usb_is_faulted(fx.priv));
  TEST_CHECK(g_usb_mock.tx_flush_writes == before_tx);
  /* A8: pre-CSRST quiesce & post-CSRST isolation */
  TEST_CHECK(g_usb_mock.csrst_writes == 1u);
  TEST_CHECK(g_usb_mock.csrst_saw_sdis);
  TEST_CHECK(g_usb_mock.csrst_saw_pwrdwn_zero);
  TEST_CHECK(g_usb_mock.csrst_saw_gint_off);
  TEST_CHECK((fx.inst->GCCFG & USB_OTG_GCCFG_PWRDWN) == 0u);
  TEST_CHECK((fx.inst->GUSBCFG & USB_OTG_GUSBCFG_FDMOD) != 0u);
  TEST_CHECK((fx.inst->mock_dev.DCTL & USB_OTG_DCTL_SDIS) != 0u);
  TEST_CHECK((fx.inst->GAHBCFG & USB_OTG_GAHBCFG_GINT) == 0u);

  /* Faulted fail-closed APIs + ep_is_stalled SW fallback + ep_close skips LL */
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x82u, OS_USB_EP_TYPE_BULK, 64u).code == OS_IO_ERROR);
  TEST_CHECK(stm32h7_usb_ep_stall(&fx.priv->hw, 0x81u, true).code == OS_IO_ERROR);
  TEST_CHECK(stm32h7_usb_set_address(&fx.priv->hw, 5u).code == OS_IO_ERROR);
  TEST_CHECK(stm32h7_usb_ep0_arm_setup(&fx.priv->hw, UINT32_C(0x30002000)).code == OS_IO_ERROR);
  TEST_CHECK(stm32h7_usb_ep_tx_dma(&fx.priv->hw, 0x81u, 0u, 0u).code == OS_IO_ERROR);
  fx.priv->in_ep[1].is_stall    = 1u;
  fx.inst->mock_inep[1].DIEPCTL = 0u;
  TEST_CHECK(stm32h7_usb_ep_is_stalled(&fx.priv->hw, 0x81u));
  {
    fx.inst->mock_dev.DAINTMSK    = UINT32_C(0x00000002);
    fx.inst->mock_inep[1].DIEPCTL = USB_OTG_DIEPCTL_USBAEP | USB_OTG_DIEPCTL_STALL;
    fx.inst->mock_inep[1].DIEPINT = USB_OTG_DIEPINT_XFRC;
    stm32h7_usb_ep_close(&fx.priv->hw, 0x81u);
    TEST_CHECK(fx.inst->mock_dev.DAINTMSK == UINT32_C(0x00000002));
    TEST_CHECK(fx.inst->mock_inep[1].DIEPCTL ==
               (USB_OTG_DIEPCTL_USBAEP | USB_OTG_DIEPCTL_STALL));
    TEST_CHECK(fx.inst->mock_inep[1].DIEPINT == USB_OTG_DIEPINT_XFRC);
    TEST_CHECK(fx.priv->in_ep[1].maxpacket == 0u);
    TEST_CHECK(fx.priv->in_ep[1].is_stall == 0u);
  }

  /* A1 variant: EPDIS asserts EPDISD while EPENA stays 1 -> MUST STILL fault */
  g_usb_mock.stuck_epdis             = false;
  stm32h7_usb_stop(&fx.priv->hw);
  TEST_CHECK(stm32h7_usb_start(&fx.priv->hw, UINT32_C(0x30002000)).code == OS_OK);
  g_usb_mock.stuck_epdis             = true;
  g_usb_mock.stuck_epdis_sets_epdisd = true;
  fx.inst->mock_inep[1].DIEPCTL      = USB_OTG_DIEPCTL_EPENA;
  fx.inst->mock_inep[1].DIEPINT      = 0u;
  stm32h7_usb_ep_abort(&fx.priv->hw, 0x81u);
  TEST_CHECK(usb_is_faulted(fx.priv));

  /* Restart for OUT EP1 abort matrix (B2) */
  g_usb_mock.stuck_epdis             = false;
  g_usb_mock.stuck_epdis_sets_epdisd = false;
  stm32h7_usb_stop(&fx.priv->hw);
  TEST_CHECK(stm32h7_usb_start(&fx.priv->hw, UINT32_C(0x30002000)).code == OS_OK);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x01u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);

  /* OUT EP1 idle (EPENA==0): skips SGONAK, clears XFRC */
  {
    uint32_t before_sgonak = g_usb_mock.sgonak_writes;
    fx.inst->mock_outep[1].DOEPCTL = USB_OTG_DOEPCTL_NAKSTS;
    fx.inst->mock_outep[1].DOEPINT = USB_OTG_DOEPINT_XFRC;
    stm32h7_usb_ep_abort(&fx.priv->hw, 0x01u);
    TEST_CHECK(!usb_is_faulted(fx.priv));
    TEST_CHECK(g_usb_mock.sgonak_writes == before_sgonak);
    TEST_CHECK(fx.inst->mock_outep[1].DOEPINT == 0u);
  }

  /* OUT EP1 active (healthy): SGONAK -> BOUTNAKEFF -> EPDIS -> EPENA==0 -> CGONAK */
  {
    uint32_t before_sg = g_usb_mock.sgonak_writes;
    uint32_t before_cg = g_usb_mock.cgonak_writes;
    fx.inst->mock_outep[1].DOEPCTL = USB_OTG_DOEPCTL_EPENA;
    fx.inst->mock_outep[1].DOEPINT = USB_OTG_DOEPINT_XFRC | USB_OTG_DOEPINT_EPDISD;
    stm32h7_usb_ep_abort(&fx.priv->hw, 0x01u);
    TEST_CHECK(!usb_is_faulted(fx.priv));
    TEST_CHECK(g_usb_mock.sgonak_writes == before_sg + 1u);
    TEST_CHECK(g_usb_mock.cgonak_writes == before_cg + 1u);
    TEST_CHECK((fx.inst->GINTSTS & USB_OTG_GINTSTS_BOUTNAKEFF) == 0u);
    TEST_CHECK((fx.inst->mock_outep[1].DOEPCTL & USB_OTG_DOEPCTL_EPENA) == 0u);
    TEST_CHECK(fx.inst->mock_outep[1].DOEPINT == 0u);
  }

  /* OUT EP1 self-completes during SGONAK wait: EPENA drops to 0 -> SNAK + CGONAK, no fault */
  {
    uint32_t before_cg = g_usb_mock.cgonak_writes;
    g_usb_mock.clear_out_epena_on_sgonak = true;
    g_usb_mock.clear_out_epena_epnum     = 1u;
    fx.inst->mock_outep[1].DOEPCTL       = USB_OTG_DOEPCTL_EPENA;
    stm32h7_usb_ep_abort(&fx.priv->hw, 0x01u);
    g_usb_mock.clear_out_epena_on_sgonak = false;
    TEST_CHECK(!usb_is_faulted(fx.priv));
    TEST_CHECK(g_usb_mock.cgonak_writes == before_cg + 1u);
    TEST_CHECK((fx.inst->mock_outep[1].DOEPCTL & USB_OTG_DOEPCTL_NAKSTS) != 0u);
  }

  /* OUT EP1 BOUTNAKEFF timeout: writes SNAK + isolates fault */
  g_usb_mock.stuck_boutnakeff    = true;
  fx.inst->mock_outep[1].DOEPCTL = USB_OTG_DOEPCTL_EPENA;
  stm32h7_usb_ep_abort(&fx.priv->hw, 0x01u);
  TEST_CHECK(usb_is_faulted(fx.priv));
  TEST_CHECK((fx.inst->mock_outep[1].DOEPCTL & USB_OTG_DOEPCTL_NAKSTS) != 0u);

  /* A1: OUT EP1 stale EPDISD==1 + stuck_epdis==true MUST fault */
  g_usb_mock.stuck_boutnakeff    = false;
  stm32h7_usb_stop(&fx.priv->hw);
  TEST_CHECK(stm32h7_usb_start(&fx.priv->hw, UINT32_C(0x30002000)).code == OS_OK);
  g_usb_mock.stuck_epdis         = true;
  fx.inst->mock_outep[1].DOEPCTL = USB_OTG_DOEPCTL_EPENA;
  fx.inst->mock_outep[1].DOEPINT = USB_OTG_DOEPINT_EPDISD;
  stm32h7_usb_ep_abort(&fx.priv->hw, 0x01u);
  TEST_CHECK(usb_is_faulted(fx.priv));

  /* Slave-mode OUT EP1 abort drains pending RXFLVL so BOUTNAKEFF asserts */
  usb_mock_reset();
  usb_fixture_init(&fx, USB_OTG_HS, OTG_HS_IRQn, false, false);
  TEST_CHECK(usb_fixture_probe_start(&fx, 0u));
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x01u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);
  {
    uint8_t junk[8] = { 1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u };
    g_usb_mock.defer_boutnakeff_until_rx_empty = true;
    usb_mock_push_rx_pkt(fx.inst, 1u, STS_DATA_UPDT, junk, 8u);
    usb_mock_push_rx_pkt(fx.inst, 1u, STS_DATA_UPDT, junk, 8u);
    fx.inst->mock_outep[1].DOEPCTL = USB_OTG_DOEPCTL_EPENA;
    stm32h7_usb_ep_abort(&fx.priv->hw, 0x01u);
    TEST_CHECK(!usb_is_faulted(fx.priv));
    TEST_CHECK(g_usb_mock.rx_q_count == 0u);
    TEST_CHECK((fx.inst->GINTSTS & USB_OTG_GINTSTS_RXFLVL) == 0u);
    TEST_CHECK((fx.inst->mock_outep[1].DOEPCTL & USB_OTG_DOEPCTL_EPENA) == 0u);
  }

  /* Verify IN EP0 & EP1 stuck_in_nak (even with stale INEPNE) still fault cleanly */
  usb_mock_reset();
  usb_fixture_init(&fx, USB_OTG_HS, OTG_HS_IRQn, true, false);
  TEST_CHECK(usb_fixture_probe_start(&fx, UINT32_C(0x30002000)));
  g_usb_mock.stuck_in_nak       = true;
  fx.inst->mock_inep[0].DIEPCTL = USB_OTG_DIEPCTL_EPENA;
  fx.inst->mock_inep[0].DIEPINT = USB_OTG_DIEPINT_INEPNE;
  stm32h7_usb_ep_abort(&fx.priv->hw, 0x80u);
  TEST_CHECK(usb_is_faulted(fx.priv));

  g_usb_mock.stuck_in_nak = false;
  stm32h7_usb_stop(&fx.priv->hw);
  TEST_CHECK(stm32h7_usb_start(&fx.priv->hw, UINT32_C(0x30002000)).code == OS_OK);
  g_usb_mock.stuck_in_nak       = true;
  fx.inst->mock_inep[1].DIEPCTL = USB_OTG_DIEPCTL_EPENA;
  fx.inst->mock_inep[1].DIEPINT = USB_OTG_DIEPINT_INEPNE;
  stm32h7_usb_ep_abort(&fx.priv->hw, 0x81u);
  TEST_CHECK(usb_is_faulted(fx.priv));

  g_usb_mock.stuck_in_nak = false;
  stm32h7_usb_stop(&fx.priv->hw);
  TEST_CHECK(g_usb_mock.epctl_rmw_violations == 0u);
  TEST_CHECK(g_usb_mock.epena_echo_violations == 0u);
  TEST_CHECK(g_usb_mock.flush_while_ep_active_violations == 0u);
  TEST_CHECK(g_usb_mock.dp_pullup_glitch_violations == 0u);
  return 0;
}

/* =========================================================================
 * Test 4: Full DMA Enumeration, 3-Slot B2B SETUP, IEPINT+STUP Race & EP0 Len (A2, A9)
 * ========================================================================= */

static usb_fixture_t *g_cb_fx;
static uintptr_t      g_cb_setup_base;

static void cb_enum_on_reset(os_usb_speed speed)
{
  (void)speed;
  /* Exact usb_dev_on_reset() sequence: abort EP0 IN/OUT + arm SETUP */
  stm32h7_usb_ep_abort(&g_cb_fx->priv->hw, 0x80u);
  stm32h7_usb_ep_abort(&g_cb_fx->priv->hw, 0x00u);
  (void)stm32h7_usb_ep0_arm_setup(&g_cb_fx->priv->hw, g_cb_setup_base);
}

static void cb_arm_status_out_on_ep0_in_done(uint8_t ep_addr, uint32_t xferred)
{
  (void)xferred;
  if (ep_addr == 0x80u)
    {
      /* Exact usb_ep0.c:118 + usb_dev.c:1018 seam: DMA Status OUT arms 64 B ep0_buf */
      (void)stm32h7_usb_ep_rx_dma(&g_cb_fx->priv->hw, 0x00u,
                                  UINT32_C(0x30003400), OS_USB_EP0_MPS);
    }
}

static void cb_arm_setup_on_ep0_in_done(uint8_t ep_addr, uint32_t xferred)
{
  (void)xferred;
  if (ep_addr == 0x80u)
    {
      (void)stm32h7_usb_ep0_arm_setup(&g_cb_fx->priv->hw, g_cb_setup_base);
    }
}

static void cb_arm_slave_status_out_on_ep0_in_done(uint8_t ep_addr, uint32_t xferred)
{
  (void)xferred;
  if (ep_addr == 0x80u)
    {
      (void)stm32h7_usb_ep_rx_irq(&g_cb_fx->priv->hw, 0x00u, NULL, 0u);
    }
}

static int test_usb_dma_enumeration_b2b_setup_and_stup_race(void)
{
  usb_fixture_t fx;
  const uintptr_t sbase  = UINT32_C(0x30002000);
  const uintptr_t ep0_tx = UINT32_C(0x30003000);
  const uintptr_t ep0_rx = UINT32_C(0x30003400);

  usb_mock_reset();
  usb_fixture_init(&fx, USB_OTG_HS, OTG_HS_IRQn, true, false);
  g_cb_fx                = &fx;
  g_cb_setup_base        = sbase;
  g_usb_mock.cb_on_reset = cb_enum_on_reset;

  /* 1) Full first DMA enumeration: start -> USBRST -> ENUMDNE -> SET_ADDRESS ->
   *    GET_DESCRIPTOR -> Status OUT (64 B ep0_buf) -> SET_CONFIGURATION
   */
  TEST_CHECK(usb_fixture_probe_start(&fx, sbase));
  usb_fixture_deliver_bus_reset(&fx);
  TEST_CHECK(!usb_is_faulted(fx.priv));
  TEST_CHECK(g_usb_mock.on_reset_calls == 1u);
  TEST_CHECK(g_usb_mock.last_reset_speed == OS_USB_SPEED_FULL);
  TEST_CHECK((fx.inst->mock_dev.DCTL & USB_OTG_DCTL_SDIS) == 0u);
  TEST_CHECK(fx.inst->mock_outep[0].DOEPDMA == (uint32_t)sbase);
  TEST_CHECK((fx.inst->mock_outep[0].DOEPTSIZ & USB_OTG_DOEPTSIZ_STUPCNT) ==
             (3u << USB_OTG_DOEPTSIZ_STUPCNT_Pos));
  TEST_CHECK((fx.inst->mock_outep[0].DOEPCTL & USB_OTG_DOEPCTL_EPENA) != 0u);

  /* SET_ADDRESS SETUP arrives in slot 0 (DOEPDMA0 advances to sbase + 8, STUPCNT=2) */
  fx.inst->mock_outep[0].DOEPDMA  = (uint32_t)(sbase + 8u);
  fx.inst->mock_outep[0].DOEPTSIZ = (2u << USB_OTG_DOEPTSIZ_STUPCNT_Pos) | 16u;
  fx.inst->mock_outep[0].DOEPINT  = USB_OTG_DOEPINT_STUP;
  fx.inst->GINTSTS               |= USB_OTG_GINTSTS_OEPINT;
  on_usb_irq(&fx.priv->irq_listener);
  TEST_CHECK(g_usb_mock.on_setup_dma_calls == 1u);
  TEST_CHECK(g_usb_mock.last_setup_bus_addr == sbase);
  TEST_CHECK(stm32h7_usb_set_address(&fx.priv->hw, 7u).code == OS_OK);
  TEST_CHECK(g_usb_mock.last_dev_addr == 7u);

  /* A2: 3-slot back-to-back SETUP keeps active DOEPDMA0 & STUPCNT untouched */
  TEST_CHECK(stm32h7_usb_ep0_arm_setup(&fx.priv->hw, sbase).code == OS_OK);
  TEST_CHECK(fx.inst->mock_outep[0].DOEPDMA == (uint32_t)(sbase + 8u));
  TEST_CHECK((fx.inst->mock_outep[0].DOEPTSIZ & USB_OTG_DOEPTSIZ_STUPCNT) ==
             (2u << USB_OTG_DOEPTSIZ_STUPCNT_Pos));

  /* Slot 1 arrives (DOEPDMA0 -> sbase + 16, STUPCNT = 1) */
  fx.inst->mock_outep[0].DOEPDMA  = (uint32_t)(sbase + 16u);
  fx.inst->mock_outep[0].DOEPTSIZ = (1u << USB_OTG_DOEPTSIZ_STUPCNT_Pos) | 8u;
  fx.inst->mock_outep[0].DOEPINT  = USB_OTG_DOEPINT_STUP;
  fx.inst->GINTSTS               |= USB_OTG_GINTSTS_OEPINT;
  on_usb_irq(&fx.priv->irq_listener);
  TEST_CHECK(g_usb_mock.on_setup_dma_calls == 2u);
  TEST_CHECK(g_usb_mock.last_setup_bus_addr == sbase + 8u);
  TEST_CHECK(stm32h7_usb_ep0_arm_setup(&fx.priv->hw, sbase).code == OS_OK);
  TEST_CHECK(fx.inst->mock_outep[0].DOEPDMA == (uint32_t)(sbase + 16u));
  TEST_CHECK((fx.inst->mock_outep[0].DOEPTSIZ & USB_OTG_DOEPTSIZ_STUPCNT) ==
             (1u << USB_OTG_DOEPTSIZ_STUPCNT_Pos));

  /* A5: Slot 2 (3rd SETUP) drops STUPCNT 1->0 and is a Control Write; arming
   * DATA_OUT via ep_rx_dma(0x00, ep0_rx, 64) MUST reload DOEPTSIZ0.STUPCNT > 0
   * so a preemptive SETUP landing in ep0_rx is never dropped.
   */
  fx.inst->mock_outep[0].DOEPDMA  = (uint32_t)(sbase + 24u);
  fx.inst->mock_outep[0].DOEPTSIZ = 0u;
  fx.inst->mock_outep[0].DOEPINT  = USB_OTG_DOEPINT_STUP;
  fx.inst->GINTSTS               |= USB_OTG_GINTSTS_OEPINT;
  on_usb_irq(&fx.priv->irq_listener);
  TEST_CHECK(g_usb_mock.on_setup_dma_calls == 3u);
  TEST_CHECK(g_usb_mock.last_setup_bus_addr == sbase + 16u);

  TEST_CHECK(stm32h7_usb_ep_rx_dma(&fx.priv->hw, 0x00u, ep0_rx, OS_USB_EP0_MPS).code == OS_OK);
  TEST_CHECK(fx.inst->mock_outep[0].DOEPDMA == (uint32_t)ep0_rx);
  TEST_CHECK((fx.inst->mock_outep[0].DOEPTSIZ & USB_OTG_DOEPTSIZ_STUPCNT) ==
             (3u << USB_OTG_DOEPTSIZ_STUPCNT_Pos));

  /* Preemptive SETUP arrives directly in ep0_rx buffer (DOEPDMA0 -> ep0_rx + 8) */
  fx.inst->mock_outep[0].DOEPDMA  = (uint32_t)(ep0_rx + 8u);
  fx.inst->mock_outep[0].DOEPTSIZ = (2u << USB_OTG_DOEPTSIZ_STUPCNT_Pos) | 56u;
  fx.inst->mock_outep[0].DOEPINT  = USB_OTG_DOEPINT_STUP;
  fx.inst->GINTSTS               |= USB_OTG_GINTSTS_OEPINT;
  on_usb_irq(&fx.priv->irq_listener);
  TEST_CHECK(g_usb_mock.on_setup_dma_calls == 4u);
  TEST_CHECK(g_usb_mock.last_setup_bus_addr == ep0_rx);

  /* DOEPDMA0 is outside [sbase, sbase + 24), so ep0_arm_setup rewinds to sbase */
  TEST_CHECK(stm32h7_usb_ep0_arm_setup(&fx.priv->hw, sbase).code == OS_OK);
  TEST_CHECK(fx.inst->mock_outep[0].DOEPDMA == (uint32_t)sbase);
  TEST_CHECK((fx.inst->mock_outep[0].DOEPTSIZ & USB_OTG_DOEPTSIZ_STUPCNT) ==
             (3u << USB_OTG_DOEPTSIZ_STUPCNT_Pos));

  /* GET_DESCRIPTOR Data IN (18 B) + Status OUT (real 64 B ep0_rx seam) + ZLP XFRC */
  TEST_CHECK(stm32h7_usb_ep_tx_dma(&fx.priv->hw, 0x80u, ep0_tx, 18u).code == OS_OK);
  fx.inst->mock_inep[0].DIEPINT = USB_OTG_DIEPINT_XFRC;
  fx.inst->GINTSTS             |= USB_OTG_GINTSTS_IEPINT;
  on_usb_irq(&fx.priv->irq_listener);
  TEST_CHECK(g_usb_mock.on_ep_in_done_calls == 1u);
  TEST_CHECK(g_usb_mock.last_ep_in_addr == 0x80u);
  TEST_CHECK(g_usb_mock.last_ep_in_xferred == 18u);
  /* F6(b): IN XFRC resets xfer_len/xfer_buff parity with OUT XFRC */
  TEST_CHECK(fx.priv->in_ep[0].xfer_len == 0u);
  TEST_CHECK(fx.priv->in_ep[0].xfer_buff == NULL);

  TEST_CHECK(stm32h7_usb_ep_rx_dma(&fx.priv->hw, 0x00u, ep0_rx, OS_USB_EP0_MPS).code == OS_OK);
  TEST_CHECK(fx.inst->mock_outep[0].DOEPDMA == (uint32_t)ep0_rx);
  fx.inst->mock_outep[0].DOEPTSIZ = (3u << USB_OTG_DOEPTSIZ_STUPCNT_Pos) | OS_USB_EP0_MPS;
  fx.inst->mock_outep[0].DOEPINT  = USB_OTG_DOEPINT_XFRC;
  fx.inst->GINTSTS               |= USB_OTG_GINTSTS_OEPINT;
  on_usb_irq(&fx.priv->irq_listener);
  TEST_CHECK(g_usb_mock.on_ep_out_done_calls == 1u);
  TEST_CHECK(g_usb_mock.last_ep_out_addr == 0x00u);
  TEST_CHECK(g_usb_mock.last_ep_out_xferred == 0u);
  TEST_CHECK(stm32h7_usb_ep0_arm_setup(&fx.priv->hw, sbase).code == OS_OK);
  TEST_CHECK(fx.inst->mock_outep[0].DOEPDMA == (uint32_t)sbase);

  /* SET_CONFIGURATION opens bulk + isoc endpoints */
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x81u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x01u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x82u, OS_USB_EP_TYPE_ISOCHRONOUS, 64u).code == OS_OK);

  /* A2: Simultaneous IEPINT (EP0 IN XFRC) + OEPINT (EP0 OUT STUP):
   * Status OUT submit inside on_ep_in_done MUST skip USB_EPStartXfer so
   * DOEPDMA0 == sbase + 8 stays intact for handle_oep_setup().
   */
  g_usb_mock.cb_on_ep_in_done         = cb_arm_status_out_on_ep0_in_done;
  g_usb_mock.ep0_out_start_xfer_calls = 0u;
  fx.inst->mock_outep[0].DOEPDMA      = (uint32_t)(sbase + 8u);
  fx.inst->mock_outep[0].DOEPTSIZ     = (2u << USB_OTG_DOEPTSIZ_STUPCNT_Pos) | 16u;
  fx.inst->mock_outep[0].DOEPINT      = USB_OTG_DOEPINT_STUP;
  fx.inst->mock_inep[0].DIEPINT       = USB_OTG_DIEPINT_XFRC;
  fx.inst->GINTSTS                   |= USB_OTG_GINTSTS_IEPINT | USB_OTG_GINTSTS_OEPINT;
  on_usb_irq(&fx.priv->irq_listener);
  g_usb_mock.cb_on_ep_in_done = NULL;
  TEST_CHECK(g_usb_mock.ep0_out_start_xfer_calls == 0u);
  TEST_CHECK(g_usb_mock.on_setup_dma_calls == 5u);
  TEST_CHECK(g_usb_mock.last_setup_bus_addr == sbase);

  /* F1: Simultaneous IEPINT (EP0 IN XFRC) + OEPINT (STUP) when HW cleared
   * DOEPCTL0.EPENA == 0: ep0_arm_setup(sbase) inside on_ep_in_done MUST NOT
   * rewind DOEPDMA0 to sbase so handle_oep_setup() delivers sbase (NOT sbase - 8).
   */
  g_usb_mock.cb_on_ep_in_done     = cb_arm_setup_on_ep0_in_done;
  fx.inst->mock_outep[0].DOEPCTL  = USB_OTG_DOEPCTL_USBAEP; /* EPENA == 0 */
  fx.inst->mock_outep[0].DOEPDMA  = (uint32_t)(sbase + 8u);
  fx.inst->mock_outep[0].DOEPTSIZ = 0u;
  fx.inst->mock_outep[0].DOEPINT  = USB_OTG_DOEPINT_STUP;
  fx.inst->mock_inep[0].DIEPINT   = USB_OTG_DIEPINT_XFRC;
  fx.inst->GINTSTS               |= USB_OTG_GINTSTS_IEPINT | USB_OTG_GINTSTS_OEPINT;
  on_usb_irq(&fx.priv->irq_listener);
  g_usb_mock.cb_on_ep_in_done     = NULL;
  TEST_CHECK(g_usb_mock.on_setup_dma_calls == 6u);
  TEST_CHECK(g_usb_mock.last_setup_bus_addr == sbase);
  TEST_CHECK(fx.inst->mock_outep[0].DOEPDMA == (uint32_t)(sbase + 8u));

  /* Same guard for STPKTRX */
  g_usb_mock.ep0_out_start_xfer_calls = 0u;
  fx.inst->mock_outep[0].DOEPDMA      = (uint32_t)(sbase + 8u);
  fx.inst->mock_outep[0].DOEPINT      = USB_OTG_DOEPINT_STPKTRX;
  TEST_CHECK(stm32h7_usb_ep_rx_dma(&fx.priv->hw, 0x00u, ep0_rx, OS_USB_EP0_MPS).code == OS_OK);
  TEST_CHECK(g_usb_mock.ep0_out_start_xfer_calls == 0u);
  TEST_CHECK(fx.inst->mock_outep[0].DOEPDMA == (uint32_t)(sbase + 8u));
  fx.inst->mock_outep[0].DOEPINT = 0u;

  /* A9 / A7 / A8: EP0 length cap, multi-packet DMA (>MPS), ISOC MULCNT <= 3,
   * and 32-bit DMA address wraparound / >4GB validation.
   */
  TEST_CHECK(stm32h7_usb_ep_tx_dma(&fx.priv->hw, 0x80u, ep0_tx, 65u).code == OS_INVALID_ARGUMENT);
  TEST_CHECK(stm32h7_usb_ep_rx_dma(&fx.priv->hw, 0x00u, ep0_rx, 65u).code == OS_INVALID_ARGUMENT);
  TEST_CHECK(stm32h7_usb_ep_tx_dma(&fx.priv->hw, 0x80u, ep0_tx, 64u).code == OS_OK);
  TEST_CHECK(stm32h7_usb_ep_tx_dma(&fx.priv->hw, 0x80u, 0u, 0u).code == OS_OK);

  /* A8: 32-bit address wraparound & >4 GiB addresses rejected on ep0_arm_setup and ep_tx/rx_dma */
  TEST_CHECK(stm32h7_usb_ep0_arm_setup(&fx.priv->hw, UINT32_C(0xFFFFFFF0)).code == OS_INVALID_ARGUMENT);
  TEST_CHECK(stm32h7_usb_ep_tx_dma(&fx.priv->hw, 0x81u, UINT32_C(0xFFFFFFF0), 64u).code == OS_INVALID_ARGUMENT);
  TEST_CHECK(stm32h7_usb_ep_rx_dma(&fx.priv->hw, 0x01u, UINT32_C(0xFFFFFFF0), 64u).code == OS_INVALID_ARGUMENT);
  if (sizeof(uintptr_t) > 4u)
    {
      uintptr_t hi = (uintptr_t)UINT64_C(0x100000000);
      TEST_CHECK(stm32h7_usb_ep0_arm_setup(&fx.priv->hw, hi).code == OS_INVALID_ARGUMENT);
      TEST_CHECK(stm32h7_usb_ep_tx_dma(&fx.priv->hw, 0x81u, hi, 64u).code == OS_INVALID_ARGUMENT);
      TEST_CHECK(stm32h7_usb_ep_rx_dma(&fx.priv->hw, 0x01u, hi, 64u).code == OS_INVALID_ARGUMENT);
    }

  /* Multi-packet (>MPS) Bulk DMA TX (192 B = 3 pkts) & RX (192 B, 150 B short) */
  TEST_CHECK(stm32h7_usb_ep_tx_dma(&fx.priv->hw, 0x81u, ep0_tx, 192u).code == OS_OK);
  TEST_CHECK(((fx.inst->mock_inep[1].DIEPTSIZ & USB_OTG_DIEPTSIZ_PKTCNT) >>
              USB_OTG_DIEPTSIZ_PKTCNT_Pos) == 3u);
  TEST_CHECK((fx.inst->mock_inep[1].DIEPTSIZ & USB_OTG_DIEPTSIZ_XFRSIZ) == 192u);
  /* Non-EP0 ZLP while EPENA == 1 still returns OS_BUSY */
  TEST_CHECK(stm32h7_usb_ep_tx_dma(&fx.priv->hw, 0x81u, 0u, 0u).code == OS_BUSY);
  fx.inst->mock_inep[1].DIEPCTL &= ~USB_OTG_DIEPCTL_EPENA;

  TEST_CHECK(stm32h7_usb_ep_rx_dma(&fx.priv->hw, 0x01u, ep0_rx, 192u).code == OS_OK);
  TEST_CHECK(((fx.inst->mock_outep[1].DOEPTSIZ & USB_OTG_DOEPTSIZ_PKTCNT) >>
              USB_OTG_DOEPTSIZ_PKTCNT_Pos) == 3u);
  TEST_CHECK((fx.inst->mock_outep[1].DOEPTSIZ & USB_OTG_DOEPTSIZ_XFRSIZ) == 192u);
  fx.inst->mock_outep[1].DOEPTSIZ = 42u; /* 192 - 42 = 150 B */
  fx.inst->mock_outep[1].DOEPINT  = USB_OTG_DOEPINT_XFRC;
  fx.inst->GINTSTS               |= USB_OTG_GINTSTS_OEPINT;
  on_usb_irq(&fx.priv->irq_listener);
  TEST_CHECK(g_usb_mock.last_ep_out_addr == 0x01u);
  TEST_CHECK(g_usb_mock.last_ep_out_xferred == 150u);

  /* A7: DMA ISOC IN allows pktcnt <= 3 (192 B -> MULCNT=3), rejects pktcnt == 4 (256 B) */
  TEST_CHECK(stm32h7_usb_ep_tx_dma(&fx.priv->hw, 0x82u, ep0_tx, 256u).code == OS_INVALID_ARGUMENT);
  TEST_CHECK(stm32h7_usb_ep_tx_dma(&fx.priv->hw, 0x82u, ep0_tx, 192u).code == OS_OK);
  TEST_CHECK(((fx.inst->mock_inep[2].DIEPTSIZ & USB_OTG_DIEPTSIZ_MULCNT) >>
              USB_OTG_DIEPTSIZ_MULCNT_Pos) == 3u);

  /* F5: ep_stall(0x00, true) followed by ep0_arm_setup() preserves STALL
   * without triggering epena_echo_violations.
   */
  TEST_CHECK(stm32h7_usb_ep_stall(&fx.priv->hw, 0x00u, true).code == OS_OK);
  fx.inst->mock_outep[0].DOEPTSIZ = 0u; /* force reprogram */
  TEST_CHECK(stm32h7_usb_ep0_arm_setup(&fx.priv->hw, sbase).code == OS_OK);
  TEST_CHECK((fx.inst->mock_outep[0].DOEPCTL & USB_OTG_DOEPCTL_STALL) != 0u);
  TEST_CHECK((fx.inst->mock_outep[0].DOEPCTL & USB_OTG_DOEPCTL_EPENA) != 0u);
  TEST_CHECK(stm32h7_usb_ep_stall(&fx.priv->hw, 0x00u, false).code == OS_OK);

  stm32h7_usb_stop(&fx.priv->hw);
  TEST_CHECK(g_usb_mock.epctl_rmw_violations == 0u);
  TEST_CHECK(g_usb_mock.epena_echo_violations == 0u);
  TEST_CHECK(g_usb_mock.flush_while_ep_active_violations == 0u);
  TEST_CHECK(g_usb_mock.dp_pullup_glitch_violations == 0u);
  return 0;
}

/* =========================================================================
 * Test 5: Fault Disconnect Notification Exactly Once Across All 4 Paths (A4)
 * ========================================================================= */

static void cb_faulting_ep_abort_on_reset(os_usb_speed speed)
{
  (void)speed;
  g_usb_mock.stuck_in_nak              = true;
  g_cb_fx->inst->mock_inep[0].DIEPCTL  = USB_OTG_DIEPCTL_EPENA;
  g_cb_fx->inst->mock_inep[0].DIEPINT  = 0u;
  stm32h7_usb_ep_abort(&g_cb_fx->priv->hw, 0x80u);
}

static void cb_faulting_ep_abort_on_disconnect(void)
{
  g_usb_mock.stuck_in_nak              = true;
  g_cb_fx->inst->mock_inep[1].DIEPCTL  = USB_OTG_DIEPCTL_EPENA;
  g_cb_fx->inst->mock_inep[1].DIEPINT  = 0u;
  stm32h7_usb_ep_abort(&g_cb_fx->priv->hw, 0x81u);
}

static int test_usb_fault_disconnect_notification_all_paths(void)
{
  usb_fixture_t fx;
  const uintptr_t sbase = UINT32_C(0x30002000);

  /* Path 1: USBRST TX FIFO flush timeout -> fault + on_disconnect ONCE (ENUMDNE skipped) */
  usb_mock_reset();
  usb_fixture_init(&fx, USB_OTG_HS, OTG_HS_IRQn, true, false);
  TEST_CHECK(usb_fixture_probe_start(&fx, sbase));
  g_usb_mock.stuck_tx_flush = true;
  fx.inst->GINTSTS          = USB_OTG_GINTSTS_USBRST | USB_OTG_GINTSTS_ENUMDNE;
  on_usb_irq(&fx.priv->irq_listener);
  TEST_CHECK(usb_is_faulted(fx.priv));
  TEST_CHECK(g_usb_mock.on_reset_calls == 0u);
  TEST_CHECK(g_usb_mock.on_disconnect_calls == 1u);
  /* Delivering any pended NVIC IRQ MUST NOT duplicate on_disconnect */
  usb_fixture_deliver_pending_nvic(&fx);
  TEST_CHECK(g_usb_mock.on_disconnect_calls == 1u);

  /* Path 2: IEPINT EPDISD TxFIFO flush timeout -> fault + on_disconnect ONCE */
  usb_mock_reset();
  usb_fixture_init(&fx, USB_OTG_HS, OTG_HS_IRQn, true, false);
  TEST_CHECK(usb_fixture_probe_start(&fx, sbase));
  usb_fixture_deliver_bus_reset(&fx);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x81u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);
  g_usb_mock.stuck_tx_flush     = true;
  fx.inst->mock_inep[1].DIEPINT = USB_OTG_DIEPINT_EPDISD;
  fx.inst->GINTSTS              = USB_OTG_GINTSTS_IEPINT;
  on_usb_irq(&fx.priv->irq_listener);
  TEST_CHECK(usb_is_faulted(fx.priv));
  TEST_CHECK(g_usb_mock.on_disconnect_calls == 1u);
  usb_fixture_deliver_pending_nvic(&fx);
  TEST_CHECK(g_usb_mock.on_disconnect_calls == 1u);

  /* Path 3: Upcall-triggered ep_abort timeout inside ENUMDNE on_reset -> on_disconnect ONCE */
  usb_mock_reset();
  usb_fixture_init(&fx, USB_OTG_HS, OTG_HS_IRQn, true, false);
  g_cb_fx                = &fx;
  g_usb_mock.cb_on_reset = cb_faulting_ep_abort_on_reset;
  TEST_CHECK(usb_fixture_probe_start(&fx, sbase));
  usb_fixture_deliver_bus_reset(&fx);
  TEST_CHECK(usb_is_faulted(fx.priv));
  TEST_CHECK(g_usb_mock.on_disconnect_calls == 1u);
  usb_fixture_deliver_pending_nvic(&fx);
  TEST_CHECK(g_usb_mock.on_disconnect_calls == 1u);

  /* Path 4: Thread-context ep_abort timeout (under usb_dev spinlock) ->
   * does NOT call on_disconnect synchronously; pends NVIC IRQ -> on_usb_irq
   * runs after unlock and calls on_disconnect ONCE.
   */
  usb_mock_reset();
  usb_fixture_init(&fx, USB_OTG_HS, OTG_HS_IRQn, true, false);
  TEST_CHECK(usb_fixture_probe_start(&fx, sbase));
  g_usb_mock.stuck_in_nak       = true;
  fx.inst->mock_inep[1].DIEPCTL = USB_OTG_DIEPCTL_EPENA;
  fx.inst->mock_inep[1].DIEPINT = 0u;
  stm32h7_usb_ep_abort(&fx.priv->hw, 0x81u);
  TEST_CHECK(usb_is_faulted(fx.priv));
  TEST_CHECK(g_usb_mock.on_disconnect_calls == 0u);
  TEST_CHECK(g_usb_mock.nvic_pend_calls == 1u);
  TEST_CHECK(g_usb_mock.nvic_pend_last_irqn == OTG_HS_IRQn);
  TEST_CHECK(g_usb_mock.nvic_pending_flag);

  usb_fixture_deliver_pending_nvic(&fx);
  TEST_CHECK(g_usb_mock.on_disconnect_calls == 1u);
  /* Second ISR re-entry stays at 1 */
  on_usb_irq(&fx.priv->irq_listener);
  TEST_CHECK(g_usb_mock.on_disconnect_calls == 1u);

  g_usb_mock.stuck_in_nak = false;
  stm32h7_usb_stop(&fx.priv->hw);

  /* Path 5 (F5/F7): OTGINT.SEDET calls on_disconnect(), inside which a faulting
   * ep_abort isolates HW fault -> GOTGINT cleared via rc_w1, on_disconnect
   * delivered ONCE even after delivering any pended NVIC IRQ.
   */
  usb_mock_reset();
  usb_fixture_init(&fx, USB_OTG_HS, OTG_HS_IRQn, true, true);
  g_cb_fx                     = &fx;
  g_usb_mock.cb_on_disconnect = cb_faulting_ep_abort_on_disconnect;
  TEST_CHECK(usb_fixture_probe_start(&fx, sbase));
  fx.inst->GOTGINT = USB_OTG_GOTGINT_SEDET;
  fx.inst->GINTSTS = USB_OTG_GINTSTS_OTGINT;
  on_usb_irq(&fx.priv->irq_listener);
  g_usb_mock.cb_on_disconnect = NULL;
  g_usb_mock.stuck_in_nak     = false;
  TEST_CHECK(fx.inst->GOTGINT == 0u);
  TEST_CHECK(usb_is_faulted(fx.priv));
  TEST_CHECK(g_usb_mock.on_disconnect_calls == 1u);
  usb_fixture_deliver_pending_nvic(&fx);
  TEST_CHECK(g_usb_mock.on_disconnect_calls == 1u);
  stm32h7_usb_stop(&fx.priv->hw);

  TEST_CHECK(g_usb_mock.epctl_rmw_violations == 0u);
  TEST_CHECK(g_usb_mock.epena_echo_violations == 0u);
  TEST_CHECK(g_usb_mock.flush_while_ep_active_violations == 0u);
  TEST_CHECK(g_usb_mock.dp_pullup_glitch_violations == 0u);
  return 0;
}

/* =========================================================================
 * Test 6: start() VBUS Sense SDIS, Post-FIFO Flush, Rollback, ZLP & Stop (A6, A9)
 * ========================================================================= */

static int test_usb_start_vbus_sense_rollback_zlp_and_stop(void)
{
  usb_fixture_t fx;
  const uintptr_t sbase = UINT32_C(0x30002000);
  os_result rc;

  /* 1) vbus_sensing_enable == true: USB_DevInit leaves SDIS==0, start() MUST
   *    disconnect immediately so SDIS==1 during FIFO programming & IRQ attach,
   *    flush Rx+Tx FIFOs post-programming, clear SDIS only at DevConnect(), and
   *    NEVER call os_device_irq_enable() (A-1: usb_dev.c:1773 owns NVIC enable
   *    after transitioning STARTING -> CONNECTED).
   */
  usb_mock_reset();
  usb_fixture_init(&fx, USB_OTG_HS, OTG_HS_IRQn, true, true);
  TEST_CHECK(usb_fixture_probe_start(&fx, sbase));
  TEST_CHECK(g_usb_mock.sdis_before_dev_init);
  TEST_CHECK(g_usb_mock.sdis_during_fifo_prog);
  TEST_CHECK(g_usb_mock.sdis_during_irq_attach);
  TEST_CHECK(g_usb_mock.rx_flush_writes == 1u);
  TEST_CHECK(g_usb_mock.tx_flush_writes == 1u);
  TEST_CHECK(g_usb_mock.last_tx_flush_num == STM32H7_USB_TXFIFO_FLUSH_ALL);
  TEST_CHECK((fx.inst->mock_dev.DCTL & USB_OTG_DCTL_SDIS) == 0u);
  TEST_CHECK((fx.inst->GAHBCFG & USB_OTG_GAHBCFG_GINT) != 0u);
  TEST_CHECK(g_h7_mock.irq_attach_calls == 1u);
  TEST_CHECK(g_h7_mock.irq_enable_calls == 0u);

  /* Reconnect (stop -> start) powers down embedded PHY & clears VBDEN on stop
   * (F1/F6c) and re-attaches cleanly with zero D+ pull-up glitch during
   * USB_CoreInit()/USB_SetCurrentMode(), even on fault recovery or dirty GCCFG.
   */
  TEST_CHECK(g_usb_mock.dp_pullup_glitch_violations == 0u);
  TEST_CHECK((fx.inst->GCCFG & (USB_OTG_GCCFG_PWRDWN | USB_OTG_GCCFG_VBDEN)) ==
             (USB_OTG_GCCFG_PWRDWN | USB_OTG_GCCFG_VBDEN));
  stm32h7_usb_stop(&fx.priv->hw);
  TEST_CHECK(g_h7_mock.irq_detach_calls == 1u);
  TEST_CHECK((fx.inst->GAHBCFG & USB_OTG_GAHBCFG_DMAEN) == 0u);
  TEST_CHECK((fx.inst->GCCFG & (USB_OTG_GCCFG_PWRDWN | USB_OTG_GCCFG_VBDEN)) == 0u);
  TEST_CHECK(stm32h7_usb_start(&fx.priv->hw, sbase).code == OS_OK);
  TEST_CHECK(g_h7_mock.irq_attach_calls == 2u);
  TEST_CHECK(g_h7_mock.irq_enable_calls == 0u);
  TEST_CHECK(g_usb_mock.dp_pullup_glitch_violations == 0u);

  /* Fault isolation + recovery under vbus_sensing_enable==true: CSRST & restart
   * must produce zero D+ pull-up glitches, and post-CSRST 1 us quiet delay must
   * perform zero extra AHB reads to GRSTCTL (only the single CSRST==0 check).
   */
  usb_isolate_hw_fault(fx.priv);
  TEST_CHECK((fx.inst->GCCFG & (USB_OTG_GCCFG_PWRDWN | USB_OTG_GCCFG_VBDEN)) == 0u);
  TEST_CHECK(g_usb_mock.dp_pullup_glitch_violations == 0u);
  TEST_CHECK(g_usb_mock.grstctl_reads_after_csrst == 1u);
  stm32h7_usb_stop(&fx.priv->hw);
  /* Adversarial pre-dirty GCCFG (e.g. bootloader left PWRDWN|VBDEN set):
   * start() must clear PWRDWN|VBDEN before USB_CoreInit() so CSRST cannot glitch D+.
   */
  fx.inst->GCCFG = USB_OTG_GCCFG_PWRDWN | USB_OTG_GCCFG_VBDEN;
  TEST_CHECK(stm32h7_usb_start(&fx.priv->hw, sbase).code == OS_OK);
  TEST_CHECK(g_usb_mock.dp_pullup_glitch_violations == 0u);
  stm32h7_usb_stop(&fx.priv->hw);

  /* 2) start() rollback on irq_attach failure quiesces HW & frees ZLP buffers */
  usb_mock_reset();
  usb_fixture_init(&fx, USB_OTG_HS, OTG_HS_IRQn, true, true);
  TEST_CHECK(stm32h7_usb_device_probe(&fx.dev, &fx.cfg).code == OS_OK);
  g_usb_mock.resolve_fail    = true;
  g_usb_mock.irq_attach_fail = true;
  rc = stm32h7_usb_start(&fx.priv->hw, sbase);
  TEST_CHECK(rc.code != OS_OK);
  TEST_CHECK((fx.inst->GAHBCFG & USB_OTG_GAHBCFG_GINT) == 0u);
  TEST_CHECK((fx.inst->mock_dev.DCTL & USB_OTG_DCTL_SDIS) != 0u);
  TEST_CHECK(fx.inst->GINTMSK == 0u);
  TEST_CHECK(fx.inst->mock_dev.DAINTMSK == 0u);
  TEST_CHECK((fx.inst->GAHBCFG & USB_OTG_GAHBCFG_DMAEN) == 0u);
  TEST_CHECK(g_usb_mock.dma_alloc_calls == 2u);
  TEST_CHECK(g_usb_mock.dma_free_calls == 2u);
  TEST_CHECK(fx.priv->zlp_tx_heap == NULL && fx.priv->zlp_rx_heap == NULL);
  TEST_CHECK(!fx.priv->irq_attached);

  /* 3) B3: wait_usb33_voltage_ready() timeout fails cleanly & frees ZLP buffers */
  g_usb_mock.irq_attach_fail   = false;
  g_usb_mock.usb33_rdy_timeout = true;
  rc = stm32h7_usb_start(&fx.priv->hw, sbase);
  TEST_CHECK(rc.code == OS_TIMEOUT);
  TEST_CHECK(g_usb_mock.dma_alloc_calls == 4u);
  TEST_CHECK(g_usb_mock.dma_free_calls == 4u);
  TEST_CHECK(!fx.priv->zlp_leaked);
  g_usb_mock.usb33_rdy_timeout = false;

  /* 4) A8: pre-DMA USB_CoreInit() failure with AHBIDL==0 MUST NOT latch zlp_leaked */
  g_usb_mock.core_init_fail = true;
  g_usb_mock.stuck_ahbidl   = true;
  fx.inst->GAHBCFG          = 0u; /* DMAEN never enabled */
  fx.inst->GRSTCTL          = 0u; /* AHBIDL == 0 */
  rc = stm32h7_usb_start(&fx.priv->hw, sbase);
  TEST_CHECK(rc.code == OS_IO_ERROR);
  TEST_CHECK(!fx.priv->zlp_leaked);
  TEST_CHECK(g_usb_mock.dma_alloc_calls == 6u);
  TEST_CHECK(g_usb_mock.dma_free_calls == 6u);
  g_usb_mock.core_init_fail = false;
  g_usb_mock.stuck_ahbidl   = false;
  fx.inst->GRSTCTL          = USB_OTG_GRSTCTL_AHBIDL;
  TEST_CHECK(stm32h7_usb_start(&fx.priv->hw, sbase).code == OS_OK);
  stm32h7_usb_stop(&fx.priv->hw);

  /* 5) A8: start() rejects 32-bit wraparound setup_dma_addr */
  TEST_CHECK(stm32h7_usb_start(&fx.priv->hw, UINT32_C(0xFFFFFFF0)).code == OS_INVALID_ARGUMENT);

  /* 6) A9: os_dma_alloc() returning dma_addr == 0 fails cleanly & frees heap */
  g_usb_mock.alloc_bad_dma_addr      = true;
  g_usb_mock.alloc_override_dma_addr = 0u;
  {
    uint32_t before_alloc = g_usb_mock.dma_alloc_calls;
    uint32_t before_free  = g_usb_mock.dma_free_calls;
    rc = stm32h7_usb_start(&fx.priv->hw, sbase);
    TEST_CHECK(rc.code == OS_UNAVAILABLE);
    TEST_CHECK(g_usb_mock.dma_alloc_calls == before_alloc + 1u);
    TEST_CHECK(g_usb_mock.dma_free_calls == before_free + 1u);
  }

  /* 7) Static const TX ZLP dummy + static RX ZLP dummy fast path syncs cleanly */
  {
    uint8_t *heap_out = NULL;
    uintptr_t dma_out = 0u;
    uint32_t before_sync = g_usb_mock.dma_sync_calls;
    g_usb_mock.resolve_fail       = false;
    g_usb_mock.alloc_bad_dma_addr = false;
    TEST_CHECK(usb_resolve_or_alloc_zlp(g_usb_zlp_tx_dummy,
                                        sizeof(g_usb_zlp_tx_dummy),
                                        OS_MEMORY_ACCESS_READ, true,
                                        &heap_out, &dma_out) == OS_OK);
    TEST_CHECK(heap_out == NULL && dma_out != 0u);
    TEST_CHECK(g_usb_mock.dma_sync_calls == before_sync + 1u);
    TEST_CHECK(usb_resolve_or_alloc_zlp(g_usb_zlp_rx_dummy,
                                        sizeof(g_usb_zlp_rx_dummy),
                                        OS_MEMORY_ACCESS_WRITE, false,
                                        &heap_out, &dma_out) == OS_OK);
    TEST_CHECK(heap_out == NULL && dma_out != 0u);
    TEST_CHECK(g_usb_mock.dma_sync_calls == before_sync + 2u);
  }

  /* 8) F4: stop() with active IN EP and stuck_epdis == true flushes RxFIFO but
   *    skips TxFIFO 0x10 flush while EPENA == 1 (zero flush_while_ep_active_violations),
   *    and powers down embedded PHY.
   */
  TEST_CHECK(stm32h7_usb_start(&fx.priv->hw, sbase).code == OS_OK);
  {
    uint32_t before_rx = g_usb_mock.rx_flush_writes;
    uint32_t before_tx = g_usb_mock.tx_flush_writes;
    g_usb_mock.stuck_epdis        = true;
    fx.inst->mock_inep[1].DIEPCTL = USB_OTG_DIEPCTL_USBAEP | USB_OTG_DIEPCTL_EPENA;
    stm32h7_usb_stop(&fx.priv->hw);
    g_usb_mock.stuck_epdis = false;
    TEST_CHECK(g_usb_mock.rx_flush_writes == before_rx + 1u);
    TEST_CHECK(g_usb_mock.tx_flush_writes == before_tx);
    TEST_CHECK(g_usb_mock.flush_while_ep_active_violations == 0u);
    TEST_CHECK((fx.inst->GCCFG & USB_OTG_GCCFG_PWRDWN) == 0u);
  }

  /* 9) stop() with stuck AHBIDL preserves DMAEN, skips ZLP free, latches zlp_leaked */
  g_usb_mock.resolve_fail = true;
  TEST_CHECK(stm32h7_usb_start(&fx.priv->hw, sbase).code == OS_OK);
  g_usb_mock.stuck_ahbidl = true;
  fx.inst->GRSTCTL        = 0u;
  {
    uint32_t before_free = g_usb_mock.dma_free_calls;
    stm32h7_usb_stop(&fx.priv->hw);
    TEST_CHECK((fx.inst->GAHBCFG & USB_OTG_GAHBCFG_DMAEN) != 0u);
    TEST_CHECK(g_usb_mock.dma_free_calls == before_free);
    TEST_CHECK(fx.priv->zlp_leaked);
  }
  TEST_CHECK(stm32h7_usb_start(&fx.priv->hw, sbase).code == OS_IO_ERROR);
  TEST_CHECK(g_usb_mock.dp_pullup_glitch_violations == 0u);
  return 0;
}

/* =========================================================================
 * Test 7: Slave Mode, USBRST RxFIFO Flush & Stale gintsts Discard,
 *         XFRC/OTEPSPR, Power Events & AHBERR (A7)
 * ========================================================================= */

static int test_usb_slave_mode_usbrst_xfrc_power_and_ahberr(void)
{
  usb_fixture_t fx;
  uint8_t rx_buf[16];
  uint8_t tx_buf[8] = { 0x11u, 0x22u, 0x33u, 0x44u, 0x55u, 0x66u, 0x77u, 0x88u };
  uint8_t setup_pkt[8] = { 0x80u, 0x06u, 0x00u, 0x01u, 0x00u, 0x00u, 0x12u, 0x00u };

  /* 1) Slave mode: USBRST flushes RxFIFO + all TxFIFOs and discards stale
   *    pre-reset RXFLVL/IEPINT/OEPINT/WKUINT/USBSUSP bits while still running ENUMDNE.
   */
  usb_mock_reset();
  usb_fixture_init(&fx, USB_OTG_HS, OTG_HS_IRQn, false, true);
  TEST_CHECK(usb_fixture_probe_start(&fx, 0u));
  {
    uint32_t before_rx = g_usb_mock.rx_flush_writes;
    uint32_t before_tx = g_usb_mock.tx_flush_writes;
    usb_mock_push_rx_pkt(fx.inst, 0u, STS_SETUP_UPDT, setup_pkt, 8u);
    fx.inst->mock_dev.DSTS        = USB_OTG_DSTS_SUSPSTS;
    fx.inst->mock_dev.DAINTMSK    = UINT32_C(0x00010001);
    fx.inst->mock_dev.DIEPMSK     = USB_OTG_DIEPMSK_XFRCM;
    fx.inst->mock_dev.DOEPMSK     = USB_OTG_DOEPMSK_XFRCM;
    fx.inst->mock_inep[0].DIEPINT = USB_OTG_DIEPINT_XFRC;
    fx.inst->mock_outep[0].DOEPINT = USB_OTG_DOEPINT_XFRC;
    fx.inst->GINTSTS = USB_OTG_GINTSTS_USBRST | USB_OTG_GINTSTS_RXFLVL |
                       USB_OTG_GINTSTS_IEPINT | USB_OTG_GINTSTS_OEPINT |
                       USB_OTG_GINTSTS_WKUINT | USB_OTG_GINTSTS_USBSUSP |
                       USB_OTG_GINTSTS_ENUMDNE;
    on_usb_irq(&fx.priv->irq_listener);
    TEST_CHECK(g_usb_mock.rx_flush_writes == before_rx + 1u);
    TEST_CHECK(g_usb_mock.tx_flush_writes == before_tx + 1u);
    TEST_CHECK(g_usb_mock.on_ep_in_done_calls == 0u);
    TEST_CHECK(g_usb_mock.on_ep_out_done_calls == 0u);
    TEST_CHECK(g_usb_mock.on_suspend_calls == 0u);
    TEST_CHECK(g_usb_mock.on_resume_calls == 0u);
    TEST_CHECK(g_usb_mock.on_reset_calls == 1u);
  }

  /* 2) Slave ep0_arm_setup preserves EPENA==0 and reloads STUPCNT=3 */
  fx.inst->mock_outep[0].DOEPCTL  = 0u;
  fx.inst->mock_outep[0].DOEPTSIZ = 0u;
  TEST_CHECK(stm32h7_usb_ep0_arm_setup(&fx.priv->hw, 0u).code == OS_OK);
  TEST_CHECK((fx.inst->mock_outep[0].DOEPCTL & USB_OTG_DOEPCTL_EPENA) == 0u);
  TEST_CHECK((fx.inst->mock_outep[0].DOEPTSIZ & USB_OTG_DOEPTSIZ_STUPCNT) ==
             (3u << USB_OTG_DOEPTSIZ_STUPCNT_Pos));

  /* 3) Slave SETUP via RXFLVL + DOEPINT.STUP */
  usb_mock_push_rx_pkt(fx.inst, 0u, STS_SETUP_UPDT, setup_pkt, 8u);
  on_usb_irq(&fx.priv->irq_listener);
  fx.inst->mock_outep[0].DOEPINT = USB_OTG_DOEPINT_STUP;
  fx.inst->GINTSTS              |= USB_OTG_GINTSTS_OEPINT;
  on_usb_irq(&fx.priv->irq_listener);
  TEST_CHECK(g_usb_mock.on_setup_calls == 1u);
  TEST_CHECK(memcmp(g_usb_mock.last_slave_setup, setup_pkt, 8u) == 0);

  /* 4) Slave BULK OUT RXFLVL + XFRC and BULK IN TXFE + XFRC */
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x01u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x81u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);
  memset(rx_buf, 0, sizeof(rx_buf));
  TEST_CHECK(stm32h7_usb_ep_rx_irq(&fx.priv->hw, 0x01u, rx_buf, sizeof(rx_buf)).code == OS_OK);
  TEST_CHECK(stm32h7_usb_ep_rx_irq(&fx.priv->hw, 0x01u, rx_buf, sizeof(rx_buf)).code == OS_BUSY);
  usb_mock_push_rx_pkt(fx.inst, 1u, STS_DATA_UPDT, tx_buf, 8u);
  on_usb_irq(&fx.priv->irq_listener);
  fx.inst->mock_outep[1].DOEPINT = USB_OTG_DOEPINT_XFRC | USB_OTG_DOEPINT_OTEPSPR;
  fx.inst->GINTSTS              |= USB_OTG_GINTSTS_OEPINT;
  on_usb_irq(&fx.priv->irq_listener);
  TEST_CHECK(g_usb_mock.on_ep_out_done_calls == 1u);
  TEST_CHECK(g_usb_mock.last_ep_out_addr == 0x01u);
  TEST_CHECK(g_usb_mock.last_ep_out_xferred == 8u);
  TEST_CHECK(memcmp(rx_buf, tx_buf, 8u) == 0);
  TEST_CHECK((fx.inst->mock_outep[1].DOEPINT & USB_OTG_DOEPINT_OTEPSPR) == 0u);

  fx.inst->mock_inep[1].DTXFSTS = 32u;
  TEST_CHECK(stm32h7_usb_ep_tx_irq(&fx.priv->hw, 0x81u, tx_buf, sizeof(tx_buf)).code == OS_OK);
  fx.inst->mock_inep[1].DIEPINT = USB_OTG_DIEPINT_TXFE;
  fx.inst->GINTSTS             |= USB_OTG_GINTSTS_IEPINT;
  on_usb_irq(&fx.priv->irq_listener);
  TEST_CHECK(g_usb_mock.tx_log_len == sizeof(tx_buf));
  TEST_CHECK(memcmp(g_usb_mock.tx_log, tx_buf, sizeof(tx_buf)) == 0);
  TEST_CHECK((fx.inst->mock_dev.DIEPEMPMSK & (UINT32_C(1) << 1)) == 0u);

  /* 5) Power events: USBSUSP (SUSPSTS=0 vs 1), WKUINT, OTGINT.SEDET */
  fx.inst->mock_dev.DSTS = 0u;
  fx.inst->GINTSTS       = USB_OTG_GINTSTS_USBSUSP;
  on_usb_irq(&fx.priv->irq_listener);
  TEST_CHECK(g_usb_mock.on_suspend_calls == 0u);

  fx.inst->mock_dev.DSTS = USB_OTG_DSTS_SUSPSTS;
  fx.inst->GINTSTS       = USB_OTG_GINTSTS_USBSUSP;
  on_usb_irq(&fx.priv->irq_listener);
  TEST_CHECK(g_usb_mock.on_suspend_calls == 1u);

  fx.inst->GINTSTS = USB_OTG_GINTSTS_WKUINT;
  on_usb_irq(&fx.priv->irq_listener);
  TEST_CHECK(g_usb_mock.on_resume_calls == 1u);

  fx.inst->GOTGINT = USB_OTG_GOTGINT_SEDET;
  fx.inst->GINTSTS = USB_OTG_GINTSTS_OTGINT;
  on_usb_irq(&fx.priv->irq_listener);
  TEST_CHECK(g_usb_mock.on_disconnect_calls == 1u);
  stm32h7_usb_stop(&fx.priv->hw);

  /* 6) DMA mode: handle_oep_xfrc length calc + DOEPINT/DIEPINT AHBERR */
  usb_mock_reset();
  usb_fixture_init(&fx, USB_OTG_HS, OTG_HS_IRQn, true, false);
  TEST_CHECK(usb_fixture_probe_start(&fx, UINT32_C(0x30002000)));
  usb_fixture_deliver_bus_reset(&fx);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x01u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x82u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);

  TEST_CHECK(stm32h7_usb_ep_rx_dma(&fx.priv->hw, 0x01u, UINT32_C(0x30004000), 64u).code == OS_OK);
  fx.inst->mock_outep[1].DOEPTSIZ = 20u; /* 64 - 20 = 44 bytes transferred */
  fx.inst->mock_outep[1].DOEPINT  = USB_OTG_DOEPINT_XFRC;
  fx.inst->GINTSTS                = USB_OTG_GINTSTS_OEPINT;
  on_usb_irq(&fx.priv->irq_listener);
  TEST_CHECK(g_usb_mock.on_ep_out_done_calls == 1u);
  TEST_CHECK(g_usb_mock.last_ep_out_xferred == 44u);

  /* A6: AHBERR on OUT EP1 isolates fatal DMA fault (SDIS=1, PWRDWN=0, DAD=0,
   * CSRST, hw_faulted=true) and reports on_disconnect EXACTLY ONCE (no duplicate).
   */
  TEST_CHECK(stm32h7_usb_set_address(&fx.priv->hw, 11u).code == OS_OK);
  TEST_CHECK((fx.inst->mock_dev.DCFG & USB_OTG_DCFG_DAD) != 0u);
  fx.inst->mock_outep[1].DOEPCTL = USB_OTG_DOEPCTL_EPENA;
  fx.inst->mock_outep[1].DOEPINT = USB_OTG_DOEPINT_AHBERR;
  fx.inst->GINTSTS               = USB_OTG_GINTSTS_OEPINT | USB_OTG_GINTSTS_ENUMDNE;
  on_usb_irq(&fx.priv->irq_listener);
  TEST_CHECK((fx.inst->mock_outep[1].DOEPINT & USB_OTG_DOEPINT_AHBERR) == 0u);
  TEST_CHECK(usb_is_faulted(fx.priv));
  TEST_CHECK((fx.inst->mock_dev.DCTL & USB_OTG_DCTL_SDIS) != 0u);
  TEST_CHECK((fx.inst->GCCFG & USB_OTG_GCCFG_PWRDWN) == 0u);
  TEST_CHECK((fx.inst->GUSBCFG & USB_OTG_GUSBCFG_FDMOD) != 0u);
  TEST_CHECK((fx.inst->mock_dev.DCFG & USB_OTG_DCFG_DAD) == 0u);
  TEST_CHECK((fx.inst->GAHBCFG & USB_OTG_GAHBCFG_GINT) == 0u);
  TEST_CHECK(g_usb_mock.csrst_writes == 1u);
  TEST_CHECK(fx.priv->ahberr_count == 1u);
  TEST_CHECK(g_usb_mock.on_disconnect_calls == 1u);
  TEST_CHECK(g_usb_mock.on_reset_calls == 1u); /* ENUMDNE skipped after AHBERR */
  usb_fixture_deliver_pending_nvic(&fx);
  TEST_CHECK(g_usb_mock.on_disconnect_calls == 1u);

  /* Restart & verify AHBERR on IN EP2 likewise isolates fault + disconnects ONCE */
  stm32h7_usb_stop(&fx.priv->hw);
  TEST_CHECK(stm32h7_usb_start(&fx.priv->hw, UINT32_C(0x30002000)).code == OS_OK);
  usb_fixture_deliver_bus_reset(&fx);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x82u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);
  TEST_CHECK(stm32h7_usb_set_address(&fx.priv->hw, 12u).code == OS_OK);
  fx.inst->mock_inep[2].DIEPCTL = USB_OTG_DIEPCTL_EPENA;
  fx.inst->mock_inep[2].DIEPINT = USB_OTG_DIEPINT_AHBERR;
  fx.inst->GINTSTS              = USB_OTG_GINTSTS_IEPINT | USB_OTG_GINTSTS_ENUMDNE;
  on_usb_irq(&fx.priv->irq_listener);
  TEST_CHECK((fx.inst->mock_inep[2].DIEPINT & USB_OTG_DIEPINT_AHBERR) == 0u);
  TEST_CHECK(usb_is_faulted(fx.priv));
  TEST_CHECK((fx.inst->mock_dev.DCTL & USB_OTG_DCTL_SDIS) != 0u);
  TEST_CHECK((fx.inst->mock_dev.DCFG & USB_OTG_DCFG_DAD) == 0u);
  TEST_CHECK(g_usb_mock.csrst_writes == 2u);
  TEST_CHECK(fx.priv->ahberr_count == 2u);
  TEST_CHECK(g_usb_mock.on_disconnect_calls == 2u);
  usb_fixture_deliver_pending_nvic(&fx);
  TEST_CHECK(g_usb_mock.on_disconnect_calls == 2u);

  stm32h7_usb_stop(&fx.priv->hw);
  TEST_CHECK(g_usb_mock.epctl_rmw_violations == 0u);
  TEST_CHECK(g_usb_mock.epena_echo_violations == 0u);
  TEST_CHECK(g_usb_mock.flush_while_ep_active_violations == 0u);
  TEST_CHECK(g_usb_mock.dp_pullup_glitch_violations == 0u);
  return 0;
}

/* =========================================================================
 * Test 8: Mid-Transfer USBRST, Slave/DMA Babble, Multi-Packet Slave/ISOC
 *         and Simultaneous H743 HS + FS Dual-Port Operation (A3, A4, A7, B3)
 * ========================================================================= */

static int test_usb_mid_xfer_usbrst_babble_isoc_and_dual_port(void)
{
  usb_fixture_t fx;
  usb_fixture_t fx_fs;
  const uintptr_t sbase = UINT32_C(0x30002000);
  const uintptr_t sbase_fs = UINT32_C(0x30002800);
  const uintptr_t dma_buf = UINT32_C(0x30004000);

  /* 1) A3: Mid-transfer USBRST with active non-EP0 DMA IN + OUT EPs:
   *    DAINTMSK masked to EP0_BOTH, active IN EPs NAKed & disabled BEFORE
   *    TxFIFO flush (flush_while_ep_active_violations == 0), DAD reset to 0.
   */
  usb_mock_reset();
  usb_fixture_init(&fx, USB_OTG_HS, OTG_HS_IRQn, true, false);
  TEST_CHECK(usb_fixture_probe_start(&fx, sbase));
  usb_fixture_deliver_bus_reset(&fx);
  TEST_CHECK(stm32h7_usb_set_address(&fx.priv->hw, 9u).code == OS_OK);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x81u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x82u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x01u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);
  TEST_CHECK(stm32h7_usb_ep_tx_dma(&fx.priv->hw, 0x81u, dma_buf, 64u).code == OS_OK);
  TEST_CHECK(stm32h7_usb_ep_tx_dma(&fx.priv->hw, 0x82u, dma_buf + 64u, 64u).code == OS_OK);
  TEST_CHECK(stm32h7_usb_ep_rx_dma(&fx.priv->hw, 0x01u, dma_buf + 128u, 64u).code == OS_OK);
  TEST_CHECK((fx.inst->mock_inep[1].DIEPCTL & USB_OTG_DIEPCTL_EPENA) != 0u);
  TEST_CHECK((fx.inst->mock_inep[2].DIEPCTL & USB_OTG_DIEPCTL_EPENA) != 0u);
  TEST_CHECK((fx.inst->mock_outep[1].DOEPCTL & USB_OTG_DOEPCTL_EPENA) != 0u);

  fx.inst->GINTSTS |= USB_OTG_GINTSTS_USBRST;
  on_usb_irq(&fx.priv->irq_listener);
  TEST_CHECK(!usb_is_faulted(fx.priv));
  TEST_CHECK(fx.inst->mock_dev.DAINTMSK == STM32H7_USB_DAINT_EP0_BOTH);
  TEST_CHECK(fx.inst->mock_dev.DIEPEMPMSK == 0u);
  TEST_CHECK((fx.inst->mock_inep[1].DIEPCTL & USB_OTG_DIEPCTL_EPENA) == 0u);
  TEST_CHECK((fx.inst->mock_inep[2].DIEPCTL & USB_OTG_DIEPCTL_EPENA) == 0u);
  TEST_CHECK((fx.inst->mock_outep[1].DOEPCTL & USB_OTG_DOEPCTL_NAKSTS) != 0u);
  TEST_CHECK((fx.inst->mock_dev.DCFG & USB_OTG_DCFG_DAD) == 0u);
  TEST_CHECK(g_usb_mock.flush_while_ep_active_violations == 0u);

  /* Mid-transfer USBRST fault when active IN EP1 fails to disable (stuck_epdis) */
  TEST_CHECK(stm32h7_usb_ep_tx_dma(&fx.priv->hw, 0x81u, dma_buf, 64u).code == OS_OK);
  g_usb_mock.stuck_epdis = true;
  fx.inst->GINTSTS      |= USB_OTG_GINTSTS_USBRST;
  on_usb_irq(&fx.priv->irq_listener);
  TEST_CHECK(usb_is_faulted(fx.priv));
  TEST_CHECK(g_usb_mock.on_disconnect_calls == 1u);
  TEST_CHECK(g_usb_mock.flush_while_ep_active_violations == 0u);
  g_usb_mock.stuck_epdis = false;
  stm32h7_usb_stop(&fx.priv->hw);

  /* 2) A4: DMA OUT babble on EP0 DATA_OUT (max=8, host sends 16) & ZLP RX (max=0, host sends 12) */
  usb_mock_reset();
  usb_fixture_init(&fx, USB_OTG_HS, OTG_HS_IRQn, true, false);
  TEST_CHECK(usb_fixture_probe_start(&fx, sbase));
  usb_fixture_deliver_bus_reset(&fx);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x01u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);

  /* F3: DMA EP0 OUT programs DOEPTSIZ0 = maxpacket (64 B), so 0xFFFFFFF0 + 8 B
   * wraps 32-bit DMA space across the 64 B hardware window and must be rejected.
   */
  TEST_CHECK(stm32h7_usb_ep_rx_dma(&fx.priv->hw, 0x00u,
                                   UINT32_C(0xFFFFFFF0), 8u).code == OS_INVALID_ARGUMENT);

  TEST_CHECK(stm32h7_usb_ep_rx_dma(&fx.priv->hw, 0x00u, dma_buf, 8u).code == OS_OK);
  fx.inst->mock_outep[0].DOEPTSIZ = 48u; /* 64 - 48 = 16 B > 8 B expected */
  fx.inst->mock_outep[0].DOEPINT  = USB_OTG_DOEPINT_XFRC;
  fx.inst->GINTSTS                = USB_OTG_GINTSTS_OEPINT;
  on_usb_irq(&fx.priv->irq_listener);
  TEST_CHECK(g_usb_mock.last_ep_out_addr == 0x00u);
  TEST_CHECK(g_usb_mock.last_ep_out_xferred == 16u);

  TEST_CHECK(stm32h7_usb_ep_rx_dma(&fx.priv->hw, 0x01u, 0u, 0u).code == OS_OK);
  fx.inst->mock_outep[1].DOEPTSIZ = 52u; /* 64 - 52 = 12 B babble on ZLP RX */
  fx.inst->mock_outep[1].DOEPINT  = USB_OTG_DOEPINT_XFRC;
  fx.inst->GINTSTS                = USB_OTG_GINTSTS_OEPINT;
  on_usb_irq(&fx.priv->irq_listener);
  TEST_CHECK(g_usb_mock.last_ep_out_addr == 0x01u);
  TEST_CHECK(g_usb_mock.last_ep_out_xferred == 12u);

  /* Healthy DMA ZLP RX (rem == maxpacket -> xferred == 0) */
  fx.inst->mock_outep[1].DOEPCTL &= ~USB_OTG_DOEPCTL_EPENA;
  TEST_CHECK(stm32h7_usb_ep_rx_dma(&fx.priv->hw, 0x01u, 0u, 0u).code == OS_OK);
  fx.inst->mock_outep[1].DOEPTSIZ = 64u;
  fx.inst->mock_outep[1].DOEPINT  = USB_OTG_DOEPINT_XFRC;
  fx.inst->GINTSTS                = USB_OTG_GINTSTS_OEPINT;
  on_usb_irq(&fx.priv->irq_listener);
  TEST_CHECK(g_usb_mock.last_ep_out_xferred == 0u);

  /* F3: DMA ISOC IN ZLP must program DIEPTSIZ.MULCNT == 1 both on a fresh EP
   * (MULCNT == 0) and after a 3-packet transfer (stale MULCNT == 3).
   */
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x82u, OS_USB_EP_TYPE_ISOCHRONOUS, 64u).code == OS_OK);
  fx.inst->mock_inep[2].DIEPTSIZ = 0u;
  TEST_CHECK(stm32h7_usb_ep_tx_dma(&fx.priv->hw, 0x82u, 0u, 0u).code == OS_OK);
  TEST_CHECK(((fx.inst->mock_inep[2].DIEPTSIZ & USB_OTG_DIEPTSIZ_MULCNT) >>
              USB_OTG_DIEPTSIZ_MULCNT_Pos) == 1u);
  TEST_CHECK(((fx.inst->mock_inep[2].DIEPTSIZ & USB_OTG_DIEPTSIZ_PKTCNT) >>
              USB_OTG_DIEPTSIZ_PKTCNT_Pos) == 1u);
  TEST_CHECK((fx.inst->mock_inep[2].DIEPTSIZ & USB_OTG_DIEPTSIZ_XFRSIZ) == 0u);
  fx.inst->mock_inep[2].DIEPCTL &= ~USB_OTG_DIEPCTL_EPENA;
  TEST_CHECK(stm32h7_usb_ep_tx_dma(&fx.priv->hw, 0x82u, dma_buf, 192u).code == OS_OK);
  TEST_CHECK(((fx.inst->mock_inep[2].DIEPTSIZ & USB_OTG_DIEPTSIZ_MULCNT) >>
              USB_OTG_DIEPTSIZ_MULCNT_Pos) == 3u);
  fx.inst->mock_inep[2].DIEPCTL &= ~USB_OTG_DIEPCTL_EPENA;
  TEST_CHECK(stm32h7_usb_ep_tx_dma(&fx.priv->hw, 0x82u, 0u, 0u).code == OS_OK);
  TEST_CHECK(((fx.inst->mock_inep[2].DIEPTSIZ & USB_OTG_DIEPTSIZ_MULCNT) >>
              USB_OTG_DIEPTSIZ_MULCNT_Pos) == 1u);
  TEST_CHECK(((fx.inst->mock_inep[2].DIEPTSIZ & USB_OTG_DIEPTSIZ_PKTCNT) >>
              USB_OTG_DIEPTSIZ_PKTCNT_Pos) == 1u);
  TEST_CHECK((fx.inst->mock_inep[2].DIEPTSIZ & USB_OTG_DIEPTSIZ_XFRSIZ) == 0u);
  stm32h7_usb_stop(&fx.priv->hw);

  /* 3) A4 + A7 + B3: Slave babble (zero OOB write, truthful xferred > max_len),
   *    Slave multi-packet (>MPS) TX/RX, and Slave ISOC TxFIFO overflow rejection.
   */
  usb_mock_reset();
  usb_fixture_init(&fx, USB_OTG_HS, OTG_HS_IRQn, false, false);
  TEST_CHECK(usb_fixture_probe_start(&fx, 0u));
  usb_fixture_deliver_bus_reset(&fx);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x01u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x81u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x82u, OS_USB_EP_TYPE_ISOCHRONOUS, 64u).code == OS_OK);

  {
    uint8_t guarded[16];
    uint8_t babble[16];
    uint8_t multi_tx[130];
    uint8_t multi_rx[130];
    uint32_t k;

    memset(guarded, 0xA5u, sizeof(guarded));
    for (k = 0u; k < 16u; k++)
      {
        babble[k] = (uint8_t)(0x40u + k);
      }
    /* Slave babble on 8 B buffer: 16 B drained safely, canary intact, xferred==16 */
    TEST_CHECK(stm32h7_usb_ep_rx_irq(&fx.priv->hw, 0x01u, guarded, 8u).code == OS_OK);
    usb_mock_push_rx_pkt(fx.inst, 1u, STS_DATA_UPDT, babble, 16u);
    on_usb_irq(&fx.priv->irq_listener);
    fx.inst->mock_outep[1].DOEPINT = USB_OTG_DOEPINT_XFRC;
    fx.inst->GINTSTS              |= USB_OTG_GINTSTS_OEPINT;
    on_usb_irq(&fx.priv->irq_listener);
    TEST_CHECK(g_usb_mock.last_ep_out_xferred == 16u);
    for (k = 8u; k < 16u; k++)
      {
        TEST_CHECK(guarded[k] == 0xA5u);
      }

    /* Slave ZLP RX (buf==NULL, len==0) receiving 8 B babble -> xferred==8 */
    fx.inst->mock_outep[1].DOEPCTL &= ~USB_OTG_DOEPCTL_EPENA;
    TEST_CHECK(stm32h7_usb_ep_rx_irq(&fx.priv->hw, 0x01u, NULL, 0u).code == OS_OK);
    usb_mock_push_rx_pkt(fx.inst, 1u, STS_DATA_UPDT, babble, 8u);
    on_usb_irq(&fx.priv->irq_listener);
    fx.inst->mock_outep[1].DOEPINT = USB_OTG_DOEPINT_XFRC;
    fx.inst->GINTSTS              |= USB_OTG_GINTSTS_OEPINT;
    on_usb_irq(&fx.priv->irq_listener);
    TEST_CHECK(g_usb_mock.last_ep_out_xferred == 8u);

    /* F2: Slave multi-packet (>MPS) TX (130 B = 64 + 64 + 2) with faithful
     * DTXFSTS word decrement forcing 3 incremental TXFE refills.
     */
    for (k = 0u; k < sizeof(multi_tx); k++)
      {
        multi_tx[k] = (uint8_t)(k ^ 0x5Au);
      }
    g_usb_mock.tx_log_len = 0u;
    TEST_CHECK(stm32h7_usb_ep_tx_irq(&fx.priv->hw, 0x81u, multi_tx, sizeof(multi_tx)).code == OS_OK);
    {
      static const uint32_t k_exp_log[3]    = { 64u, 128u, 130u };
      static const uint32_t k_exp_dtxf[3]   = { 0u,  0u,   15u };

      for (k = 0u; k < 3u; k++)
        {
          fx.inst->mock_inep[1].DTXFSTS = 16u; /* 64 B FIFO space per refill */
          fx.inst->mock_inep[1].DIEPINT = USB_OTG_DIEPINT_TXFE;
          fx.inst->GINTSTS             |= USB_OTG_GINTSTS_IEPINT;
          on_usb_irq(&fx.priv->irq_listener);
          TEST_CHECK(g_usb_mock.tx_log_len == k_exp_log[k]);
          TEST_CHECK(fx.inst->mock_inep[1].DTXFSTS == k_exp_dtxf[k]);
          if (k < 2u)
            {
              TEST_CHECK((fx.inst->mock_dev.DIEPEMPMSK & (UINT32_C(1) << 1)) != 0u);
            }
          else
            {
              TEST_CHECK((fx.inst->mock_dev.DIEPEMPMSK & (UINT32_C(1) << 1)) == 0u);
            }
        }
    }
    TEST_CHECK(memcmp(g_usb_mock.tx_log, multi_tx, sizeof(multi_tx)) == 0);
    fx.inst->mock_inep[1].DIEPINT = USB_OTG_DIEPINT_XFRC;
    fx.inst->GINTSTS             |= USB_OTG_GINTSTS_IEPINT;
    on_usb_irq(&fx.priv->irq_listener);
    TEST_CHECK(g_usb_mock.last_ep_in_xferred == sizeof(multi_tx));

    /* Slave multi-packet (>MPS) RX (130 B = 64 + 64 + 2) */
    memset(multi_rx, 0, sizeof(multi_rx));
    fx.inst->mock_outep[1].DOEPCTL &= ~USB_OTG_DOEPCTL_EPENA;
    TEST_CHECK(stm32h7_usb_ep_rx_irq(&fx.priv->hw, 0x01u, multi_rx, sizeof(multi_rx)).code == OS_OK);
    usb_mock_push_rx_pkt(fx.inst, 1u, STS_DATA_UPDT, &multi_tx[0], 64u);
    usb_mock_push_rx_pkt(fx.inst, 1u, STS_DATA_UPDT, &multi_tx[64], 64u);
    usb_mock_push_rx_pkt(fx.inst, 1u, STS_DATA_UPDT, &multi_tx[128], 2u);
    for (k = 0u; k < 3u; k++)
      {
        on_usb_irq(&fx.priv->irq_listener);
      }
    fx.inst->mock_outep[1].DOEPINT = USB_OTG_DOEPINT_XFRC;
    fx.inst->GINTSTS              |= USB_OTG_GINTSTS_OEPINT;
    on_usb_irq(&fx.priv->irq_listener);
    TEST_CHECK(g_usb_mock.last_ep_out_xferred == sizeof(multi_rx));
    TEST_CHECK(memcmp(multi_rx, multi_tx, sizeof(multi_rx)) == 0);

    /* A7 + F1 + F3 + F5: Direct Slave ISOC IN (zero bare-RMW EPENA echo),
     * odd/even frame parity via DSTS.FNSOF[0], MULCNT on fresh & post-3pkt ZLP,
     * XFRC completion reporting (192u and 0u), and TxFIFO/pktcnt caps.
     */
    {
      uint8_t isoc_tx[192];
      uint32_t before_in_done;

      memset(isoc_tx, 0x55u, sizeof(isoc_tx));
      g_usb_mock.in_soddfrm_writes[2] = 0u;
      g_usb_mock.in_sd0pid_writes[2]  = 0u;

      /* Fresh ZLP on even current frame (FNSOF[0]==0 -> arm SODDFRM for next odd frame) */
      fx.inst->mock_dev.DSTS        &= ~(UINT32_C(1) << USB_OTG_DSTS_FNSOF_Pos);
      fx.inst->mock_inep[2].DIEPTSIZ = 0u;
      TEST_CHECK(stm32h7_usb_ep_tx_irq(&fx.priv->hw, 0x82u, NULL, 0u).code == OS_OK);
      TEST_CHECK(g_usb_mock.in_soddfrm_writes[2] == 1u);
      TEST_CHECK(g_usb_mock.in_sd0pid_writes[2] == 0u);
      TEST_CHECK(((fx.inst->mock_inep[2].DIEPTSIZ & USB_OTG_DIEPTSIZ_MULCNT) >>
                  USB_OTG_DIEPTSIZ_MULCNT_Pos) == 1u);
      TEST_CHECK(((fx.inst->mock_inep[2].DIEPTSIZ & USB_OTG_DIEPTSIZ_PKTCNT) >>
                  USB_OTG_DIEPTSIZ_PKTCNT_Pos) == 1u);
      fx.inst->mock_inep[2].DIEPCTL &= ~USB_OTG_DIEPCTL_EPENA;

      /* 192 B (3 packets) on odd current frame (FNSOF[0]==1 -> arm SD0PID_SEVNFRM) + XFRC */
      g_usb_mock.tx_log_len          = 0u;
      before_in_done                 = g_usb_mock.on_ep_in_done_calls;
      fx.inst->mock_dev.DSTS        |= (UINT32_C(1) << USB_OTG_DSTS_FNSOF_Pos);
      fx.inst->mock_inep[2].DTXFSTS  = 64u;
      TEST_CHECK(stm32h7_usb_ep_tx_irq(&fx.priv->hw, 0x82u, isoc_tx, 192u).code == OS_OK);
      TEST_CHECK(g_usb_mock.in_soddfrm_writes[2] == 1u);
      TEST_CHECK(g_usb_mock.in_sd0pid_writes[2] == 1u);
      TEST_CHECK(((fx.inst->mock_inep[2].DIEPTSIZ & USB_OTG_DIEPTSIZ_MULCNT) >>
                  USB_OTG_DIEPTSIZ_MULCNT_Pos) == 3u);
      TEST_CHECK(g_usb_mock.tx_log_len == 192u);
      fx.inst->mock_inep[2].DIEPCTL &= ~USB_OTG_DIEPCTL_EPENA;
      fx.inst->mock_inep[2].DIEPINT  = USB_OTG_DIEPINT_XFRC;
      fx.inst->GINTSTS               = USB_OTG_GINTSTS_IEPINT;
      on_usb_irq(&fx.priv->irq_listener);
      TEST_CHECK(g_usb_mock.on_ep_in_done_calls == before_in_done + 1u);
      TEST_CHECK(g_usb_mock.last_ep_in_addr == 0x82u);
      TEST_CHECK(g_usb_mock.last_ep_in_xferred == 192u);

      /* Post-3pkt ZLP on even frame (FNSOF[0]==0 -> SODDFRM, stale MULCNT 3 -> 1) + XFRC */
      before_in_done                 = g_usb_mock.on_ep_in_done_calls;
      fx.inst->mock_dev.DSTS        &= ~(UINT32_C(1) << USB_OTG_DSTS_FNSOF_Pos);
      TEST_CHECK(stm32h7_usb_ep_tx_irq(&fx.priv->hw, 0x82u, NULL, 0u).code == OS_OK);
      TEST_CHECK(g_usb_mock.in_soddfrm_writes[2] == 2u);
      TEST_CHECK(((fx.inst->mock_inep[2].DIEPTSIZ & USB_OTG_DIEPTSIZ_MULCNT) >>
                  USB_OTG_DIEPTSIZ_MULCNT_Pos) == 1u);
      TEST_CHECK(((fx.inst->mock_inep[2].DIEPTSIZ & USB_OTG_DIEPTSIZ_PKTCNT) >>
                  USB_OTG_DIEPTSIZ_PKTCNT_Pos) == 1u);
      TEST_CHECK((fx.inst->mock_inep[2].DIEPTSIZ & USB_OTG_DIEPTSIZ_XFRSIZ) == 0u);
      fx.inst->mock_inep[2].DIEPCTL &= ~USB_OTG_DIEPCTL_EPENA;
      fx.inst->mock_inep[2].DIEPINT  = USB_OTG_DIEPINT_XFRC;
      fx.inst->GINTSTS               = USB_OTG_GINTSTS_IEPINT;
      on_usb_irq(&fx.priv->irq_listener);
      TEST_CHECK(g_usb_mock.on_ep_in_done_calls == before_in_done + 1u);
      TEST_CHECK(g_usb_mock.last_ep_in_addr == 0x82u);
      TEST_CHECK(g_usb_mock.last_ep_in_xferred == 0u);

      TEST_CHECK(stm32h7_usb_ep_tx_irq(&fx.priv->hw, 0x82u, isoc_tx, 256u).code == OS_INVALID_ARGUMENT);
    }

    /* Narrow TxFIFO (32 words = 128 B): 192 B (pktcnt=3) exceeds TxFIFO -> rejected */
    {
      static const uint16_t k_small_isoc_fifos[4] = { 32u, 64u, 32u, 64u };
      fx.cfg.tx_fifo_words = k_small_isoc_fifos;
      TEST_CHECK(stm32h7_usb_ep_tx_irq(&fx.priv->hw, 0x82u, multi_tx, 192u).code == OS_INVALID_ARGUMENT);
      fx.cfg.tx_fifo_words = k_usb_fifos;
    }
  }
  stm32h7_usb_stop(&fx.priv->hw);

  /* 4) B3: Simultaneous H743 HS + FS dual-port operation (independent state,
   *    immutable const g_usb_zlp_tx_dummy, independent addresses & stop isolation).
   */
  usb_mock_reset();
  usb_fixture_init(&fx, USB_OTG_HS, OTG_HS_IRQn, true, false);
  usb_fixture_init(&fx_fs, USB2_OTG_FS, OTG_FS_IRQn, true, false);
  fx_fs.dev.name = "usb1";
  TEST_CHECK(usb_fixture_probe_start(&fx, sbase));
  TEST_CHECK(usb_fixture_probe_start(&fx_fs, sbase_fs));
  TEST_CHECK(fx.priv->irqn == OTG_HS_IRQn);
  TEST_CHECK(fx_fs.priv->irqn == OTG_FS_IRQn);

  usb_fixture_deliver_bus_reset(&fx);
  usb_fixture_deliver_bus_reset(&fx_fs);
  TEST_CHECK(stm32h7_usb_set_address(&fx.priv->hw, 5u).code == OS_OK);
  TEST_CHECK(stm32h7_usb_set_address(&fx_fs.priv->hw, 9u).code == OS_OK);
  TEST_CHECK(((fx.inst->mock_dev.DCFG & USB_OTG_DCFG_DAD) >> USB_OTG_DCFG_DAD_Pos) == 5u);
  TEST_CHECK(((fx_fs.inst->mock_dev.DCFG & USB_OTG_DCFG_DAD) >> USB_OTG_DCFG_DAD_Pos) == 9u);

  TEST_CHECK(stm32h7_usb_ep_tx_dma(&fx.priv->hw, 0x80u, 0u, 0u).code == OS_OK);
  TEST_CHECK(stm32h7_usb_ep_tx_dma(&fx_fs.priv->hw, 0x80u, 0u, 0u).code == OS_OK);
  {
    uint32_t k;
    for (k = 0u; k < sizeof(g_usb_zlp_tx_dummy); k++)
      {
        TEST_CHECK(g_usb_zlp_tx_dummy[k] == 0u);
      }
  }

  /* Stopping FS port leaves HS port started and unaffected */
  stm32h7_usb_stop(&fx_fs.priv->hw);
  TEST_CHECK(!usb_is_started(fx_fs.priv));
  TEST_CHECK(usb_is_started(fx.priv));
  TEST_CHECK((fx_fs.inst->mock_dev.DCTL & USB_OTG_DCTL_SDIS) != 0u);
  TEST_CHECK((fx.inst->mock_dev.DCTL & USB_OTG_DCTL_SDIS) == 0u);
  stm32h7_usb_stop(&fx.priv->hw);

  /* 5) F2 / F5: Active non-EP0 IN ep_stall(true) synchronously waits for EPENA==0
   *    (tested with multi-poll epdis_delay_polls AND stuck_epdis timeout), flushes
   *    TxFIFO, clears EPDISD; defense-in-depth unstall flush; ep_abort clears EPDISD;
   *    stale IEPINT(EPDISD) while EPENA==1 does NOT flush TxFIFO.
   */
  usb_mock_reset();
  usb_fixture_init(&fx, USB_OTG_HS, OTG_HS_IRQn, true, false);
  TEST_CHECK(usb_fixture_probe_start(&fx, sbase));
  usb_fixture_deliver_bus_reset(&fx);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x81u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x01u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);

  /* F2/F5(a): Multi-poll delayed EPDIS + raced DIEPINT.XFRC during active IN ep_stall(true) */
  {
    uint32_t before_tx = g_usb_mock.tx_flush_writes;
    uint32_t before_in_done = g_usb_mock.on_ep_in_done_calls;
    g_usb_mock.epdis_delay_polls      = 3u;
    g_usb_mock.latch_in_xfrc_on_epdis = true;
    TEST_CHECK(stm32h7_usb_ep_tx_dma(&fx.priv->hw, 0x81u, dma_buf, 64u).code == OS_OK);
    TEST_CHECK(stm32h7_usb_ep_stall(&fx.priv->hw, 0x81u, true).code == OS_OK);
    g_usb_mock.epdis_delay_polls      = 0u;
    g_usb_mock.latch_in_xfrc_on_epdis = false;
    TEST_CHECK(g_usb_mock.in_epdis_pending_polls[0][1] == 0u);
    TEST_CHECK(fx.priv->in_ep[1].xfer_len == 0u);
    TEST_CHECK((fx.inst->mock_inep[1].DIEPCTL & USB_OTG_DIEPCTL_EPENA) == 0u);
    TEST_CHECK((fx.inst->mock_inep[1].DIEPINT &
                (USB_OTG_DIEPINT_EPDISD | USB_OTG_DIEPINT_XFRC)) == 0u);
    TEST_CHECK(g_usb_mock.tx_flush_writes == before_tx + 1u);
    TEST_CHECK(g_usb_mock.last_tx_flush_num == 1u);
    TEST_CHECK(stm32h7_usb_ep_is_stalled(&fx.priv->hw, 0x81u));
    TEST_CHECK(g_usb_mock.flush_while_ep_active_violations == 0u);

    /* Subsequent IEPINT MUST NOT fire a spurious on_ep_in_done for the stalled xfer */
    fx.inst->GINTSTS = USB_OTG_GINTSTS_IEPINT;
    on_usb_irq(&fx.priv->irq_listener);
    TEST_CHECK(g_usb_mock.on_ep_in_done_calls == before_in_done);

    /* Unstall + immediate ep_tx_dma succeeds cleanly without extra flush */
    g_usb_mock.in_sd0pid_writes[1] = 0u;
    TEST_CHECK(stm32h7_usb_ep_stall(&fx.priv->hw, 0x81u, false).code == OS_OK);
    TEST_CHECK(g_usb_mock.tx_flush_writes == before_tx + 1u);
    TEST_CHECK(g_usb_mock.in_sd0pid_writes[1] == 1u);
    TEST_CHECK(!stm32h7_usb_ep_is_stalled(&fx.priv->hw, 0x81u));
    TEST_CHECK(stm32h7_usb_ep_tx_dma(&fx.priv->hw, 0x81u, dma_buf, 64u).code == OS_OK);
    fx.inst->mock_inep[1].DIEPCTL &= ~USB_OTG_DIEPCTL_EPENA;
  }

  /* F2/F5(b): Active IN ep_stall(true) with stuck_epdis faults cleanly & disconnects ONCE */
  {
    uint32_t before_tx = g_usb_mock.tx_flush_writes;
    TEST_CHECK(stm32h7_usb_ep_tx_dma(&fx.priv->hw, 0x81u, dma_buf, 64u).code == OS_OK);
    g_usb_mock.stuck_epdis = true;
    TEST_CHECK(stm32h7_usb_ep_stall(&fx.priv->hw, 0x81u, true).code == OS_IO_ERROR);
    g_usb_mock.stuck_epdis = false;
    TEST_CHECK(usb_is_faulted(fx.priv));
    TEST_CHECK(fx.priv->hw_fault_count >= 1u);
    TEST_CHECK(g_usb_mock.tx_flush_writes == before_tx);
    TEST_CHECK(g_usb_mock.flush_while_ep_active_violations == 0u);
    usb_fixture_deliver_pending_nvic(&fx);
    TEST_CHECK(g_usb_mock.on_disconnect_calls == 1u);
  }

  /* Restart & verify defense-in-depth unstall flush when EPENA==0 && EPDISD==1 */
  stm32h7_usb_stop(&fx.priv->hw);
  TEST_CHECK(stm32h7_usb_start(&fx.priv->hw, sbase).code == OS_OK);
  usb_fixture_deliver_bus_reset(&fx);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x81u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x01u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);
  {
    uint32_t before_tx = g_usb_mock.tx_flush_writes;
    fx.inst->mock_inep[1].DIEPCTL = USB_OTG_DIEPCTL_USBAEP | USB_OTG_DIEPCTL_STALL;
    fx.inst->mock_inep[1].DIEPINT = USB_OTG_DIEPINT_EPDISD;
    TEST_CHECK(stm32h7_usb_ep_stall(&fx.priv->hw, 0x81u, false).code == OS_OK);
    TEST_CHECK(g_usb_mock.tx_flush_writes == before_tx + 1u);
    TEST_CHECK((fx.inst->mock_inep[1].DIEPINT & USB_OTG_DIEPINT_EPDISD) == 0u);
  }

  /* Unstall flush timeout when EPENA==0 && EPDISD==1 isolates fault & fails closed */
  fx.inst->mock_inep[1].DIEPCTL = USB_OTG_DIEPCTL_USBAEP | USB_OTG_DIEPCTL_STALL;
  fx.inst->mock_inep[1].DIEPINT = USB_OTG_DIEPINT_EPDISD;
  g_usb_mock.stuck_tx_flush     = true;
  TEST_CHECK(stm32h7_usb_ep_stall(&fx.priv->hw, 0x81u, false).code == OS_IO_ERROR);
  TEST_CHECK(usb_is_faulted(fx.priv));
  g_usb_mock.stuck_tx_flush = false;
  stm32h7_usb_stop(&fx.priv->hw);
  TEST_CHECK(stm32h7_usb_start(&fx.priv->hw, sbase).code == OS_OK);
  usb_fixture_deliver_bus_reset(&fx);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x81u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x01u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);

  /* ep_abort clears stale EPDISD on both IN & OUT */
  fx.inst->mock_inep[1].DIEPINT  = USB_OTG_DIEPINT_EPDISD | USB_OTG_DIEPINT_XFRC;
  fx.inst->mock_outep[1].DOEPINT = USB_OTG_DOEPINT_EPDISD | USB_OTG_DOEPINT_XFRC;
  stm32h7_usb_ep_abort(&fx.priv->hw, 0x81u);
  stm32h7_usb_ep_abort(&fx.priv->hw, 0x01u);
  TEST_CHECK((fx.inst->mock_inep[1].DIEPINT &
              (USB_OTG_DIEPINT_EPDISD | USB_OTG_DIEPINT_XFRC)) == 0u);
  TEST_CHECK((fx.inst->mock_outep[1].DOEPINT &
              (USB_OTG_DOEPINT_EPDISD | USB_OTG_DOEPINT_XFRC)) == 0u);

  /* Stale IEPINT(EPDISD) while EPENA==1 (after new ep_tx_dma) MUST NOT flush */
  TEST_CHECK(stm32h7_usb_ep_tx_dma(&fx.priv->hw, 0x81u, dma_buf, 64u).code == OS_OK);
  {
    uint32_t before_tx = g_usb_mock.tx_flush_writes;
    fx.inst->mock_inep[1].DIEPINT = USB_OTG_DIEPINT_EPDISD;
    fx.inst->GINTSTS              = USB_OTG_GINTSTS_IEPINT;
    on_usb_irq(&fx.priv->irq_listener);
    TEST_CHECK(g_usb_mock.tx_flush_writes == before_tx);
    TEST_CHECK((fx.inst->mock_inep[1].DIEPINT & USB_OTG_DIEPINT_EPDISD) == 0u);
    TEST_CHECK(g_usb_mock.flush_while_ep_active_violations == 0u);
  }

  /* F2: Mid-session DMA USBRST with depleted STUPCNT==1 zeroes DOEPTSIZ0 so
   * ENUMDNE -> ep0_arm_setup(sbase) rewinds DOEPDMA0=sbase & restores STUPCNT=3.
   */
  fx.inst->mock_outep[0].DOEPCTL  = USB_OTG_DOEPCTL_USBAEP | USB_OTG_DOEPCTL_EPENA;
  fx.inst->mock_outep[0].DOEPDMA  = (uint32_t)(sbase + 16u);
  fx.inst->mock_outep[0].DOEPTSIZ = (1u << USB_OTG_DOEPTSIZ_STUPCNT_Pos) | 8u;
  g_cb_fx                         = &fx;
  g_cb_setup_base                 = sbase;
  g_usb_mock.cb_on_reset          = cb_enum_on_reset;
  usb_fixture_deliver_bus_reset(&fx);
  g_usb_mock.cb_on_reset          = NULL;
  TEST_CHECK(fx.inst->mock_outep[0].DOEPDMA == (uint32_t)sbase);
  TEST_CHECK((fx.inst->mock_outep[0].DOEPTSIZ & USB_OTG_DOEPTSIZ_STUPCNT) ==
             (3u << USB_OTG_DOEPTSIZ_STUPCNT_Pos));
  stm32h7_usb_stop(&fx.priv->hw);

  /* 6) F1(b) & F3 (Slave mode):
   *    - Multi-packet IN ep_stall(true) clears DIEPEMPMSK & xfer_len; IEPINT(EPDISD|TXFE)
   *      flushes TxFIFO, clears DIEPEMPMSK, and suppresses TXFE refill.
   *    - Slave EP0 OUT ep_rx_irq() restores DOEPTSIZ0.STUPCNT == 3 when STUPCNT == 0.
   */
  usb_mock_reset();
  usb_fixture_init(&fx, USB_OTG_HS, OTG_HS_IRQn, false, false);
  TEST_CHECK(usb_fixture_probe_start(&fx, 0u));
  usb_fixture_deliver_bus_reset(&fx);
  TEST_CHECK(stm32h7_usb_ep_open(&fx.priv->hw, 0x81u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);
  {
    uint8_t slave_tx[130];
    uint8_t slave_ep0_rx[16];
    uint32_t before_tx;

    memset(slave_tx, 0x3Cu, sizeof(slave_tx));
    fx.inst->mock_inep[1].DTXFSTS = 32u;
    TEST_CHECK(stm32h7_usb_ep_tx_irq(&fx.priv->hw, 0x81u, slave_tx, sizeof(slave_tx)).code == OS_OK);
    TEST_CHECK((fx.inst->mock_dev.DIEPEMPMSK & (UINT32_C(1) << 1)) != 0u);
    TEST_CHECK(stm32h7_usb_ep_stall(&fx.priv->hw, 0x81u, true).code == OS_OK);
    TEST_CHECK((fx.inst->mock_dev.DIEPEMPMSK & (UINT32_C(1) << 1)) == 0u);
    TEST_CHECK(fx.priv->in_ep[1].xfer_len == 0u);

    /* Even if DIEPEMPMSK bit were still set when IEPINT(EPDISD | TXFE) arrives,
     * handle_iepint_irq() MUST clear DIEPEMPMSK, flush TxFIFO, and suppress TXFE.
     */
    g_usb_mock.tx_log_len          = 0u;
    before_tx                      = g_usb_mock.tx_flush_writes;
    fx.inst->mock_dev.DIEPEMPMSK  |= (UINT32_C(1) << 1);
    fx.inst->mock_inep[1].DIEPINT  = USB_OTG_DIEPINT_EPDISD | USB_OTG_DIEPINT_TXFE;
    fx.inst->GINTSTS               = USB_OTG_GINTSTS_IEPINT;
    on_usb_irq(&fx.priv->irq_listener);
    TEST_CHECK(g_usb_mock.tx_flush_writes == before_tx + 1u);
    TEST_CHECK((fx.inst->mock_dev.DIEPEMPMSK & (UINT32_C(1) << 1)) == 0u);
    TEST_CHECK((fx.inst->mock_inep[1].DIEPINT & USB_OTG_DIEPINT_EPDISD) == 0u);
    TEST_CHECK(g_usb_mock.tx_log_len == 0u);

    /* F3: Slave EP0 OUT with STUPCNT==0 restores STUPCNT==3 on ep_rx_irq() */
    fx.inst->mock_outep[0].DOEPTSIZ = 0u;
    TEST_CHECK(stm32h7_usb_ep_rx_irq(&fx.priv->hw, 0x00u, slave_ep0_rx,
                                     sizeof(slave_ep0_rx)).code == OS_OK);
    TEST_CHECK((fx.inst->mock_outep[0].DOEPTSIZ & USB_OTG_DOEPTSIZ_STUPCNT) ==
               (3u << USB_OTG_DOEPTSIZ_STUPCNT_Pos));

    /* F3 / F5: Slave-mode simultaneous IEPINT(EP0 IN XFRC) + OEPINT(STUP)
     * with DOEPCTL0.EPENA == 0: ep_rx_irq(0x00, NULL, 0) inside on_ep_in_done
     * MUST skip USB_EPStartXfer so DOEPCTL0.EPENA stays 0 and CNAK is not written.
     */
    g_cb_fx                             = &fx;
    g_usb_mock.cb_on_ep_in_done         = cb_arm_slave_status_out_on_ep0_in_done;
    g_usb_mock.ep0_out_start_xfer_calls = 0u;
    g_usb_mock.on_setup_calls           = 0u;
    fx.inst->mock_outep[0].DOEPCTL      = USB_OTG_DOEPCTL_USBAEP | USB_OTG_DOEPCTL_NAKSTS;
    fx.inst->mock_outep[0].DOEPINT      = USB_OTG_DOEPINT_STUP;
    fx.inst->mock_inep[0].DIEPINT       = USB_OTG_DIEPINT_XFRC;
    fx.inst->GINTSTS                    = USB_OTG_GINTSTS_IEPINT | USB_OTG_GINTSTS_OEPINT;
    on_usb_irq(&fx.priv->irq_listener);
    g_usb_mock.cb_on_ep_in_done         = NULL;
    TEST_CHECK(g_usb_mock.ep0_out_start_xfer_calls == 0u);
    TEST_CHECK((fx.inst->mock_outep[0].DOEPCTL & USB_OTG_DOEPCTL_EPENA) == 0u);
    TEST_CHECK((fx.inst->mock_outep[0].DOEPCTL & USB_OTG_DOEPCTL_NAKSTS) != 0u);
    TEST_CHECK(g_usb_mock.on_setup_calls == 1u);

    /* Same Slave-mode guard for STPKTRX */
    g_usb_mock.ep0_out_start_xfer_calls = 0u;
    fx.inst->mock_outep[0].DOEPCTL      = USB_OTG_DOEPCTL_USBAEP | USB_OTG_DOEPCTL_NAKSTS;
    fx.inst->mock_outep[0].DOEPINT      = USB_OTG_DOEPINT_STPKTRX;
    TEST_CHECK(stm32h7_usb_ep_rx_irq(&fx.priv->hw, 0x00u, NULL, 0u).code == OS_OK);
    TEST_CHECK(g_usb_mock.ep0_out_start_xfer_calls == 0u);
    TEST_CHECK((fx.inst->mock_outep[0].DOEPCTL & USB_OTG_DOEPCTL_EPENA) == 0u);
    TEST_CHECK((fx.inst->mock_outep[0].DOEPCTL & USB_OTG_DOEPCTL_NAKSTS) != 0u);
    fx.inst->mock_outep[0].DOEPINT      = 0u;
  }
  stm32h7_usb_stop(&fx.priv->hw);

  TEST_CHECK(g_usb_mock.epctl_rmw_violations == 0u);
  TEST_CHECK(g_usb_mock.epena_echo_violations == 0u);
  TEST_CHECK(g_usb_mock.flush_while_ep_active_violations == 0u);
  TEST_CHECK(g_usb_mock.dp_pullup_glitch_violations == 0u);
  return 0;
}

static void usb_run_one(const char *name, int (*fn)(void))
{
  int rc;
  printf("[RUN ] %s\n", name);
  fflush(stdout);
  rc = fn();
  if (rc != 0)
    {
      fprintf(stderr, "[FAIL] %s\n", name);
      fflush(stderr);
      exit(1);
    }
  printf("[PASS] %s\n", name);
  fflush(stdout);
}

void run_h7_usb_device_tests(void)
{
  usb_run_one("usb_probe_gate6_split_ops_and_h743_fs",
              test_usb_probe_gate6_split_ops_and_h743_fs);
  usb_run_one("usb_ep_open_close_clears_stall_epint_and_empmsk",
              test_usb_ep_open_close_clears_stall_epint_and_empmsk);
  usb_run_one("usb_in_and_out_ep_abort_silicon_contracts",
              test_usb_in_and_out_ep_abort_silicon_contracts);
  usb_run_one("usb_dma_enumeration_b2b_setup_and_stup_race",
              test_usb_dma_enumeration_b2b_setup_and_stup_race);
  usb_run_one("usb_fault_disconnect_notification_all_paths",
              test_usb_fault_disconnect_notification_all_paths);
  usb_run_one("usb_start_vbus_sense_rollback_zlp_and_stop",
              test_usb_start_vbus_sense_rollback_zlp_and_stop);
  usb_run_one("usb_slave_mode_usbrst_xfrc_power_and_ahberr",
              test_usb_slave_mode_usbrst_xfrc_power_and_ahberr);
  usb_run_one("usb_mid_xfer_usbrst_babble_isoc_and_dual_port",
              test_usb_mid_xfer_usbrst_babble_isoc_and_dual_port);
}
