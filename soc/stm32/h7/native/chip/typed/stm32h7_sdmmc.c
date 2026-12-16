/* STM32H7 family LL/IDMA three-tier (Poll / Irq / Dma) Typed SDMMC host driver
 *
 * Lifecycle, bus configuration, card-detect EXTI debounce, and Stage 30 probe.
 * Command/data/FIFO/IDMA transfer and quiesce engine lives in
 * stm32h7_sdmmc_xfer.c (strictly downward DAG).
 *
 * Key Silicon & Concurrency Invariants:
 *  - Ceiling CLKDIV calculation prevents ST HAL truncation overclock.
 *  - SDMMC_PF_CLK_HELD tracks peripheral clock ownership across fail-closed
 *    halt failures so unquiesced IDMA hardware never has its bus clock gated.
 *  - Peer instance uniqueness uses stateless os_platform_device_at() scan.
 */
#include <nuttx/config.h>
#include <nuttx/clock.h>
#include <nuttx/irq.h>
#include <nuttx/semaphore.h>
#include <nuttx/spinlock.h>
#ifdef CONFIG_SCHED_LPWORK
#  include <nuttx/wqueue.h>
#endif
#include <nuttx/typed/backend/block.h>
#include <nuttx/typed/backend/sdmmc.h>
#include <nuttx/typed/backend/sync.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/provider.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_gpio.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_rcc.h>
#include <arch/chip/stm32h7_sdmmc.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_bus.h>
#include <stm32h7xx_ll_sdmmc.h>

#include "stm32h7_res_helpers.h"
#include "stm32h7_sdmmc_internal.h"

#define STM32H7_SDMMC_MAX_CLKDIV      0x3FFu
#define STM32H7_SDMMC_POWERUP_US      2500u
#define STM32H7_SDMMC_CD_DEBOUNCE_MS  80u

typedef struct sdmmc_validated_hw
{
  IRQn_Type    irqn;
  uint32_t     rcc_bus_periph;
  uint8_t      rcc_bus_group;
  sdmmc_pin_id cmd;
  sdmmc_pin_id cd;
  sdmmc_pin_id wp;
  bool         has_cd;
  bool         has_wp;
} sdmmc_validated_hw;

_Static_assert(sizeof(stm32h7_sdmmc_port) <= sizeof(stm32h7_sdmmc_priv_storage),
               "stm32h7_sdmmc_priv_storage too small");
_Static_assert(_Alignof(stm32h7_sdmmc_port) <= _Alignof(stm32h7_sdmmc_priv_storage),
               "stm32h7_sdmmc_priv_storage alignment insufficient");

static void sdmmc_port_clear_fields(stm32h7_sdmmc_port *port)
{
  /* Preserve port->slot (owned by caller os_sdmmc_reset_all during iteration) */
  memset(&port->hc, 0, sizeof(*port) - offsetof(stm32h7_sdmmc_port, hc));
  spin_lock_init(&port->lock);
}

static bool extract_pin_port_line(stm32h7_pin_spec spec, sdmmc_pin_id *out)
{
  uint8_t port_idx;

  if (!stm32h7_pin_spec_valid(spec))
    {
      return false;
    }

  port_idx = stm32h7_pin_port(spec);
  if (stm32h7_gpio_port_by_index(port_idx) == NULL)
    {
      return false;
    }

  out->port = port_idx;
  out->line = stm32h7_pin_line(spec);
  return true;
}

/* Pin order contract (modules/ST/soc/stm32/h7/host/Sdmmc.cs):
 *   pins[0] = CK, pins[1] = CMD, pins[2 .. 1 + bus_width] = D0 .. D{width-1}.
 */
static bool sdmmc_cmd_pin_spec(const struct stm32h7_gpio_config *pin_cfg,
                               uint8_t bus_width,
                               stm32h7_pin_spec *out_cmd)
{
  if (pin_cfg == NULL || pin_cfg->pins == NULL ||
      pin_cfg->pin_count < 2u ||
      pin_cfg->pin_count < 2u + (uint32_t)bus_width)
    {
      return false;
    }

  *out_cmd = pin_cfg->pins[1];
  return true;
}

static uint32_t read_sdmmc_kernel_hz(const os_device_desc *dev)
{
  uint32_t max_ker_hz = stm32h7_variant_max_sdmmc_ker_hz();
  uint64_t rate_hz = 0u;

  if (max_ker_hz == 0u ||
      os_device_clock_rate_hz(dev, 0u, &rate_hz).code != OS_OK ||
      rate_hz == 0u || rate_hz > (uint64_t)max_ker_hz)
    {
      return 0u;
    }

  return (uint32_t)rate_hz;
}

/* Silicon Law 1: Ceiling CLKDIV computation (prevents ST HAL truncation overclock) */
static os_result compute_clkdiv(uint32_t kernel_hz,
                                uint32_t target_hz,
                                uint32_t *out_clkdiv,
                                uint32_t *out_actual_hz)
{
  uint32_t clkdiv;
  uint32_t actual_hz;

  if (kernel_hz == 0u || target_hz == 0u)
    {
      return SDMMC_HW_RES(OS_CONFIG_CONFLICT);
    }

  if (target_hz >= kernel_hz)
    {
      clkdiv = 0u;
      actual_hz = kernel_hz;
    }
  else
    {
      /* Overflow-free exact ceiling ceil(kernel_hz / (2 * target_hz)) */
      clkdiv = (target_hz > (kernel_hz - 1u) / 2u) ?
               1u : (((kernel_hz - 1u) / (2u * target_hz)) + 1u);
      if (clkdiv > STM32H7_SDMMC_MAX_CLKDIV)
        {
          return SDMMC_HW_RES(OS_CONFIG_CONFLICT);
        }

      actual_hz = kernel_hz / (2u * clkdiv);
    }

  *out_clkdiv = clkdiv;
  if (out_actual_hz != NULL)
    {
      *out_actual_hz = actual_hz;
    }

  return OS_RESULT_OK;
}

static bool map_bus_wide(os_sdmmc_bus_width width, uint32_t *out_wide)
{
  switch (width)
    {
      case OS_SDMMC_BUS_WIDTH_1B: *out_wide = SDMMC_BUS_WIDE_1B; return true;
      case OS_SDMMC_BUS_WIDTH_4B: *out_wide = SDMMC_BUS_WIDE_4B; return true;
      case OS_SDMMC_BUS_WIDTH_8B: *out_wide = SDMMC_BUS_WIDE_8B; return true;
      default:                    return false;
    }
}

static void sdmmc_power_off_hw(stm32h7_sdmmc_port *port, bool clear_saved_clkcr)
{
  (void)SDMMC_PowerState_OFF(port->sdmmcx);
  port->bus_hz      = 0u;
  port->bus_powered = false;
  if (clear_saved_clkcr)
    {
      port->saved_clkcr = 0u;
    }
}

static void stm32h7_sdmmc_power_off(os_sdmmc_hc_backend *hc)
{
  stm32h7_sdmmc_port *port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);

  if (!sdmmc_flag_get(port, SDMMC_PF_BUS_ACQUIRED) || port->sdmmcx == NULL ||
      stm32h7_sdmmc_is_hw_faulted(port))
    {
      return;
    }

  sdmmc_power_off_hw(port, false);
}

static os_result stm32h7_sdmmc_acquire_bus_hw(os_sdmmc_hc_backend *hc)
{
  stm32h7_sdmmc_port *port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);
  os_result res;

  if (sdmmc_flag_get(port, SDMMC_PF_BUS_ACQUIRED))
    {
      return stm32h7_sdmmc_is_hw_faulted(port) ?
             SDMMC_HW_RES(OS_IO_ERROR) : OS_RESULT_OK;
    }

  if (!sdmmc_flag_get(port, SDMMC_PF_CLK_HELD))
    {
      OS_TRY(os_device_clock_enable(port->dev));
      sdmmc_flag_set(port, SDMMC_PF_CLK_HELD, true);
    }

  if (read_sdmmc_kernel_hz(port->dev) == 0u)
    {
      if (!stm32h7_sdmmc_is_hw_faulted(port))
        {
          os_device_clock_disable(port->dev);
          sdmmc_flag_set(port, SDMMC_PF_CLK_HELD, false);
        }
      return SDMMC_HW_RES(OS_CONFIG_CONFLICT);
    }

  if (!stm32h7_sdmmc_abort_halt_internal(port, false))
    {
      return SDMMC_HW_RES(OS_IO_ERROR);
    }

  sdmmc_power_off_hw(port, true);

  os_typed_sem_drain(&port->busy_sem);

  if (port->transport_mode != OS_TRANSPORT_POLL)
    {
      res = os_device_irq_enable(port->dev);
      if (res.code != OS_OK)
        {
          os_device_clock_disable(port->dev);
          sdmmc_flag_set(port, SDMMC_PF_CLK_HELD, false);
          return res;
        }
    }

  sdmmc_flag_set(port, SDMMC_PF_BUS_ACQUIRED, true);
  return OS_RESULT_OK;
}

static void stm32h7_sdmmc_release_bus_hw(os_sdmmc_hc_backend *hc)
{
  stm32h7_sdmmc_port *port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);
  bool was_acquired = sdmmc_flag_get(port, SDMMC_PF_BUS_ACQUIRED);
  bool clk_held     = sdmmc_flag_get(port, SDMMC_PF_CLK_HELD);
  bool halted;

  /* (1) Return early iff neither bus acquisition nor clock hold is active */
  if (!was_acquired && !clk_held)
    {
      return;
    }

  /* (2) Halt hardware and power off strictly iff halted cleanly */
  halted = (port->sdmmcx == NULL) ?
           true : stm32h7_sdmmc_abort_halt_internal(port, false);
  if (port->sdmmcx != NULL && halted)
    {
      sdmmc_power_off_hw(port, true);
    }

  /* (3) Disable NVIC IRQ & synchronize all peer CPUs (SMP contract) */
  if (was_acquired && port->transport_mode != OS_TRANSPORT_POLL)
    {
      os_device_irq_disable(port->dev);
      (void)os_device_irq_synchronize_all(port->dev);
    }
  sdmmc_flag_set(port, SDMMC_PF_BUS_ACQUIRED, false);

  /* (4) Disable bus clock strictly iff clock held AND hardware halted cleanly */
  if (clk_held && halted)
    {
      os_device_clock_disable(port->dev);
      sdmmc_flag_set(port, SDMMC_PF_CLK_HELD, false);
    }
}

static os_result stm32h7_sdmmc_set_bus(os_sdmmc_hc_backend *hc,
                                       const os_sdmmc_bus_config *cfg,
                                       uint32_t *out_actual_hz)
{
  stm32h7_sdmmc_port *port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);
  SDMMC_InitTypeDef init;
  uint32_t kernel_hz;
  uint32_t bus_wide = SDMMC_BUS_WIDE_1B;
  uint32_t clkdiv = 0u;
  uint32_t actual_hz = 0u;
  uint64_t idle_until_ns;

  if (!sdmmc_flag_get(port, SDMMC_PF_BUS_ACQUIRED) || cfg == NULL)
    {
      return SDMMC_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (stm32h7_sdmmc_is_hw_faulted(port))
    {
      return SDMMC_HW_RES(OS_IO_ERROR);
    }

  if ((uint8_t)cfg->width > port->hw_cfg->bus_width ||
      !map_bus_wide(cfg->width, &bus_wide))
    {
      return SDMMC_HW_RES(OS_INVALID_ARGUMENT);
    }

  /* Validate divider & wait for CPSM/DPSM idle BEFORE mutating CMD GPIO */
  kernel_hz = read_sdmmc_kernel_hz(port->dev);
  OS_TRY(compute_clkdiv(kernel_hz, cfg->target_hz, &clkdiv, &actual_hz));
  if (cfg->timing == OS_SDMMC_TIMING_IDENT &&
      actual_hz > STM32H7_SDMMC_IDENT_MAX_HZ)
    {
      return SDMMC_HW_RES(OS_CONFIG_CONFLICT);
    }

  idle_until_ns = os_typed_now_ns() + UINT64_C(5000000);
  while (sdmmc_sm_busy(port->sdmmcx))
    {
      if (os_typed_now_ns() >= idle_until_ns)
        {
          return SDMMC_HW_RES(OS_BUSY);
        }
    }

  /* Switch CMD pin between AF_OD (eMMC CMD1..CMD3) and AF_PP */
  OS_TRY(stm32h7_gpio_set_claimed_pin_open_drain(
      port->cmd_pin.port, port->cmd_pin.line, cfg->open_drain_cmd));

  memset(&init, 0, sizeof(init));
  init.ClockEdge           = SDMMC_CLOCK_EDGE_RISING;
  init.ClockPowerSave      = cfg->power_save ? SDMMC_CLOCK_POWER_SAVE_ENABLE :
                                               SDMMC_CLOCK_POWER_SAVE_DISABLE;
  init.BusWide             = bus_wide;
  init.HardwareFlowControl = SDMMC_HARDWARE_FLOW_CONTROL_ENABLE;
  init.ClockDiv            = clkdiv;
  (void)SDMMC_Init(port->sdmmcx, init);
  /* SDMMC_InitTypeDef lacks BusSpeed; set CLKCR.BUSSPEED when > 50 MHz. */
  if (actual_hz > 50000000u)
    {
      SET_BIT(port->sdmmcx->CLKCR, SDMMC_CLKCR_BUSSPEED);
    }

  port->saved_clkcr = READ_REG(port->sdmmcx->CLKCR);
  port->bus_hz      = actual_hz;
  if (out_actual_hz != NULL)
    {
      *out_actual_hz = actual_hz;
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_sdmmc_power_up_clocks(os_sdmmc_hc_backend *hc)
{
  static const os_sdmmc_bus_config k_ident_bus =
  {
    .width          = OS_SDMMC_BUS_WIDTH_1B,
    .timing         = OS_SDMMC_TIMING_IDENT,
    .target_hz      = STM32H7_SDMMC_IDENT_MAX_HZ,
    .power_save     = false,
    .open_drain_cmd = false
  };
  stm32h7_sdmmc_port *port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);

  if (!sdmmc_flag_get(port, SDMMC_PF_BUS_ACQUIRED))
    {
      return SDMMC_HW_RES(OS_INVALID_CONTEXT);
    }

  OS_TRY(stm32h7_sdmmc_set_bus(hc, &k_ident_bus, NULL));
  (void)SDMMC_PowerState_ON(port->sdmmcx);
  port->bus_powered = true;
  os_typed_sleep_us(STM32H7_SDMMC_POWERUP_US);
  return OS_RESULT_OK;
}

static os_result sdmmc_read_signal(sdmmc_pin_id pin,
                                   bool active_low,
                                   bool *out_active)
{
  bool high = false;

  OS_TRY(stm32h7_gpio_read_claimed_pin(pin.port, pin.line, &high));
  *out_active = active_low ? !high : high;
  return OS_RESULT_OK;
}

static os_result stm32h7_sdmmc_get_slot_signals(os_sdmmc_hc_backend *hc,
                                                bool *out_card_present,
                                                bool *out_write_protected)
{
  stm32h7_sdmmc_port *port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);
  bool present = true;
  bool wp = false;

  if (port->has_cd)
    {
      OS_TRY(sdmmc_read_signal(port->cd_pin, port->cd_active_low, &present));
    }

  if (port->has_wp)
    {
      OS_TRY(sdmmc_read_signal(port->wp_pin, port->hw_cfg->wp_active_low, &wp));
    }

  if (out_card_present != NULL)
    {
      *out_card_present = present;
    }
  if (out_write_protected != NULL)
    {
      *out_write_protected = wp;
    }

  return OS_RESULT_OK;
}

#ifdef CONFIG_SCHED_LPWORK
static void stm32h7_sdmmc_cd_debounce_worker(void *arg)
{
  stm32h7_sdmmc_port *port = (stm32h7_sdmmc_port *)arg;
  irqstate_t flags;
  sdmmc_pin_id cd_pin;
  bool cd_active_low;
  bool present = false;

  if (port == NULL)
    {
      return;
    }

  flags = spin_lock_irqsave(&port->lock);
  if (port->dev == NULL || port->cd_state != SDMMC_CD_READY)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }
  cd_pin        = port->cd_pin;
  cd_active_low = port->cd_active_low;
  spin_unlock_irqrestore(&port->lock, flags);

  if (sdmmc_read_signal(cd_pin, cd_active_low, &present).code != OS_OK)
    {
      return;
    }

  flags = spin_lock_irqsave(&port->lock);
  if (port->dev == NULL || port->cd_state != SDMMC_CD_READY ||
      present == port->cd_last_present)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }
  port->cd_last_present = present;
  spin_unlock_irqrestore(&port->lock, flags);

  os_sdmmc_hc_notify_card_detect(&port->slot, present);
}

static void sdmmc_schedule_cd_debounce(stm32h7_sdmmc_port *port)
{
  (void)work_queue(LPWORK,
                   &port->cd_debounce_work,
                   stm32h7_sdmmc_cd_debounce_worker,
                   port,
                   (clock_t)MSEC2TICK(STM32H7_SDMMC_CD_DEBOUNCE_MS));
}

static void stm32h7_sdmmc_cd_exti_isr(stm32h7_exti_listener *self,
                                      uint32_t line)
{
  stm32h7_sdmmc_port *port;
  irqstate_t flags;
  bool queue_cd;

  (void)line;
  if (self == NULL)
    {
      return;
    }

  port = OS_CONTAINER_OF(self, stm32h7_sdmmc_port, cd_exti_listener);
  flags = spin_lock_irqsave(&port->lock);
  queue_cd = (port->dev != NULL && port->cd_state == SDMMC_CD_READY);
  spin_unlock_irqrestore(&port->lock, flags);

  /* Queue debounce work OUTSIDE port->lock */
  if (queue_cd)
    {
      sdmmc_schedule_cd_debounce(port);
    }
}
#endif /* CONFIG_SCHED_LPWORK */

/* Tear down controller port before config_arena is wiped on cross-DTB reboot
 * (or on probe failure rollback). Never dereferences hw_cfg.
 */
static void stm32h7_sdmmc_deinit_hw(os_sdmmc_hc_backend *hc)
{
  stm32h7_sdmmc_port *port;
  irqstate_t flags;
  bool detach_cd;
  sdmmc_pin_id cd_pin;

  if (hc == NULL)
    {
      return;
    }

  port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);

  flags = spin_lock_irqsave(&port->lock);
  detach_cd = (port->cd_state == SDMMC_CD_ATTACHED ||
               port->cd_state == SDMMC_CD_READY);
  cd_pin    = port->cd_pin;
  port->cd_state = SDMMC_CD_NONE;
  spin_unlock_irqrestore(&port->lock, flags);

#ifdef CONFIG_SCHED_LPWORK
  if (detach_cd)
    {
      stm32h7_gpio_exti_detach(cd_pin.port, cd_pin.line);
      (void)work_cancel_sync(LPWORK, &port->cd_debounce_work);
    }
#else
  (void)detach_cd;
  (void)cd_pin;
#endif

  if ((port->flags & (SDMMC_PF_BUS_ACQUIRED | SDMMC_PF_CLK_HELD)) != 0u)
    {
      stm32h7_sdmmc_release_bus_hw(&port->hc);
    }
  {
    bool irq_attached = sdmmc_flag_get(port, SDMMC_PF_IRQ_ATTACHED);
    if (port->dev != NULL)
      {
        if (irq_attached)
          {
            os_device_irq_disable(port->dev);
          }
        (void)os_device_irq_synchronize_all(port->dev);
      }
    if (irq_attached && port->dev != NULL)
      {
        (void)os_device_irq_detach(port->dev, 0u);
      }
  }
  if (sdmmc_flag_get(port, SDMMC_PF_BUSY_SEM_INIT))
    {
      (void)nxsem_destroy(&port->busy_sem);
    }

  sdmmc_port_clear_fields(port);
}

static const os_sdmmc_hc_backend_ops g_stm32h7_sdmmc_ops =
{
  .acquire_bus_hw   = stm32h7_sdmmc_acquire_bus_hw,
  .release_bus_hw   = stm32h7_sdmmc_release_bus_hw,
  .set_bus          = stm32h7_sdmmc_set_bus,
  .power_up_clocks  = stm32h7_sdmmc_power_up_clocks,
  .power_off        = stm32h7_sdmmc_power_off,
  .get_slot_signals = stm32h7_sdmmc_get_slot_signals,
  .exec_cmd         = stm32h7_sdmmc_exec_cmd,
  .wait_busy        = stm32h7_sdmmc_wait_busy,
  .xfer_poll        = stm32h7_sdmmc_xfer_poll,
  .xfer_irq         = stm32h7_sdmmc_xfer_irq,
  .xfer_dma         = stm32h7_sdmmc_xfer_dma,
  .abort_halt       = stm32h7_sdmmc_abort_halt,
  .wake_waiters     = stm32h7_sdmmc_wake_waiters,
  .deinit_hw        = stm32h7_sdmmc_deinit_hw
};

static bool sdmmc_has_active_peer_instance(const os_device_desc *self_dev,
                                           uint32_t instance_number)
{
  uint32_t count = os_platform_device_count();
  uint32_t i;

  for (i = 0u; i < count; i++)
    {
      const os_device_desc *other = os_platform_device_at(i);
      const struct stm32h7_sdmmc_driver_config *ocfg;

      if (other == NULL || other == self_dev ||
          other->driver != &stm32h7_sdmmc_driver ||
          os_device_state_load_acq(other) != OS_DEVICE_STATE_READY ||
          other->hw_config == NULL)
        {
          continue;
        }

      ocfg = (const struct stm32h7_sdmmc_driver_config *)(uintptr_t)
             other->hw_config;
      if (ocfg->instance_number == instance_number)
        {
          return true;
        }
    }

  return false;
}

static bool sdmmc_pin_in_config(const struct stm32h7_gpio_config *pin_cfg,
                                stm32h7_pin_spec spec)
{
  uint32_t i;

  if (pin_cfg == NULL || pin_cfg->pins == NULL)
    {
      return false;
    }

  for (i = 0u; i < pin_cfg->pin_count; i++)
    {
      if (pin_cfg->pins[i] == spec)
        {
          return true;
        }
    }

  return false;
}

static bool validate_hw_config(const os_device_desc *dev,
                               const struct stm32h7_sdmmc_driver_config *cfg,
                               const os_block_family_config_t *fam_cfg,
                               sdmmc_validated_hw *out)
{
  static const struct
  {
    SDMMC_TypeDef *instance;
    uint32_t       ll_bus_periph;
    uint8_t        bus_group;
    uint8_t        idma_master_id;
    IRQn_Type      irqn;
  } k_sdmmc_hw[2] =
  {
    {
      SDMMC1, LL_AHB3_GRP1_PERIPH_SDMMC1, (uint8_t)STM32H7_LL_BUS_AHB3_GRP1,
      STM32H7_SDMMC1_IDMA_MASTER_ID, SDMMC1_IRQn
    },
    {
      SDMMC2, LL_AHB2_GRP1_PERIPH_SDMMC2, (uint8_t)STM32H7_LL_BUS_AHB2_GRP1,
      STM32H7_SDMMC2_IDMA_MASTER_ID, SDMMC2_IRQn
    }
  };
  const struct stm32h7_rcc_config *rcc_cfg;
  const struct stm32h7_gpio_config *pin_cfg;
  stm32h7_pin_spec cmd_spec = 0u;
  uint32_t dummy_wide = 0u;
  uint32_t idx;

  memset(out, 0, sizeof(*out));
  if (cfg == NULL || cfg->instance == NULL ||
      cfg->instance_number < 1u || cfg->instance_number > 2u)
    {
      return false;
    }

  idx = cfg->instance_number - 1u;
  if (cfg->instance != k_sdmmc_hw[idx].instance ||
      cfg->idma_master_id != k_sdmmc_hw[idx].idma_master_id)
    {
      return false;
    }
  out->irqn = k_sdmmc_hw[idx].irqn;

  rcc_cfg = stm32h7_find_rcc_config(dev);
  if (rcc_cfg == NULL ||
      rcc_cfg->hal_periph_clk != RCC_PERIPHCLK_SDMMC ||
      (uint32_t)rcc_cfg->bus_group != (uint32_t)k_sdmmc_hw[idx].bus_group ||
      rcc_cfg->ll_bus_periph != k_sdmmc_hw[idx].ll_bus_periph ||
      cfg->irq_priority < STM32H7_IRQ_MIN_PRIORITY ||
      cfg->irq_priority > STM32H7_IRQ_MAX_PRIORITY ||
      cfg->media_policy > (uint8_t)OS_SDMMC_MEDIA_EMMC_ONLY)
    {
      return false;
    }
  out->rcc_bus_group  = k_sdmmc_hw[idx].bus_group;
  out->rcc_bus_periph = k_sdmmc_hw[idx].ll_bus_periph;

  if (fam_cfg->dma.tx_mode != OS_TRANSPORT_POLL)
    {
      if (stm32h7_count_resources(dev, OS_RESOURCE_IRQ) != 1u ||
          !stm32h7_probe_check_irq(dev, 0u, out->irqn))
        {
          return false;
        }
    }
  else if (stm32h7_count_resources(dev, OS_RESOURCE_IRQ) != 0u)
    {
      return false;
    }

  if (!map_bus_wide((os_sdmmc_bus_width)cfg->bus_width, &dummy_wide) ||
      (cfg->media_policy == (uint8_t)OS_SDMMC_MEDIA_SD_ONLY &&
       cfg->bus_width == (uint8_t)OS_SDMMC_BUS_WIDTH_8B))
    {
      return false;
    }

  pin_cfg = stm32h7_find_gpio_config(dev);
  if (!sdmmc_cmd_pin_spec(pin_cfg, cfg->bus_width, &cmd_spec) ||
      !extract_pin_port_line(cmd_spec, &out->cmd))
    {
      return false;
    }

  if (cfg->cd_pin != STM32H7_PIN_SPEC_NONE)
    {
      if (!extract_pin_port_line(cfg->cd_pin, &out->cd) ||
          !sdmmc_pin_in_config(pin_cfg, cfg->cd_pin) ||
          (cfg->removable && !stm32h7_pin_exti(cfg->cd_pin)))
        {
          return false;
        }
    }
  if (cfg->wp_pin != STM32H7_PIN_SPEC_NONE)
    {
      if (!extract_pin_port_line(cfg->wp_pin, &out->wp) ||
          !sdmmc_pin_in_config(pin_cfg, cfg->wp_pin))
        {
          return false;
        }
    }
  out->has_cd = (cfg->cd_pin != STM32H7_PIN_SPEC_NONE);
  out->has_wp = (cfg->wp_pin != STM32H7_PIN_SPEC_NONE);

  return true;
}

static os_result sdmmc_validate_probe_clocks(const os_device_desc *dev,
                                             uint32_t max_hz)
{
  uint32_t kernel_hz = read_sdmmc_kernel_hz(dev);
  uint32_t probe_div = 0u;
  uint32_t probe_hz = 0u;

  if (kernel_hz == 0u)
    {
      return SDMMC_HW_RES(OS_CONFIG_CONFLICT);
    }

  OS_TRY(compute_clkdiv(kernel_hz, STM32H7_SDMMC_IDENT_MAX_HZ,
                        &probe_div, &probe_hz));
  if (probe_hz > STM32H7_SDMMC_IDENT_MAX_HZ)
    {
      return SDMMC_HW_RES(OS_CONFIG_CONFLICT);
    }

  return compute_clkdiv(kernel_hz, max_hz, &probe_div, &probe_hz);
}

#ifdef CONFIG_SCHED_LPWORK
static os_result sdmmc_probe_attach_cd_irq(
    stm32h7_sdmmc_port *port,
    const struct stm32h7_sdmmc_driver_config *cfg,
    bool *out_has_cd_irq)
{
  irqstate_t flags;
  os_result res;

  if (!port->has_cd || !cfg->removable)
    {
      return OS_RESULT_OK;
    }

  OS_TRY(sdmmc_read_signal(port->cd_pin, cfg->cd_active_low,
                           &port->cd_last_present));

  port->cd_exti_listener.on_exti = stm32h7_sdmmc_cd_exti_isr;
  res = stm32h7_gpio_exti_attach(port->cd_pin.port,
                                 port->cd_pin.line,
                                 STM32H7_EXTI_BOTH,
                                 cfg->irq_priority,
                                 &port->cd_exti_listener);
  if (res.code != OS_OK)
    {
      return res;
    }

  flags = spin_lock_irqsave(&port->lock);
  port->cd_state = SDMMC_CD_ATTACHED;
  spin_unlock_irqrestore(&port->lock, flags);
  *out_has_cd_irq = true;
  return OS_RESULT_OK;
}

static void sdmmc_probe_arm_cd_ready(stm32h7_sdmmc_port *port)
{
  bool cur_present = false;
  bool queue_cd = false;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  if (port->cd_state != SDMMC_CD_ATTACHED)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }
  port->cd_state = SDMMC_CD_READY;
  spin_unlock_irqrestore(&port->lock, flags);

  /* Catch any CD edge that arrived while os_sdmmc_slot_init() ran */
  if (sdmmc_read_signal(port->cd_pin, port->cd_active_low,
                        &cur_present).code == OS_OK)
    {
      flags = spin_lock_irqsave(&port->lock);
      queue_cd = (port->dev != NULL &&
                  port->cd_state == SDMMC_CD_READY &&
                  cur_present != port->cd_last_present);
      spin_unlock_irqrestore(&port->lock, flags);
    }

  /* Queue debounce work OUTSIDE port->lock */
  if (queue_cd)
    {
      sdmmc_schedule_cd_debounce(port);
    }
}
#endif /* CONFIG_SCHED_LPWORK */

static os_result stm32h7_sdmmc_probe(
    const os_device_desc *dev,
    const struct stm32h7_sdmmc_driver_config *cfg)
{
  const os_block_family_config_t *fam_cfg;
  sdmmc_validated_hw vhw;
  stm32h7_sdmmc_port *port;
  os_sdmmc_slot_caps caps;
  os_result res;

  if (dev == NULL || dev->family != OS_FAMILY_BLOCK)
    {
      return SDMMC_HW_RES(OS_INVALID_ARGUMENT);
    }

  _Static_assert(OS_TRANSPORT_POLL == 0u && OS_TRANSPORT_IRQ == 1u &&
                 OS_TRANSPORT_DMA == 2u,
                 "OS_TRANSPORT_* enum values must remain contiguous 0..2");
  fam_cfg = (const os_block_family_config_t *)(uintptr_t)dev->family_config;
  if (fam_cfg == NULL ||
      fam_cfg->dma.tx_mode != fam_cfg->dma.rx_mode ||
      fam_cfg->dma.tx_mode > OS_TRANSPORT_DMA ||
      !validate_hw_config(dev, cfg, fam_cfg, &vhw))
    {
      return SDMMC_HW_RES(OS_CONFIG_CONFLICT);
    }

#ifndef CONFIG_OS_DMA
  if (fam_cfg->dma.tx_mode == OS_TRANSPORT_DMA)
    {
      return SDMMC_HW_RES(OS_UNSUPPORTED);
    }
#else
  if (fam_cfg->dma.tx_mode == OS_TRANSPORT_DMA &&
      (fam_cfg->dma.tx_master_id != cfg->idma_master_id ||
       fam_cfg->dma.rx_master_id != cfg->idma_master_id))
    {
      return SDMMC_HW_RES(OS_CONFIG_CONFLICT);
    }
#endif

  OS_TRY(sdmmc_validate_probe_clocks(dev, fam_cfg->max_hz));

  if (dev->drv_priv == 0u)
    {
      return SDMMC_HW_RES(OS_UNAVAILABLE);
    }

  port = (stm32h7_sdmmc_port *)dev->drv_priv;
  if (port->dev != NULL ||
      sdmmc_has_active_peer_instance(dev, cfg->instance_number))
    {
      return SDMMC_HW_RES(OS_CONFIG_CONFLICT);
    }

  if (!stm32h7_sdmmc_quiesce_hw_sync(cfg->instance,
                                     vhw.rcc_bus_group,
                                     vhw.rcc_bus_periph,
                                     false,
                                     0u))
    {
      return SDMMC_HW_RES(OS_IO_ERROR);
    }
  (void)SDMMC_PowerState_OFF(cfg->instance);

  sdmmc_port_clear_fields(port);
  if (nxsem_init(&port->busy_sem, 0, 0) != 0)
    {
      return SDMMC_HW_RES(OS_NO_MEMORY);
    }
  (void)nxsem_set_protocol(&port->busy_sem, SEM_PRIO_NONE);
  sdmmc_flag_set(port, SDMMC_PF_BUSY_SEM_INIT, true);

  port->dev                 = dev;
  port->hw_cfg              = cfg;
  port->sdmmcx              = cfg->instance;
  port->hc.ops              = &g_stm32h7_sdmmc_ops;
  port->irq_listener.on_irq = stm32h7_sdmmc_irq_handler;
  port->attached_irqn       = vhw.irqn;
  port->rcc_bus_group       = vhw.rcc_bus_group;
  port->rcc_bus_periph      = vhw.rcc_bus_periph;
  port->transport_mode      = fam_cfg->dma.tx_mode;
  port->cmd_pin             = vhw.cmd;
  port->cd_pin              = vhw.cd;
  port->wp_pin              = vhw.wp;
  port->cd_state            = vhw.has_cd ? SDMMC_CD_POLL : SDMMC_CD_NONE;
  port->has_cd              = vhw.has_cd;
  port->has_wp              = vhw.has_wp;
  port->cd_active_low       = cfg->cd_active_low;

  if (port->transport_mode != OS_TRANSPORT_POLL)
    {
      res = os_device_irq_attach(dev, 0u, &port->irq_listener);
      if (res.code != OS_OK)
        {
          goto err_deinit;
        }
      sdmmc_flag_set(port, SDMMC_PF_IRQ_ATTACHED, true);
    }

  memset(&caps, 0, sizeof(caps));
  caps.max_bus_width          = (os_sdmmc_bus_width)cfg->bus_width;
  caps.media_policy           = (os_sdmmc_media_policy)cfg->media_policy;
  caps.max_data_bytes         = STM32H7_SDMMC_MAX_DATA_BYTES;
  caps.removable              = cfg->removable;
  caps.has_card_detect        = vhw.has_cd;
  caps.has_write_protect      = vhw.has_wp;

#ifdef CONFIG_SCHED_LPWORK
  res = sdmmc_probe_attach_cd_irq(port, cfg, &caps.has_card_detect_irq);
  if (res.code != OS_OK)
    {
      goto err_deinit;
    }
#endif

  res = os_sdmmc_slot_init(&port->slot, dev, &port->hc, &caps);
  if (res.code != OS_OK)
    {
      goto err_deinit;
    }

#ifdef CONFIG_SCHED_LPWORK
  sdmmc_probe_arm_cd_ready(port);
#endif

  return OS_RESULT_OK;

err_deinit:
  stm32h7_sdmmc_deinit_hw(&port->hc);
  return res;
}

static uintptr_t stm32h7_sdmmc_exclusive_mmio(
    const struct stm32h7_sdmmc_driver_config *cfg)
{
  return (uintptr_t)cfg->instance;
}

OS_DRIVER_WITH_PRIV_EX(stm32h7_sdmmc_driver,
                       struct stm32h7_sdmmc_driver_config,
                       stm32h7_sdmmc_priv_storage,
                       stm32h7_sdmmc_probe,
                       0u,
                       1u,
                       stm32h7_sdmmc_exclusive_mmio);
