/* Early polling USARTv3 debug output & emergency panic console handoff */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/init.h>
#include <nuttx/irq.h>
#include <nuttx/sched.h>
#include <arch/chip/stm32h7_gpio.h>
#include <arch/chip/stm32h7_rcc.h>
#include <arch/chip/stm32h7_uart_early.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stdint.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_lpuart.h>
#include <stm32h7xx_ll_usart.h>

enum early_uart_state
{
  EARLY_UART_OFF = 0,
  EARLY_UART_ACTIVE,
  EARLY_UART_HANDED_OFF
};

static volatile enum early_uart_state g_early_state;
static USART_TypeDef *g_console_regs;
static uint32_t g_poll_limit;
static uint8_t g_active_bus_group;
static uint32_t g_active_bus_periph;

static bool g_stage0_held;
static USART_TypeDef *g_stage0_regs;
static uint8_t g_stage0_bus_group;
static uint32_t g_stage0_bus_periph;
static uint32_t g_stage0_tx_port_index;
static uint32_t g_stage0_tx_pin_mask;
static uint32_t g_stage0_tx_mode;
static uint32_t g_stage0_tx_alternate;

__attribute__((weak)) const stm32h7_early_uart_config_t
g_stm32h7_early_uart_config =
{
  .enabled = false
};

static bool emergency_poll_allowed(enum early_uart_state st)
{
  return st != EARLY_UART_OFF;
}

static void retire_stage0_resources(bool gate_unclaimed_clock)
{
  uint32_t primask;
  bool was_held;
  USART_TypeDef *stage0_regs;
  uint8_t bus_group;
  uint32_t bus_periph;
  uint32_t tx_port_index;
  uint32_t tx_pin_mask;
  uint32_t i;

  primask = __get_PRIMASK();
  __disable_irq();
  was_held      = g_stage0_held;
  g_stage0_held = false;
  stage0_regs   = g_stage0_regs;
  bus_group     = g_stage0_bus_group;
  bus_periph    = g_stage0_bus_periph;
  tx_port_index = g_stage0_tx_port_index;
  tx_pin_mask   = g_stage0_tx_pin_mask;

  if (g_early_state == EARLY_UART_ACTIVE &&
      stage0_regs != NULL &&
      g_console_regs == stage0_regs)
    {
      g_early_state       = EARLY_UART_OFF;
      g_active_bus_group  = 0u;
      g_active_bus_periph = 0u;
    }
  __set_PRIMASK(primask);

  if (was_held && stage0_regs != NULL)
    {
      for (i = 0u;
           i < g_poll_limit && !LL_USART_IsActiveFlag_TC(stage0_regs);
           i++)
        {
        }

      LL_USART_Disable(stage0_regs);
    }

  if (was_held)
    {
      stm32h7_gpio_release_early_pin(tx_port_index, tx_pin_mask);
      if (gate_unclaimed_clock)
        {
          stm32h7_rcc_release_early_clock(bus_group, bus_periph);
        }
    }
}

void stm32h7_early_uart_init(const stm32h7_early_uart_config_t *cfg)
{
  stm32h7_pin_spec tx_spec;
  USART_TypeDef *regs;
  bool is_lpuart;
  uint32_t lpuart_prescaler = LL_LPUART_PRESCALER_DIV1;
  uint32_t ker_hz;
  uint32_t div;

  if (g_early_state != EARLY_UART_OFF || cfg == NULL || !cfg->enabled ||
      cfg->register_base == 0u || cfg->baudrate == 0u ||
      cfg->tx_port_index >= 11u || cfg->tx_pin_mask == 0u)
    {
      return;
    }

  if (!stm32h7_rcc_claim_early_clock((uint8_t)cfg->bus_group,
                                     cfg->ll_bus_periph))
    {
      return;
    }

  ker_hz = stm32h7_periph_clock_hz(cfg->hal_periph_clk);
  if (ker_hz == 0u)
    {
      stm32h7_rcc_release_early_clock((uint8_t)cfg->bus_group,
                                      cfg->ll_bus_periph);
      return;
    }

  regs = (USART_TypeDef *)cfg->register_base;
  is_lpuart = IS_LPUART_INSTANCE(regs);
  if (is_lpuart)
    {
      static const struct
      {
        uint32_t ll_presc;
        uint16_t div_factor;
      } k_lp_presc[] =
      {
        { LL_LPUART_PRESCALER_DIV1,   1u   },
        { LL_LPUART_PRESCALER_DIV2,   2u   },
        { LL_LPUART_PRESCALER_DIV4,   4u   },
        { LL_LPUART_PRESCALER_DIV6,   6u   },
        { LL_LPUART_PRESCALER_DIV8,   8u   },
        { LL_LPUART_PRESCALER_DIV10,  10u  },
        { LL_LPUART_PRESCALER_DIV12,  12u  },
        { LL_LPUART_PRESCALER_DIV16,  16u  },
        { LL_LPUART_PRESCALER_DIV32,  32u  },
        { LL_LPUART_PRESCALER_DIV64,  64u  },
        { LL_LPUART_PRESCALER_DIV128, 128u },
        { LL_LPUART_PRESCALER_DIV256, 256u }
      };
      bool found = false;
      uint32_t idx;

      for (idx = 0u;
           idx < (uint32_t)(sizeof(k_lp_presc) / sizeof(k_lp_presc[0]));
           idx++)
        {
          uint32_t ker_pres = ker_hz / k_lp_presc[idx].div_factor;
          uint64_t brr;

          if ((uint64_t)ker_pres < UINT64_C(3) * cfg->baudrate ||
              (uint64_t)ker_pres > UINT64_C(4096) * cfg->baudrate)
            {
              continue;
            }

          brr = (UINT64_C(256) * ker_pres + (uint64_t)(cfg->baudrate / 2u)) /
                cfg->baudrate;
          if (brr >= UINT64_C(0x300) && brr <= UINT64_C(0xFFFFF))
            {
              lpuart_prescaler = k_lp_presc[idx].ll_presc;
              found = true;
              break;
            }
        }

      if (!found)
        {
          stm32h7_rcc_release_early_clock((uint8_t)cfg->bus_group,
                                          cfg->ll_bus_periph);
          return;
        }
    }
  else
    {
      div = __LL_USART_DIV_SAMPLING16(ker_hz, LL_USART_PRESCALER_DIV1,
                                      cfg->baudrate);
      if (div < 16u || div > 65535u)
        {
          stm32h7_rcc_release_early_clock((uint8_t)cfg->bus_group,
                                          cfg->ll_bus_periph);
          return;
        }
    }

  /* H6: Register early console TX pin through GPIO Provider */
  {
    uint32_t tx_line = cfg->tx_pin_id & 0x0Fu;
    stm32h7_pin_mode_t pin_mode;

    if (cfg->tx_mode == GPIO_MODE_AF_PP)
      {
        pin_mode = STM32H7_PIN_MODE_AF_PP;
      }
    else if (cfg->tx_mode == GPIO_MODE_AF_OD)
      {
        pin_mode = STM32H7_PIN_MODE_AF_OD;
      }
    else
      {
        stm32h7_rcc_release_early_clock((uint8_t)cfg->bus_group,
                                        cfg->ll_bus_periph);
        return;
      }

    if (stm32h7_gpio_port_by_index(cfg->tx_port_index) == NULL ||
        (UINT32_C(1) << tx_line) != cfg->tx_pin_mask ||
        cfg->tx_alternate > 15u ||
        cfg->tx_pull > GPIO_PULLDOWN ||
        cfg->tx_speed > GPIO_SPEED_FREQ_VERY_HIGH)
      {
        stm32h7_rcc_release_early_clock((uint8_t)cfg->bus_group,
                                        cfg->ll_bus_periph);
        return;
      }

    tx_spec = STM32H7_PIN_SPEC(
        cfg->tx_port_index,
        tx_line,
        pin_mode,
        cfg->tx_pull,
        cfg->tx_speed,
        cfg->tx_alternate,
        false,
        cfg->tx_analog_switch);
  }

  if (stm32h7_gpio_claim_early_pin(tx_spec).code != OS_OK)
    {
      stm32h7_rcc_release_early_clock((uint8_t)cfg->bus_group,
                                      cfg->ll_bus_periph);
      return;
    }

  g_poll_limit           = (stm32h7_variant_core_clock_hz() /
                            cfg->baudrate + 1u) * 24u;
  g_console_regs         = (USART_TypeDef *)cfg->register_base;
  g_active_bus_group     = (uint8_t)cfg->bus_group;
  g_active_bus_periph    = cfg->ll_bus_periph;

  g_stage0_regs          = g_console_regs;
  g_stage0_bus_group     = (uint8_t)cfg->bus_group;
  g_stage0_bus_periph    = cfg->ll_bus_periph;
  g_stage0_tx_port_index = cfg->tx_port_index;
  g_stage0_tx_pin_mask   = cfg->tx_pin_mask;
  g_stage0_tx_mode       = cfg->tx_mode;
  g_stage0_tx_alternate  = cfg->tx_alternate;
  g_stage0_held          = true;

  if (is_lpuart)
    {
      LL_LPUART_ConfigCharacter(g_console_regs, LL_LPUART_DATAWIDTH_8B,
                                LL_LPUART_PARITY_NONE, LL_LPUART_STOPBITS_1);
      LL_LPUART_SetPrescaler(g_console_regs, lpuart_prescaler);
      LL_LPUART_SetBaudRate(g_console_regs, ker_hz, lpuart_prescaler,
                            cfg->baudrate);
      LL_LPUART_SetTransferDirection(g_console_regs, LL_LPUART_DIRECTION_TX);
      LL_LPUART_Enable(g_console_regs);
    }
  else
    {
      LL_USART_ConfigCharacter(g_console_regs, LL_USART_DATAWIDTH_8B,
                               LL_USART_PARITY_NONE, LL_USART_STOPBITS_1);
      LL_USART_SetBaudRate(g_console_regs, ker_hz, LL_USART_PRESCALER_DIV1,
                           LL_USART_OVERSAMPLING_16, cfg->baudrate);
      LL_USART_SetTransferDirection(g_console_regs, LL_USART_DIRECTION_TX);
      LL_USART_Enable(g_console_regs);
    }
  g_early_state = EARLY_UART_ACTIVE;
}

void arm_lowputc(char ch)
{
  uint32_t i;

  if (g_console_regs == NULL)
    {
      return;
    }

  for (i = 0u; i < g_poll_limit; i++)
    {
      enum early_uart_state st = g_early_state;
      if (!emergency_poll_allowed(st))
        {
          return;
        }

      if (LL_USART_IsActiveFlag_TXE_TXFNF(g_console_regs))
        {
          uint32_t primask = __get_PRIMASK();
          __disable_irq();
          st = g_early_state;
          if (!emergency_poll_allowed(st))
            {
              __set_PRIMASK(primask);
              return;
            }

          if (st == EARLY_UART_HANDED_OFF &&
              (!LL_USART_IsEnabled(g_console_regs) ||
               (LL_USART_GetTransferDirection(g_console_regs) &
                LL_USART_DIRECTION_TX) == 0u))
            {
              __set_PRIMASK(primask);
              return;
            }

          if (LL_USART_IsActiveFlag_TXE_TXFNF(g_console_regs))
            {
              LL_USART_TransmitData8(g_console_regs, (uint8_t)ch);
              __set_PRIMASK(primask);
              return;
            }

          __set_PRIMASK(primask);
        }
    }
}

void up_putc(int ch)
{
  arm_lowputc((char)ch);
}

void arm_serialinit(void)
{
}

static void release_internal(uintptr_t reg_base, bool gate_unclaimed_clock)
{
  uint32_t primask;

  if (reg_base == 0u)
    {
      return;
    }

  if (g_stage0_held && g_stage0_regs != NULL &&
      reg_base == (uintptr_t)g_stage0_regs)
    {
      retire_stage0_resources(gate_unclaimed_clock);
      return;
    }

  if (g_console_regs == NULL || reg_base != (uintptr_t)g_console_regs)
    {
      return;
    }

  primask = __get_PRIMASK();
  __disable_irq();
  g_early_state       = EARLY_UART_OFF;
  g_active_bus_group  = 0u;
  g_active_bus_periph = 0u;
  __set_PRIMASK(primask);
}

void stm32h7_early_uart_release(uintptr_t reg_base)
{
  release_internal(reg_base, true);
}

void stm32h7_early_uart_retire_unclaimed(void)
{
  if (g_stage0_held || g_early_state == EARLY_UART_ACTIVE)
    {
      retire_stage0_resources(true);
    }
}

void stm32h7_early_uart_release_pin(uint32_t port_index,
                                    uint32_t pin_mask,
                                    uint32_t new_mode,
                                    uint32_t new_alternate)
{
  if (g_stage0_held &&
      g_stage0_regs != NULL &&
      port_index == g_stage0_tx_port_index &&
      (pin_mask & g_stage0_tx_pin_mask) != 0u &&
      (new_mode != g_stage0_tx_mode ||
       new_alternate != g_stage0_tx_alternate))
    {
      retire_stage0_resources(true);
    }
}

void stm32h7_early_uart_notify_driver_active(uintptr_t reg_base,
                                             uint32_t baudrate,
                                             uint8_t bus_group,
                                             uint32_t ll_bus_periph,
                                             bool is_chosen_console,
                                             bool active)
{
  uint32_t primask;

  if (active && is_chosen_console && reg_base != 0u)
    {
      primask = __get_PRIMASK();
      __disable_irq();
      g_console_regs      = (USART_TypeDef *)reg_base;
      g_active_bus_group  = bus_group;
      g_active_bus_periph = ll_bus_periph;
      if (baudrate > 0u)
        {
          g_poll_limit = (stm32h7_variant_core_clock_hz() / baudrate + 1u) *
                         24u;
        }
      else if (g_poll_limit == 0u)
        {
          g_poll_limit = (stm32h7_variant_core_clock_hz() / 115200u + 1u) *
                         24u;
        }
      g_early_state = EARLY_UART_HANDED_OFF;
      __set_PRIMASK(primask);
      return;
    }

  if (g_console_regs == NULL || reg_base != (uintptr_t)g_console_regs)
    {
      return;
    }

  primask = __get_PRIMASK();
  __disable_irq();
  if (active)
    {
      g_active_bus_group  = bus_group;
      g_active_bus_periph = ll_bus_periph;
      g_early_state       = EARLY_UART_HANDED_OFF;
    }
  else if (g_stage0_held && g_stage0_regs != NULL)
    {
      g_console_regs      = g_stage0_regs;
      g_active_bus_group  = g_stage0_bus_group;
      g_active_bus_periph = g_stage0_bus_periph;
      g_early_state       = EARLY_UART_ACTIVE;
    }
  else
    {
      g_active_bus_group  = 0u;
      g_active_bus_periph = 0u;
      g_early_state       = EARLY_UART_OFF;
    }
  __set_PRIMASK(primask);
}

bool stm32h7_early_uart_uses_bus_clock(uint8_t bus_group,
                                       uint32_t ll_bus_periph)
{
  return g_stage0_held &&
         g_stage0_regs != NULL &&
         bus_group == g_stage0_bus_group &&
         (ll_bus_periph & g_stage0_bus_periph) != 0u;
}

void stm32h7_early_uart_release_bus_clock(uint8_t bus_group,
                                          uint32_t ll_bus_periph)
{
  /* Retire ONLY Stage-0 early console outside g_rcc_lock; never clobber an
   * active EARLY_UART_HANDED_OFF driver whose detach is guarded strictly
   * inside g_rcc_lock right before gating off disable_mask.
   */
  if (g_stage0_held &&
      g_stage0_regs != NULL &&
      bus_group == g_stage0_bus_group &&
      (ll_bus_periph & g_stage0_bus_periph) != 0u)
    {
      retire_stage0_resources(false);
    }
}

bool stm32h7_early_uart_detach_bus_clock_locked(uint8_t bus_group,
                                                uint32_t ll_bus_periph,
                                                uint32_t *out_tx_port_index,
                                                uint32_t *out_tx_pin_mask)
{
  bool release_pin = false;

  if (out_tx_port_index != NULL)
    {
      *out_tx_port_index = 0u;
    }

  if (out_tx_pin_mask != NULL)
    {
      *out_tx_pin_mask = 0u;
    }

  if (g_stage0_held &&
      g_stage0_regs != NULL &&
      bus_group == g_stage0_bus_group &&
      (ll_bus_periph & g_stage0_bus_periph) != 0u)
    {
      g_stage0_held = false;
      if (g_early_state == EARLY_UART_ACTIVE &&
          g_console_regs == g_stage0_regs)
        {
          g_early_state       = EARLY_UART_OFF;
          g_active_bus_group  = 0u;
          g_active_bus_periph = 0u;
        }
      LL_USART_Disable(g_stage0_regs);
      if (out_tx_port_index != NULL)
        {
          *out_tx_port_index = g_stage0_tx_port_index;
        }
      if (out_tx_pin_mask != NULL)
        {
          *out_tx_pin_mask = g_stage0_tx_pin_mask;
        }
      release_pin = true;
    }

  if (g_console_regs != NULL &&
      bus_group == g_active_bus_group &&
      (ll_bus_periph & g_active_bus_periph) != 0u)
    {
      g_early_state       = EARLY_UART_OFF;
      g_active_bus_group  = 0u;
      g_active_bus_periph = 0u;
    }

  return release_pin;
}
