/* Early polling USARTv3 debug output & emergency panic console handoff */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_gpio.h>
#include <arch/chip/stm32h7_rcc.h>
#include <arch/chip/stm32h7_uart_early.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stdint.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_lpuart.h>
#include <stm32h7xx_ll_usart.h>

#include "stm32h7_uart_baud.h"

/* Lock shared stm32h7_uart_solve_baud() prescaler codes (0..11) to ST LL */
_Static_assert(LL_USART_PRESCALER_DIV1 == 0u,
               "LL_USART_PRESCALER_DIV1 mismatch");
_Static_assert(LL_USART_PRESCALER_DIV256 == 11u,
               "LL_USART_PRESCALER_DIV256 mismatch");
_Static_assert(LL_LPUART_PRESCALER_DIV1 == 0u,
               "LL_LPUART_PRESCALER_DIV1 mismatch");
_Static_assert(LL_LPUART_PRESCALER_DIV256 == 11u,
               "LL_LPUART_PRESCALER_DIV256 mismatch");

#define EARLY_UART_DEFAULT_BAUDRATE 115200u
#define EARLY_UART_POLL_BITS_MARGIN 24u

typedef enum early_stage0_state
{
  EARLY_S0_NONE     = 0u,
  EARLY_S0_ACTIVE   = 1u,
  EARLY_S0_RETIRING = 2u,
  EARLY_S0_HANDOFF  = 3u
} early_stage0_state;

typedef struct early_uart_ctx
{
  USART_TypeDef     *console_regs;
  USART_TypeDef     *stage0_regs;
  stm32h7_pin_spec   stage0_tx_pin;
  uint8_t            stage0_bus_group;
  uint32_t           stage0_bus_periph;
  uint32_t           console_poll_limit;
  uint32_t           stage0_poll_limit;
  uint8_t            console_bus_group;
  uint32_t           console_bus_periph;
  early_stage0_state stage0_state;
  bool               driver_active;
} early_uart_ctx;

static early_uart_ctx g_early_uart;

__attribute__((weak)) const stm32h7_early_uart_config_t
g_stm32h7_early_uart_config =
{
  .enabled = false
};

static uint32_t calc_poll_limit(uint32_t baudrate)
{
  uint32_t core_hz = stm32h7_variant_core_clock_hz();
  uint32_t safe_baud = (baudrate > 0u) ? baudrate : EARLY_UART_DEFAULT_BAUDRATE;
  uint64_t limit = ((uint64_t)(core_hz / safe_baud) + 1u) *
                   EARLY_UART_POLL_BITS_MARGIN;

  return (limit > UINT32_MAX) ? UINT32_MAX : (uint32_t)limit;
}

static uint32_t early_pin_hal_mode(stm32h7_pin_spec spec)
{
  return (stm32h7_pin_mode(spec) == (uint8_t)STM32H7_PIN_MODE_AF_OD) ?
         GPIO_MODE_AF_OD : GPIO_MODE_AF_PP;
}

static bool early_tx_pin_valid(stm32h7_pin_spec tx_pin)
{
  uint8_t port;
  uint8_t mode;

  if (!stm32h7_pin_spec_valid(tx_pin))
    {
      return false;
    }

  port = stm32h7_pin_port(tx_pin);
  mode = stm32h7_pin_mode(tx_pin);
  return port < STM32H7_GPIO_PORT_COUNT &&
         stm32h7_gpio_port_by_index(port) != NULL &&
         (mode == (uint8_t)STM32H7_PIN_MODE_AF_PP ||
          mode == (uint8_t)STM32H7_PIN_MODE_AF_OD);
}

static void early_program_hw(USART_TypeDef *regs,
                             bool is_lpuart,
                             uint32_t ker_hz,
                             uint32_t presc_code,
                             uint32_t baudrate)
{
  if (is_lpuart)
    {
      LL_LPUART_ConfigCharacter(regs, LL_LPUART_DATAWIDTH_8B,
                                LL_LPUART_PARITY_NONE, LL_LPUART_STOPBITS_1);
      LL_LPUART_SetPrescaler(regs, presc_code);
      LL_LPUART_SetBaudRate(regs, ker_hz, presc_code, baudrate);
      LL_LPUART_SetTransferDirection(regs, LL_LPUART_DIRECTION_TX);
      LL_LPUART_Enable(regs);
    }
  else
    {
      LL_USART_ConfigCharacter(regs, LL_USART_DATAWIDTH_8B,
                               LL_USART_PARITY_NONE, LL_USART_STOPBITS_1);
      LL_USART_SetPrescaler(regs, presc_code);
      LL_USART_SetBaudRate(regs, ker_hz, presc_code,
                           LL_USART_OVERSAMPLING_16, baudrate);
      LL_USART_SetTransferDirection(regs, LL_USART_DIRECTION_TX);
      LL_USART_Enable(regs);
    }
}

static bool emergency_poll_allowed_locked(USART_TypeDef *regs)
{
  if (regs == NULL)
    {
      return false;
    }

  if (g_early_uart.driver_active)
    {
      return LL_USART_IsEnabled(regs) != 0u &&
             (LL_USART_GetTransferDirection(regs) &
              LL_USART_DIRECTION_TX) != 0u;
    }

  return g_early_uart.stage0_state == EARLY_S0_ACTIVE &&
         regs == g_early_uart.stage0_regs;
}

static void console_restore_or_clear_locked(void)
{
  if (g_early_uart.stage0_state == EARLY_S0_ACTIVE &&
      g_early_uart.stage0_regs != NULL)
    {
      g_early_uart.console_regs       = g_early_uart.stage0_regs;
      g_early_uart.console_bus_group  = g_early_uart.stage0_bus_group;
      g_early_uart.console_bus_periph = g_early_uart.stage0_bus_periph;
      g_early_uart.console_poll_limit = g_early_uart.stage0_poll_limit;
    }
  else
    {
      g_early_uart.console_regs       = NULL;
      g_early_uart.console_bus_group  = 0u;
      g_early_uart.console_bus_periph = 0u;
    }

  g_early_uart.driver_active = false;
}

static void retire_stage0_resources(bool gate_unclaimed_clock)
{
  uint32_t primask;
  USART_TypeDef *stage0_regs;
  stm32h7_pin_spec tx_pin;
  uint8_t bus_group;
  uint32_t bus_periph;
  uint32_t poll_limit;
  uint32_t i;

  primask = __get_PRIMASK();
  __disable_irq();
  if (g_early_uart.stage0_state != EARLY_S0_ACTIVE ||
      g_early_uart.stage0_regs == NULL)
    {
      __set_PRIMASK(primask);
      return;
    }

  g_early_uart.stage0_state = EARLY_S0_RETIRING;
  stage0_regs = g_early_uart.stage0_regs;
  tx_pin      = g_early_uart.stage0_tx_pin;
  bus_group   = g_early_uart.stage0_bus_group;
  bus_periph  = g_early_uart.stage0_bus_periph;
  poll_limit  = g_early_uart.stage0_poll_limit;

  if (!g_early_uart.driver_active &&
      g_early_uart.console_regs == stage0_regs)
    {
      g_early_uart.console_regs       = NULL;
      g_early_uart.console_bus_group  = 0u;
      g_early_uart.console_bus_periph = 0u;
    }
  __set_PRIMASK(primask);

  for (i = 0u; i < poll_limit; i++)
    {
      bool stop;

      primask = __get_PRIMASK();
      __disable_irq();
      stop = (g_early_uart.stage0_state != EARLY_S0_RETIRING) ||
             (LL_USART_IsActiveFlag_TC(stage0_regs) != 0u);
      __set_PRIMASK(primask);
      if (stop)
        {
          break;
        }
    }

  primask = __get_PRIMASK();
  __disable_irq();
  if (g_early_uart.stage0_state == EARLY_S0_RETIRING)
    {
      LL_USART_Disable(stage0_regs);
      g_early_uart.stage0_state = EARLY_S0_NONE;
    }
  else if (g_early_uart.stage0_state == EARLY_S0_HANDOFF)
    {
      g_early_uart.stage0_state = EARLY_S0_NONE;
    }
  __set_PRIMASK(primask);

  /* Sole winner of ACTIVE -> RETIRING always releases early TX pin and, when
   * gate_unclaimed_clock is true, unconditionally releases the single
   * g_rcc_early_mask bit (even after RETIRING -> HANDOFF, preventing a leak).
   */
  stm32h7_gpio_release_early_pin(
      stm32h7_pin_port(tx_pin),
      UINT32_C(1) << stm32h7_pin_line(tx_pin));
  if (gate_unclaimed_clock)
    {
      stm32h7_rcc_release_early_clock(bus_group, bus_periph);
    }
}

void stm32h7_early_uart_init(const stm32h7_early_uart_config_t *cfg)
{
  USART_TypeDef *regs;
  uint32_t presc_code = 0u;
  uint32_t poll_limit;
  uint32_t primask;
  uint32_t ker_hz;
  bool is_lpuart;
  bool busy;

  if (cfg == NULL || !cfg->enabled ||
      cfg->register_base == 0u || cfg->baudrate == 0u ||
      !early_tx_pin_valid(cfg->tx_pin))
    {
      return;
    }

  primask = __get_PRIMASK();
  __disable_irq();
  busy = (g_early_uart.stage0_state != EARLY_S0_NONE) ||
         g_early_uart.driver_active ||
         (g_early_uart.console_regs != NULL);
  __set_PRIMASK(primask);
  if (busy)
    {
      return;
    }

  if (!stm32h7_rcc_claim_early_clock((uint8_t)cfg->bus_group,
                                     cfg->ll_bus_periph))
    {
      return;
    }

  ker_hz = stm32h7_periph_clock_hz(cfg->hal_periph_clk);
  regs = (USART_TypeDef *)cfg->register_base;
  is_lpuart = IS_LPUART_INSTANCE(regs);
  if (ker_hz == 0u ||
      !stm32h7_uart_solve_baud(ker_hz, cfg->baudrate, is_lpuart, 0u,
                               &presc_code, NULL))
    {
      goto fail_clock;
    }

  if (stm32h7_gpio_claim_early_pin(cfg->tx_pin).code != OS_OK)
    {
      goto fail_clock;
    }

  poll_limit = calc_poll_limit(cfg->baudrate);
  early_program_hw(regs, is_lpuart, ker_hz, presc_code, cfg->baudrate);

  primask = __get_PRIMASK();
  __disable_irq();
  g_early_uart.console_regs       = regs;
  g_early_uart.stage0_regs        = regs;
  g_early_uart.stage0_tx_pin      = cfg->tx_pin;
  g_early_uart.stage0_bus_group   = (uint8_t)cfg->bus_group;
  g_early_uart.stage0_bus_periph  = cfg->ll_bus_periph;
  g_early_uart.console_poll_limit = poll_limit;
  g_early_uart.stage0_poll_limit  = poll_limit;
  g_early_uart.console_bus_group  = (uint8_t)cfg->bus_group;
  g_early_uart.console_bus_periph = cfg->ll_bus_periph;
  g_early_uart.driver_active      = false;
  g_early_uart.stage0_state       = EARLY_S0_ACTIVE;
  __set_PRIMASK(primask);
  return;

fail_clock:
  stm32h7_rcc_release_early_clock((uint8_t)cfg->bus_group, cfg->ll_bus_periph);
}

void arm_lowputc(char ch)
{
  uint32_t i;

  for (i = 0u; ; i++)
    {
      uint32_t primask = __get_PRIMASK();
      USART_TypeDef *regs;
      uint32_t limit;

      __disable_irq();
      regs  = g_early_uart.console_regs;
      limit = g_early_uart.console_poll_limit;
      if (i >= limit || !emergency_poll_allowed_locked(regs))
        {
          __set_PRIMASK(primask);
          return;
        }

      if (LL_USART_IsActiveFlag_TXE_TXFNF(regs) != 0u)
        {
          LL_USART_TransmitData8(regs, (uint8_t)ch);
          __set_PRIMASK(primask);
          return;
        }

      __set_PRIMASK(primask);
    }
}

void up_putc(int ch)
{
  arm_lowputc((char)ch);
}

void arm_serialinit(void)
{
}

void stm32h7_early_uart_release(uintptr_t reg_base)
{
  uint32_t primask;

  if (reg_base == 0u)
    {
      return;
    }

  primask = __get_PRIMASK();
  __disable_irq();
  if (g_early_uart.stage0_regs != NULL &&
      reg_base == (uintptr_t)g_early_uart.stage0_regs)
    {
      if (g_early_uart.stage0_state == EARLY_S0_ACTIVE)
        {
          __set_PRIMASK(primask);
          retire_stage0_resources(true);
          return;
        }

      if (g_early_uart.stage0_state == EARLY_S0_RETIRING)
        {
          g_early_uart.stage0_state = EARLY_S0_HANDOFF;
          if (g_early_uart.console_regs == g_early_uart.stage0_regs)
            {
              g_early_uart.console_regs       = NULL;
              g_early_uart.driver_active      = false;
              g_early_uart.console_bus_group  = 0u;
              g_early_uart.console_bus_periph = 0u;
            }
          __set_PRIMASK(primask);
          return;
        }
    }

  if (g_early_uart.console_regs != NULL &&
      reg_base == (uintptr_t)g_early_uart.console_regs)
    {
      console_restore_or_clear_locked();
    }
  __set_PRIMASK(primask);
}

void stm32h7_early_uart_retire_unclaimed(void)
{
  retire_stage0_resources(true);
}

void stm32h7_early_uart_release_pin(uint32_t port_index,
                                    uint32_t pin_mask,
                                    uint32_t new_mode,
                                    uint32_t new_alternate)
{
  uint32_t primask;
  bool conflict;

  primask = __get_PRIMASK();
  __disable_irq();
  conflict = (g_early_uart.stage0_state == EARLY_S0_ACTIVE) &&
             (g_early_uart.stage0_regs != NULL) &&
             (port_index == stm32h7_pin_port(g_early_uart.stage0_tx_pin)) &&
             ((pin_mask &
               (UINT32_C(1) << stm32h7_pin_line(g_early_uart.stage0_tx_pin))) != 0u) &&
             (new_mode != early_pin_hal_mode(g_early_uart.stage0_tx_pin) ||
              new_alternate != stm32h7_pin_af(g_early_uart.stage0_tx_pin));
  __set_PRIMASK(primask);

  if (conflict)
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
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  if (active && reg_base != 0u &&
      g_early_uart.stage0_regs == (USART_TypeDef *)reg_base &&
      g_early_uart.stage0_state == EARLY_S0_RETIRING)
    {
      g_early_uart.stage0_state = EARLY_S0_HANDOFF;
    }

  if (active && is_chosen_console && reg_base != 0u)
    {
      g_early_uart.console_regs       = (USART_TypeDef *)reg_base;
      g_early_uart.console_bus_group  = bus_group;
      g_early_uart.console_bus_periph = ll_bus_periph;
      if (baudrate > 0u || g_early_uart.console_poll_limit == 0u)
        {
          g_early_uart.console_poll_limit = calc_poll_limit(baudrate);
        }
      g_early_uart.driver_active = true;
      __set_PRIMASK(primask);
      return;
    }

  if (g_early_uart.console_regs == NULL ||
      reg_base != (uintptr_t)g_early_uart.console_regs)
    {
      __set_PRIMASK(primask);
      return;
    }

  if (active)
    {
      g_early_uart.console_bus_group  = bus_group;
      g_early_uart.console_bus_periph = ll_bus_periph;
      if (baudrate > 0u)
        {
          g_early_uart.console_poll_limit = calc_poll_limit(baudrate);
        }
      g_early_uart.driver_active = true;
    }
  else
    {
      console_restore_or_clear_locked();
    }
  __set_PRIMASK(primask);
}

bool stm32h7_early_uart_uses_bus_clock(uint8_t bus_group,
                                       uint32_t ll_bus_periph)
{
  uint32_t primask = __get_PRIMASK();
  bool used;

  __disable_irq();
  used = (g_early_uart.stage0_state == EARLY_S0_ACTIVE) &&
         (g_early_uart.stage0_regs != NULL) &&
         (bus_group == g_early_uart.stage0_bus_group) &&
         ((ll_bus_periph & g_early_uart.stage0_bus_periph) != 0u);
  __set_PRIMASK(primask);
  return used;
}

void stm32h7_early_uart_release_bus_clock(uint8_t bus_group,
                                          uint32_t ll_bus_periph)
{
  /* Retire ONLY Stage-0 early console outside g_rcc_lock; never clobber an
   * active handed-off driver whose detach runs strictly under g_rcc_lock
   * immediately before gating off disable_mask.
   */
  if (stm32h7_early_uart_uses_bus_clock(bus_group, ll_bus_periph))
    {
      retire_stage0_resources(false);
    }
}

bool stm32h7_early_uart_detach_bus_clock_locked(uint8_t bus_group,
                                                uint32_t ll_bus_periph,
                                                uint32_t *out_tx_port_index,
                                                uint32_t *out_tx_pin_mask)
{
  uint32_t primask;
  bool release_pin = false;

  if (out_tx_port_index != NULL)
    {
      *out_tx_port_index = 0u;
    }

  if (out_tx_pin_mask != NULL)
    {
      *out_tx_pin_mask = 0u;
    }

  primask = __get_PRIMASK();
  __disable_irq();
  if (g_early_uart.stage0_regs != NULL &&
      bus_group == g_early_uart.stage0_bus_group &&
      (ll_bus_periph & g_early_uart.stage0_bus_periph) != 0u)
    {
      if (g_early_uart.stage0_state == EARLY_S0_ACTIVE)
        {
          g_early_uart.stage0_state = EARLY_S0_NONE;
          if (!g_early_uart.driver_active &&
              g_early_uart.console_regs == g_early_uart.stage0_regs)
            {
              g_early_uart.console_regs       = NULL;
              g_early_uart.console_bus_group  = 0u;
              g_early_uart.console_bus_periph = 0u;
            }
          LL_USART_Disable(g_early_uart.stage0_regs);
          if (out_tx_port_index != NULL)
            {
              *out_tx_port_index = stm32h7_pin_port(g_early_uart.stage0_tx_pin);
            }
          if (out_tx_pin_mask != NULL)
            {
              *out_tx_pin_mask =
                  UINT32_C(1) << stm32h7_pin_line(g_early_uart.stage0_tx_pin);
            }
          release_pin = true;
        }
      else if (g_early_uart.stage0_state == EARLY_S0_RETIRING)
        {
          g_early_uart.stage0_state = EARLY_S0_NONE;
          LL_USART_Disable(g_early_uart.stage0_regs);
        }
      else if (g_early_uart.stage0_state == EARLY_S0_HANDOFF)
        {
          g_early_uart.stage0_state = EARLY_S0_NONE;
        }
    }

  if (g_early_uart.console_regs != NULL &&
      bus_group == g_early_uart.console_bus_group &&
      (ll_bus_periph & g_early_uart.console_bus_periph) != 0u)
    {
      g_early_uart.console_regs       = NULL;
      g_early_uart.driver_active      = false;
      g_early_uart.console_bus_group  = 0u;
      g_early_uart.console_bus_periph = 0u;
    }
  __set_PRIMASK(primask);

  return release_pin;
}
