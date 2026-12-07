/* Chip-wide shared STM32H7 HAL-First GPIO & Pinmux provider */
#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/provider.h>
#include <arch/chip/irq.h>
#include <arch/chip/stm32h7_gpio.h>
#ifdef CONFIG_OS_UART
#  include <arch/chip/stm32h7_uart_early.h>
#endif
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stdint.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_bus.h>
#include <stm32h7xx_ll_exti.h>
#include <stm32h7xx_ll_gpio.h>
#include <stm32h7xx_ll_system.h>

/* Lock C <-> C# Stm32H7PinSpec.cs & HAL GPIO mode/pull/speed numeric parity */
_Static_assert(sizeof(stm32h7_pin_spec) == 4u, "stm32h7_pin_spec must be 4 bytes");
_Static_assert(GPIO_NOPULL == 0UL, "GPIO_NOPULL mismatch");
_Static_assert(GPIO_PULLUP == 1UL, "GPIO_PULLUP mismatch");
_Static_assert(GPIO_PULLDOWN == 2UL, "GPIO_PULLDOWN mismatch");
_Static_assert(GPIO_SPEED_FREQ_LOW == 0UL, "GPIO_SPEED_FREQ_LOW mismatch");
_Static_assert(GPIO_SPEED_FREQ_VERY_HIGH == 3UL, "GPIO_SPEED_FREQ_VERY_HIGH mismatch");

static const uint32_t k_hal_gpio_modes[6] =
{
  [STM32H7_PIN_MODE_INPUT]     = GPIO_MODE_INPUT,
  [STM32H7_PIN_MODE_OUTPUT_PP] = GPIO_MODE_OUTPUT_PP,
  [STM32H7_PIN_MODE_OUTPUT_OD] = GPIO_MODE_OUTPUT_OD,
  [STM32H7_PIN_MODE_AF_PP]     = GPIO_MODE_AF_PP,
  [STM32H7_PIN_MODE_AF_OD]     = GPIO_MODE_AF_OD,
  [STM32H7_PIN_MODE_ANALOG]    = GPIO_MODE_ANALOG
};

#define GPIO_RESULT(c)          ((os_result){ (c), OS_DOMAIN_GPIO, 0u, 0u })
#define STM32H7_MAX_GPIO_PORTS  11u
#define STM32H7_EXTI_LINE_COUNT 16u
#define STM32H7_EXTI_VEC_COUNT  7u

typedef struct stm32h7_exti_slot
{
  stm32h7_exti_listener *listener;
  uint8_t                port_index;
  uint8_t                irq_priority;
  bool                   attached;
} stm32h7_exti_slot;

struct stm32h7_gpio_state
{
  spinlock_t        lock;
  uint16_t          device_claimed_mask[STM32H7_MAX_GPIO_PORTS];
  uint16_t          early_console_mask[STM32H7_MAX_GPIO_PORTS];
  stm32h7_exti_slot exti_slots[STM32H7_EXTI_LINE_COUNT];
  uint8_t           exti_vec_refcount[STM32H7_EXTI_VEC_COUNT];
};

static struct stm32h7_gpio_state g_gpio_state =
{
  .lock = SP_UNLOCKED
};

typedef struct stm32h7_gpio_port_desc
{
  GPIO_TypeDef *port;
  uint32_t ahb4_periph;
} stm32h7_gpio_port_desc;

typedef struct stm32h7_exti_vec_desc
{
  IRQn_Type irqn;
  uint8_t   line_lo;
  uint8_t   line_hi;
} stm32h7_exti_vec_desc;

static const stm32h7_gpio_port_desc k_gpio_ports[STM32H7_MAX_GPIO_PORTS] =
{
  { GPIOA, LL_AHB4_GRP1_PERIPH_GPIOA },
  { GPIOB, LL_AHB4_GRP1_PERIPH_GPIOB },
  { GPIOC, LL_AHB4_GRP1_PERIPH_GPIOC },
  { GPIOD, LL_AHB4_GRP1_PERIPH_GPIOD },
  { GPIOE, LL_AHB4_GRP1_PERIPH_GPIOE },
  { GPIOF, LL_AHB4_GRP1_PERIPH_GPIOF },
  { GPIOG, LL_AHB4_GRP1_PERIPH_GPIOG },
  { GPIOH, LL_AHB4_GRP1_PERIPH_GPIOH },
#if defined(GPIOI) && defined(LL_AHB4_GRP1_PERIPH_GPIOI)
  { GPIOI, LL_AHB4_GRP1_PERIPH_GPIOI },
#else
  { NULL, 0u },
#endif
  { GPIOJ, LL_AHB4_GRP1_PERIPH_GPIOJ },
  { GPIOK, LL_AHB4_GRP1_PERIPH_GPIOK }
};

static const uint32_t k_syscfg_exti_ports[STM32H7_MAX_GPIO_PORTS] =
{
  LL_SYSCFG_EXTI_PORTA,
  LL_SYSCFG_EXTI_PORTB,
  LL_SYSCFG_EXTI_PORTC,
  LL_SYSCFG_EXTI_PORTD,
  LL_SYSCFG_EXTI_PORTE,
  LL_SYSCFG_EXTI_PORTF,
  LL_SYSCFG_EXTI_PORTG,
  LL_SYSCFG_EXTI_PORTH,
#ifdef LL_SYSCFG_EXTI_PORTI
  LL_SYSCFG_EXTI_PORTI,
#else
  0u,
#endif
  LL_SYSCFG_EXTI_PORTJ,
  LL_SYSCFG_EXTI_PORTK
};

static const uint32_t k_syscfg_exti_lines[STM32H7_EXTI_LINE_COUNT] =
{
  LL_SYSCFG_EXTI_LINE0,  LL_SYSCFG_EXTI_LINE1,
  LL_SYSCFG_EXTI_LINE2,  LL_SYSCFG_EXTI_LINE3,
  LL_SYSCFG_EXTI_LINE4,  LL_SYSCFG_EXTI_LINE5,
  LL_SYSCFG_EXTI_LINE6,  LL_SYSCFG_EXTI_LINE7,
  LL_SYSCFG_EXTI_LINE8,  LL_SYSCFG_EXTI_LINE9,
  LL_SYSCFG_EXTI_LINE10, LL_SYSCFG_EXTI_LINE11,
  LL_SYSCFG_EXTI_LINE12, LL_SYSCFG_EXTI_LINE13,
  LL_SYSCFG_EXTI_LINE14, LL_SYSCFG_EXTI_LINE15
};

static const uint32_t k_ll_exti_lines[STM32H7_EXTI_LINE_COUNT] =
{
  LL_EXTI_LINE_0,  LL_EXTI_LINE_1,  LL_EXTI_LINE_2,  LL_EXTI_LINE_3,
  LL_EXTI_LINE_4,  LL_EXTI_LINE_5,  LL_EXTI_LINE_6,  LL_EXTI_LINE_7,
  LL_EXTI_LINE_8,  LL_EXTI_LINE_9,  LL_EXTI_LINE_10, LL_EXTI_LINE_11,
  LL_EXTI_LINE_12, LL_EXTI_LINE_13, LL_EXTI_LINE_14, LL_EXTI_LINE_15
};

static const stm32h7_exti_vec_desc k_exti_vecs[STM32H7_EXTI_VEC_COUNT] =
{
  { EXTI0_IRQn,     0u,  0u },
  { EXTI1_IRQn,     1u,  1u },
  { EXTI2_IRQn,     2u,  2u },
  { EXTI3_IRQn,     3u,  3u },
  { EXTI4_IRQn,     4u,  4u },
  { EXTI9_5_IRQn,   5u,  9u },
  { EXTI15_10_IRQn, 10u, 15u }
};

GPIO_TypeDef *stm32h7_gpio_port_by_index(uint32_t port_index)
{
  if (port_index >= STM32H7_MAX_GPIO_PORTS)
    {
      return NULL;
    }

  return k_gpio_ports[port_index].port;
}

bool stm32h7_pin_spec_valid(stm32h7_pin_spec spec)
{
  uint8_t port;
  uint8_t line;
  uint8_t mode;
  uint8_t pull;
  uint8_t speed;
  uint8_t af;

  if ((spec & STM32H7_PIN_SPEC_RESERVED_MASK) != 0u)
    {
      return false;
    }

  port  = stm32h7_pin_port(spec);
  line  = stm32h7_pin_line(spec);
  mode  = stm32h7_pin_mode(spec);
  pull  = stm32h7_pin_pull(spec);
  speed = stm32h7_pin_speed(spec);
  af    = stm32h7_pin_af(spec);

  if (port >= STM32H7_MAX_GPIO_PORTS ||
      line >= 16u ||
      mode > (uint8_t)STM32H7_PIN_MODE_ANALOG ||
      pull > GPIO_PULLDOWN ||
      speed > GPIO_SPEED_FREQ_VERY_HIGH ||
      af > 15u)
    {
      return false;
    }

  return k_gpio_ports[port].port != NULL &&
         k_gpio_ports[port].ahb4_periph != 0u;
}

static void apply_hal_pin(stm32h7_pin_spec spec)
{
  GPIO_InitTypeDef init = { 0 };
  uint8_t port_index = stm32h7_pin_port(spec);
  uint8_t line = stm32h7_pin_line(spec);
  uint8_t mode = stm32h7_pin_mode(spec);
  bool analog_switch = stm32h7_pin_analog_switch(spec);
  GPIO_TypeDef *port = k_gpio_ports[port_index].port;
  uint32_t ahb4_periph = k_gpio_ports[port_index].ahb4_periph;
  uint32_t pin_mask = UINT32_C(1) << line;

  (void)stm32h7_ll_bus_clock_control(STM32H7_LL_BUS_AHB4_GRP1, ahb4_periph,
                                     true, false);

  /* Configure SYSCFG PMCR analog switch on dual-pad PA0/PA1/PC2/PC3 pins:
   * *_CLOSE connects the *_C analog pad to the GPIO cell; *_OPEN isolates it.
   */
  if (port_index == 0u && (line == 0u || line == 1u))
    {
      if (line == 0u)
        {
          stm32h7_syscfg_config_analog_switch(
              SYSCFG_SWITCH_PA0,
              analog_switch ? SYSCFG_SWITCH_PA0_CLOSE :
                              SYSCFG_SWITCH_PA0_OPEN);
        }
      else
        {
          stm32h7_syscfg_config_analog_switch(
              SYSCFG_SWITCH_PA1,
              analog_switch ? SYSCFG_SWITCH_PA1_CLOSE :
                              SYSCFG_SWITCH_PA1_OPEN);
        }
    }
  else if (port_index == 2u && (line == 2u || line == 3u))
    {
      if (line == 2u)
        {
          stm32h7_syscfg_config_analog_switch(
              SYSCFG_SWITCH_PC2,
              analog_switch ? SYSCFG_SWITCH_PC2_CLOSE :
                              SYSCFG_SWITCH_PC2_OPEN);
        }
      else
        {
          stm32h7_syscfg_config_analog_switch(
              SYSCFG_SWITCH_PC3,
              analog_switch ? SYSCFG_SWITCH_PC3_CLOSE :
                              SYSCFG_SWITCH_PC3_OPEN);
        }
    }

  if (mode == (uint8_t)STM32H7_PIN_MODE_OUTPUT_PP ||
      mode == (uint8_t)STM32H7_PIN_MODE_OUTPUT_OD)
    {
      /* Pre-drive output latch into BSRR strictly from initial_high
       * before switching MODER so active-low resets/CS never glitch at boot.
       */
      HAL_GPIO_WritePin(port, (uint16_t)pin_mask,
                        stm32h7_pin_initial_high(spec) ?
                        GPIO_PIN_SET : GPIO_PIN_RESET);
    }

  init.Pin       = pin_mask;
  init.Mode      = k_hal_gpio_modes[mode];
  init.Pull      = stm32h7_pin_pull(spec);
  init.Speed     = stm32h7_pin_speed(spec);
  init.Alternate = stm32h7_pin_af(spec);
  HAL_GPIO_Init(port, &init);
}

os_result stm32h7_gpio_claim_early_pin(stm32h7_pin_spec spec)
{
  irqstate_t flags;
  uint8_t port_index;
  uint16_t bit;

  if (!stm32h7_pin_spec_valid(spec))
    {
      return GPIO_RESULT(OS_INVALID_ARGUMENT);
    }

  port_index = stm32h7_pin_port(spec);
  bit = (uint16_t)(1u << stm32h7_pin_line(spec));
  flags = spin_lock_irqsave(&g_gpio_state.lock);
  if ((g_gpio_state.device_claimed_mask[port_index] & bit) != 0u)
    {
      spin_unlock_irqrestore(&g_gpio_state.lock, flags);
      return GPIO_RESULT(OS_CONFIG_CONFLICT);
    }

  g_gpio_state.early_console_mask[port_index] |= bit;
  apply_hal_pin(spec);
  spin_unlock_irqrestore(&g_gpio_state.lock, flags);
  return OS_RESULT_OK;
}

void stm32h7_gpio_release_early_pin(uint32_t port_index, uint32_t pin_mask)
{
  GPIO_TypeDef *port;
  uint16_t bit;
  irqstate_t flags;

  if (port_index >= STM32H7_MAX_GPIO_PORTS || pin_mask == 0u ||
      pin_mask > GPIO_PIN_15)
    {
      return;
    }

  port = k_gpio_ports[port_index].port;
  bit = (uint16_t)pin_mask;
  flags = spin_lock_irqsave(&g_gpio_state.lock);
  if ((g_gpio_state.early_console_mask[port_index] & bit) != 0u)
    {
      g_gpio_state.early_console_mask[port_index] &= (uint16_t)~bit;
      if ((g_gpio_state.device_claimed_mask[port_index] & bit) == 0u &&
          port != NULL)
        {
          HAL_GPIO_DeInit(port, pin_mask);
        }
    }

  spin_unlock_irqrestore(&g_gpio_state.lock, flags);
}

void stm32h7_gpio_write_pin(stm32h7_pin_spec spec, bool high)
{
  if (stm32h7_pin_spec_valid(spec))
    {
      HAL_GPIO_WritePin(k_gpio_ports[stm32h7_pin_port(spec)].port,
                        (uint16_t)(1u << stm32h7_pin_line(spec)),
                        high ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
}

os_result stm32h7_gpio_write_claimed_pin(uint32_t port_index,
                                         uint32_t line,
                                         bool high)
{
  GPIO_TypeDef *port;
  uint16_t bit;
  irqstate_t flags;
  bool claimed;

  if (port_index >= STM32H7_MAX_GPIO_PORTS || line > 15u)
    {
      return GPIO_RESULT(OS_INVALID_ARGUMENT);
    }

  port = k_gpio_ports[port_index].port;
  if (port == NULL)
    {
      return GPIO_RESULT(OS_INVALID_ARGUMENT);
    }

  bit = (uint16_t)(1u << line);
  flags = spin_lock_irqsave(&g_gpio_state.lock);
  claimed = ((g_gpio_state.device_claimed_mask[port_index] |
              g_gpio_state.early_console_mask[port_index]) & bit) != 0u;
  spin_unlock_irqrestore(&g_gpio_state.lock, flags);

  if (!claimed)
    {
      return GPIO_RESULT(OS_CONFIG_CONFLICT);
    }

  HAL_GPIO_WritePin(port, bit, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
  return OS_RESULT_OK;
}

os_result stm32h7_gpio_read_claimed_pin(uint32_t port_index,
                                        uint32_t line,
                                        bool *out_high)
{
  GPIO_TypeDef *port;
  uint16_t bit;
  irqstate_t flags;
  bool claimed;

  if (out_high == NULL || port_index >= STM32H7_MAX_GPIO_PORTS || line > 15u)
    {
      return GPIO_RESULT(OS_INVALID_ARGUMENT);
    }

  port = k_gpio_ports[port_index].port;
  if (port == NULL)
    {
      return GPIO_RESULT(OS_INVALID_ARGUMENT);
    }

  bit = (uint16_t)(1u << line);
  flags = spin_lock_irqsave(&g_gpio_state.lock);
  claimed = ((g_gpio_state.device_claimed_mask[port_index] |
              g_gpio_state.early_console_mask[port_index]) & bit) != 0u;
  spin_unlock_irqrestore(&g_gpio_state.lock, flags);

  if (!claimed)
    {
      return GPIO_RESULT(OS_CONFIG_CONFLICT);
    }

  *out_high = (HAL_GPIO_ReadPin(port, bit) == GPIO_PIN_SET);
  return OS_RESULT_OK;
}

os_result stm32h7_gpio_toggle_claimed_pin(uint32_t port_index,
                                          uint32_t line)
{
  GPIO_TypeDef *port;
  uint16_t bit;
  irqstate_t flags;

  if (port_index >= STM32H7_MAX_GPIO_PORTS || line > 15u)
    {
      return GPIO_RESULT(OS_INVALID_ARGUMENT);
    }

  port = k_gpio_ports[port_index].port;
  if (port == NULL)
    {
      return GPIO_RESULT(OS_INVALID_ARGUMENT);
    }

  bit = (uint16_t)(1u << line);
  flags = spin_lock_irqsave(&g_gpio_state.lock);
  if ((g_gpio_state.device_claimed_mask[port_index] & bit) == 0u)
    {
      spin_unlock_irqrestore(&g_gpio_state.lock, flags);
      return GPIO_RESULT(OS_CONFIG_CONFLICT);
    }

  HAL_GPIO_TogglePin(port, bit);
  spin_unlock_irqrestore(&g_gpio_state.lock, flags);
  return OS_RESULT_OK;
}

os_result stm32h7_gpio_set_claimed_pin_open_drain(uint32_t port_index,
                                                  uint32_t line,
                                                  bool open_drain)
{
  GPIO_TypeDef *port;
  uint16_t bit;
  irqstate_t flags;

  if (port_index >= STM32H7_MAX_GPIO_PORTS || line > 15u)
    {
      return GPIO_RESULT(OS_INVALID_ARGUMENT);
    }

  port = k_gpio_ports[port_index].port;
  if (port == NULL)
    {
      return GPIO_RESULT(OS_INVALID_ARGUMENT);
    }

  bit = (uint16_t)(1u << line);
  flags = spin_lock_irqsave(&g_gpio_state.lock);
  if ((g_gpio_state.device_claimed_mask[port_index] & bit) == 0u)
    {
      spin_unlock_irqrestore(&g_gpio_state.lock, flags);
      return GPIO_RESULT(OS_CONFIG_CONFLICT);
    }

  LL_GPIO_SetPinOutputType(port, (uint32_t)bit,
                           open_drain ? LL_GPIO_OUTPUT_OPENDRAIN :
                                        LL_GPIO_OUTPUT_PUSHPULL);
  spin_unlock_irqrestore(&g_gpio_state.lock, flags);
  return OS_RESULT_OK;
}

os_result stm32h7_gpio_reconfigure_claimed_pin(stm32h7_pin_spec spec)
{
  uint8_t port_index;
  uint16_t bit;
  irqstate_t flags;

  if (!stm32h7_pin_spec_valid(spec))
    {
      return GPIO_RESULT(OS_INVALID_ARGUMENT);
    }

  port_index = stm32h7_pin_port(spec);
  bit = (uint16_t)(1u << stm32h7_pin_line(spec));
  flags = spin_lock_irqsave(&g_gpio_state.lock);
  if ((g_gpio_state.device_claimed_mask[port_index] & bit) == 0u)
    {
      spin_unlock_irqrestore(&g_gpio_state.lock, flags);
      return GPIO_RESULT(OS_CONFIG_CONFLICT);
    }

  apply_hal_pin(spec);
  spin_unlock_irqrestore(&g_gpio_state.lock, flags);
  return OS_RESULT_OK;
}

static uint32_t exti_line_to_vec_idx(uint32_t line)
{
  if (line <= 4u)
    {
      return line;
    }

  if (line <= 9u)
    {
      return 5u;
    }

  return 6u;
}

static int stm32h7_exti_isr(int nuttx_irq, void *context, void *arg)
{
  uint32_t vec_idx = (uint32_t)(uintptr_t)arg;
  const stm32h7_exti_vec_desc *vec;
  uint32_t line;

  (void)nuttx_irq;
  (void)context;

  if (vec_idx >= STM32H7_EXTI_VEC_COUNT)
    {
      return 0;
    }

  vec = &k_exti_vecs[vec_idx];
  for (line = (uint32_t)vec->line_lo; line <= (uint32_t)vec->line_hi; line++)
    {
      uint32_t ll_mask = k_ll_exti_lines[line];
      stm32h7_exti_listener *listener = NULL;
      irqstate_t flags;

      if (LL_EXTI_IsEnabledIT_0_31(ll_mask) == 0u ||
          LL_EXTI_IsActiveFlag_0_31(ll_mask) == 0u)
        {
          continue;
        }

      LL_EXTI_ClearFlag_0_31(ll_mask);

      flags = spin_lock_irqsave(&g_gpio_state.lock);
      if (g_gpio_state.exti_slots[line].attached)
        {
          listener = g_gpio_state.exti_slots[line].listener;
        }
      spin_unlock_irqrestore(&g_gpio_state.lock, flags);

      if (listener != NULL && listener->on_exti != NULL)
        {
          listener->on_exti(listener, line);
        }
    }

  /* ARM AN321 §4.2: ensure posted EXTI->PR1 clear completes before IRQ exit. */
  __DSB();
  return 0;
}

static void exti_detach_locked(uint32_t port_index, uint32_t line)
{
  uint32_t ll_mask;
  uint32_t vec_idx;
  const stm32h7_exti_vec_desc *vec;

  if (port_index >= STM32H7_MAX_GPIO_PORTS || line >= STM32H7_EXTI_LINE_COUNT)
    {
      return;
    }

  if (!g_gpio_state.exti_slots[line].attached ||
      g_gpio_state.exti_slots[line].port_index != (uint8_t)port_index)
    {
      return;
    }

  ll_mask = k_ll_exti_lines[line];
  LL_EXTI_DisableIT_0_31(ll_mask);
  LL_EXTI_DisableRisingTrig_0_31(ll_mask);
  LL_EXTI_DisableFallingTrig_0_31(ll_mask);
  LL_EXTI_ClearFlag_0_31(ll_mask);

  g_gpio_state.exti_slots[line].listener     = NULL;
  g_gpio_state.exti_slots[line].port_index   = 0u;
  g_gpio_state.exti_slots[line].irq_priority = 0u;
  g_gpio_state.exti_slots[line].attached     = false;

  vec_idx = exti_line_to_vec_idx(line);
  vec = &k_exti_vecs[vec_idx];
  if (g_gpio_state.exti_vec_refcount[vec_idx] > 0u)
    {
      g_gpio_state.exti_vec_refcount[vec_idx]--;
      if (g_gpio_state.exti_vec_refcount[vec_idx] == 0u)
        {
          HAL_NVIC_DisableIRQ(vec->irqn);
          HAL_NVIC_ClearPendingIRQ(vec->irqn);
          (void)irq_detach(ARMV7M_IRQ_NUMBER((uint32_t)vec->irqn));
        }
      else
        {
          uint8_t min_prio = 15u;
          uint32_t l;

          for (l = (uint32_t)vec->line_lo; l <= (uint32_t)vec->line_hi; l++)
            {
              if (g_gpio_state.exti_slots[l].attached &&
                  g_gpio_state.exti_slots[l].irq_priority < min_prio)
                {
                  min_prio = g_gpio_state.exti_slots[l].irq_priority;
                }
            }
          HAL_NVIC_SetPriority(vec->irqn, min_prio, 0u);
        }
    }
}

os_result stm32h7_gpio_exti_attach(uint32_t port_index,
                                   uint32_t line,
                                   stm32h7_exti_edge edge,
                                   uint8_t irq_priority,
                                   stm32h7_exti_listener *listener)
{
  uint32_t edge_bits = (uint32_t)edge;
  uint32_t ll_mask;
  uint32_t vec_idx;
  const stm32h7_exti_vec_desc *vec;
  uint16_t bit;
  irqstate_t flags;

  if (port_index >= STM32H7_MAX_GPIO_PORTS ||
      k_gpio_ports[port_index].port == NULL ||
      line >= STM32H7_EXTI_LINE_COUNT ||
      listener == NULL ||
      listener->on_exti == NULL ||
      edge_bits < (uint32_t)STM32H7_EXTI_RISING ||
      edge_bits > (uint32_t)STM32H7_EXTI_BOTH ||
      irq_priority < 8u || irq_priority > 15u)
    {
      return GPIO_RESULT(OS_INVALID_ARGUMENT);
    }

  bit = (uint16_t)(1u << line);
  ll_mask = k_ll_exti_lines[line];
  vec_idx = exti_line_to_vec_idx(line);
  vec = &k_exti_vecs[vec_idx];

  flags = spin_lock_irqsave(&g_gpio_state.lock);
  if ((g_gpio_state.device_claimed_mask[port_index] & bit) == 0u)
    {
      spin_unlock_irqrestore(&g_gpio_state.lock, flags);
      return GPIO_RESULT(OS_CONFIG_CONFLICT);
    }

  if (g_gpio_state.exti_slots[line].attached)
    {
      spin_unlock_irqrestore(&g_gpio_state.lock, flags);
      return GPIO_RESULT(OS_BUSY);
    }

  if (!stm32h7_ll_bus_clock_control(STM32H7_LL_BUS_APB4_GRP1,
                                    LL_APB4_GRP1_PERIPH_SYSCFG,
                                    true, false))
    {
      spin_unlock_irqrestore(&g_gpio_state.lock, flags);
      return GPIO_RESULT(OS_IO_ERROR);
    }

  LL_EXTI_DisableIT_0_31(ll_mask);
  LL_SYSCFG_SetEXTISource(k_syscfg_exti_ports[port_index],
                          k_syscfg_exti_lines[line]);

  if ((edge_bits & (uint32_t)STM32H7_EXTI_RISING) != 0u)
    {
      LL_EXTI_EnableRisingTrig_0_31(ll_mask);
    }
  else
    {
      LL_EXTI_DisableRisingTrig_0_31(ll_mask);
    }

  if ((edge_bits & (uint32_t)STM32H7_EXTI_FALLING) != 0u)
    {
      LL_EXTI_EnableFallingTrig_0_31(ll_mask);
    }
  else
    {
      LL_EXTI_DisableFallingTrig_0_31(ll_mask);
    }

  LL_EXTI_ClearFlag_0_31(ll_mask);

  if (g_gpio_state.exti_vec_refcount[vec_idx] == 0u)
    {
      HAL_NVIC_SetPriority(vec->irqn, irq_priority, 0u);
      if (irq_attach(ARMV7M_IRQ_NUMBER((uint32_t)vec->irqn),
                     stm32h7_exti_isr,
                     (void *)(uintptr_t)vec_idx) < 0)
        {
          LL_EXTI_DisableRisingTrig_0_31(ll_mask);
          LL_EXTI_DisableFallingTrig_0_31(ll_mask);
          LL_EXTI_ClearFlag_0_31(ll_mask);
          spin_unlock_irqrestore(&g_gpio_state.lock, flags);
          return GPIO_RESULT(OS_IO_ERROR);
        }

      HAL_NVIC_ClearPendingIRQ(vec->irqn);
      HAL_NVIC_EnableIRQ(vec->irqn);
    }
  else
    {
      uint8_t min_prio = irq_priority;
      uint32_t l;

      for (l = (uint32_t)vec->line_lo; l <= (uint32_t)vec->line_hi; l++)
        {
          if (g_gpio_state.exti_slots[l].attached &&
              g_gpio_state.exti_slots[l].irq_priority < min_prio)
            {
              min_prio = g_gpio_state.exti_slots[l].irq_priority;
            }
        }
      HAL_NVIC_SetPriority(vec->irqn, min_prio, 0u);
    }

  g_gpio_state.exti_slots[line].listener     = listener;
  g_gpio_state.exti_slots[line].port_index   = (uint8_t)port_index;
  g_gpio_state.exti_slots[line].irq_priority = irq_priority;
  g_gpio_state.exti_slots[line].attached     = true;
  g_gpio_state.exti_vec_refcount[vec_idx]++;

  LL_EXTI_ClearFlag_0_31(ll_mask);
  LL_EXTI_EnableIT_0_31(ll_mask);
  spin_unlock_irqrestore(&g_gpio_state.lock, flags);
  return OS_RESULT_OK;
}

void stm32h7_gpio_exti_detach(uint32_t port_index, uint32_t line)
{
  irqstate_t flags;

  if (port_index >= STM32H7_MAX_GPIO_PORTS || line >= STM32H7_EXTI_LINE_COUNT)
    {
      return;
    }

  flags = spin_lock_irqsave(&g_gpio_state.lock);
  exti_detach_locked(port_index, line);
  spin_unlock_irqrestore(&g_gpio_state.lock, flags);
}

static os_result gpio_apply(const struct stm32h7_gpio_config *hw)
{
  bool reclaim_early = false;
  uint32_t rec_port = 0u;
  uint32_t rec_mask = 0u;
  uint32_t rec_mode = 0u;
  uint32_t rec_af = 0u;
  uint16_t batch_mask[STM32H7_MAX_GPIO_PORTS] = { 0 };
  irqstate_t flags;
  uint32_t i;

  if (hw == NULL || hw->pins == NULL || hw->pin_count == 0u)
    {
      return GPIO_RESULT(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&g_gpio_state.lock);
  for (i = 0u; i < hw->pin_count; i++)
    {
      stm32h7_pin_spec spec = hw->pins[i];
      uint8_t port_index;
      uint16_t bit;

      if (!stm32h7_pin_spec_valid(spec))
        {
          spin_unlock_irqrestore(&g_gpio_state.lock, flags);
          return GPIO_RESULT(OS_INVALID_ARGUMENT);
        }

      port_index = stm32h7_pin_port(spec);
      bit = (uint16_t)(1u << stm32h7_pin_line(spec));
      if (((g_gpio_state.device_claimed_mask[port_index] |
            batch_mask[port_index]) & bit) != 0u)
        {
          spin_unlock_irqrestore(&g_gpio_state.lock, flags);
          return GPIO_RESULT(OS_CONFIG_CONFLICT);
        }

      batch_mask[port_index] |= bit;
    }

  for (i = 0u; i < hw->pin_count; i++)
    {
      stm32h7_pin_spec spec = hw->pins[i];
      uint8_t port_index = stm32h7_pin_port(spec);
      uint16_t bit = (uint16_t)(1u << stm32h7_pin_line(spec));

      if ((g_gpio_state.early_console_mask[port_index] & bit) != 0u)
        {
          reclaim_early = true;
          rec_port = port_index;
          rec_mask = (uint32_t)bit;
          rec_mode = k_hal_gpio_modes[stm32h7_pin_mode(spec)];
          rec_af   = stm32h7_pin_af(spec);
        }
      g_gpio_state.device_claimed_mask[port_index] |= bit;
    }
  spin_unlock_irqrestore(&g_gpio_state.lock, flags);

#ifdef CONFIG_OS_UART
  if (reclaim_early)
    {
      stm32h7_early_uart_release_pin(rec_port, rec_mask, rec_mode, rec_af);
    }
#else
  (void)reclaim_early;
  (void)rec_port;
  (void)rec_mask;
  (void)rec_mode;
  (void)rec_af;
#endif

  flags = spin_lock_irqsave(&g_gpio_state.lock);
  for (i = 0u; i < hw->pin_count; i++)
    {
      apply_hal_pin(hw->pins[i]);
    }
  spin_unlock_irqrestore(&g_gpio_state.lock, flags);
  return OS_RESULT_OK;
}

static os_result gpio_release(const struct stm32h7_gpio_config *hw)
{
  irqstate_t flags;
  uint32_t i;

  if (hw == NULL || hw->pins == NULL || hw->pin_count == 0u)
    {
      return GPIO_RESULT(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&g_gpio_state.lock);
  for (i = 0u; i < hw->pin_count; i++)
    {
      stm32h7_pin_spec spec = hw->pins[i];
      uint8_t port_index;
      uint8_t line;
      uint16_t bit;

      if (!stm32h7_pin_spec_valid(spec))
        {
          continue;
        }

      port_index = stm32h7_pin_port(spec);
      line = stm32h7_pin_line(spec);
      bit = (uint16_t)(1u << line);
      exti_detach_locked(port_index, line);
      g_gpio_state.device_claimed_mask[port_index] &= (uint16_t)~bit;
      if ((g_gpio_state.early_console_mask[port_index] & bit) == 0u)
        {
          HAL_GPIO_DeInit(k_gpio_ports[port_index].port, (uint32_t)bit);
        }
    }

  spin_unlock_irqrestore(&g_gpio_state.lock, flags);
  return OS_RESULT_OK;
}

OS_PIN_PROVIDER(stm32h7_gpio, struct stm32h7_gpio_config,
                gpio_apply, gpio_release);
