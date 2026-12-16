/* Chip-wide shared STM32H7 HAL-First GPIO & Pinmux provider */
#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/provider.h>
#include <arch/chip/irq.h>
#include <arch/chip/stm32h7_gpio.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_syscfg.h>
#include <arch/chip/stm32h7_uart_early.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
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

#define GPIO_RESULT(c)         ((os_result){ (c), OS_DOMAIN_GPIO, 0u, 0u })
#define STM32H7_EXTI_VEC_COUNT 7u

static const uint32_t k_hal_gpio_modes[6] =
{
  [STM32H7_PIN_MODE_INPUT]     = GPIO_MODE_INPUT,
  [STM32H7_PIN_MODE_OUTPUT_PP] = GPIO_MODE_OUTPUT_PP,
  [STM32H7_PIN_MODE_OUTPUT_OD] = GPIO_MODE_OUTPUT_OD,
  [STM32H7_PIN_MODE_AF_PP]     = GPIO_MODE_AF_PP,
  [STM32H7_PIN_MODE_AF_OD]     = GPIO_MODE_AF_OD,
  [STM32H7_PIN_MODE_ANALOG]    = GPIO_MODE_ANALOG
};

typedef struct stm32h7_exti_slot
{
  stm32h7_exti_listener *listener; /* Non-NULL iff attached */
  uint8_t                port_index;
  uint8_t                irq_priority;
} stm32h7_exti_slot;

struct stm32h7_gpio_state
{
  spinlock_t        lock;
  uint16_t          device_claimed_mask[STM32H7_GPIO_PORT_COUNT];
  uint16_t          early_console_mask[STM32H7_GPIO_PORT_COUNT];
  stm32h7_exti_slot exti_slots[STM32H7_GPIO_PIN_COUNT];
  uint8_t           exti_vec_refcount[STM32H7_EXTI_VEC_COUNT];
  uint8_t           exti_vec_prio[STM32H7_EXTI_VEC_COUNT];
};

static struct stm32h7_gpio_state g_gpio_state =
{
  .lock = SP_UNLOCKED
};

typedef struct stm32h7_gpio_port_desc
{
  GPIO_TypeDef *port;
  uint32_t      ahb4_periph;
} stm32h7_gpio_port_desc;

typedef struct stm32h7_exti_vec_desc
{
  IRQn_Type irqn;
  uint8_t   line_lo;
  uint8_t   line_hi;
} stm32h7_exti_vec_desc;

typedef struct stm32h7_analog_sw_desc
{
  uint8_t  port_index;
  uint8_t  line;
  uint32_t switch_id;
  uint32_t state_close;
  uint32_t state_open;
} stm32h7_analog_sw_desc;

static const stm32h7_gpio_port_desc k_gpio_ports[STM32H7_GPIO_PORT_COUNT] =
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

static const uint32_t k_syscfg_exti_ports[STM32H7_GPIO_PORT_COUNT] =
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

static const uint32_t k_syscfg_exti_lines[STM32H7_GPIO_PIN_COUNT] =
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

static const uint32_t k_ll_exti_lines[STM32H7_GPIO_PIN_COUNT] =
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

/* Dual-pad SYSCFG PMCR analog switches (PA0/PA1/PC2/PC3) */
static const stm32h7_analog_sw_desc k_analog_switches[4] =
{
  { 0u, 0u, SYSCFG_SWITCH_PA0, SYSCFG_SWITCH_PA0_CLOSE, SYSCFG_SWITCH_PA0_OPEN },
  { 0u, 1u, SYSCFG_SWITCH_PA1, SYSCFG_SWITCH_PA1_CLOSE, SYSCFG_SWITCH_PA1_OPEN },
  { 2u, 2u, SYSCFG_SWITCH_PC2, SYSCFG_SWITCH_PC2_CLOSE, SYSCFG_SWITCH_PC2_OPEN },
  { 2u, 3u, SYSCFG_SWITCH_PC3, SYSCFG_SWITCH_PC3_CLOSE, SYSCFG_SWITCH_PC3_OPEN }
};

GPIO_TypeDef *stm32h7_gpio_port_by_index(uint32_t port_index)
{
  if (port_index >= STM32H7_GPIO_PORT_COUNT)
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

  if (port >= STM32H7_GPIO_PORT_COUNT ||
      line >= STM32H7_GPIO_PIN_COUNT ||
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
  GPIO_InitTypeDef init;
  uint8_t port_index = stm32h7_pin_port(spec);
  uint8_t line = stm32h7_pin_line(spec);
  uint8_t mode = stm32h7_pin_mode(spec);
  bool analog_switch = stm32h7_pin_analog_switch(spec);
  GPIO_TypeDef *port = k_gpio_ports[port_index].port;
  uint32_t ahb4_periph = k_gpio_ports[port_index].ahb4_periph;
  uint32_t pin_mask = UINT32_C(1) << line;
  size_t idx;

  (void)stm32h7_ll_bus_clock_control(STM32H7_LL_BUS_AHB4_GRP1, ahb4_periph,
                                     true, false);

  for (idx = 0u;
       idx < sizeof(k_analog_switches) / sizeof(k_analog_switches[0]);
       idx++)
    {
      if (k_analog_switches[idx].port_index == port_index &&
          k_analog_switches[idx].line == line)
        {
          stm32h7_syscfg_config_analog_switch(
              k_analog_switches[idx].switch_id,
              analog_switch ? k_analog_switches[idx].state_close :
                              k_analog_switches[idx].state_open);
          break;
        }
    }

  if (mode == (uint8_t)STM32H7_PIN_MODE_OUTPUT_PP ||
      mode == (uint8_t)STM32H7_PIN_MODE_OUTPUT_OD)
    {
      /* Pre-drive BSRR strictly before MODER so active-low pins never glitch */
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

/* Uniform device-claimed pin resolver (consistently excludes early-console-only
 * pins across write/read/toggle/open-drain/reconfigure). Caller holds lock.
 */
static os_result gpio_resolve_claimed_locked(uint32_t port_index,
                                             uint32_t line,
                                             GPIO_TypeDef **out_port,
                                             uint16_t *out_bit)
{
  GPIO_TypeDef *port;
  uint16_t bit;

  if (port_index >= STM32H7_GPIO_PORT_COUNT || line >= STM32H7_GPIO_PIN_COUNT)
    {
      return GPIO_RESULT(OS_INVALID_ARGUMENT);
    }

  port = k_gpio_ports[port_index].port;
  if (port == NULL)
    {
      return GPIO_RESULT(OS_INVALID_ARGUMENT);
    }

  bit = (uint16_t)(1u << line);
  if ((g_gpio_state.device_claimed_mask[port_index] & bit) == 0u)
    {
      return GPIO_RESULT(OS_CONFIG_CONFLICT);
    }

  *out_port = port;
  *out_bit  = bit;
  return OS_RESULT_OK;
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
  uint16_t released;
  irqstate_t flags;

  if (port_index >= STM32H7_GPIO_PORT_COUNT || pin_mask == 0u ||
      (pin_mask & ~(uint32_t)GPIO_PIN_All) != 0u)
    {
      return;
    }

  port = k_gpio_ports[port_index].port;
  flags = spin_lock_irqsave(&g_gpio_state.lock);
  released = (uint16_t)(g_gpio_state.early_console_mask[port_index] &
                        (uint16_t)pin_mask);
  if (released != 0u)
    {
      uint16_t to_deinit =
          (uint16_t)(released &
                     (uint16_t)~g_gpio_state.device_claimed_mask[port_index]);

      g_gpio_state.early_console_mask[port_index] &= (uint16_t)~released;
      if (to_deinit != 0u && port != NULL)
        {
          HAL_GPIO_DeInit(port, (uint32_t)to_deinit);
        }
    }

  spin_unlock_irqrestore(&g_gpio_state.lock, flags);
}

os_result stm32h7_gpio_write_claimed_pin(uint32_t port_index,
                                         uint32_t line,
                                         bool high)
{
  GPIO_TypeDef *port = NULL;
  uint16_t bit = 0u;
  irqstate_t flags;
  os_result res;

  flags = spin_lock_irqsave(&g_gpio_state.lock);
  res = gpio_resolve_claimed_locked(port_index, line, &port, &bit);
  if (res.code == OS_OK)
    {
      HAL_GPIO_WritePin(port, bit, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
  spin_unlock_irqrestore(&g_gpio_state.lock, flags);
  return res;
}

os_result stm32h7_gpio_read_claimed_pin(uint32_t port_index,
                                        uint32_t line,
                                        bool *out_high)
{
  GPIO_TypeDef *port = NULL;
  uint16_t bit = 0u;
  irqstate_t flags;
  os_result res;

  if (out_high == NULL)
    {
      return GPIO_RESULT(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&g_gpio_state.lock);
  res = gpio_resolve_claimed_locked(port_index, line, &port, &bit);
  if (res.code == OS_OK)
    {
      *out_high = (HAL_GPIO_ReadPin(port, bit) == GPIO_PIN_SET);
    }
  spin_unlock_irqrestore(&g_gpio_state.lock, flags);
  return res;
}

os_result stm32h7_gpio_toggle_claimed_pin(uint32_t port_index,
                                          uint32_t line)
{
  GPIO_TypeDef *port = NULL;
  uint16_t bit = 0u;
  irqstate_t flags;
  os_result res;

  flags = spin_lock_irqsave(&g_gpio_state.lock);
  res = gpio_resolve_claimed_locked(port_index, line, &port, &bit);
  if (res.code == OS_OK)
    {
      HAL_GPIO_TogglePin(port, bit);
    }
  spin_unlock_irqrestore(&g_gpio_state.lock, flags);
  return res;
}

os_result stm32h7_gpio_set_claimed_pin_open_drain(uint32_t port_index,
                                                  uint32_t line,
                                                  bool open_drain)
{
  GPIO_TypeDef *port = NULL;
  uint16_t bit = 0u;
  irqstate_t flags;
  os_result res;

  flags = spin_lock_irqsave(&g_gpio_state.lock);
  res = gpio_resolve_claimed_locked(port_index, line, &port, &bit);
  if (res.code == OS_OK)
    {
      LL_GPIO_SetPinOutputType(port, (uint32_t)bit,
                               open_drain ? LL_GPIO_OUTPUT_OPENDRAIN :
                                            LL_GPIO_OUTPUT_PUSHPULL);
    }
  spin_unlock_irqrestore(&g_gpio_state.lock, flags);
  return res;
}

os_result stm32h7_gpio_reconfigure_claimed_pin(stm32h7_pin_spec spec)
{
  GPIO_TypeDef *port = NULL;
  uint16_t bit = 0u;
  irqstate_t flags;
  os_result res;

  if (!stm32h7_pin_spec_valid(spec))
    {
      return GPIO_RESULT(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&g_gpio_state.lock);
  res = gpio_resolve_claimed_locked(stm32h7_pin_port(spec),
                                    stm32h7_pin_line(spec),
                                    &port, &bit);
  if (res.code == OS_OK)
    {
      apply_hal_pin(spec);
    }
  spin_unlock_irqrestore(&g_gpio_state.lock, flags);
  return res;
}

static uint32_t exti_line_to_vec_idx(uint32_t line)
{
  if (line <= 4u)
    {
      return line;
    }

  return (line <= 9u) ? 5u : 6u;
}

static void exti_program_edge_locked(uint32_t ll_mask, stm32h7_exti_edge edge)
{
  uint32_t edge_bits = (uint32_t)edge;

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
}

static void exti_recompute_vec_priority_locked(uint32_t vec_idx)
{
  const stm32h7_exti_vec_desc *vec = &k_exti_vecs[vec_idx];
  uint8_t min_prio = STM32H7_IRQ_MAX_PRIORITY;
  uint32_t l;

  for (l = (uint32_t)vec->line_lo; l <= (uint32_t)vec->line_hi; l++)
    {
      const stm32h7_exti_slot *slot = &g_gpio_state.exti_slots[l];

      if (slot->listener != NULL && slot->irq_priority < min_prio)
        {
          min_prio = slot->irq_priority;
        }
    }

  if (min_prio != g_gpio_state.exti_vec_prio[vec_idx])
    {
      /* ARMv7-M §B3.4.9: never change NVIC priority on an enabled IRQ. */
      HAL_NVIC_DisableIRQ(vec->irqn);
      __DSB();
      __ISB();
      HAL_NVIC_SetPriority(vec->irqn, min_prio, 0u);
      g_gpio_state.exti_vec_prio[vec_idx] = min_prio;
      HAL_NVIC_EnableIRQ(vec->irqn);
    }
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
      stm32h7_exti_listener *listener;
      irqstate_t flags;

      if (LL_EXTI_IsEnabledIT_0_31(ll_mask) == 0u ||
          LL_EXTI_IsActiveFlag_0_31(ll_mask) == 0u)
        {
          continue;
        }

      LL_EXTI_ClearFlag_0_31(ll_mask);

      flags = spin_lock_irqsave(&g_gpio_state.lock);
      listener = g_gpio_state.exti_slots[line].listener;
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
  stm32h7_exti_slot *slot;
  uint32_t ll_mask;
  uint32_t vec_idx;
  const stm32h7_exti_vec_desc *vec;

  if (port_index >= STM32H7_GPIO_PORT_COUNT || line >= STM32H7_GPIO_PIN_COUNT)
    {
      return;
    }

  slot = &g_gpio_state.exti_slots[line];
  if (slot->listener == NULL || slot->port_index != (uint8_t)port_index)
    {
      return;
    }

  ll_mask = k_ll_exti_lines[line];
  LL_EXTI_DisableIT_0_31(ll_mask);
  LL_EXTI_DisableRisingTrig_0_31(ll_mask);
  LL_EXTI_DisableFallingTrig_0_31(ll_mask);
  LL_EXTI_ClearFlag_0_31(ll_mask);
  /* ARM AN321 §4.6: drain posted EXTI->PR1 clear before NVIC ClearPending. */
  __DSB();

  slot->listener     = NULL;
  slot->port_index   = 0u;
  slot->irq_priority = 0u;

  vec_idx = exti_line_to_vec_idx(line);
  vec = &k_exti_vecs[vec_idx];
  if (g_gpio_state.exti_vec_refcount[vec_idx] > 0u)
    {
      g_gpio_state.exti_vec_refcount[vec_idx]--;
      if (g_gpio_state.exti_vec_refcount[vec_idx] == 0u)
        {
          HAL_NVIC_DisableIRQ(vec->irqn);
          /* ARM AN321 §4.6: synchronize NVIC disable before ClearPending/detach. */
          __DSB();
          __ISB();
          HAL_NVIC_ClearPendingIRQ(vec->irqn);
          (void)irq_detach(ARMV7M_IRQ_NUMBER((uint32_t)vec->irqn));
          g_gpio_state.exti_vec_prio[vec_idx] = 0u;
        }
      else
        {
          exti_recompute_vec_priority_locked(vec_idx);
        }
    }
}

static bool exti_attach_args_valid(uint32_t port_index,
                                   uint32_t line,
                                   stm32h7_exti_edge edge,
                                   uint8_t irq_priority,
                                   const stm32h7_exti_listener *listener)
{
  uint32_t edge_bits = (uint32_t)edge;

  return port_index < STM32H7_GPIO_PORT_COUNT &&
         k_gpio_ports[port_index].port != NULL &&
         line < STM32H7_GPIO_PIN_COUNT &&
         listener != NULL &&
         listener->on_exti != NULL &&
         edge_bits >= (uint32_t)STM32H7_EXTI_RISING &&
         edge_bits <= (uint32_t)STM32H7_EXTI_BOTH &&
         irq_priority >= STM32H7_IRQ_MIN_PRIORITY &&
         irq_priority <= STM32H7_IRQ_MAX_PRIORITY;
}

static os_result exti_attach_vec_locked(uint32_t vec_idx,
                                        uint32_t ll_mask,
                                        uint8_t irq_priority)
{
  const stm32h7_exti_vec_desc *vec = &k_exti_vecs[vec_idx];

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
          return GPIO_RESULT(OS_IO_ERROR);
        }

      g_gpio_state.exti_vec_prio[vec_idx] = irq_priority;
      HAL_NVIC_ClearPendingIRQ(vec->irqn);
      HAL_NVIC_EnableIRQ(vec->irqn);
    }
  else
    {
      exti_recompute_vec_priority_locked(vec_idx);
    }

  g_gpio_state.exti_vec_refcount[vec_idx]++;
  return OS_RESULT_OK;
}

os_result stm32h7_gpio_exti_attach(uint32_t port_index,
                                   uint32_t line,
                                   stm32h7_exti_edge edge,
                                   uint8_t irq_priority,
                                   stm32h7_exti_listener *listener)
{
  GPIO_TypeDef *port = NULL;
  stm32h7_exti_slot *slot;
  uint32_t ll_mask;
  uint32_t vec_idx;
  uint16_t bit = 0u;
  irqstate_t flags;
  os_result res;

  if (!exti_attach_args_valid(port_index, line, edge, irq_priority, listener))
    {
      return GPIO_RESULT(OS_INVALID_ARGUMENT);
    }

  ll_mask = k_ll_exti_lines[line];
  vec_idx = exti_line_to_vec_idx(line);
  slot    = &g_gpio_state.exti_slots[line];

  flags = spin_lock_irqsave(&g_gpio_state.lock);
  res = gpio_resolve_claimed_locked(port_index, line, &port, &bit);
  if (res.code != OS_OK)
    {
      spin_unlock_irqrestore(&g_gpio_state.lock, flags);
      return res;
    }

  if (slot->listener != NULL)
    {
      if (slot->listener != listener || slot->port_index != (uint8_t)port_index)
        {
          spin_unlock_irqrestore(&g_gpio_state.lock, flags);
          return GPIO_RESULT(OS_BUSY);
        }

      /* Atomic in-place edge/priority update with zero detach window (P2-14) */
      LL_EXTI_DisableIT_0_31(ll_mask);
      exti_program_edge_locked(ll_mask, edge);
      LL_EXTI_ClearFlag_0_31(ll_mask);
      if (slot->irq_priority != irq_priority)
        {
          slot->irq_priority = irq_priority;
          exti_recompute_vec_priority_locked(vec_idx);
        }
      LL_EXTI_EnableIT_0_31(ll_mask);
      spin_unlock_irqrestore(&g_gpio_state.lock, flags);
      return OS_RESULT_OK;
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
  /* ARM AN321: APB4 readback barrier ensuring EXTICR mux settles before edge/PR1 */
  (void)LL_SYSCFG_GetEXTISource(k_syscfg_exti_lines[line]);
  exti_program_edge_locked(ll_mask, edge);
  LL_EXTI_ClearFlag_0_31(ll_mask);

  slot->listener     = listener;
  slot->port_index   = (uint8_t)port_index;
  slot->irq_priority = irq_priority;
  res = exti_attach_vec_locked(vec_idx, ll_mask, irq_priority);
  if (res.code != OS_OK)
    {
      slot->listener     = NULL;
      slot->port_index   = 0u;
      slot->irq_priority = 0u;
      spin_unlock_irqrestore(&g_gpio_state.lock, flags);
      return res;
    }

  LL_EXTI_ClearFlag_0_31(ll_mask);
  LL_EXTI_EnableIT_0_31(ll_mask);
  spin_unlock_irqrestore(&g_gpio_state.lock, flags);
  return OS_RESULT_OK;
}

void stm32h7_gpio_exti_detach(uint32_t port_index, uint32_t line)
{
  irqstate_t flags;

  if (port_index >= STM32H7_GPIO_PORT_COUNT || line >= STM32H7_GPIO_PIN_COUNT)
    {
      return;
    }

  flags = spin_lock_irqsave(&g_gpio_state.lock);
  exti_detach_locked(port_index, line);
  spin_unlock_irqrestore(&g_gpio_state.lock, flags);
}

static os_result gpio_apply(const struct stm32h7_gpio_config *hw)
{
  uint16_t batch_mask[STM32H7_GPIO_PORT_COUNT];
  uint32_t next_idx = 0u;
  irqstate_t flags;
  uint32_t i;
  uint32_t p;

  if (hw == NULL || hw->pins == NULL || hw->pin_count == 0u)
    {
      return GPIO_RESULT(OS_INVALID_ARGUMENT);
    }

  memset(batch_mask, 0, sizeof(batch_mask));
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

  for (p = 0u; p < STM32H7_GPIO_PORT_COUNT; p++)
    {
      g_gpio_state.device_claimed_mask[p] |= batch_mask[p];
    }

  for (;;)
    {
      bool found_early = false;
      uint32_t rec_port = 0u;
      uint32_t rec_mask = 0u;
      uint32_t rec_mode = 0u;
      uint32_t rec_af = 0u;

      while (next_idx < hw->pin_count)
        {
          stm32h7_pin_spec spec = hw->pins[next_idx++];
          uint8_t port_index = stm32h7_pin_port(spec);
          uint16_t bit = (uint16_t)(1u << stm32h7_pin_line(spec));

          if ((g_gpio_state.early_console_mask[port_index] & bit) != 0u)
            {
              found_early = true;
              rec_port = port_index;
              rec_mask = (uint32_t)bit;
              rec_mode = k_hal_gpio_modes[stm32h7_pin_mode(spec)];
              rec_af   = stm32h7_pin_af(spec);
              break;
            }
        }

      if (!found_early)
        {
          break;
        }

      spin_unlock_irqrestore(&g_gpio_state.lock, flags);
      stm32h7_early_uart_release_pin(rec_port, rec_mask, rec_mode, rec_af);
      flags = spin_lock_irqsave(&g_gpio_state.lock);

      for (p = 0u; p < STM32H7_GPIO_PORT_COUNT; p++)
        {
          if ((g_gpio_state.device_claimed_mask[p] & batch_mask[p]) !=
              batch_mask[p])
            {
              uint32_t rb;

              for (rb = 0u; rb < STM32H7_GPIO_PORT_COUNT; rb++)
                {
                  g_gpio_state.device_claimed_mask[rb] &=
                      (uint16_t)~batch_mask[rb];
                }

              spin_unlock_irqrestore(&g_gpio_state.lock, flags);
              return GPIO_RESULT(OS_BUSY);
            }
        }
    }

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
      if ((g_gpio_state.device_claimed_mask[port_index] & bit) == 0u)
        {
          continue;
        }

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

static bool gpio_validate_config(const struct stm32h7_gpio_config *hw)
{
  uint16_t seen_port[STM32H7_GPIO_PORT_COUNT];
  uint16_t seen_exti = 0u;
  uint32_t i;

  if (hw == NULL || hw->pins == NULL || hw->pin_count == 0u)
    {
      return false;
    }

  memset(seen_port, 0, sizeof(seen_port));
  for (i = 0u; i < hw->pin_count; i++)
    {
      stm32h7_pin_spec spec = hw->pins[i];
      uint8_t port;
      uint8_t line;
      uint16_t bit;

      if (!stm32h7_pin_spec_valid(spec))
        {
          return false;
        }

      port = stm32h7_pin_port(spec);
      line = stm32h7_pin_line(spec);
      bit  = (uint16_t)(1u << line);
      if ((seen_port[port] & bit) != 0u)
        {
          return false;
        }
      seen_port[port] |= bit;

      if (stm32h7_pin_exti(spec))
        {
          if ((seen_exti & bit) != 0u)
            {
              return false;
            }
          seen_exti |= bit;
        }
    }

  return true;
}

static bool gpio_conflicts(const struct stm32h7_gpio_config *a,
                           const struct stm32h7_gpio_config *b)
{
  uint32_t ia;
  uint32_t ib;

  if (a == NULL || b == NULL || a->pins == NULL || b->pins == NULL)
    {
      return false;
    }

  for (ia = 0u; ia < a->pin_count; ia++)
    {
      uint8_t pa = stm32h7_pin_port(a->pins[ia]);
      uint8_t la = stm32h7_pin_line(a->pins[ia]);
      bool ea = stm32h7_pin_exti(a->pins[ia]);

      for (ib = 0u; ib < b->pin_count; ib++)
        {
          uint8_t pb = stm32h7_pin_port(b->pins[ib]);
          uint8_t lb = stm32h7_pin_line(b->pins[ib]);
          bool eb = stm32h7_pin_exti(b->pins[ib]);

          if ((pa == pb && la == lb) || (ea && eb && la == lb))
            {
              return true;
            }
        }
    }

  return false;
}

OS_PIN_PROVIDER_EX(stm32h7_gpio, struct stm32h7_gpio_config,
                   gpio_apply, gpio_release,
                   gpio_validate_config, gpio_conflicts);
