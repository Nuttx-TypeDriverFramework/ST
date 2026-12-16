#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_GPIO_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_GPIO_H

#include <arch/chip/stm32h7_variant.h>
#include <nuttx/typed/provider.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define STM32H7_GPIO_PORT_COUNT 11u /* Ports A..K */
#define STM32H7_GPIO_PIN_COUNT  16u /* Lines 0..15 */

/* Linux-style single-cell 32-bit pin specification (matching Stm32H7PinSpec.cs):
 *   [ 3: 0] line          (0..15)
 *   [ 7: 4] port_index    (0=A .. 10=K)
 *   [11: 8] mode          (stm32h7_pin_mode: 0..5)
 *   [13:12] pull          (0=NOPULL, 1=PULLUP, 2=PULLDOWN)
 *   [15:14] speed         (0=LOW, 1=MEDIUM, 2=HIGH, 3=VERY_HIGH)
 *   [19:16] af            (0..15)
 *   [20]    initial_high  (0/1, pre-latched into BSRR before switching MODER)
 *   [21]    analog_switch (0/1, 1=close *_C analog switch; 0=open)
 *   [22]    exti          (0/1, 1=pin claims its EXTI line; 0=no EXTI)
 *   [31:23] reserved      (MUST be 0 for valid specs)
 */
typedef uint32_t stm32h7_pin_spec;

#ifdef USE_HAL_DRIVER

typedef enum stm32h7_pin_mode_e
{
  STM32H7_PIN_MODE_INPUT     = 0u,
  STM32H7_PIN_MODE_OUTPUT_PP = 1u,
  STM32H7_PIN_MODE_OUTPUT_OD = 2u,
  STM32H7_PIN_MODE_AF_PP     = 3u,
  STM32H7_PIN_MODE_AF_OD     = 4u,
  STM32H7_PIN_MODE_ANALOG    = 5u
} stm32h7_pin_mode_t;

#define STM32H7_PIN_SPEC_EXTI           (UINT32_C(1) << 22u)
#define STM32H7_PIN_SPEC_RESERVED_MASK  UINT32_C(0xFF800000)
#define STM32H7_PIN_SPEC_NONE           UINT32_C(0xFFFFFFFF)

#define STM32H7_PIN_SPEC(port, line, mode, pull, speed, af, init_hi, an_sw) \
  ((stm32h7_pin_spec)( \
    (((uint32_t)(line)          & 0x0Fu) <<  0u) | \
    (((uint32_t)(port)          & 0x0Fu) <<  4u) | \
    (((uint32_t)(mode)          & 0x0Fu) <<  8u) | \
    (((uint32_t)(pull)          & 0x03u) << 12u) | \
    (((uint32_t)(speed)         & 0x03u) << 14u) | \
    (((uint32_t)(af)            & 0x0Fu) << 16u) | \
    (((uint32_t)((init_hi) ? 1u : 0u))   << 20u) | \
    (((uint32_t)((an_sw)   ? 1u : 0u))   << 21u)))

static inline uint8_t stm32h7_pin_line(stm32h7_pin_spec spec)
{
  return (uint8_t)(spec & 0x0Fu);
}

static inline uint8_t stm32h7_pin_port(stm32h7_pin_spec spec)
{
  return (uint8_t)((spec >> 4u) & 0x0Fu);
}

static inline uint8_t stm32h7_pin_mode(stm32h7_pin_spec spec)
{
  return (uint8_t)((spec >> 8u) & 0x0Fu);
}

static inline uint8_t stm32h7_pin_pull(stm32h7_pin_spec spec)
{
  return (uint8_t)((spec >> 12u) & 0x03u);
}

static inline uint8_t stm32h7_pin_speed(stm32h7_pin_spec spec)
{
  return (uint8_t)((spec >> 14u) & 0x03u);
}

static inline uint8_t stm32h7_pin_af(stm32h7_pin_spec spec)
{
  return (uint8_t)((spec >> 16u) & 0x0Fu);
}

static inline bool stm32h7_pin_initial_high(stm32h7_pin_spec spec)
{
  return ((spec >> 20u) & 0x01u) != 0u;
}

static inline bool stm32h7_pin_analog_switch(stm32h7_pin_spec spec)
{
  return ((spec >> 21u) & 0x01u) != 0u;
}

static inline bool stm32h7_pin_exti(stm32h7_pin_spec spec)
{
  return (spec & STM32H7_PIN_SPEC_EXTI) != 0u;
}

static inline stm32h7_pin_spec stm32h7_pin_spec_reconfig(stm32h7_pin_spec base,
                                                         stm32h7_pin_mode_t mode,
                                                         uint8_t af,
                                                         bool initial_high)
{
  return (stm32h7_pin_spec)(
      STM32H7_PIN_SPEC(
          stm32h7_pin_port(base),
          stm32h7_pin_line(base),
          mode,
          stm32h7_pin_pull(base),
          stm32h7_pin_speed(base),
          af,
          initial_high,
          stm32h7_pin_analog_switch(base)) |
      (base & STM32H7_PIN_SPEC_EXTI));
}

struct stm32h7_gpio_config
{
  const stm32h7_pin_spec *pins;
  uint32_t pin_count;
};

OS_PIN_PROVIDER_DECLARE(stm32h7_gpio, struct stm32h7_gpio_config);

bool stm32h7_pin_spec_valid(stm32h7_pin_spec spec);
os_result stm32h7_gpio_claim_early_pin(stm32h7_pin_spec spec);
void stm32h7_gpio_release_early_pin(uint32_t port_index, uint32_t pin_mask);
GPIO_TypeDef *stm32h7_gpio_port_by_index(uint32_t port_index);
os_result stm32h7_gpio_write_claimed_pin(uint32_t port_index,
                                         uint32_t line,
                                         bool high);
os_result stm32h7_gpio_read_claimed_pin(uint32_t port_index,
                                        uint32_t line,
                                        bool *out_high);
os_result stm32h7_gpio_toggle_claimed_pin(uint32_t port_index,
                                          uint32_t line);
os_result stm32h7_gpio_set_claimed_pin_open_drain(uint32_t port_index,
                                                  uint32_t line,
                                                  bool open_drain);
os_result stm32h7_gpio_reconfigure_claimed_pin(stm32h7_pin_spec spec);

typedef enum stm32h7_exti_edge
{
  STM32H7_EXTI_RISING  = 1u,
  STM32H7_EXTI_FALLING = 2u,
  STM32H7_EXTI_BOTH    = 3u
} stm32h7_exti_edge;

typedef struct stm32h7_exti_listener
{
  void (*on_exti)(struct stm32h7_exti_listener *self, uint32_t line);
} stm32h7_exti_listener;

os_result stm32h7_gpio_exti_attach(uint32_t port_index,
                                   uint32_t line,
                                   stm32h7_exti_edge edge,
                                   uint8_t irq_priority,
                                   stm32h7_exti_listener *listener);
void stm32h7_gpio_exti_detach(uint32_t port_index, uint32_t line);

#endif /* USE_HAL_DRIVER */

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_GPIO_H */
