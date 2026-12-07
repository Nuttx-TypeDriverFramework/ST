#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_UART_EARLY_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_UART_EARLY_H

#include <arch/chip/stm32h7_variant.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct stm32h7_early_uart_config_t
{
  bool enabled;
  uintptr_t register_base;
  uint32_t baudrate;
  stm32h7_ll_bus_group bus_group;
  uint32_t ll_bus_periph;
  uint64_t hal_periph_clk;
  uint32_t tx_port_index;
  uint32_t tx_pin_mask;
  uint32_t tx_pin_id;
  uint32_t tx_mode;
  uint32_t tx_pull;
  uint32_t tx_speed;
  uint32_t tx_alternate;
  bool tx_analog_switch;
} stm32h7_early_uart_config_t;

extern const stm32h7_early_uart_config_t g_stm32h7_early_uart_config;

void stm32h7_early_uart_init(const stm32h7_early_uart_config_t *cfg);
void stm32h7_early_uart_release(uintptr_t reg_base);
void stm32h7_early_uart_retire_unclaimed(void);
void stm32h7_early_uart_release_pin(uint32_t port_index,
                                    uint32_t pin_mask,
                                    uint32_t new_mode,
                                    uint32_t new_alternate);
void stm32h7_early_uart_notify_driver_active(uintptr_t reg_base,
                                             uint32_t baudrate,
                                             uint8_t bus_group,
                                             uint32_t ll_bus_periph,
                                             bool is_chosen_console,
                                             bool active);
bool stm32h7_early_uart_uses_bus_clock(uint8_t bus_group,
                                       uint32_t ll_bus_periph);
void stm32h7_early_uart_release_bus_clock(uint8_t bus_group,
                                          uint32_t ll_bus_periph);
bool stm32h7_early_uart_detach_bus_clock_locked(uint8_t bus_group,
                                                uint32_t ll_bus_periph,
                                                uint32_t *out_tx_port_index,
                                                uint32_t *out_tx_pin_mask);

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_UART_EARLY_H */
