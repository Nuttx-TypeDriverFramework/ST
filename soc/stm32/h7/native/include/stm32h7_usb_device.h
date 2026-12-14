#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_USB_DEVICE_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_USB_DEVICE_H

#include <arch/chip/stm32h7_variant.h>
#include <nuttx/typed/driver.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef USE_HAL_DRIVER

struct stm32h7_usb_device_driver_config
{
  USB_OTG_GlobalTypeDef *instance;            /* USB1_OTG_HS_PERIPH_BASE / USB2_OTG_FS_PERIPH_BASE */
  const uint16_t        *tx_fifo_words;       /* OS_DTB_FIELD_ARRAY (1..9 words) */
  uint32_t               tx_fifo_count;       /* 1..9 */
  uint16_t               rx_fifo_words;
  uint8_t                phy_itface;          /* USB_OTG_EMBEDDED_PHY / USB_OTG_ULPI_PHY */
  uint8_t                speed;               /* USBD_FS_SPEED / USBD_HS_SPEED */
  uint8_t                dev_endpoints;       /* <= 9 */
  bool                   vbus_sensing_enable;
  bool                   dma_enable;
};

typedef struct stm32h7_usb_device_priv_storage
{
  _Alignas(32) uint8_t opaque[736];
} stm32h7_usb_device_priv_storage;

OS_DRIVER_DECLARE(stm32h7_usb_device_driver, struct stm32h7_usb_device_driver_config);

#endif /* USE_HAL_DRIVER */

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_USB_DEVICE_H */
