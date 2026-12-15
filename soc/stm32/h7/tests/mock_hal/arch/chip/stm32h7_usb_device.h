#ifndef __H7_MOCK_ARCH_CHIP_STM32H7_USB_DEVICE_H
#define __H7_MOCK_ARCH_CHIP_STM32H7_USB_DEVICE_H

#include <stm32h7xx_hal.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef __H7_MOCK_USB_TYPEDEFS
#define __H7_MOCK_USB_TYPEDEFS

typedef struct
{
  volatile uint32_t DCFG;
  volatile uint32_t DCTL;
  volatile uint32_t DSTS;
  volatile uint32_t DIEPMSK;
  volatile uint32_t DOEPMSK;
  volatile uint32_t DAINTMSK;
  volatile uint32_t DIEPEMPMSK;
} USB_OTG_DeviceTypeDef;

typedef struct
{
  volatile uint32_t DIEPCTL;
  volatile uint32_t DIEPINT;
  volatile uint32_t DIEPTSIZ;
  volatile uint32_t DIEPDMA;
  volatile uint32_t DTXFSTS;
} USB_OTG_INEndpointTypeDef;

typedef struct
{
  volatile uint32_t DOEPCTL;
  volatile uint32_t DOEPINT;
  volatile uint32_t DOEPTSIZ;
  volatile uint32_t DOEPDMA;
} USB_OTG_OUTEndpointTypeDef;

typedef struct
{
  volatile uint32_t          GAHBCFG;
  volatile uint32_t          GUSBCFG;
  volatile uint32_t          GRSTCTL;
  volatile uint32_t          GINTSTS;
  volatile uint32_t          GINTMSK;
  volatile uint32_t          GRXSTSP;
  volatile uint32_t          GRXFSIZ;
  volatile uint32_t          DIEPTXF0_HNPTXFSIZ;
  volatile uint32_t          GCCFG;
  volatile uint32_t          GOTGINT;
  volatile uint32_t          DIEPTXF[15];
  USB_OTG_DeviceTypeDef      mock_dev;
  USB_OTG_INEndpointTypeDef  mock_inep[16];
  USB_OTG_OUTEndpointTypeDef mock_outep[16];
} USB_OTG_GlobalTypeDef;

typedef struct
{
  uint8_t dev_endpoints;
  uint8_t dma_enable;
  uint8_t speed;
  uint8_t ep0_mps;
  uint8_t phy_itface;
  uint8_t vbus_sensing_enable;
} USB_OTG_CfgTypeDef;

typedef struct
{
  uint8_t   num;
  uint8_t   is_in;
  uint8_t   is_stall;
  uint8_t   type;
  uint16_t  tx_fifo_num;
  uint32_t  maxpacket;
  uint8_t  *xfer_buff;
  uint32_t  dma_addr;
  uint32_t  xfer_len;
  uint32_t  xfer_size;
  uint32_t  xfer_count;
} USB_OTG_EPTypeDef;

#endif /* __H7_MOCK_USB_TYPEDEFS */

/* Expand priv_storage for 64-bit host tests while keeping real driver config. */
#define stm32h7_usb_device_priv_storage stm32h7_usb_device_priv_storage_arm32
#include <stm32h7_usb_device.h>
#undef stm32h7_usb_device_priv_storage

typedef struct stm32h7_usb_device_priv_storage
{
  _Alignas(32) uint8_t opaque[1408];
} stm32h7_usb_device_priv_storage;

#ifdef __cplusplus
}
#endif

#endif /* __H7_MOCK_ARCH_CHIP_STM32H7_USB_DEVICE_H */
