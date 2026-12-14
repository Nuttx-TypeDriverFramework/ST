#ifndef __H7_MOCK_STM32H7XX_LL_USB_H
#define __H7_MOCK_STM32H7XX_LL_USB_H

#include <arch/chip/stm32h7_usb_device.h>

#ifdef __cplusplus
extern "C" {
#endif

#define USB_OTG_ULPI_PHY                  1U
#define USB_OTG_EMBEDDED_PHY              2U
#define USBD_HS_SPEED                     0U
#define USBD_FS_SPEED                     2U
#define USB_OTG_MAX_EP0_SIZE              64U

#define USB_DEVICE_MODE                   0U
#define USB_OTG_MODE_DEVICE               0U

#define EP_TYPE_CTRL                      0U
#define EP_TYPE_ISOC                      1U
#define EP_TYPE_BULK                      2U
#define EP_TYPE_INTR                      3U
#define EP_ADDR_MSK                       0x0FU

#define STS_DATA_UPDT                     2U
#define STS_SETUP_UPDT                    6U

#ifndef PWR_FLAG_USB33RDY
#  define PWR_FLAG_USB33RDY               UINT32_C(0x04000000)
#endif

#define USB_OTG_GAHBCFG_DMAEN             UINT32_C(0x00000020)
#define USB_OTG_GAHBCFG_TXFELVL           UINT32_C(0x00000080)
#define USB_OTG_GRSTCTL_CSRST             UINT32_C(0x00000001)
#define USB_OTG_GRSTCTL_RXFFLSH           UINT32_C(0x00000010)
#define USB_OTG_GRSTCTL_TXFFLSH           UINT32_C(0x00000020)
#define USB_OTG_GRSTCTL_TXFNUM_Pos        6U
#define USB_OTG_GRSTCTL_AHBIDL            UINT32_C(0x80000000)

#define USB_OTG_GINTSTS_MMIS              UINT32_C(0x00000002)
#define USB_OTG_GINTSTS_OTGINT            UINT32_C(0x00000004)
#define USB_OTG_GINTSTS_RXFLVL            UINT32_C(0x00000010)
#define USB_OTG_GINTSTS_BOUTNAKEFF        UINT32_C(0x00000080)
#define USB_OTG_GINTSTS_USBSUSP           UINT32_C(0x00000800)
#define USB_OTG_GINTSTS_USBRST            UINT32_C(0x00001000)
#define USB_OTG_GINTSTS_ENUMDNE           UINT32_C(0x00002000)
#define USB_OTG_GINTSTS_IEPINT            UINT32_C(0x00040000)
#define USB_OTG_GINTSTS_OEPINT            UINT32_C(0x00080000)
#define USB_OTG_GINTSTS_SRQINT            UINT32_C(0x40000000)
#define USB_OTG_GINTSTS_WKUINT            UINT32_C(0x80000000)

#define USB_OTG_GINTMSK_IISOIXFRM         UINT32_C(0x00100000)
#define USB_OTG_GINTMSK_PXFRM_IISOOXFRM   UINT32_C(0x00200000)

#define USB_OTG_GOTGINT_SEDET             UINT32_C(0x00000004)

#define USB_OTG_GRXSTSP_EPNUM             UINT32_C(0x0000000F)
#define USB_OTG_GRXSTSP_BCNT_Pos          4u
#define USB_OTG_GRXSTSP_BCNT              UINT32_C(0x00007FF0)
#define USB_OTG_GRXSTSP_PKTSTS_Pos        17u
#define USB_OTG_GRXSTSP_PKTSTS            UINT32_C(0x001E0000)

#define USB_OTG_DCTL_SDIS                 UINT32_C(0x00000002)
#define USB_OTG_DCTL_SGONAK               UINT32_C(0x00000200)
#define USB_OTG_DCTL_CGONAK               UINT32_C(0x00000400)
#define USB_OTG_DSTS_SUSPSTS              UINT32_C(0x00000001)

#define USB_OTG_DIEPCTL_STALL             UINT32_C(0x00200000)
#define USB_OTG_DIEPCTL_SNAK              UINT32_C(0x08000000)
#define USB_OTG_DIEPCTL_EPDIS             UINT32_C(0x40000000)
#define USB_OTG_DIEPCTL_EPENA             UINT32_C(0x80000000)

#define USB_OTG_DIEPINT_XFRC              UINT32_C(0x00000001)
#define USB_OTG_DIEPINT_EPDISD            UINT32_C(0x00000002)
#define USB_OTG_DIEPINT_AHBERR            UINT32_C(0x00000004)
#define USB_OTG_DIEPINT_TOC               UINT32_C(0x00000008)
#define USB_OTG_DIEPINT_ITTXFE            UINT32_C(0x00000010)
#define USB_OTG_DIEPINT_INEPNE            UINT32_C(0x00000040)
#define USB_OTG_DIEPINT_TXFE              UINT32_C(0x00000080)

#define USB_OTG_DIEPMSK_XFRCM             UINT32_C(0x00000001)
#define USB_OTG_DIEPMSK_EPDM              UINT32_C(0x00000002)
#define USB_OTG_DIEPMSK_AHBERRM           UINT32_C(0x00000004)
#define USB_OTG_DIEPMSK_TOM               UINT32_C(0x00000008)

#define USB_OTG_DTXFSTS_INEPTFSAV         UINT32_C(0x0000FFFF)

#define USB_OTG_DOEPCTL_USBAEP            UINT32_C(0x00008000)
#define USB_OTG_DOEPCTL_STALL             UINT32_C(0x00200000)
#define USB_OTG_DOEPCTL_SNAK              UINT32_C(0x08000000)
#define USB_OTG_DOEPCTL_EPDIS             UINT32_C(0x40000000)
#define USB_OTG_DOEPCTL_EPENA             UINT32_C(0x80000000)

#define USB_OTG_DOEPINT_XFRC              UINT32_C(0x00000001)
#define USB_OTG_DOEPINT_EPDISD            UINT32_C(0x00000002)
#define USB_OTG_DOEPINT_AHBERR            UINT32_C(0x00000004)
#define USB_OTG_DOEPINT_STUP              UINT32_C(0x00000008)
#define USB_OTG_DOEPINT_OTEPDIS           UINT32_C(0x00000010)
#define USB_OTG_DOEPINT_OTEPSPR           UINT32_C(0x00000020)
#define USB_OTG_DOEPINT_NAK               UINT32_C(0x00002000)
#define USB_OTG_DOEPINT_STPKTRX           UINT32_C(0x00008000)

#define USB_OTG_DOEPMSK_XFRCM             UINT32_C(0x00000001)
#define USB_OTG_DOEPMSK_EPDM              UINT32_C(0x00000002)
#define USB_OTG_DOEPMSK_AHBERRM           UINT32_C(0x00000004)
#define USB_OTG_DOEPMSK_STUPM             UINT32_C(0x00000008)
#define USB_OTG_DOEPMSK_OTEPSPRM          UINT32_C(0x00000020)

#define USB_OTG_DOEPTSIZ_XFRSIZ           UINT32_C(0x0007FFFF)
#define USB_OTG_DOEPTSIZ_PKTCNT           UINT32_C(0x1FF80000)
#define USB_OTG_DOEPTSIZ_STUPCNT_Pos      29u
#define USB_OTG_DOEPTSIZ_STUPCNT          UINT32_C(0x60000000)

#define USBx_DEVICE                       (&(((USB_OTG_GlobalTypeDef *)USBx_BASE)->mock_dev))
#define USBx_INEP(i)                      (&(((USB_OTG_GlobalTypeDef *)USBx_BASE)->mock_inep[(i)]))
#define USBx_OUTEP(i)                     (&(((USB_OTG_GlobalTypeDef *)USBx_BASE)->mock_outep[(i)]))

#define CLEAR_IN_EP_INTR(epnum, intr)     do { USBx_INEP((epnum))->DIEPINT &= ~(intr); } while (0)
#define CLEAR_OUT_EP_INTR(epnum, intr)    do { USBx_OUTEP((epnum))->DOEPINT &= ~(intr); } while (0)
#define USB_MASK_INTERRUPT(inst, intr)    do { (inst)->GINTMSK &= ~(intr); } while (0)
#define USB_UNMASK_INTERRUPT(inst, intr)  do { (inst)->GINTMSK |= (intr); } while (0)

#ifndef H7_MOCK_CUSTOM_LL_USB
void              HAL_PWREx_EnableUSBVoltageDetector(void);
HAL_StatusTypeDef USB_CoreInit(USB_OTG_GlobalTypeDef *usbx, USB_OTG_CfgTypeDef cfg);
HAL_StatusTypeDef USB_EnableGlobalInt(USB_OTG_GlobalTypeDef *usbx);
HAL_StatusTypeDef USB_DisableGlobalInt(USB_OTG_GlobalTypeDef *usbx);
HAL_StatusTypeDef USB_SetCurrentMode(USB_OTG_GlobalTypeDef *usbx, uint32_t mode);
uint32_t          USB_GetMode(const USB_OTG_GlobalTypeDef *usbx);
HAL_StatusTypeDef USB_DevInit(USB_OTG_GlobalTypeDef *usbx, USB_OTG_CfgTypeDef cfg);
HAL_StatusTypeDef USB_DevConnect(USB_OTG_GlobalTypeDef *usbx);
HAL_StatusTypeDef USB_DevDisconnect(USB_OTG_GlobalTypeDef *usbx);
HAL_StatusTypeDef USB_StopDevice(USB_OTG_GlobalTypeDef *usbx);
HAL_StatusTypeDef USB_SetDevAddress(USB_OTG_GlobalTypeDef *usbx, uint8_t address);
HAL_StatusTypeDef USB_SetTurnaroundTime(USB_OTG_GlobalTypeDef *usbx, uint32_t hclk, uint8_t speed);
uint8_t           USB_GetDevSpeed(const USB_OTG_GlobalTypeDef *usbx);
HAL_StatusTypeDef USB_ActivateSetup(USB_OTG_GlobalTypeDef *usbx);
HAL_StatusTypeDef USB_EP0_OutStart(USB_OTG_GlobalTypeDef *usbx, uint8_t dma, const uint8_t *psetup);
HAL_StatusTypeDef USB_ActivateEndpoint(USB_OTG_GlobalTypeDef *usbx, USB_OTG_EPTypeDef *ep);
HAL_StatusTypeDef USB_DeactivateEndpoint(USB_OTG_GlobalTypeDef *usbx, USB_OTG_EPTypeDef *ep);
HAL_StatusTypeDef USB_EPStartXfer(USB_OTG_GlobalTypeDef *usbx, USB_OTG_EPTypeDef *ep, uint8_t dma);
HAL_StatusTypeDef USB_EPStopXfer(USB_OTG_GlobalTypeDef *usbx, USB_OTG_EPTypeDef *ep);
HAL_StatusTypeDef USB_EPSetStall(USB_OTG_GlobalTypeDef *usbx, USB_OTG_EPTypeDef *ep);
HAL_StatusTypeDef USB_EPClearStall(USB_OTG_GlobalTypeDef *usbx, USB_OTG_EPTypeDef *ep);
HAL_StatusTypeDef USB_FlushTxFifo(USB_OTG_GlobalTypeDef *usbx, uint32_t num);
HAL_StatusTypeDef USB_WritePacket(USB_OTG_GlobalTypeDef *usbx, uint8_t *src, uint8_t ch_ep_num, uint16_t len, uint8_t dma);
uint8_t          *USB_ReadPacket(const USB_OTG_GlobalTypeDef *usbx, uint8_t *dest, uint16_t len);
uint32_t          USB_ReadInterrupts(const USB_OTG_GlobalTypeDef *usbx);
void              USB_ClearInterrupts(USB_OTG_GlobalTypeDef *usbx, uint32_t flags);
uint32_t          USB_ReadDevAllOutEpInterrupt(const USB_OTG_GlobalTypeDef *usbx);
uint32_t          USB_ReadDevOutEPInterrupt(const USB_OTG_GlobalTypeDef *usbx, uint8_t epnum);
uint32_t          USB_ReadDevAllInEpInterrupt(const USB_OTG_GlobalTypeDef *usbx);
uint32_t          USB_ReadDevInEPInterrupt(const USB_OTG_GlobalTypeDef *usbx, uint8_t epnum);
void              USB_DeActivateRemoteWakeup(USB_OTG_GlobalTypeDef *usbx);
#endif /* H7_MOCK_CUSTOM_LL_USB */

#ifdef __cplusplus
}
#endif

#endif /* __H7_MOCK_STM32H7XX_LL_USB_H */
