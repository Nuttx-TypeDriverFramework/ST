#ifndef __H7_MOCK_STM32H7XX_LL_SPI_H
#define __H7_MOCK_STM32H7XX_LL_SPI_H

#include <stm32h7_cmsis.h>

#define LL_SPI_FIFO_TH_01DATA 0u

void     LL_SPI_Enable(SPI_TypeDef *spix);
void     LL_SPI_Disable(SPI_TypeDef *spix);
void     LL_SPI_StartMasterTransfer(SPI_TypeDef *spix);
void     LL_SPI_SetTransferSize(SPI_TypeDef *spix, uint32_t tsize);
void     LL_SPI_SetFIFOThreshold(SPI_TypeDef *spix, uint32_t th);
void     LL_SPI_TransmitData8(SPI_TypeDef *spix, uint8_t data);
uint8_t  LL_SPI_ReceiveData8(SPI_TypeDef *spix);
uint32_t LL_SPI_IsActiveFlag_TXP(const SPI_TypeDef *spix);
uint32_t LL_SPI_IsActiveFlag_RXP(const SPI_TypeDef *spix);
uint32_t LL_SPI_IsActiveFlag_EOT(const SPI_TypeDef *spix);
uint32_t LL_SPI_IsActiveFlag_OVR(const SPI_TypeDef *spix);
uint32_t LL_SPI_IsActiveFlag_UDR(const SPI_TypeDef *spix);
uint32_t LL_SPI_IsActiveFlag_FRE(const SPI_TypeDef *spix);
uint32_t LL_SPI_IsActiveFlag_MODF(const SPI_TypeDef *spix);
void     LL_SPI_ClearFlag_EOT(SPI_TypeDef *spix);
void     LL_SPI_ClearFlag_TXTF(SPI_TypeDef *spix);
void     LL_SPI_ClearFlag_UDR(SPI_TypeDef *spix);
void     LL_SPI_ClearFlag_OVR(SPI_TypeDef *spix);
void     LL_SPI_ClearFlag_CRCERR(SPI_TypeDef *spix);
void     LL_SPI_ClearFlag_MODF(SPI_TypeDef *spix);
void     LL_SPI_ClearFlag_FRE(SPI_TypeDef *spix);
void     LL_SPI_ClearFlag_TSER(SPI_TypeDef *spix);
void     LL_SPI_ClearFlag_SUSP(SPI_TypeDef *spix);
void     LL_SPI_EnableIT_RXP(SPI_TypeDef *spix);
void     LL_SPI_DisableIT_RXP(SPI_TypeDef *spix);
void     LL_SPI_EnableIT_TXP(SPI_TypeDef *spix);
void     LL_SPI_DisableIT_TXP(SPI_TypeDef *spix);
void     LL_SPI_DisableIT_DXP(SPI_TypeDef *spix);
void     LL_SPI_EnableIT_EOT(SPI_TypeDef *spix);
void     LL_SPI_DisableIT_EOT(SPI_TypeDef *spix);
void     LL_SPI_DisableIT_TXTF(SPI_TypeDef *spix);
void     LL_SPI_EnableIT_UDR(SPI_TypeDef *spix);
void     LL_SPI_DisableIT_UDR(SPI_TypeDef *spix);
void     LL_SPI_EnableIT_OVR(SPI_TypeDef *spix);
void     LL_SPI_DisableIT_OVR(SPI_TypeDef *spix);
void     LL_SPI_EnableIT_FRE(SPI_TypeDef *spix);
void     LL_SPI_DisableIT_FRE(SPI_TypeDef *spix);
void     LL_SPI_EnableIT_MODF(SPI_TypeDef *spix);
void     LL_SPI_DisableIT_MODF(SPI_TypeDef *spix);
void     LL_SPI_EnableDMAReq_TX(SPI_TypeDef *spix);
void     LL_SPI_DisableDMAReq_TX(SPI_TypeDef *spix);
void     LL_SPI_EnableDMAReq_RX(SPI_TypeDef *spix);
void     LL_SPI_DisableDMAReq_RX(SPI_TypeDef *spix);
uintptr_t LL_SPI_DMA_GetTxRegAddr(const SPI_TypeDef *spix);
uintptr_t LL_SPI_DMA_GetRxRegAddr(const SPI_TypeDef *spix);

#ifndef SPI_CR1_CSTART
#  define SPI_CR1_CSTART UINT32_C(0x00000200)
#endif
#ifndef SPI_CR1_CSUSP
#  define SPI_CR1_CSUSP  UINT32_C(0x00000400)
#endif
#ifndef SPI_SR_SUSP
#  define SPI_SR_SUSP    UINT32_C(0x00000800)
#endif

#ifndef LL_SPI_IsActiveFlag_SUSP
static inline uint32_t LL_SPI_IsActiveFlag_SUSP(const SPI_TypeDef *spix)
{
  return (spix != NULL && (spix->SR & SPI_SR_SUSP) != 0u) ? 1u : 0u;
}
#endif

#ifndef LL_SPI_IsActiveMasterTransfer
static inline uint32_t LL_SPI_IsActiveMasterTransfer(const SPI_TypeDef *spix)
{
  return (spix != NULL && (spix->CR1 & SPI_CR1_CSTART) != 0u) ? 1u : 0u;
}
#endif

#ifndef LL_SPI_SuspendMasterTransfer
static inline void LL_SPI_SuspendMasterTransfer(SPI_TypeDef *spix)
{
  if (spix != NULL)
    {
      spix->CR1 |= SPI_CR1_CSUSP;
      spix->CR1 &= ~SPI_CR1_CSTART;
      spix->SR  |= SPI_SR_SUSP;
    }
}
#endif

#endif /* __H7_MOCK_STM32H7XX_LL_SPI_H */
