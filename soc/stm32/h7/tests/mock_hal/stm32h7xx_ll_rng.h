#ifndef __H7_MOCK_STM32H7XX_LL_RNG_H
#define __H7_MOCK_STM32H7XX_LL_RNG_H

#include <stm32h7_cmsis.h>

#ifndef LL_RNG_IsActiveFlag_DRDY
static inline uint32_t LL_RNG_IsActiveFlag_DRDY(const RNG_TypeDef *rngx)
{
  return ((rngx->SR & RNG_SR_DRDY) != 0u) ? 1u : 0u;
}
#endif

#ifndef LL_RNG_IsActiveFlag_CECS
static inline uint32_t LL_RNG_IsActiveFlag_CECS(const RNG_TypeDef *rngx)
{
  return ((rngx->SR & RNG_SR_CECS) != 0u) ? 1u : 0u;
}
#endif

#ifndef LL_RNG_IsActiveFlag_SECS
static inline uint32_t LL_RNG_IsActiveFlag_SECS(const RNG_TypeDef *rngx)
{
  return ((rngx->SR & RNG_SR_SECS) != 0u) ? 1u : 0u;
}
#endif

#ifndef LL_RNG_IsActiveFlag_CEIS
static inline uint32_t LL_RNG_IsActiveFlag_CEIS(const RNG_TypeDef *rngx)
{
  return ((rngx->SR & RNG_SR_CEIS) != 0u) ? 1u : 0u;
}
#endif

#ifndef LL_RNG_IsActiveFlag_SEIS
static inline uint32_t LL_RNG_IsActiveFlag_SEIS(const RNG_TypeDef *rngx)
{
  return ((rngx->SR & RNG_SR_SEIS) != 0u) ? 1u : 0u;
}
#endif

#ifndef LL_RNG_ReadRandData32
static inline uint32_t LL_RNG_ReadRandData32(const RNG_TypeDef *rngx)
{
  return rngx->DR;
}
#endif

#endif /* __H7_MOCK_STM32H7XX_LL_RNG_H */
