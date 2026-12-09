#ifndef __H7_MOCK_STM32H7XX_LL_PWR_H
#define __H7_MOCK_STM32H7XX_LL_PWR_H

#include <stdint.h>

#define LL_PWR_LDO_SUPPLY              UINT32_C(0x00000002)
#define LL_PWR_EXTERNAL_SOURCE_SUPPLY  UINT32_C(0x00000001)

void     LL_PWR_ConfigSupply(uint32_t supply);
uint32_t LL_PWR_GetSupply(void);
uint32_t LL_PWR_IsActiveFlag_ACTVOS(void);
uint32_t LL_PWR_IsEnabledBkUpAccess(void);

#endif /* __H7_MOCK_STM32H7XX_LL_PWR_H */
