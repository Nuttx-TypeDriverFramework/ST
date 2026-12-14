#ifndef __H7_MOCK_STM32H7XX_LL_WWDG_H
#define __H7_MOCK_STM32H7XX_LL_WWDG_H

#include <stm32h7_cmsis.h>

#ifndef H7_MOCK_CUSTOM_LL_WWDG
static inline uint32_t LL_WWDG_IsActiveFlag_EWKUP(const WWDG_TypeDef *inst)
{
  return inst->SR & UINT32_C(1);
}
#endif /* !H7_MOCK_CUSTOM_LL_WWDG */

#endif /* __H7_MOCK_STM32H7XX_LL_WWDG_H */
