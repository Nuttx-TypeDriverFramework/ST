#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_CMSIS_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_CMSIS_H

/* Include <stddef.h> and <stdint.h> first so NuttX <sys/types.h> and
 * <nuttx/compiler.h> finish using FAR before we shield CMSIS `FAR` & `UNUSED`.
 */
#include <stddef.h>
#include <stdint.h>

#ifdef UNUSED
#  undef UNUSED
#endif
#define UNUSED(x) ((void)(x))

#ifdef FAR
#  undef FAR
#  include <stm32h7xx_hal.h>
#  define FAR
#else
#  include <stm32h7xx_hal.h>
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_CMSIS_H */
