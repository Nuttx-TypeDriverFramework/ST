#ifndef __MODULES_ST_STM32H7_INCLUDE_IRQ_H
#define __MODULES_ST_STM32H7_INCLUDE_IRQ_H

#ifdef __NuttX__
#  include <nuttx/config.h>
#endif
#include <arch/armv7-m/irq_number.h>

#if defined(CONFIG_STM32H7_EXT_IRQ_COUNT)
#  define STM32H7_EXT_IRQ_COUNT CONFIG_STM32H7_EXT_IRQ_COUNT
#elif !defined(__NuttX__) && defined(STM32H723xx)
#  define STM32H7_EXT_IRQ_COUNT 163 /* Host standalone mock fallback only */
#elif !defined(__NuttX__) && defined(STM32H743xx)
#  define STM32H7_EXT_IRQ_COUNT 150 /* Host standalone mock fallback only */
#else
#  error "CONFIG_STM32H7_EXT_IRQ_COUNT must be exported by CSConfig"
#endif

#ifndef ARMV7M_IRQ_EXTINT
#  define ARMV7M_IRQ_EXTINT NVIC_IRQ_FIRST
#endif

#define NR_IRQS ARMV7M_IRQ_NUMBER(STM32H7_EXT_IRQ_COUNT)

#endif /* __MODULES_ST_STM32H7_INCLUDE_IRQ_H */
