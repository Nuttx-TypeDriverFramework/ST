#ifndef __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_BUS_IRQ_MAP_H
#define __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_BUS_IRQ_MAP_H

#include <arch/chip/stm32h7_variant.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(USART1)
#  define STM32H7_BIRQ_USART1 1
#else
#  define STM32H7_BIRQ_USART1 0
#endif
#if defined(USART2)
#  define STM32H7_BIRQ_USART2 1
#else
#  define STM32H7_BIRQ_USART2 0
#endif
#if defined(USART3)
#  define STM32H7_BIRQ_USART3 1
#else
#  define STM32H7_BIRQ_USART3 0
#endif
#if defined(UART4)
#  define STM32H7_BIRQ_UART4 1
#else
#  define STM32H7_BIRQ_UART4 0
#endif
#if defined(UART5)
#  define STM32H7_BIRQ_UART5 1
#else
#  define STM32H7_BIRQ_UART5 0
#endif
#if defined(USART6)
#  define STM32H7_BIRQ_USART6 1
#else
#  define STM32H7_BIRQ_USART6 0
#endif
#if defined(UART7)
#  define STM32H7_BIRQ_UART7 1
#else
#  define STM32H7_BIRQ_UART7 0
#endif
#if defined(UART8)
#  define STM32H7_BIRQ_UART8 1
#else
#  define STM32H7_BIRQ_UART8 0
#endif
#if defined(UART9)
#  define STM32H7_BIRQ_UART9 1
#else
#  define STM32H7_BIRQ_UART9 0
#endif
#if defined(USART10)
#  define STM32H7_BIRQ_USART10 1
#else
#  define STM32H7_BIRQ_USART10 0
#endif
#if defined(LPUART1)
#  define STM32H7_BIRQ_LPUART1 1
#else
#  define STM32H7_BIRQ_LPUART1 0
#endif
#if defined(SPI1)
#  define STM32H7_BIRQ_SPI1 1
#else
#  define STM32H7_BIRQ_SPI1 0
#endif
#if defined(SPI2)
#  define STM32H7_BIRQ_SPI2 1
#else
#  define STM32H7_BIRQ_SPI2 0
#endif
#if defined(SPI3)
#  define STM32H7_BIRQ_SPI3 1
#else
#  define STM32H7_BIRQ_SPI3 0
#endif
#if defined(SPI4)
#  define STM32H7_BIRQ_SPI4 1
#else
#  define STM32H7_BIRQ_SPI4 0
#endif
#if defined(SPI5)
#  define STM32H7_BIRQ_SPI5 1
#else
#  define STM32H7_BIRQ_SPI5 0
#endif
#if defined(SPI6)
#  define STM32H7_BIRQ_SPI6 1
#else
#  define STM32H7_BIRQ_SPI6 0
#endif
#if defined(I2C1)
#  define STM32H7_BIRQ_I2C1 1
#else
#  define STM32H7_BIRQ_I2C1 0
#endif
#if defined(I2C2)
#  define STM32H7_BIRQ_I2C2 1
#else
#  define STM32H7_BIRQ_I2C2 0
#endif
#if defined(I2C3)
#  define STM32H7_BIRQ_I2C3 1
#else
#  define STM32H7_BIRQ_I2C3 0
#endif
#if defined(I2C4)
#  define STM32H7_BIRQ_I2C4 1
#else
#  define STM32H7_BIRQ_I2C4 0
#endif
#if defined(I2C5)
#  define STM32H7_BIRQ_I2C5 1
#else
#  define STM32H7_BIRQ_I2C5 0
#endif
#if defined(FDCAN1)
#  define STM32H7_BIRQ_FDCAN1 1
#else
#  define STM32H7_BIRQ_FDCAN1 0
#endif
#if defined(FDCAN2)
#  define STM32H7_BIRQ_FDCAN2 1
#else
#  define STM32H7_BIRQ_FDCAN2 0
#endif
#if defined(FDCAN3)
#  define STM32H7_BIRQ_FDCAN3 1
#else
#  define STM32H7_BIRQ_FDCAN3 0
#endif
#if defined(USB_OTG_HS)
#  define STM32H7_BIRQ_USB_OTG_HS 1
#else
#  define STM32H7_BIRQ_USB_OTG_HS 0
#endif
#if defined(USB_OTG_FS)
#  define STM32H7_BIRQ_USB_OTG_FS 1
#else
#  define STM32H7_BIRQ_USB_OTG_FS 0
#endif

#define STM32H7_BUS_IRQ_MAP_ENTRIES \
  (STM32H7_BIRQ_USART1 + STM32H7_BIRQ_USART2 + STM32H7_BIRQ_USART3 + \
   STM32H7_BIRQ_UART4 + STM32H7_BIRQ_UART5 + STM32H7_BIRQ_USART6 + \
   STM32H7_BIRQ_UART7 + STM32H7_BIRQ_UART8 + STM32H7_BIRQ_UART9 + \
   STM32H7_BIRQ_USART10 + STM32H7_BIRQ_LPUART1 + \
   STM32H7_BIRQ_SPI1 + STM32H7_BIRQ_SPI2 + STM32H7_BIRQ_SPI3 + \
   STM32H7_BIRQ_SPI4 + STM32H7_BIRQ_SPI5 + STM32H7_BIRQ_SPI6 + \
   STM32H7_BIRQ_I2C1 + STM32H7_BIRQ_I2C2 + STM32H7_BIRQ_I2C3 + \
   STM32H7_BIRQ_I2C4 + STM32H7_BIRQ_I2C5 + \
   STM32H7_BIRQ_FDCAN1 + STM32H7_BIRQ_FDCAN2 + STM32H7_BIRQ_FDCAN3 + \
   STM32H7_BIRQ_USB_OTG_HS + STM32H7_BIRQ_USB_OTG_FS)

#if defined(__NuttX__) && (STM32H7_BUS_IRQ_MAP_ENTRIES == 0)
#  error "stm32h7_bus_irq_map.h: no CMSIS peripheral macros visible"
#endif

static inline bool stm32h7_periph_expected_irqn(uintptr_t reg_base,
                                                IRQn_Type *out_irqn,
                                                IRQn_Type *out_err_irqn)
{
  if (out_irqn == NULL)
    {
      return false;
    }

  if (out_err_irqn == NULL)
    {
#if defined(USART1)
      if (reg_base == (uintptr_t)USART1)
        {
          *out_irqn = USART1_IRQn;
          return true;
        }
#endif
#if defined(USART2)
      if (reg_base == (uintptr_t)USART2)
        {
          *out_irqn = USART2_IRQn;
          return true;
        }
#endif
#if defined(USART3)
      if (reg_base == (uintptr_t)USART3)
        {
          *out_irqn = USART3_IRQn;
          return true;
        }
#endif
#if defined(UART4)
      if (reg_base == (uintptr_t)UART4)
        {
          *out_irqn = UART4_IRQn;
          return true;
        }
#endif
#if defined(UART5)
      if (reg_base == (uintptr_t)UART5)
        {
          *out_irqn = UART5_IRQn;
          return true;
        }
#endif
#if defined(USART6)
      if (reg_base == (uintptr_t)USART6)
        {
          *out_irqn = USART6_IRQn;
          return true;
        }
#endif
#if defined(UART7)
      if (reg_base == (uintptr_t)UART7)
        {
          *out_irqn = UART7_IRQn;
          return true;
        }
#endif
#if defined(UART8)
      if (reg_base == (uintptr_t)UART8)
        {
          *out_irqn = UART8_IRQn;
          return true;
        }
#endif
#if defined(UART9)
      if (reg_base == (uintptr_t)UART9)
        {
          *out_irqn = UART9_IRQn;
          return true;
        }
#endif
#if defined(USART10)
      if (reg_base == (uintptr_t)USART10)
        {
          *out_irqn = USART10_IRQn;
          return true;
        }
#endif
#if defined(LPUART1)
      if (reg_base == (uintptr_t)LPUART1)
        {
          *out_irqn = LPUART1_IRQn;
          return true;
        }
#endif
#if defined(SPI1)
      if (reg_base == (uintptr_t)SPI1)
        {
          *out_irqn = SPI1_IRQn;
          return true;
        }
#endif
#if defined(SPI2)
      if (reg_base == (uintptr_t)SPI2)
        {
          *out_irqn = SPI2_IRQn;
          return true;
        }
#endif
#if defined(SPI3)
      if (reg_base == (uintptr_t)SPI3)
        {
          *out_irqn = SPI3_IRQn;
          return true;
        }
#endif
#if defined(SPI4)
      if (reg_base == (uintptr_t)SPI4)
        {
          *out_irqn = SPI4_IRQn;
          return true;
        }
#endif
#if defined(SPI5)
      if (reg_base == (uintptr_t)SPI5)
        {
          *out_irqn = SPI5_IRQn;
          return true;
        }
#endif
#if defined(SPI6)
      if (reg_base == (uintptr_t)SPI6)
        {
          *out_irqn = SPI6_IRQn;
          return true;
        }
#endif
#if defined(FDCAN1)
      if (reg_base == (uintptr_t)FDCAN1)
        {
          *out_irqn = FDCAN1_IT0_IRQn;
          return true;
        }
#endif
#if defined(FDCAN2)
      if (reg_base == (uintptr_t)FDCAN2)
        {
          *out_irqn = FDCAN2_IT0_IRQn;
          return true;
        }
#endif
#if defined(FDCAN3)
      if (reg_base == (uintptr_t)FDCAN3)
        {
          *out_irqn = FDCAN3_IT0_IRQn;
          return true;
        }
#endif
#if defined(USB_OTG_HS)
      if (reg_base == (uintptr_t)USB_OTG_HS)
        {
          *out_irqn = OTG_HS_IRQn;
          return true;
        }
#endif
#if defined(USB_OTG_FS)
      if (reg_base == (uintptr_t)USB_OTG_FS)
        {
          *out_irqn = OTG_FS_IRQn;
          return true;
        }
#endif
    }
  else
    {
#if defined(I2C1)
      if (reg_base == (uintptr_t)I2C1)
        {
          *out_irqn     = I2C1_EV_IRQn;
          *out_err_irqn = I2C1_ER_IRQn;
          return true;
        }
#endif
#if defined(I2C2)
      if (reg_base == (uintptr_t)I2C2)
        {
          *out_irqn     = I2C2_EV_IRQn;
          *out_err_irqn = I2C2_ER_IRQn;
          return true;
        }
#endif
#if defined(I2C3)
      if (reg_base == (uintptr_t)I2C3)
        {
          *out_irqn     = I2C3_EV_IRQn;
          *out_err_irqn = I2C3_ER_IRQn;
          return true;
        }
#endif
#if defined(I2C4)
      if (reg_base == (uintptr_t)I2C4)
        {
          *out_irqn     = I2C4_EV_IRQn;
          *out_err_irqn = I2C4_ER_IRQn;
          return true;
        }
#endif
#if defined(I2C5)
      if (reg_base == (uintptr_t)I2C5)
        {
          *out_irqn     = I2C5_EV_IRQn;
          *out_err_irqn = I2C5_ER_IRQn;
          return true;
        }
#endif
    }

  (void)reg_base;
  return false;
}

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_BUS_IRQ_MAP_H */
