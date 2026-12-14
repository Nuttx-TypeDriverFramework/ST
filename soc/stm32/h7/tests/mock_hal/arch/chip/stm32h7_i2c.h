#ifndef __H7_MOCK_ARCH_CHIP_STM32H7_I2C_H
#define __H7_MOCK_ARCH_CHIP_STM32H7_I2C_H

#include <stm32h7xx_hal.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef __H7_MOCK_I2C_TYPEDEFS
#define __H7_MOCK_I2C_TYPEDEFS

typedef struct
{
  volatile uint32_t CR1;
  volatile uint32_t CR2;
  volatile uint32_t TIMINGR;
  volatile uint32_t ISR;
  volatile uint32_t ICR;
  volatile uint32_t RXDR;
  volatile uint32_t TXDR;
} I2C_TypeDef;

typedef struct
{
  uint32_t Timing;
  uint32_t OwnAddress1;
  uint32_t AddressingMode;
  uint32_t DualAddressMode;
  uint32_t OwnAddress2;
  uint32_t OwnAddress2Masks;
  uint32_t GeneralCallMode;
  uint32_t NoStretchMode;
} I2C_InitTypeDef;

typedef struct
{
  I2C_TypeDef    *Instance;
  I2C_InitTypeDef Init;
} I2C_HandleTypeDef;

#define I2C_ADDRESSINGMODE_7BIT    UINT32_C(0x00000001)
#define I2C_DUALADDRESS_DISABLE    UINT32_C(0x00000000)
#define I2C_OA2_NOMASK             UINT32_C(0x00000000)
#define I2C_GENERALCALL_DISABLE    UINT32_C(0x00000000)
#define I2C_NOSTRETCH_DISABLE      UINT32_C(0x00000000)
#define I2C_ANALOGFILTER_ENABLE    UINT32_C(0x00000000)
#define I2C_ANALOGFILTER_DISABLE   UINT32_C(0x00001000)

#define I2C_FASTMODEPLUS_PB6       UINT32_C(0x00000001)
#define I2C_FASTMODEPLUS_PB7       UINT32_C(0x00000002)
#define I2C_FASTMODEPLUS_PB8       UINT32_C(0x00000004)
#define I2C_FASTMODEPLUS_PB9       UINT32_C(0x00000008)
#define I2C_FASTMODEPLUS_I2C1      UINT32_C(0x00000010)
#define I2C_FASTMODEPLUS_I2C2      UINT32_C(0x00000020)
#define I2C_FASTMODEPLUS_I2C3      UINT32_C(0x00000040)
#define I2C_FASTMODEPLUS_I2C4      UINT32_C(0x00000080)
#define I2C_FASTMODEPLUS_I2C5      UINT32_C(0x00000100)

#define I2C_ISR_TXE                UINT32_C(0x00000001)
#define I2C_ISR_TXIS               UINT32_C(0x00000002)
#define I2C_ISR_RXNE               UINT32_C(0x00000004)
#define I2C_ISR_NACKF              UINT32_C(0x00000010)
#define I2C_ISR_STOPF              UINT32_C(0x00000020)
#define I2C_ISR_TC                 UINT32_C(0x00000040)
#define I2C_ISR_TCR                UINT32_C(0x00000080)
#define I2C_ISR_BERR               UINT32_C(0x00000100)
#define I2C_ISR_ARLO               UINT32_C(0x00000200)
#define I2C_ISR_OVR                UINT32_C(0x00000400)
#define I2C_ISR_BUSY               UINT32_C(0x00008000)

#ifndef I2C1_EV_IRQn
#  define I2C1_EV_IRQn             ((IRQn_Type)31)
#  define I2C1_ER_IRQn             ((IRQn_Type)32)
#  define I2C2_EV_IRQn             ((IRQn_Type)33)
#  define I2C2_ER_IRQn             ((IRQn_Type)34)
#  define I2C3_EV_IRQn             ((IRQn_Type)72)
#  define I2C3_ER_IRQn             ((IRQn_Type)73)
#  define I2C4_EV_IRQn             ((IRQn_Type)95)
#  define I2C4_ER_IRQn             ((IRQn_Type)96)
#endif

#ifndef H7_MOCK_CUSTOM_HAL_I2C
HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef HAL_I2CEx_ConfigAnalogFilter(I2C_HandleTypeDef *hi2c,
                                               uint32_t analog_filter);
HAL_StatusTypeDef HAL_I2CEx_ConfigDigitalFilter(I2C_HandleTypeDef *hi2c,
                                                uint32_t digital_filter);
#endif

#endif /* __H7_MOCK_I2C_TYPEDEFS */

/* Expand priv_storage for 64-bit host tests while keeping real driver config. */
#define stm32h7_i2c_priv_storage stm32h7_i2c_priv_storage_arm32
#include <stm32h7_i2c.h>
#undef stm32h7_i2c_priv_storage

typedef struct stm32h7_i2c_priv_storage
{
  _Alignas(8) uint8_t opaque[384];
} stm32h7_i2c_priv_storage;

#ifdef __cplusplus
}
#endif

#endif /* __H7_MOCK_ARCH_CHIP_STM32H7_I2C_H */
