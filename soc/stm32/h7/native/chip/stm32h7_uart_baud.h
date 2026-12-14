/* Shared STM32H7 USART / LPUART prescaler & baudrate solver (internal) */
#ifndef __MODULES_ST_STM32H7_CHIP_STM32H7_UART_BAUD_H
#define __MODULES_ST_STM32H7_CHIP_STM32H7_UART_BAUD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct stm32h7_uart_presc_entry
{
  uint32_t presc_code; /* 0..11: matches HAL UART / LL USART / LL LPUART PRESC */
  uint16_t div_factor;
} stm32h7_uart_presc_entry;

static const stm32h7_uart_presc_entry k_stm32h7_uart_presc[12] =
{
  { 0u,   1u   },
  { 1u,   2u   },
  { 2u,   4u   },
  { 3u,   6u   },
  { 4u,   8u   },
  { 5u,   10u  },
  { 6u,   12u  },
  { 7u,   16u  },
  { 8u,   32u  },
  { 9u,   64u  },
  { 10u,  128u },
  { 11u,  256u }
};

/* Solve minimum legal USART/LPUART prescaler (OVERSAMPLING=16 for USART).
 * When max_err_denom > 0 (e.g. 50u for <= 2% error), enforces
 * |real_baud - baudrate| * max_err_denom <= baudrate.
 */
static inline bool stm32h7_uart_solve_baud(uint32_t ker_hz,
                                           uint32_t baudrate,
                                           bool is_lpuart,
                                           uint32_t max_err_denom,
                                           uint32_t *out_presc_code,
                                           uint32_t *out_real_baud)
{
  size_t idx;

  if (ker_hz == 0u || baudrate == 0u)
    {
      return false;
    }

  for (idx = 0u;
       idx < sizeof(k_stm32h7_uart_presc) / sizeof(k_stm32h7_uart_presc[0]);
       idx++)
    {
      uint32_t ker_pres = ker_hz / k_stm32h7_uart_presc[idx].div_factor;
      uint64_t brr;
      uint64_t real_b;
      uint64_t err_b;

      if (ker_pres == 0u)
        {
          break;
        }

      if (is_lpuart)
        {
          if ((uint64_t)ker_pres < UINT64_C(3) * baudrate ||
              (uint64_t)ker_pres > UINT64_C(4096) * baudrate)
            {
              continue;
            }

          brr = (UINT64_C(256) * ker_pres + (uint64_t)(baudrate / 2u)) /
                baudrate;
          if (brr < UINT64_C(0x300) || brr > UINT64_C(0xFFFFF))
            {
              continue;
            }

          real_b = (UINT64_C(256) * ker_pres + brr / 2u) / brr;
        }
      else
        {
          brr = ((uint64_t)ker_pres + (uint64_t)(baudrate / 2u)) / baudrate;
          if (brr < UINT64_C(16) || brr > UINT64_C(65535))
            {
              continue;
            }

          real_b = ((uint64_t)ker_pres + brr / 2u) / brr;
        }

      err_b = real_b > baudrate ? (real_b - baudrate) : (baudrate - real_b);
      if (max_err_denom > 0u && err_b * max_err_denom > baudrate)
        {
          continue;
        }

      if (out_presc_code != NULL)
        {
          *out_presc_code = k_stm32h7_uart_presc[idx].presc_code;
        }

      if (out_real_baud != NULL)
        {
          *out_real_baud = (uint32_t)real_b;
        }

      return true;
    }

  return false;
}

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_CHIP_STM32H7_UART_BAUD_H */
