#ifdef _WIN32
#  ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#  endif
#  include <Windows.h>
#else
#  include <pthread.h>
#  include <unistd.h>
#endif

#include "h7_test_common.h"

#include <nuttx/arch.h>
#include <nuttx/semaphore.h>
#include <nuttx/typed/backend/adc.h>
#include <nuttx/typed/backend/can.h>
#include <nuttx/typed/backend/dac.h>
#include <nuttx/typed/backend/display.h>
#include <nuttx/typed/backend/mtd.h>
#include <nuttx/typed/backend/rng.h>
#include <nuttx/typed/backend/rtc.h>
#include <nuttx/typed/backend/spi.h>
#include <nuttx/typed/backend/uart.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/provider.h>
#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_gpio.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_syscfg.h>
#include <arch/chip/stm32h7_tim.h>
#include <arch/chip/stm32h7_uart_early.h>
#include <arch/chip/stm32h7_variant.h>
#include <stm32h7xx_ll_dac.h>
#include <stm32h7xx_ll_pwr.h>
#include <stm32h7xx_ll_rcc.h>
#include <stm32h7xx_ll_rtc.h>
#include <stm32h7xx_ll_spi.h>

#include <stdlib.h>
#include <string.h>

/* Mock peripheral register instances */
FDCAN_GlobalTypeDef  g_mock_fdcan1;
FDCAN_GlobalTypeDef  g_mock_fdcan2;
FDCAN_GlobalTypeDef  g_mock_fdcan3;
MDMA_TypeDef         g_mock_mdma;
MDMA_Channel_TypeDef g_mock_mdma_ch[16];
DMA_TypeDef          g_mock_dma1;
DMA_TypeDef          g_mock_dma2;
BDMA_TypeDef         g_mock_bdma;
RNG_TypeDef          g_mock_rng;
LTDC_TypeDef         g_mock_ltdc;
GPV_TypeDef          g_mock_gpv;
ADC_TypeDef          g_mock_adc1;
ADC_TypeDef          g_mock_adc2;
ADC_TypeDef          g_mock_adc3;
ADC_Common_TypeDef   g_mock_adc12_common;
ADC_Common_TypeDef   g_mock_adc3_common;
DAC_TypeDef          g_mock_dac1;
RTC_TypeDef          g_mock_rtc;
SYSCFG_TypeDef       g_mock_syscfg;
CRS_TypeDef          g_mock_crs;
FMC_Bank5_6_TypeDef  g_mock_fmc_sdram;

const uint16_t g_mock_vrefint_cal = 1500u;
const uint16_t g_mock_ts_cal1     = 12000u;
const uint16_t g_mock_ts_cal2     = 16000u;

h7_mock_env g_h7_mock;

static uint32_t g_mock_tick = 1u;
static uint32_t g_mock_pll3r_div = 10u;
static bool     g_mock_pll3_ready = true;
static bool     g_mock_pll3r_enabled = true;
static uint32_t g_mock_rtc_bkp[32];

void h7_mock_env_reset(void)
{
  memset(&g_h7_mock, 0, sizeof(g_h7_mock));
  memset(&g_mock_fdcan1, 0, sizeof(g_mock_fdcan1));
  memset(&g_mock_fdcan2, 0, sizeof(g_mock_fdcan2));
  memset(&g_mock_fdcan3, 0, sizeof(g_mock_fdcan3));
  memset(&g_mock_mdma, 0, sizeof(g_mock_mdma));
  memset(g_mock_mdma_ch, 0, sizeof(g_mock_mdma_ch));
  memset(&g_mock_dma1, 0, sizeof(g_mock_dma1));
  memset(&g_mock_dma2, 0, sizeof(g_mock_dma2));
  memset(&g_mock_bdma, 0, sizeof(g_mock_bdma));
  memset(&g_mock_rng, 0, sizeof(g_mock_rng));
  memset(&g_mock_ltdc, 0, sizeof(g_mock_ltdc));
  memset(&g_mock_gpv, 0, sizeof(g_mock_gpv));
  memset(&g_mock_adc1, 0, sizeof(g_mock_adc1));
  memset(&g_mock_adc2, 0, sizeof(g_mock_adc2));
  memset(&g_mock_adc3, 0, sizeof(g_mock_adc3));
  memset(&g_mock_adc12_common, 0, sizeof(g_mock_adc12_common));
  memset(&g_mock_adc3_common, 0, sizeof(g_mock_adc3_common));
  memset(&g_mock_dac1, 0, sizeof(g_mock_dac1));
  memset(&g_mock_rtc, 0, sizeof(g_mock_rtc));
  memset(&g_mock_syscfg, 0, sizeof(g_mock_syscfg));
  memset(&g_mock_crs, 0, sizeof(g_mock_crs));
  memset(&g_mock_fmc_sdram, 0, sizeof(g_mock_fmc_sdram));
  memset(g_mock_rtc_bkp, 0, sizeof(g_mock_rtc_bkp));

  g_h7_mock.rev_id        = UINT32_C(0x2003);
  g_h7_mock.pwr_scuen     = 1u;
  g_h7_mock.pwr_actvos    = 1u;
  g_h7_mock.pwr_vos_scale = PWR_REGULATOR_VOLTAGE_SCALE0;
  g_h7_mock.clk_rate_hz   = UINT64_C(48000000);
  g_h7_mock.rtc_lse_ready     = 1u;
  g_h7_mock.rtc_lsi_ready     = 1u;
  g_h7_mock.rtc_shadow_year   = 26u;
  g_h7_mock.rtc_shadow_month  = 1u;
  g_h7_mock.rtc_shadow_day    = 1u;
  g_h7_mock.rtc_shadow_subsec = 255u;
  g_mock_pll3r_div            = 10u;
  g_mock_pll3_ready       = true;
  g_mock_pll3r_enabled    = true;
}

int h7_test_record_sem_protocol(sem_t *sem, int protocol)
{
  if (protocol == SEM_PRIO_NONE)
    {
      g_h7_mock.sem_prio_none_calls++;
      g_h7_mock.sem_prio_none_last = sem;
    }

  return nxsem_set_protocol(sem, protocol);
}

/* ==================== Portable Thread Helpers ==================== */
typedef struct h7_thread_ctx
{
  h7_thread_fn fn;
  void        *arg;
} h7_thread_ctx;

#ifdef _WIN32
static DWORD WINAPI h7_win32_trampoline(LPVOID param)
{
  h7_thread_ctx *ctx = (h7_thread_ctx *)param;
  h7_thread_fn fn = ctx->fn;
  void *arg = ctx->arg;
  free(ctx);
  fn(arg);
  return 0u;
}

bool h7_thread_start(h7_thread *t, h7_thread_fn fn, void *arg)
{
  h7_thread_ctx *ctx = (h7_thread_ctx *)malloc(sizeof(*ctx));
  HANDLE h;

  if (ctx == NULL)
    {
      return false;
    }

  ctx->fn = fn;
  ctx->arg = arg;
  h = CreateThread(NULL, 0u, h7_win32_trampoline, ctx, 0u, NULL);
  if (h == NULL)
    {
      free(ctx);
      return false;
    }

  t->handle = (void *)h;
  return true;
}

void h7_thread_join(h7_thread *t)
{
  if (t != NULL && t->handle != NULL)
    {
      WaitForSingleObject((HANDLE)t->handle, INFINITE);
      CloseHandle((HANDLE)t->handle);
      t->handle = NULL;
    }
}

void h7_sleep_ms(uint32_t ms)
{
  Sleep(ms);
}
#else
static void *h7_posix_trampoline(void *param)
{
  h7_thread_ctx *ctx = (h7_thread_ctx *)param;
  h7_thread_fn fn = ctx->fn;
  void *arg = ctx->arg;
  free(ctx);
  fn(arg);
  return NULL;
}

bool h7_thread_start(h7_thread *t, h7_thread_fn fn, void *arg)
{
  h7_thread_ctx *ctx = (h7_thread_ctx *)malloc(sizeof(*ctx));
  pthread_t *pt = (pthread_t *)malloc(sizeof(*pt));

  if (ctx == NULL || pt == NULL)
    {
      free(ctx);
      free(pt);
      return false;
    }

  ctx->fn = fn;
  ctx->arg = arg;
  if (pthread_create(pt, NULL, h7_posix_trampoline, ctx) != 0)
    {
      free(ctx);
      free(pt);
      return false;
    }

  t->handle = pt;
  return true;
}

void h7_thread_join(h7_thread *t)
{
  if (t != NULL && t->handle != NULL)
    {
      pthread_t *pt = (pthread_t *)t->handle;
      (void)pthread_join(*pt, NULL);
      free(pt);
      t->handle = NULL;
    }
}

void h7_sleep_ms(uint32_t ms)
{
  (void)usleep(ms * 1000u);
}
#endif

/* ==================== NuttX Platform & Provider Stubs ==================== */
void up_udelay(uint32_t us)
{
  g_h7_mock.udelay_calls++;
  g_h7_mock.last_udelay_us = us;
  if (g_h7_mock.on_udelay != NULL)
    {
      g_h7_mock.on_udelay(us);
    }
}

uint32_t HAL_GetTick(void)
{
  return g_mock_tick++;
}

uint32_t HAL_GetREVID(void)
{
  return (g_h7_mock.rev_id != 0u) ? g_h7_mock.rev_id : UINT32_C(0x2003);
}

uint32_t HAL_PWREx_GetVoltageRange(void)
{
  return g_h7_mock.pwr_vos_scale;
}

uint32_t stm32h7_variant_active_vos(void)
{
  return HAL_PWREx_GetVoltageRange();
}

uint32_t stm32h7_variant_max_sdmmc_ker_hz(void)
{
  return UINT32_C(200000000);
}

void HAL_NVIC_DisableIRQ(IRQn_Type irqn) { (void)irqn; }
void HAL_NVIC_EnableIRQ(IRQn_Type irqn)  { (void)irqn; }
void NVIC_SetPendingIRQ(IRQn_Type irqn)  { (void)irqn; }

os_result os_device_clock_enable(const os_device_desc *dev)
{
  (void)dev;
  g_h7_mock.clk_enable_calls++;
  return OS_RESULT_OK;
}

void os_device_clock_disable(const os_device_desc *dev)
{
  g_h7_mock.clk_disable_calls++;
  if (g_h7_mock.on_clk_disable != NULL)
    {
      g_h7_mock.on_clk_disable(dev);
    }
}

os_result os_device_clock_rate_hz(const os_device_desc *dev,
                                  uint32_t index,
                                  uint64_t *out_hz)
{
  (void)dev;
  (void)index;
  if (out_hz == NULL)
    {
      return (os_result){ OS_INVALID_ARGUMENT, OS_DOMAIN_PLATFORM, 0u, 0u };
    }
  *out_hz = g_h7_mock.clk_rate_hz;
  return OS_RESULT_OK;
}

os_result os_device_irq_attach(const os_device_desc *dev,
                               uint32_t index,
                               os_irq_listener *listener)
{
  (void)dev;
  (void)index;
  (void)listener;
  g_h7_mock.irq_attach_calls++;
  return OS_RESULT_OK;
}

os_result os_device_irq_detach(const os_device_desc *dev, uint32_t index)
{
  (void)dev;
  (void)index;
  g_h7_mock.irq_detach_calls++;
  return OS_RESULT_OK;
}

os_result os_device_irq_enable(const os_device_desc *dev)
{
  (void)dev;
  g_h7_mock.irq_enable_calls++;
  return OS_RESULT_OK;
}

void os_device_irq_disable(const os_device_desc *dev)
{
  (void)dev;
  g_h7_mock.irq_disable_calls++;
}

os_result os_device_dma_reserve(const os_device_desc *dev)
{
  (void)dev;
  return OS_RESULT_OK;
}

void os_device_dma_release(const os_device_desc *dev)
{
  (void)dev;
}

os_result os_device_dma_token(const os_device_desc *dev,
                              uint32_t index,
                              os_dma_token *out_token)
{
  (void)dev;
  (void)index;
  if (out_token != NULL)
    {
      out_token->provider = NULL;
      out_token->slot = index;
    }
  return OS_RESULT_OK;
}

const os_device_desc *os_platform_chosen_console(void) { return NULL; }
uint32_t os_platform_device_count(void) { return 0u; }
const os_device_desc *os_platform_device_at(uint32_t idx) { (void)idx; return NULL; }

uint32_t os_dma_cache_line_bytes(void) { return 32u; }

os_result os_dma_prepare_rx(uint8_t master_id, uint8_t *buf, uint32_t len,
                            uint16_t align, bool allow_bounce,
                            os_dma_mapping *out_map)
{
  (void)master_id; (void)buf; (void)len; (void)align; (void)allow_bounce;
  if (out_map != NULL) { memset(out_map, 0, sizeof(*out_map)); }
  return OS_RESULT_OK;
}

os_result os_dma_mapping_get_info(const os_dma_mapping *map,
                                  os_dma_mapping_info *out_info)
{
  (void)map;
  if (out_info != NULL) { memset(out_info, 0, sizeof(*out_info)); }
  return OS_RESULT_OK;
}

os_result os_dma_mapping_complete(os_dma_mapping *map, uint32_t bytes, bool ok)
{
  (void)map; (void)bytes; (void)ok;
  return OS_RESULT_OK;
}

os_result os_dma_mapping_release(os_dma_mapping *map)
{
  (void)map;
  return OS_RESULT_OK;
}

/* ==================== STM32H7 Shared Provider Stubs ==================== */
static os_result mock_irq_enable(const struct stm32h7_irq_config *cfg)
{
  (void)cfg;
  g_h7_mock.irq_enable_calls++;
  return OS_RESULT_OK;
}

static os_result mock_irq_disable(const struct stm32h7_irq_config *cfg)
{
  (void)cfg;
  g_h7_mock.irq_disable_calls++;
  return OS_RESULT_OK;
}

static os_result mock_irq_attach(const struct stm32h7_irq_config *cfg,
                                 os_irq_listener *listener)
{
  (void)listener;
  g_h7_mock.irq_attach_calls++;
  if (g_h7_mock.on_irq_attach != NULL && cfg != NULL)
    {
      g_h7_mock.on_irq_attach(cfg->irqn, cfg->priority);
    }
  return OS_RESULT_OK;
}

OS_IRQ_PROVIDER(stm32h7_irq, struct stm32h7_irq_config,
                mock_irq_enable, mock_irq_disable, mock_irq_attach);

void stm32h7_irq_detach(IRQn_Type irqn)
{
  g_h7_mock.irq_detach_calls++;
  if (g_h7_mock.on_irq_detach != NULL)
    {
      g_h7_mock.on_irq_detach(irqn);
    }
}

os_result stm32h7_irq_attach_internal(const struct stm32h7_irq_config *hw,
                                      os_irq_listener *listener)
{
  return mock_irq_attach(hw, listener);
}

os_result stm32h7_irq_enable_internal(const struct stm32h7_irq_config *hw)
{
  return mock_irq_enable(hw);
}

os_result stm32h7_irq_disable_internal(const struct stm32h7_irq_config *hw)
{
  return mock_irq_disable(hw);
}

bool stm32h7_ll_bus_clock_control(uint8_t bus_group,
                                  uint32_t periph_mask,
                                  bool enable,
                                  bool pulse_reset)
{
  if (g_h7_mock.on_bus_clk_ctrl != NULL)
    {
      return g_h7_mock.on_bus_clk_ctrl(bus_group, periph_mask, enable, pulse_reset);
    }
  return true;
}

uint32_t HAL_RCC_GetHCLKFreq(void)    { return (uint32_t)g_h7_mock.clk_rate_hz; }
uint32_t stm32h7_adc_clock_hz(void)   { return 50000000u; }
uint32_t stm32h7_fdcan_clock_hz(void) { return 40000000u; }
os_result stm32h7_enable_io_compensation(void) { return OS_RESULT_OK; }

void stm32h7_early_uart_release(uintptr_t reg_base) { (void)reg_base; }
void stm32h7_early_uart_notify_driver_active(uintptr_t reg_base,
                                             uint32_t baudrate,
                                             uint8_t bus_group,
                                             uint32_t ll_bus_periph,
                                             bool is_chosen_console,
                                             bool active)
{
  (void)reg_base; (void)baudrate; (void)bus_group;
  (void)ll_bus_periph; (void)is_chosen_console; (void)active;
}

os_result stm32h7_gpio_write_claimed_pin(uint32_t port_index, uint32_t line, bool high)
{
  (void)port_index; (void)line; (void)high;
  return OS_RESULT_OK;
}

stm32h7_tim_host *stm32h7_tim_find_by_device(const os_device_desc *dev)
{
  return (stm32h7_tim_host *)(uintptr_t)dev;
}
bool stm32h7_tim_is_trgo_update(const stm32h7_tim_host *tim) { return tim != NULL; }
uint32_t stm32h7_tim_get_instance_number(const stm32h7_tim_host *tim) { (void)tim; return 6u; }
os_result stm32h7_tim_claim_trgo(stm32h7_tim_host *tim)
{
  (void)tim;
  return OS_RESULT_OK;
}
void stm32h7_tim_release_trgo(stm32h7_tim_host *tim)
{
  (void)tim;
}
os_result stm32h7_tim_trgo_start(stm32h7_tim_host *tim)
{
  (void)tim;
  if (g_h7_mock.dac_on_tim_start != NULL)
    {
      return g_h7_mock.dac_on_tim_start();
    }
  return OS_RESULT_OK;
}
os_result stm32h7_tim_trgo_stop(stm32h7_tim_host *tim)
{
  (void)tim;
  if (g_h7_mock.dac_on_tim_stop != NULL)
    {
      return g_h7_mock.dac_on_tim_stop();
    }
  return OS_RESULT_OK;
}

/* ==================== Typed Family Backend Stubs ==================== */
static int g_dummy_family_dev;

os_result os_can_register_device(const os_device_desc *dev, os_can_backend *hw)
{
  (void)dev;
  if (hw != NULL)
    {
      __atomic_store_n(&hw->owner,
                       (os_can_dev *)(void *)&g_dummy_family_dev,
                       __ATOMIC_RELEASE);
    }
  return OS_RESULT_OK;
}
void os_can_backend_notify_rx(os_can_dev *dev, const os_can_frame *frame)
{
  (void)dev; (void)frame;
  g_h7_mock.fdcan_rx_notify_calls++;
}
void os_can_backend_notify_tx_space(os_can_dev *dev, uint32_t n) { (void)dev; (void)n; }
void os_can_backend_notify_event(os_can_dev *dev, uint32_t ev) { (void)dev; (void)ev; }

os_result os_uart_register_device(const os_device_desc *dev, os_uart_backend *hw)
{
  (void)dev;
  if (hw != NULL)
    {
      __atomic_store_n(&hw->owner,
                       (os_uart_port *)(void *)&g_dummy_family_dev,
                       __ATOMIC_RELEASE);
    }
  return OS_RESULT_OK;
}
void os_uart_backend_rx_push(os_uart_port *p, const uint8_t *b, uint32_t n, uint32_t f)
{
  (void)p; (void)b; (void)n; (void)f;
}
void os_uart_backend_rx_event(os_uart_port *p, uint32_t f) { (void)p; (void)f; }
void os_uart_backend_tx_done(os_uart_port *p) { (void)p; }
void os_uart_backend_tx_error(os_uart_port *p, uint32_t s) { (void)p; (void)s; }

os_result os_spi_register_device(const os_device_desc *dev, os_spi_backend *hw)
{
  (void)dev;
  if (hw != NULL)
    {
      __atomic_store_n(&hw->owner,
                       (os_spi_bus *)(void *)&g_dummy_family_dev,
                       __ATOMIC_RELEASE);
    }
  return OS_RESULT_OK;
}
void os_spi_backend_transfer_done(os_spi_bus *bus, os_result status)
{
  (void)bus;
  g_h7_mock.spi_done_called = true;
  g_h7_mock.spi_done_status = status;
}

os_result os_rng_register_device(const os_device_desc *dev, os_rng_backend *b)
{
  (void)dev;
  if (b != NULL)
    {
      __atomic_store_n(&b->owner,
                       (struct os_rng_dev *)(void *)&g_dummy_family_dev,
                       __ATOMIC_RELEASE);
    }
  return OS_RESULT_OK;
}

os_result os_display_register_device(const os_device_desc *dev, os_display_backend *b)
{
  (void)dev;
  if (b != NULL)
    {
      __atomic_store_n(&b->owner,
                       (struct os_display_dev *)(void *)&g_dummy_family_dev,
                       __ATOMIC_RELEASE);
    }
  return OS_RESULT_OK;
}
void os_display_backend_on_vsync(os_display_backend *b) { (void)b; }
void os_display_backend_on_reload_done(os_display_backend *b) { (void)b; }
void os_display_backend_on_error(os_display_backend *b, bool fu, bool te)
{
  (void)b; (void)fu; (void)te;
}

os_result os_mtd_register_device(const os_device_desc *dev, os_mtd_backend *hw)
{
  (void)dev;
  if (hw != NULL)
    {
      __atomic_store_n(&hw->owner,
                       (os_mtd_port *)(void *)&g_dummy_family_dev,
                       __ATOMIC_RELEASE);
    }
  return OS_RESULT_OK;
}

os_result os_adc_register_device(const os_device_desc *dev, os_adc_backend *hw)
{
  (void)dev;
  if (hw != NULL)
    {
      __atomic_store_n(&hw->owner,
                       (os_adc_dev *)(void *)&g_dummy_family_dev,
                       __ATOMIC_RELEASE);
    }
  return OS_RESULT_OK;
}

bool os_adc_backend_is_cancelled(const os_adc_backend *hw)
{
  (void)hw;
  return __atomic_load_n(&g_h7_mock.adc_cancelled, __ATOMIC_SEQ_CST);
}

os_result os_dac_register_device(const os_device_desc *dev, os_dac_backend *hw)
{
  (void)dev;
  if (hw != NULL)
    {
      __atomic_store_n(&hw->owner,
                       (os_dac_dev *)(void *)&g_dummy_family_dev,
                       __ATOMIC_RELEASE);
    }
  return OS_RESULT_OK;
}
void os_dac_backend_notify_stream_event(os_dac_dev *dev, uint32_t ev) { (void)dev; (void)ev; }

os_result os_rtc_register_device(const os_device_desc *dev, os_rtc_backend *b)
{
  (void)dev;
  if (b != NULL)
    {
      __atomic_store_n(&b->owner,
                       (struct os_rtc_dev *)(void *)&g_dummy_family_dev,
                       __ATOMIC_RELEASE);
    }
  return OS_RESULT_OK;
}
void os_rtc_backend_on_alarm(os_rtc_backend *b, uint8_t id)
{
  (void)b;
  g_h7_mock.rtc_alarm_cb_calls++;
  g_h7_mock.rtc_alarm_cb_last_id = id;
}

static int64_t h7_mock_days_from_civil(uint16_t year, uint8_t month, uint8_t day)
{
  int64_t y = (int64_t)year - (month <= 2u ? 1 : 0);
  int64_t era = (y >= 0 ? y : y - 399) / 400;
  uint32_t yoe = (uint32_t)(y - era * 400);
  uint32_t mp = (uint32_t)(month > 2u ? (month - 3u) : (month + 9u));
  uint32_t doy = (153u * mp + 2u) / 5u + (uint32_t)day - 1u;
  uint32_t doe = yoe * 365u + yoe / 4u - yoe / 100u + doy;

  return era * INT64_C(146097) + (int64_t)doe - INT64_C(719468);
}

os_result os_rtc_time_to_unix(const os_rtc_time *t, int64_t *out_sec, uint32_t *out_ns)
{
  int64_t days;

  if (t == NULL || out_sec == NULL || t->year < 1970u ||
      t->month < 1u || t->month > 12u || t->day < 1u || t->day > 31u ||
      t->hour > 23u || t->minute > 59u || t->second > 59u)
    {
      return (os_result){ OS_INVALID_ARGUMENT, OS_DOMAIN_RTC, 0u, 0u };
    }

  days = h7_mock_days_from_civil(t->year, t->month, t->day);
  *out_sec = days * INT64_C(86400) +
             (int64_t)t->hour * INT64_C(3600) +
             (int64_t)t->minute * INT64_C(60) +
             (int64_t)t->second;
  if (out_ns != NULL)
    {
      *out_ns = t->subsec_ns;
    }
  return OS_RESULT_OK;
}

os_result os_rtc_unix_to_time(int64_t unix_sec, uint32_t ns, os_rtc_time *out)
{
  int64_t days;
  uint32_t rem;
  int64_t z;
  int64_t era;
  uint32_t doe;
  uint32_t yoe;
  int64_t y;
  uint32_t doy;
  uint32_t mp;
  uint32_t d;
  uint32_t m;

  if (out == NULL || unix_sec < 0)
    {
      return (os_result){ OS_INVALID_ARGUMENT, OS_DOMAIN_RTC, 0u, 0u };
    }

  days = unix_sec / INT64_C(86400);
  rem  = (uint32_t)(unix_sec % INT64_C(86400));
  z    = days + INT64_C(719468);
  era  = (z >= 0 ? z : z - 146096) / 146097;
  doe  = (uint32_t)(z - era * 146097);
  yoe  = (doe - doe / 1460u + doe / 36524u - doe / 146096u) / 365u;
  y    = (int64_t)yoe + era * 400;
  doy  = doe - (365u * yoe + yoe / 4u - yoe / 100u);
  mp   = (5u * doy + 2u) / 153u;
  d    = doy - (153u * mp + 2u) / 5u + 1u;
  m    = mp < 10u ? (mp + 3u) : (mp - 9u);
  y   += (m <= 2u) ? 1 : 0;

  memset(out, 0, sizeof(*out));
  out->year      = (uint16_t)y;
  out->month     = (uint8_t)m;
  out->day       = (uint8_t)d;
  out->hour      = (uint8_t)(rem / 3600u);
  out->minute    = (uint8_t)((rem % 3600u) / 60u);
  out->second    = (uint8_t)(rem % 60u);
  out->weekday   = (uint8_t)(((days + INT64_C(3)) % INT64_C(7)) + INT64_C(1));
  out->subsec_ns = ns;
  return OS_RESULT_OK;
}

/* ==================== Mock HAL / LL Functions ==================== */
uint32_t h7_mock_pwr_get_flag(uint32_t flag)
{
  if (flag == PWR_FLAG_SCUEN)
    {
      return g_h7_mock.pwr_scuen;
    }

  if (flag == PWR_FLAG_ACTVOSRDY)
    {
      return g_h7_mock.pwr_actvos;
    }

  return 0u;
}
void LL_PWR_ConfigSupply(uint32_t supply)
{
  g_h7_mock.pwr_supply = supply;
  g_h7_mock.pwr_config_calls++;
}
uint32_t LL_PWR_GetSupply(void)           { return g_h7_mock.pwr_supply; }
uint32_t LL_PWR_IsActiveFlag_ACTVOS(void) { return g_h7_mock.pwr_actvos; }
uint32_t LL_PWR_IsEnabledBkUpAccess(void) { return 1u; }
void HAL_PWR_EnableBkUpAccess(void)       {}

void HAL_RCCEx_GetPLL3ClockFreq(PLL3_ClocksTypeDef *pll3)
{
  if (pll3 != NULL) { pll3->PLL3_R_Frequency = 33000000u; }
}
uint32_t h7_mock_rcc_get_flag(uint32_t flag)
{
  if (flag == RCC_FLAG_LSIRDY) { return g_h7_mock.rtc_lsi_ready; }
  if (flag == RCC_FLAG_HSERDY) { return 1u; }
  return 0u;
}
void h7_mock_rcc_lsi_enable(void) { g_h7_mock.rtc_lsi_ready = 1u; }
uint32_t h7_mock_rcc_get_rtc_source(void) { return g_h7_mock.rtc_source; }
void h7_mock_rcc_rtc_config(uint32_t src) { g_h7_mock.rtc_source = src & RCC_BDCR_RTCSEL; }
void h7_mock_rcc_rtc_enable(void) { g_h7_mock.rtc_enabled = 1u; }
void h7_mock_rcc_backup_reset(bool force) { if (force) { g_h7_mock.rtc_source = 0u; } }

uint32_t LL_RCC_PLL3_IsReady(void)     { return g_mock_pll3_ready ? 1u : 0u; }
uint32_t LL_RCC_PLL3R_IsEnabled(void)  { return g_mock_pll3r_enabled ? 1u : 0u; }
uint32_t LL_RCC_PLL3P_IsEnabled(void)  { return 0u; }
uint32_t LL_RCC_PLL3Q_IsEnabled(void)  { return 0u; }
uint32_t LL_RCC_PLL3_GetM(void)        { return 5u; }
uint32_t LL_RCC_PLL3_GetR(void)        { return g_mock_pll3r_div; }
void     LL_RCC_PLL3_Disable(void)     { g_mock_pll3_ready = false; }
void     LL_RCC_PLL3_SetR(uint32_t r)  { g_mock_pll3r_div = r; }
void     LL_RCC_PLL3R_Enable(void)     { g_mock_pll3r_enabled = true; }
void     LL_RCC_PLL3R_Disable(void)    { g_mock_pll3r_enabled = false; }
void     LL_RCC_PLL3_Enable(void)      { g_mock_pll3_ready = true; }
uint32_t LL_RCC_LSE_IsReady(void)      { return g_h7_mock.rtc_lse_ready; }
void     LL_RCC_LSE_Enable(void)       {}
void     LL_RCC_LSE_Disable(void)      {}
uint32_t LL_RCC_LSI_IsReady(void)      { return g_h7_mock.rtc_lsi_ready; }
void     LL_RCC_LSI_Enable(void)       { g_h7_mock.rtc_lsi_ready = 1u; }
uint32_t LL_RCC_IsEnabledRTC(void)     { return g_h7_mock.rtc_enabled; }

/* FDCAN HAL stubs */
HAL_StatusTypeDef HAL_FDCAN_Init(FDCAN_HandleTypeDef *h) { if (h) h->State = HAL_FDCAN_STATE_READY; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h) { if (h) h->State = HAL_FDCAN_STATE_BUSY; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *h) { if (h) h->State = HAL_FDCAN_STATE_READY; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h, uint32_t a, uint32_t b, uint32_t c, uint32_t d) { (void)h;(void)a;(void)b;(void)c;(void)d; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ConfigRxFifoOverwrite(FDCAN_HandleTypeDef *h, uint32_t a, uint32_t b) { (void)h;(void)a;(void)b; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_EnableISOMode(FDCAN_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_DisableISOMode(FDCAN_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ConfigTxDelayCompensation(FDCAN_HandleTypeDef *h, uint32_t a, uint32_t b) { (void)h;(void)a;(void)b; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_EnableTxDelayCompensation(FDCAN_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_DisableTxDelayCompensation(FDCAN_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ConfigTimestampCounter(FDCAN_HandleTypeDef *h, uint32_t a) { (void)h;(void)a; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_EnableTimestampCounter(FDCAN_HandleTypeDef *h, uint32_t a) { (void)h;(void)a; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ConfigInterruptLines(FDCAN_HandleTypeDef *h, uint32_t a, uint32_t b) { (void)h;(void)a;(void)b; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h, uint32_t a, uint32_t b) { (void)h;(void)a;(void)b; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_DeactivateNotification(FDCAN_HandleTypeDef *h, uint32_t a) { (void)h;(void)a; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *h, uint32_t a) { (void)h;(void)a; return HAL_OK; }
uint32_t          HAL_FDCAN_GetTxFifoFreeLevel(const FDCAN_HandleTypeDef *h) { (void)h; return 1u; }
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h, const FDCAN_TxHeaderTypeDef *hdr, const uint8_t *d) { (void)h;(void)hdr;(void)d; return HAL_OK; }
uint32_t          HAL_FDCAN_GetLatestTxFifoQRequestBuffer(const FDCAN_HandleTypeDef *h) { (void)h; return 1u; }
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h, const FDCAN_FilterTypeDef *f) { (void)h;(void)f; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_GetProtocolStatus(const FDCAN_HandleTypeDef *h, FDCAN_ProtocolStatusTypeDef *p) { (void)h;(void)p; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_GetErrorCounters(const FDCAN_HandleTypeDef *h, FDCAN_ErrorCountersTypeDef *e) { (void)h;(void)e; return HAL_OK; }

/* MDMA / DMA / UART / SPI HAL stubs */
void HAL_MDMA_IRQHandler(MDMA_HandleTypeDef *h) { (void)h; }
HAL_StatusTypeDef HAL_DMA_Init(DMA_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_DMA_DeInit(DMA_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_UART_DeInit(UART_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_UARTEx_SetTxFifoThreshold(UART_HandleTypeDef *h, uint32_t t) { (void)h;(void)t; return HAL_OK; }
HAL_StatusTypeDef HAL_UARTEx_SetRxFifoThreshold(UART_HandleTypeDef *h, uint32_t t) { (void)h;(void)t; return HAL_OK; }
HAL_StatusTypeDef HAL_UARTEx_EnableFifoMode(UART_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_UARTEx_DisableFifoMode(UART_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_SPI_Init(SPI_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_SPI_DeInit(SPI_HandleTypeDef *h) { (void)h; return HAL_OK; }

/* LL_SPI dispatch to test simulator */
void LL_SPI_Enable(SPI_TypeDef *s) { if (g_h7_mock.spi_ops && g_h7_mock.spi_ops->enable) g_h7_mock.spi_ops->enable(s, true); }
void LL_SPI_Disable(SPI_TypeDef *s) { if (g_h7_mock.spi_ops && g_h7_mock.spi_ops->enable) g_h7_mock.spi_ops->enable(s, false); }
void LL_SPI_StartMasterTransfer(SPI_TypeDef *s) { if (g_h7_mock.spi_ops && g_h7_mock.spi_ops->start_master) g_h7_mock.spi_ops->start_master(s); }
void LL_SPI_SetTransferSize(SPI_TypeDef *s, uint32_t n) { if (g_h7_mock.spi_ops && g_h7_mock.spi_ops->set_tsize) g_h7_mock.spi_ops->set_tsize(s, n); }
void LL_SPI_SetFIFOThreshold(SPI_TypeDef *s, uint32_t t) { (void)s; (void)t; }
void LL_SPI_TransmitData8(SPI_TypeDef *s, uint8_t d) { if (g_h7_mock.spi_ops && g_h7_mock.spi_ops->tx8) g_h7_mock.spi_ops->tx8(s, d); }
uint8_t LL_SPI_ReceiveData8(SPI_TypeDef *s) { return (g_h7_mock.spi_ops && g_h7_mock.spi_ops->rx8) ? g_h7_mock.spi_ops->rx8(s) : 0u; }
uint32_t LL_SPI_IsActiveFlag_TXP(const SPI_TypeDef *s) { return (g_h7_mock.spi_ops && g_h7_mock.spi_ops->is_txp) ? g_h7_mock.spi_ops->is_txp(s) : 0u; }
uint32_t LL_SPI_IsActiveFlag_RXP(const SPI_TypeDef *s) { return (g_h7_mock.spi_ops && g_h7_mock.spi_ops->is_rxp) ? g_h7_mock.spi_ops->is_rxp(s) : 0u; }
uint32_t LL_SPI_IsActiveFlag_EOT(const SPI_TypeDef *s) { return (g_h7_mock.spi_ops && g_h7_mock.spi_ops->is_eot) ? g_h7_mock.spi_ops->is_eot(s) : 0u; }
uint32_t LL_SPI_IsActiveFlag_OVR(const SPI_TypeDef *s) { (void)s; return 0u; }
uint32_t LL_SPI_IsActiveFlag_UDR(const SPI_TypeDef *s) { (void)s; return 0u; }
uint32_t LL_SPI_IsActiveFlag_FRE(const SPI_TypeDef *s) { (void)s; return 0u; }
uint32_t LL_SPI_IsActiveFlag_MODF(const SPI_TypeDef *s) { (void)s; return 0u; }
void LL_SPI_ClearFlag_EOT(SPI_TypeDef *s) { if (g_h7_mock.spi_ops && g_h7_mock.spi_ops->clear_eot) g_h7_mock.spi_ops->clear_eot(s); }
void LL_SPI_ClearFlag_TXTF(SPI_TypeDef *s) { (void)s; }
void LL_SPI_ClearFlag_UDR(SPI_TypeDef *s) { (void)s; }
void LL_SPI_ClearFlag_OVR(SPI_TypeDef *s) { (void)s; }
void LL_SPI_ClearFlag_CRCERR(SPI_TypeDef *s) { (void)s; }
void LL_SPI_ClearFlag_MODF(SPI_TypeDef *s) { (void)s; }
void LL_SPI_ClearFlag_FRE(SPI_TypeDef *s) { (void)s; }
void LL_SPI_ClearFlag_TSER(SPI_TypeDef *s) { (void)s; }
void LL_SPI_ClearFlag_SUSP(SPI_TypeDef *s) { (void)s; }
void LL_SPI_EnableIT_RXP(SPI_TypeDef *s) { if (g_h7_mock.spi_ops && g_h7_mock.spi_ops->set_it_rxp) g_h7_mock.spi_ops->set_it_rxp(s, true); }
void LL_SPI_DisableIT_RXP(SPI_TypeDef *s) { if (g_h7_mock.spi_ops && g_h7_mock.spi_ops->set_it_rxp) g_h7_mock.spi_ops->set_it_rxp(s, false); }
void LL_SPI_EnableIT_TXP(SPI_TypeDef *s) { if (g_h7_mock.spi_ops && g_h7_mock.spi_ops->set_it_txp) g_h7_mock.spi_ops->set_it_txp(s, true); }
void LL_SPI_DisableIT_TXP(SPI_TypeDef *s) { if (g_h7_mock.spi_ops && g_h7_mock.spi_ops->set_it_txp) g_h7_mock.spi_ops->set_it_txp(s, false); }
void LL_SPI_DisableIT_DXP(SPI_TypeDef *s) { (void)s; }
void LL_SPI_EnableIT_EOT(SPI_TypeDef *s) { if (g_h7_mock.spi_ops && g_h7_mock.spi_ops->set_it_eot) g_h7_mock.spi_ops->set_it_eot(s, true); }
void LL_SPI_DisableIT_EOT(SPI_TypeDef *s) { if (g_h7_mock.spi_ops && g_h7_mock.spi_ops->set_it_eot) g_h7_mock.spi_ops->set_it_eot(s, false); }
void LL_SPI_DisableIT_TXTF(SPI_TypeDef *s) { (void)s; }
void LL_SPI_EnableIT_UDR(SPI_TypeDef *s) { (void)s; }
void LL_SPI_DisableIT_UDR(SPI_TypeDef *s) { (void)s; }
void LL_SPI_EnableIT_OVR(SPI_TypeDef *s) { (void)s; }
void LL_SPI_DisableIT_OVR(SPI_TypeDef *s) { (void)s; }
void LL_SPI_EnableIT_FRE(SPI_TypeDef *s) { (void)s; }
void LL_SPI_DisableIT_FRE(SPI_TypeDef *s) { (void)s; }
void LL_SPI_EnableIT_MODF(SPI_TypeDef *s) { (void)s; }
void LL_SPI_DisableIT_MODF(SPI_TypeDef *s) { (void)s; }
void LL_SPI_EnableDMAReq_TX(SPI_TypeDef *s) { (void)s; }
void LL_SPI_DisableDMAReq_TX(SPI_TypeDef *s) { (void)s; }
void LL_SPI_EnableDMAReq_RX(SPI_TypeDef *s) { (void)s; }
void LL_SPI_DisableDMAReq_RX(SPI_TypeDef *s) { (void)s; }
uintptr_t LL_SPI_DMA_GetTxRegAddr(const SPI_TypeDef *s) { return (uintptr_t)&s->TXDR; }
uintptr_t LL_SPI_DMA_GetRxRegAddr(const SPI_TypeDef *s) { return (uintptr_t)&s->RXDR; }

/* RNG HAL */
HAL_StatusTypeDef HAL_RNG_Init(RNG_HandleTypeDef *h) { if (h) h->ErrorCode = HAL_RNG_ERROR_NONE; return HAL_OK; }
HAL_StatusTypeDef HAL_RNG_DeInit(RNG_HandleTypeDef *h) { (void)h; return HAL_OK; }
uint32_t HAL_RNG_GetError(const RNG_HandleTypeDef *h) { return h ? h->ErrorCode : 0u; }

/* LTDC HAL */
void h7_mock_ltdc_reload_immediate(LTDC_HandleTypeDef *h)
{
  g_h7_mock.ltdc_imr_calls++;
  if (h != NULL && h->Instance != NULL)
    {
      h->Instance->SRCR |= LTDC_SRCR_IMR;
    }
}
HAL_StatusTypeDef HAL_LTDC_Init(LTDC_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_LTDC_ConfigLayer_NoReload(LTDC_HandleTypeDef *h, LTDC_LayerCfgTypeDef *c, uint32_t l) { (void)h;(void)c;(void)l; return HAL_OK; }
HAL_StatusTypeDef HAL_LTDC_ConfigColorKeying_NoReload(LTDC_HandleTypeDef *h, uint32_t rgb, uint32_t l) { (void)h;(void)rgb;(void)l; return HAL_OK; }
HAL_StatusTypeDef HAL_LTDC_ProgramLineEvent(LTDC_HandleTypeDef *h, uint32_t line) { (void)h;(void)line; return HAL_OK; }
HAL_StatusTypeDef HAL_LTDC_Reload(LTDC_HandleTypeDef *h, uint32_t reload_type)
{
  if (reload_type == LTDC_RELOAD_VERTICAL_BLANKING)
    {
      g_h7_mock.ltdc_vbr_calls++;
      if (h != NULL && h->Instance != NULL)
        {
          h->Instance->SRCR |= LTDC_SRCR_VBR;
        }
    }
  else
    {
      h7_mock_ltdc_reload_immediate(h);
    }
  return HAL_OK;
}

/* Internal Flash HAL */
HAL_StatusTypeDef HAL_FLASHEx_Unlock_Bank1(void) { return HAL_OK; }
HAL_StatusTypeDef HAL_FLASHEx_Unlock_Bank2(void) { return HAL_OK; }
HAL_StatusTypeDef HAL_FLASHEx_Lock_Bank1(void)   { return HAL_OK; }
HAL_StatusTypeDef HAL_FLASHEx_Lock_Bank2(void)   { return HAL_OK; }
HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *init, uint32_t *sec_err)
{
  g_h7_mock.iflash_erase_calls++;
  if (g_h7_mock.on_iflash_erase != NULL)
    {
      return g_h7_mock.on_iflash_erase(init, sec_err);
    }
  if (sec_err != NULL) { *sec_err = 0xFFFFFFFFu; }
  return HAL_OK;
}
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t type, uint32_t addr, uint32_t data)
{
  g_h7_mock.iflash_prog_calls++;
  if (g_h7_mock.on_iflash_program != NULL)
    {
      return g_h7_mock.on_iflash_program(type, addr, data);
    }
  return HAL_OK;
}
uint32_t HAL_FLASH_GetError(void) { return 0u; }

/* ADC HAL */
HAL_StatusTypeDef HAL_ADC_Init(ADC_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_ADC_ConfigChannel(ADC_HandleTypeDef *h, const ADC_ChannelConfTypeDef *c) { (void)h;(void)c; return HAL_OK; }
HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *h, uint32_t m, uint32_t sd) { (void)h;(void)m;(void)sd; return HAL_OK; }

/* DAC HAL & LL */
void h7_mock_dac_enable_it(DAC_HandleTypeDef *h, uint32_t it)
{
  if (g_h7_mock.dac_on_cr_rmw != NULL) { g_h7_mock.dac_on_cr_rmw("ENABLE_IT"); }
  if (h && h->Instance) { h->Instance->CR |= it; }
}
void h7_mock_dac_disable_it(DAC_HandleTypeDef *h, uint32_t it)
{
  if (g_h7_mock.dac_on_cr_rmw != NULL) { g_h7_mock.dac_on_cr_rmw("DISABLE_IT"); }
  if (h && h->Instance) { h->Instance->CR &= ~it; }
}
void h7_mock_dac_clear_flag(DAC_HandleTypeDef *h, uint32_t fl)
{
  if (h && h->Instance) { h->Instance->SR &= ~fl; }
}
uint32_t h7_mock_dac_get_it_source(const DAC_HandleTypeDef *h, uint32_t it)
{
  return (h && h->Instance) ? ((h->Instance->CR & it) != 0u ? 1u : 0u) : 0u;
}
uint32_t h7_mock_dac_get_flag(const DAC_HandleTypeDef *h, uint32_t fl)
{
  return (h && h->Instance) ? ((h->Instance->SR & fl) != 0u ? 1u : 0u) : 0u;
}
void LL_DAC_EnableDMAReq(DAC_TypeDef *d, uint32_t ch)
{
  if (g_h7_mock.dac_on_cr_rmw != NULL) { g_h7_mock.dac_on_cr_rmw("ENABLE_DMA"); }
  if (d) { d->CR |= (ch == LL_DAC_CHANNEL_2) ? DAC_CR_DMAEN2 : DAC_CR_DMAEN1; }
}
void LL_DAC_DisableDMAReq(DAC_TypeDef *d, uint32_t ch)
{
  if (g_h7_mock.dac_on_cr_rmw != NULL) { g_h7_mock.dac_on_cr_rmw("DISABLE_DMA"); }
  if (d) { d->CR &= ~((ch == LL_DAC_CHANNEL_2) ? DAC_CR_DMAEN2 : DAC_CR_DMAEN1); }
}
uintptr_t LL_DAC_DMA_GetRegAddr(const DAC_TypeDef *d, uint32_t ch, uint32_t reg)
{
  (void)reg;
  return (ch == LL_DAC_CHANNEL_2) ? (uintptr_t)&d->DHR12R2 : (uintptr_t)&d->DHR12R1;
}
HAL_StatusTypeDef HAL_DAC_Init(DAC_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_DAC_DeInit(DAC_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_DAC_ConfigChannel(DAC_HandleTypeDef *h, const DAC_ChannelConfTypeDef *c, uint32_t ch)
{
  (void)h;
  if (g_h7_mock.dac_on_config_channel != NULL)
    {
      return g_h7_mock.dac_on_config_channel(c, ch);
    }
  return HAL_OK;
}
HAL_StatusTypeDef HAL_DAC_Start(DAC_HandleTypeDef *h, uint32_t ch)
{
  if (g_h7_mock.dac_on_start != NULL) { g_h7_mock.dac_on_start(false); }
  if (h && h->Instance) { h->Instance->CR |= (ch == DAC_CHANNEL_2) ? DAC_CR_EN2 : DAC_CR_EN1; }
  return HAL_OK;
}
HAL_StatusTypeDef HAL_DAC_Stop(DAC_HandleTypeDef *h, uint32_t ch)
{
  if (g_h7_mock.dac_on_stop != NULL) { g_h7_mock.dac_on_stop(false); }
  if (h && h->Instance) { h->Instance->CR &= ~((ch == DAC_CHANNEL_2) ? DAC_CR_EN2 : DAC_CR_EN1); }
  return HAL_OK;
}
HAL_StatusTypeDef HAL_DAC_SetValue(DAC_HandleTypeDef *h, uint32_t ch, uint32_t a, uint32_t v) { (void)h;(void)ch;(void)a;(void)v; return HAL_OK; }
uint32_t HAL_DAC_GetValue(const DAC_HandleTypeDef *h, uint32_t ch) { (void)h;(void)ch; return 0u; }
HAL_StatusTypeDef HAL_DACEx_DualStart(DAC_HandleTypeDef *h)
{
  if (g_h7_mock.dac_on_start != NULL) { g_h7_mock.dac_on_start(true); }
  if (h && h->Instance) { h->Instance->CR |= (DAC_CR_EN1 | DAC_CR_EN2); }
  return HAL_OK;
}
HAL_StatusTypeDef HAL_DACEx_DualStop(DAC_HandleTypeDef *h)
{
  if (g_h7_mock.dac_on_stop != NULL) { g_h7_mock.dac_on_stop(true); }
  if (h && h->Instance) { h->Instance->CR &= ~(DAC_CR_EN1 | DAC_CR_EN2); }
  return HAL_OK;
}
HAL_StatusTypeDef HAL_DACEx_DualSetValue(DAC_HandleTypeDef *h, uint32_t a, uint32_t d1, uint32_t d2) { (void)h;(void)a;(void)d1;(void)d2; return HAL_OK; }
HAL_StatusTypeDef HAL_DACEx_SelfCalibrate(DAC_HandleTypeDef *h, DAC_ChannelConfTypeDef *c, uint32_t ch) { (void)h;(void)c;(void)ch; return HAL_OK; }

/* RTC HAL & LL */
uint32_t LL_RTC_GetAsynchPrescaler(const RTC_TypeDef *r) { (void)r; return g_h7_mock.rtc_prediv_a; }
uint32_t LL_RTC_GetSynchPrescaler(const RTC_TypeDef *r) { (void)r; return g_h7_mock.rtc_prediv_s; }
uint32_t LL_RTC_GetHourFormat(const RTC_TypeDef *r) { (void)r; return LL_RTC_HOURFORMAT_24HOUR; }
uint32_t LL_RTC_IsShadowRegBypassEnabled(const RTC_TypeDef *r) { (void)r; return 0u; }
uint32_t LL_RTC_TIME_IsDayLightStoreEnabled(const RTC_TypeDef *r) { (void)r; return 0u; }
uint32_t LL_RTC_CAL_GetPeriod(const RTC_TypeDef *r) { (void)r; return LL_RTC_CALIB_PERIOD_32SEC; }
uint32_t LL_RTC_CAL_IsPulseInserted(const RTC_TypeDef *r) { (void)r; return 0u; }
uint32_t LL_RTC_CAL_GetMinus(const RTC_TypeDef *r) { (void)r; return 0u; }
HAL_StatusTypeDef HAL_RTC_Init(RTC_HandleTypeDef *h) { (void)h; g_h7_mock.rtc_init_calls++; return HAL_OK; }
HAL_StatusTypeDef HAL_RTC_DeInit(RTC_HandleTypeDef *h) { (void)h; g_h7_mock.rtc_deinit_calls++; return HAL_OK; }
HAL_StatusTypeDef HAL_RTC_WaitForSynchro(RTC_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_RTC_GetTime(const RTC_HandleTypeDef *h, RTC_TimeTypeDef *t, uint32_t f)
{
  (void)h;
  (void)f;
  if (t != NULL)
    {
      t->Hours      = g_h7_mock.rtc_shadow_hour;
      t->Minutes    = g_h7_mock.rtc_shadow_minute;
      t->Seconds    = g_h7_mock.rtc_shadow_second;
      t->SubSeconds = g_h7_mock.rtc_shadow_subsec;
    }
  return HAL_OK;
}
HAL_StatusTypeDef HAL_RTC_GetDate(const RTC_HandleTypeDef *h, RTC_DateTypeDef *d, uint32_t f)
{
  (void)h;
  (void)f;
  if (d != NULL)
    {
      d->Year    = g_h7_mock.rtc_shadow_year;
      d->Month   = g_h7_mock.rtc_shadow_month;
      d->Date    = g_h7_mock.rtc_shadow_day;
      d->WeekDay = 1u;
    }
  return HAL_OK;
}
HAL_StatusTypeDef HAL_RTC_SetTime(RTC_HandleTypeDef *h, RTC_TimeTypeDef *t, uint32_t f) { (void)h;(void)t;(void)f; return HAL_OK; }
HAL_StatusTypeDef HAL_RTC_SetDate(RTC_HandleTypeDef *h, RTC_DateTypeDef *d, uint32_t f) { (void)h;(void)d;(void)f; return HAL_OK; }
HAL_StatusTypeDef HAL_RTC_SetAlarm_IT(RTC_HandleTypeDef *h, RTC_AlarmTypeDef *a, uint32_t f) { (void)h;(void)a;(void)f; return HAL_OK; }
HAL_StatusTypeDef HAL_RTC_DeactivateAlarm(RTC_HandleTypeDef *h, uint32_t a) { (void)h;(void)a; return HAL_OK; }
void HAL_RTC_AlarmIRQHandler(RTC_HandleTypeDef *h) { (void)h; }
HAL_StatusTypeDef HAL_RTCEx_DisableBypassShadow(RTC_HandleTypeDef *h) { (void)h; return HAL_OK; }
uint32_t HAL_RTCEx_BKUPRead(const RTC_HandleTypeDef *h, uint32_t idx) { (void)h; return idx < 32u ? g_mock_rtc_bkp[idx] : 0u; }
void HAL_RTCEx_BKUPWrite(RTC_HandleTypeDef *h, uint32_t idx, uint32_t val) { (void)h; if (idx < 32u) g_mock_rtc_bkp[idx] = val; }
HAL_StatusTypeDef HAL_RTCEx_SetSmoothCalib(RTC_HandleTypeDef *h, uint32_t p, uint32_t plus, uint32_t minus) { (void)h;(void)p;(void)plus;(void)minus; return HAL_OK; }
