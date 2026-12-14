#include "h7_test_common.h"

#include <errno.h>
#include <host_fault_inject.h>
#include <nuttx/mutex.h>
#include <nuttx/typed/backend/can.h>
#include <string.h>

#define __HAL_FDCAN_GET_FLAG(h, fl)      (((h)->Instance->IR) & (fl))
#define __HAL_FDCAN_GET_IT_SOURCE(h, it) (((h)->Instance->IE) & (it))
#define __HAL_FDCAN_CLEAR_FLAG(h, fl) \
  do { (h)->Instance->IR &= ~((fl) & FDCAN_IR_MASK); } while (0)

static uint32_t          g_fdcan_unlock_calls = 0u;
static uint32_t          g_fdcan_tx_space_calls = 0u;
static uint32_t          g_fdcan_tx_space_last_cnt = 99u;
static uint32_t          g_fdcan_abort_tx_calls = 0u;
static uint32_t          g_fdcan_config_filter_calls = 0u;
static bool              g_fdcan_fail_config_filter = false;
static HAL_StatusTypeDef g_fdcan_stop_rc = HAL_OK;
static uint32_t          g_fdcan_fail_init_mode = UINT32_MAX;
static uint32_t          g_fdcan_last_ok_init_mode = UINT32_MAX;

static uint32_t fdcan_test_core_clock_hz(void)
{
  return UINT32_C(480000000);
}

static int fdcan_test_mutex_unlock(mutex_t *m)
{
  g_fdcan_unlock_calls++;
  return nxmutex_unlock(m);
}

static void fdcan_test_notify_tx_space(os_can_dev *dev, uint32_t n)
{
  (void)dev;
  g_fdcan_tx_space_calls++;
  g_fdcan_tx_space_last_cnt = n;
}

static HAL_StatusTypeDef fdcan_test_abort_tx(FDCAN_HandleTypeDef *h, uint32_t bufs)
{
  if (h != NULL && h->Instance != NULL)
    {
      h->Instance->TXBRP &= ~bufs;
      h->Instance->TXBCF |= bufs;
    }
  g_fdcan_abort_tx_calls++;
  return HAL_OK;
}

static HAL_StatusTypeDef fdcan_test_stop(FDCAN_HandleTypeDef *h)
{
  if (g_fdcan_stop_rc == HAL_OK && h != NULL)
    {
      h->State = HAL_FDCAN_STATE_READY;
    }
  return g_fdcan_stop_rc;
}

static HAL_StatusTypeDef fdcan_test_config_filter(FDCAN_HandleTypeDef *h,
                                                  const FDCAN_FilterTypeDef *f)
{
  (void)f;
  g_fdcan_config_filter_calls++;
  if (g_fdcan_fail_config_filter)
    {
      if (h != NULL && h->msgRam.StandardFilterSA != 0u)
        {
          ((volatile uint32_t *)h->msgRam.StandardFilterSA)[0] = UINT32_C(0xBAD00000);
        }
      return HAL_ERROR;
    }
  return HAL_OK;
}

static HAL_StatusTypeDef fdcan_test_init(FDCAN_HandleTypeDef *h)
{
  if (h != NULL && h->Init.Mode == g_fdcan_fail_init_mode)
    {
      return HAL_ERROR;
    }
  if (h != NULL)
    {
      h->State = HAL_FDCAN_STATE_READY;
      g_fdcan_last_ok_init_mode = h->Init.Mode;
    }
  return HAL_OK;
}

#define stm32h7_variant_core_clock_hz  fdcan_test_core_clock_hz
#define nxmutex_unlock(m)              fdcan_test_mutex_unlock(m)
#define os_can_backend_notify_tx_space fdcan_test_notify_tx_space
#define HAL_FDCAN_AbortTxRequest       fdcan_test_abort_tx
#define HAL_FDCAN_Stop                 fdcan_test_stop
#define HAL_FDCAN_ConfigFilter         fdcan_test_config_filter
#define HAL_FDCAN_Init                 fdcan_test_init
#include <stm32h7_fdcan.c>
#undef HAL_FDCAN_Init
#undef HAL_FDCAN_ConfigFilter
#undef HAL_FDCAN_Stop
#undef HAL_FDCAN_AbortTxRequest
#undef os_can_backend_notify_tx_space
#undef nxmutex_unlock
#undef stm32h7_variant_core_clock_hz

static void fdcan_test_reset_hooks(void)
{
  h7_mock_env_reset();
  g_fdcan_port_head           = NULL;
  g_fdcan_unlock_calls        = 0u;
  g_fdcan_tx_space_calls      = 0u;
  g_fdcan_tx_space_last_cnt   = 99u;
  g_fdcan_abort_tx_calls      = 0u;
  g_fdcan_config_filter_calls = 0u;
  g_fdcan_fail_config_filter  = false;
  g_fdcan_stop_rc             = HAL_OK;
  g_fdcan_fail_init_mode      = UINT32_MAX;
  g_fdcan_last_ok_init_mode   = UINT32_MAX;
}

int test_s3_bug1_fdcan_poll_rx_fault_inject(void)
{
  static stm32h7_fdcan_port port;
  static struct stm32h7_fdcan_driver_config hw_cfg;
  static uint32_t mock_rx_fifo_ram[16];
  os_can_frame sentinel;
  os_result rc;

  fdcan_test_reset_hooks();
  memset(&port, 0, sizeof(port));
  memset(&hw_cfg, 0, sizeof(hw_cfg));
  memset(mock_rx_fifo_ram, 0, sizeof(mock_rx_fifo_ram));

  hw_cfg.instance          = FDCAN1;
  hw_cfg.instance_number   = 1u;
  hw_cfg.hw_rx_fifo0_depth = 1u;
  hw_cfg.hw_tx_fifo_depth  = 1u;
  hw_cfg.max_payload_bytes = 8u;
  hw_cfg.transport_mode    = OS_TRANSPORT_POLL;

  spin_lock_init(&port.lock);
  TEST_CHECK(nxmutex_init(&port.poll_lock) == 0);
  port.hw_cfg               = &hw_cfg;
  port.backend.owner        = (os_can_dev *)(uintptr_t)0x1u;
  port.hal.Instance         = FDCAN1;
  port.hal.msgRam.RxFIFO0SA = (uintptr_t)mock_rx_fifo_ram;
  port.rx_elmt_words        = 4u;
  port.opened               = true;
  port.started              = true;

  /* Valid standard 4-byte frame in RxFIFO0 slot 0 */
  mock_rx_fifo_ram[0] = (UINT32_C(0x123) << FDCAN_RXE_R0_STDID_S);
  mock_rx_fifo_ram[1] = (UINT32_C(4) << FDCAN_RXE_R1_DLC_S);
  mock_rx_fifo_ram[2] = UINT32_C(0x44332211);
  FDCAN1->RXF0S       = UINT32_C(1); /* F0FL = 1, F0GI = 0 */

  /* Case 1: -EINTR x3 must retry and succeed */
  g_fdcan_unlock_calls = 0u;
  g_h7_mock.fdcan_rx_notify_calls = 0u;
  host_fault_inject_reset();
  host_fault_inject_mutex_lock_err(-EINTR, 3u);

  rc = fdcan_poll_rx(&port.backend);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(host_fault_inject_mutex_lock_hits() == 3u);
  TEST_CHECK(g_fdcan_unlock_calls == 1u);
  TEST_CHECK(!nxmutex_is_locked(&port.poll_lock));
  TEST_CHECK(g_h7_mock.fdcan_rx_notify_calls >= 1u);
  TEST_CHECK(port.isr_rx_frame.id == UINT32_C(0x123));

  /* Case 2: -ECANCELED must return OS_CANCELLED, zero unowned unlock,
   * and leave port.isr_rx_frame completely untouched.
   */
  memset(&sentinel, 0xA5, sizeof(sentinel));
  port.isr_rx_frame = sentinel;
  g_fdcan_unlock_calls = 0u;
  g_h7_mock.fdcan_rx_notify_calls = 0u;
  host_fault_inject_reset();
  host_fault_inject_mutex_lock_err(-ECANCELED, 1u);

  rc = fdcan_poll_rx(&port.backend);
  TEST_CHECK(rc.code == OS_CANCELLED);
  TEST_CHECK(host_fault_inject_mutex_lock_hits() == 1u);
  TEST_CHECK(g_fdcan_unlock_calls == 0u);
  TEST_CHECK(!nxmutex_is_locked(&port.poll_lock));
  TEST_CHECK(g_h7_mock.fdcan_rx_notify_calls == 0u);
  TEST_CHECK(memcmp(&port.isr_rx_frame, &sentinel, sizeof(sentinel)) == 0);

  host_fault_inject_reset();
  nxmutex_destroy(&port.poll_lock);
  return 0;
}

static int fdcan_no_phantom_tx_completed(void)
{
  static stm32h7_fdcan_port port;
  static struct stm32h7_fdcan_driver_config hw_cfg;

  fdcan_test_reset_hooks();
  memset(&port, 0, sizeof(port));
  memset(&hw_cfg, 0, sizeof(hw_cfg));

  hw_cfg.instance          = FDCAN1;
  hw_cfg.instance_number   = 1u;
  hw_cfg.hw_rx_fifo0_depth = 1u;
  hw_cfg.hw_tx_fifo_depth  = 2u;
  hw_cfg.max_payload_bytes = 8u;
  hw_cfg.transport_mode    = OS_TRANSPORT_IRQ;

  spin_lock_init(&port.lock);
  TEST_CHECK(nxmutex_init(&port.poll_lock) == 0);
  port.hw_cfg            = &hw_cfg;
  port.backend.owner     = (os_can_dev *)(uintptr_t)0x1u;
  port.hal.Instance      = FDCAN1;
  port.tx_all_mask       = 0x3u;
  port.tx_in_flight_mask = 0u; /* done_mask == 0 */
  port.opened            = true;
  port.started           = true;

  /* FDCAN-P2-1 (ISR): TX_COMPLETE with done_mask==0 emits 0u, NOT phantom 1u */
  FDCAN1->IR = FDCAN_FLAG_TX_COMPLETE;
  FDCAN1->IE = FDCAN_IT_TX_COMPLETE;
  fdcan_it0_isr(&port.it0_irq_listener);
  TEST_CHECK(g_fdcan_tx_space_calls == 1u);
  TEST_CHECK(g_fdcan_tx_space_last_cnt == 0u);

  /* FDCAN-P2-1 (Poll): TX_COMPLETE with done_mask==0 emits 0u, NOT phantom 1u */
  g_fdcan_tx_space_calls    = 0u;
  g_fdcan_tx_space_last_cnt = 99u;
  FDCAN1->IR                = FDCAN_FLAG_TX_COMPLETE;
  TEST_CHECK(fdcan_poll_rx(&port.backend).code == OS_OK);
  TEST_CHECK(g_fdcan_tx_space_calls == 1u);
  TEST_CHECK(g_fdcan_tx_space_last_cnt == 0u);

  nxmutex_destroy(&port.poll_lock);
  return 0;
}

static int fdcan_set_filters_and_mode_regressions(void)
{
  static stm32h7_fdcan_port port;
  static struct stm32h7_fdcan_driver_config hw_cfg;
  static os_can_family_config_t fam_cfg;
  static os_can_frame rx_ring[4];
  static uint32_t std_shadow[2];
  static stm32h7_fdcan_priv_storage priv;
  os_device_desc dev;
  os_can_filter filt;
  os_result rc;

  fdcan_test_reset_hooks();
  memset(&port, 0, sizeof(port));
  memset(&hw_cfg, 0, sizeof(hw_cfg));
  memset(&fam_cfg, 0, sizeof(fam_cfg));
  memset(&dev, 0, sizeof(dev));
  memset(&filt, 0, sizeof(filt));

  hw_cfg.instance           = FDCAN1;
  hw_cfg.instance_number    = 1u;
  hw_cfg.std_filter_shadow  = std_shadow;
  hw_cfg.std_filters        = 2u;
  hw_cfg.hw_rx_fifo0_depth  = 2u;
  hw_cfg.hw_tx_fifo_depth   = 2u;
  hw_cfg.max_payload_bytes  = 8u;
  hw_cfg.elmt_size_code     = FDCAN_DATA_BYTES_8;
  hw_cfg.frame_format       = FDCAN_FRAME_CLASSIC;
  hw_cfg.tx_fifo_queue_mode = FDCAN_TX_FIFO_OPERATION;
  hw_cfg.nominal_prescaler  = 1u;
  hw_cfg.nominal_tseg1      = 10u;
  hw_cfg.nominal_tseg2      = 3u;
  hw_cfg.nominal_sjw        = 1u;
  hw_cfg.msg_ram_offset     = 0u;
  hw_cfg.msg_ram_words      = 32u;
  hw_cfg.transport_mode     = OS_TRANSPORT_POLL;

  fam_cfg.rx_ring_buf         = rx_ring;
  fam_cfg.std_filter_capacity = 2u;
  fam_cfg.ext_filter_capacity = 0u;
  fam_cfg.sw_rx_ring_frames   = 4u;
  fam_cfg.max_payload_bytes   = 8u;
  fam_cfg.initial_mode        = OS_CAN_MODE_NORMAL;
  fam_cfg.fd_enabled          = false;
  fam_cfg.brs_enabled         = false;

  /* FDCAN-P2-3: probe rejects NULL fam_cfg and mismatched capacity/format */
  dev.family   = OS_FAMILY_CAN;
  dev.drv_priv = (uintptr_t)&priv;
  memset(&priv, 0, sizeof(priv));
  TEST_CHECK(stm32h7_fdcan_probe(&dev, &hw_cfg).code == OS_CONFIG_CONFLICT);

  dev.family_config         = (uint8_t *)&fam_cfg;
  fam_cfg.fd_enabled        = true;
  TEST_CHECK(stm32h7_fdcan_probe(&dev, &hw_cfg).code == OS_CONFIG_CONFLICT);
  fam_cfg.fd_enabled        = false;
  fam_cfg.std_filter_capacity = 1u;
  TEST_CHECK(stm32h7_fdcan_probe(&dev, &hw_cfg).code == OS_CONFIG_CONFLICT);
  fam_cfg.std_filter_capacity = 2u;

  TEST_CHECK(stm32h7_fdcan_probe(&dev, &hw_cfg).code == OS_OK);
  TEST_CHECK(fdcan_shutdown(&((stm32h7_fdcan_port *)(void *)&priv)->backend).code == OS_OK);

  /* FDCAN-P2-2: set_filters calls AbortTxRequest when TXBRP!=0 and propagates Stop() error */
  spin_lock_init(&port.lock);
  port.hw_cfg        = &hw_cfg;
  port.fam_cfg       = &fam_cfg;
  port.backend.owner = (os_can_dev *)(uintptr_t)0x1u;
  port.hal.Instance  = FDCAN1;
  port.hal.State     = HAL_FDCAN_STATE_BUSY;
  port.tx_all_mask   = 0x3u;
  port.active_mode   = OS_CAN_MODE_NORMAL;
  port.opened        = true;
  port.started       = true;

  g_fdcan_stop_rc        = HAL_ERROR;
  g_fdcan_abort_tx_calls = 0u;
  g_fdcan_tx_space_calls = 0u;
  FDCAN1->TXBRP          = 0x1u;
  filt.id_type           = OS_CAN_ID_STD;
  rc = fdcan_set_filters(&port.backend, &filt, 1u, NULL);
  TEST_CHECK(rc.code == OS_IO_ERROR);
  TEST_CHECK(g_fdcan_abort_tx_calls == 1u);
  TEST_CHECK(g_fdcan_tx_space_calls == 1u);
  TEST_CHECK(g_fdcan_tx_space_last_cnt == 0u);
  TEST_CHECK(g_fdcan_config_filter_calls == 0u);

  /* TXBRP == 0u && tx_in_flight_mask == 0u emits 0 AbortTxRequest calls */
  g_fdcan_abort_tx_calls = 0u;
  g_fdcan_tx_space_calls = 0u;
  port.started           = true;
  port.hal.State         = HAL_FDCAN_STATE_BUSY;
  port.tx_in_flight_mask = 0u;
  FDCAN1->TXBRP          = 0u;
  rc = fdcan_set_filters(&port.backend, &filt, 1u, NULL);
  TEST_CHECK(rc.code == OS_IO_ERROR);
  TEST_CHECK(g_fdcan_abort_tx_calls == 0u);
  TEST_CHECK(g_fdcan_tx_space_calls == 0u);

  /* FDCAN-P2-3: set_mode rolls back to prev_mode when target mode Init fails */
  g_fdcan_stop_rc        = HAL_OK;
  g_fdcan_fail_init_mode = FDCAN_MODE_BUS_MONITORING;
  port.started           = true;
  port.hal.State         = HAL_FDCAN_STATE_BUSY;
  rc = fdcan_set_mode(&port.backend, OS_CAN_MODE_LISTEN_ONLY);
  TEST_CHECK(rc.code == OS_IO_ERROR);
  TEST_CHECK(port.active_mode == OS_CAN_MODE_NORMAL);
  TEST_CHECK(g_fdcan_last_ok_init_mode == FDCAN_MODE_NORMAL);
  TEST_CHECK(port.started);
  return 0;
}

static int fdcan_v3_psr_latch_and_abort_regressions(void)
{
  static stm32h7_fdcan_port port;
  static struct stm32h7_fdcan_driver_config hw_cfg;
  static os_can_family_config_t fam_cfg;
  static uint32_t std_shadow[2];
  static uint32_t hw_std_ram[2];
  os_can_hw_state state;
  os_can_filter filt;
  os_can_global_filter new_global;
  uint32_t aborted = 0u;
  os_result rc;

  fdcan_test_reset_hooks();
  memset(&port, 0, sizeof(port));
  memset(&hw_cfg, 0, sizeof(hw_cfg));
  memset(&fam_cfg, 0, sizeof(fam_cfg));
  memset(&filt, 0, sizeof(filt));
  memset(&new_global, 0, sizeof(new_global));

  hw_cfg.instance                 = FDCAN1;
  hw_cfg.instance_number          = 1u;
  hw_cfg.std_filter_shadow        = std_shadow;
  hw_cfg.std_filters              = 2u;
  hw_cfg.hw_rx_fifo0_depth        = 2u;
  hw_cfg.hw_tx_fifo_depth         = 2u;
  hw_cfg.max_payload_bytes        = 8u;
  hw_cfg.transport_mode           = OS_TRANSPORT_POLL;

  spin_lock_init(&port.lock);
  port.hw_cfg                        = &hw_cfg;
  port.fam_cfg                       = &fam_cfg;
  port.backend.owner                 = (os_can_dev *)(uintptr_t)0x1u;
  port.hal.Instance                  = FDCAN1;
  port.hal.msgRam.StandardFilterSA   = (uintptr_t)hw_std_ram;
  port.tx_all_mask                   = 0x3u;
  port.active_mode                   = OS_CAN_MODE_NORMAL;
  port.latched_lec                   = (uint8_t)FDCAN_PROTOCOL_ERROR_NO_CHANGE;
  port.latched_dlec                  = (uint8_t)FDCAN_PROTOCOL_ERROR_NO_CHANGE;
  port.opened                        = true;
  port.started                       = true;

  /* 1) ISR PSR read latches non-7 LEC/DLEC; subsequent get_hw_state consumes & clears */
  FDCAN1->IR  = FDCAN_FLAG_ERROR_WARNING;
  FDCAN1->IE  = FDCAN_IT_ERROR_WARNING;
  FDCAN1->PSR = FDCAN_PSR_EW |
                (FDCAN_PROTOCOL_ERROR_STUFF << FDCAN_PSR_LEC_Pos) |
                (FDCAN_PROTOCOL_ERROR_CRC << FDCAN_PSR_DLEC_Pos) |
                (UINT32_C(0x15) << FDCAN_PSR_TDCV_Pos);
  fdcan_it0_isr(&port.it0_irq_listener);

  /* Simulate hardware clear-on-read resetting LEC/DLEC to 7 (NO_CHANGE) */
  FDCAN1->PSR = FDCAN_PSR_EW |
                (FDCAN_PROTOCOL_ERROR_NO_CHANGE << FDCAN_PSR_LEC_Pos) |
                (FDCAN_PROTOCOL_ERROR_NO_CHANGE << FDCAN_PSR_DLEC_Pos) |
                (UINT32_C(0x15) << FDCAN_PSR_TDCV_Pos);
  rc = fdcan_get_hw_state(&port.backend, &state);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(state.bus_state == OS_CAN_STATE_ERROR_WARNING);
  TEST_CHECK(state.last_error_code == OS_CAN_LEC_STUFF);
  TEST_CHECK(state.data_last_error == OS_CAN_LEC_CRC);
  TEST_CHECK(state.tdc_value == 0x15u);

  /* Second read after consumption sees NO_CHANGE -> OS_CAN_LEC_NONE */
  rc = fdcan_get_hw_state(&port.backend, &state);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(state.last_error_code == OS_CAN_LEC_NONE);
  TEST_CHECK(state.data_last_error == OS_CAN_LEC_NONE);

  /* 2) fdcan_tx_abort_all uses fdcan_abort_pending_tx_locked and notifies tx_space(0) */
  g_fdcan_abort_tx_calls = 0u;
  g_fdcan_tx_space_calls = 0u;
  FDCAN1->TXBRP          = 0x3u;
  FDCAN1->TXBCF          = 0u;
  port.tx_in_flight_mask = 0x3u;
  rc = fdcan_tx_abort_all(&port.backend, &aborted);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(aborted == 2u);
  TEST_CHECK(g_fdcan_abort_tx_calls == 1u);
  TEST_CHECK(port.tx_in_flight_mask == 0u);
  TEST_CHECK(g_fdcan_tx_space_calls == 1u);
  TEST_CHECK(g_fdcan_tx_space_last_cnt == 0u);

  /* 3) fdcan_set_filters failure restores filter RAM + global_filter before restart */
  hw_std_ram[0] = UINT32_C(0xCAFEBABE);
  hw_std_ram[1] = UINT32_C(0x12345678);
  port.global_filter.non_matching_std  = OS_CAN_NON_MATCH_ACCEPT;
  port.global_filter.reject_remote_std = false;
  new_global.non_matching_std          = OS_CAN_NON_MATCH_REJECT;
  new_global.reject_remote_std         = true;
  g_fdcan_fail_config_filter           = true;
  filt.id_type                         = OS_CAN_ID_STD;
  rc = fdcan_set_filters(&port.backend, &filt, 1u, &new_global);
  TEST_CHECK(rc.code == OS_IO_ERROR);
  TEST_CHECK(hw_std_ram[0] == UINT32_C(0xCAFEBABE));
  TEST_CHECK(hw_std_ram[1] == UINT32_C(0x12345678));
  TEST_CHECK(port.global_filter.non_matching_std == OS_CAN_NON_MATCH_ACCEPT);
  TEST_CHECK(!port.global_filter.reject_remote_std);
  TEST_CHECK(port.started);
  return 0;
}

int test_w3_fdcan_regressions(void)
{
  TEST_CHECK(fdcan_no_phantom_tx_completed() == 0);
  TEST_CHECK(fdcan_set_filters_and_mode_regressions() == 0);
  TEST_CHECK(fdcan_v3_psr_latch_and_abort_regressions() == 0);
  return 0;
}
