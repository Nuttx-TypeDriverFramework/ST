#include "h7_test_common.h"

#include <errno.h>
#include <host_fault_inject.h>
#include <nuttx/mutex.h>
#include <string.h>

static uint32_t g_fdcan_unlock_calls = 0u;

static int fdcan_test_mutex_unlock(mutex_t *m)
{
  g_fdcan_unlock_calls++;
  return nxmutex_unlock(m);
}

#define nxmutex_unlock(m) fdcan_test_mutex_unlock(m)
#include <stm32h7_fdcan.c>
#undef nxmutex_unlock

int test_s3_bug1_fdcan_poll_rx_fault_inject(void)
{
  static stm32h7_fdcan_port port;
  static struct stm32h7_fdcan_driver_config hw_cfg;
  static uint32_t mock_rx_fifo_ram[16];
  os_can_frame sentinel;
  os_result rc;

  h7_mock_env_reset();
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
  port.poll_lock_init      = true;
  port.hw_cfg              = &hw_cfg;
  port.family_dev          = (os_can_dev *)(uintptr_t)0x1u;
  port.hal.Instance        = FDCAN1;
  port.hal.msgRam.RxFIFO0SA = (uintptr_t)mock_rx_fifo_ram;
  port.rx_elmt_words       = 4u;
  port.opened              = true;
  port.started             = true;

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
