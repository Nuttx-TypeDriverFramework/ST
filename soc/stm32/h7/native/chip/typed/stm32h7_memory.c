/* STM32H7 multi-master DMA & live MPU/SCB cache-policy topology registration */
#include <nuttx/config.h>
#include <nuttx/kmalloc.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/platform.h>
#include <arch/chip/stm32h7_cache.h>
#include <arch/chip/stm32h7_mpu.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define MEM_RES(c) ((os_result){ (c), OS_DOMAIN_MEMORY, 0u, 0u })

/* Exact Cortex-M7 tightly-coupled memory ranges on STM32H7 (bypass L1 D-Cache) */
#define STM32H7_ITCM_BASE ((uintptr_t)0x00000000u)
#define STM32H7_ITCM_SIZE ((size_t)0x00010000u) /* 64 KB  */
#define STM32H7_DTCM_BASE ((uintptr_t)0x20000000u)
#define STM32H7_DTCM_SIZE ((size_t)0x00020000u) /* 128 KB */

/* General-purpose on-chip AXI KRN_HEAP masters:
 * deliberately excludes ETH_DMA (routed exclusively to the D2_SRAM heap)
 * and BDMA (routed exclusively to the D3_SRAM4 heap).
 */
#define STM32H7_KRN_HEAP_MASTERS_MASK \
  ((UINT64_C(1) << STM32H7_DMA1_MASTER_ID) | \
   (UINT64_C(1) << STM32H7_DMA2_MASTER_ID) | \
   (UINT64_C(1) << STM32H7_MDMA_MASTER_ID) | \
   (UINT64_C(1) << STM32H7_SDMMC1_IDMA_MASTER_ID) | \
   (UINT64_C(1) << STM32H7_SDMMC2_IDMA_MASTER_ID) | \
   (UINT64_C(1) << STM32H7_USB_OTG_DMA_MASTER_ID) | \
   (UINT64_C(1) << STM32H7_LTDC_MASTER_ID) | \
   (UINT64_C(1) << STM32H7_DMA2D_MASTER_ID))

/* Lock C <-> C# PartSelection (Stm32H7Chip.cs) RM0468 Table 6 master IDs */
_Static_assert(STM32H7_CPU_MASTER_ID         == 1u, "CPU MasterId mismatch");
_Static_assert(STM32H7_DMA1_MASTER_ID        == 2u, "DMA1 MasterId mismatch");
_Static_assert(STM32H7_DMA2_MASTER_ID        == 3u, "DMA2 MasterId mismatch");
_Static_assert(STM32H7_BDMA_MASTER_ID        == 4u, "BDMA MasterId mismatch");
_Static_assert(STM32H7_MDMA_MASTER_ID        == 5u, "MDMA MasterId mismatch");
_Static_assert(STM32H7_SDMMC1_IDMA_MASTER_ID == 6u, "SDMMC1 IDMA MasterId mismatch");
_Static_assert(STM32H7_SDMMC2_IDMA_MASTER_ID == 7u, "SDMMC2 IDMA MasterId mismatch");
_Static_assert(STM32H7_ETH_DMA_MASTER_ID     == 8u, "ETH DMA MasterId mismatch");
_Static_assert(STM32H7_USB_OTG_DMA_MASTER_ID == 9u, "USB OTG DMA MasterId mismatch");
_Static_assert(STM32H7_LTDC_MASTER_ID        == 10u, "LTDC MasterId mismatch");
_Static_assert(STM32H7_DMA2D_MASTER_ID       == 11u, "DMA2D MasterId mismatch");
_Static_assert(STM32H7_DCACHE_LINE_BYTES     == 32u, "Cortex-M7 cache line mismatch");

#ifdef CONFIG_OS_DMA
static const os_dma_heap_desc g_stm32h7_axi_heap =
{
  .name         = "axi_heap",
  .cpu_base     = 0u,
  .dma_base     = 0u,
  .size         = 0u,
  .master_mask  = STM32H7_KRN_HEAP_MASTERS_MASK,
  .preference   = OS_DMA_HEAP_ONCHIP_FAST,
  .use_krn_heap = true
};
#endif

static spinlock_t g_stm32h7_mem_lock = SP_UNLOCKED;
static const os_onchip_heap_table_header *g_stm32h7_onchip_heaps;
static bool g_stm32h7_initialized;

static bool stm32h7_range_within(uintptr_t base,
                                 size_t size,
                                 uintptr_t region_base,
                                 size_t region_size)
{
  return size > 0u &&
         base >= region_base &&
         size <= region_size &&
         (base - region_base) <= (region_size - size);
}

static bool stm32h7_is_tcm_window(uintptr_t cpu_base, size_t size)
{
  return stm32h7_range_within(cpu_base, size,
                              STM32H7_ITCM_BASE, STM32H7_ITCM_SIZE) ||
         stm32h7_range_within(cpu_base, size,
                              STM32H7_DTCM_BASE, STM32H7_DTCM_SIZE);
}

/* Always query live MPU/SCB policy for every non-empty address window so
 * disabled ITCM (Region 0 NO_ACCESS when CONFIG_ARMV7M_ITCM is off), DTCM
 * XN=1, Flash sub-windows, and unmapped gaps are strictly enforced. For exact
 * ITCM/DTCM ranges, override ONLY L1-cache metadata because TCM bypasses the
 * Cortex-M7 L1 D-Cache.
 */
static os_result stm32h7_inspect_window_live(uintptr_t cpu_base,
                                             size_t size,
                                             uint8_t desired_access,
                                             uint8_t *out_access,
                                             uint8_t *out_policy,
                                             uint16_t *out_line)
{
  uint8_t live_access = desired_access;
  uint8_t live_policy = OS_CACHE_POLICY_NONE;
  uint16_t live_line = 0u;

  if (size > 0u)
    {
      uint8_t mpu_access = OS_MEMORY_ACCESS_NONE;

      OS_TRY(stm32h7_query_mpu_window_policy(
          cpu_base, size, &mpu_access, &live_policy, &live_line));
      live_access = (uint8_t)(desired_access & mpu_access);

      if (stm32h7_is_tcm_window(cpu_base, size))
        {
          live_policy = OS_CACHE_POLICY_NONE;
          live_line   = 0u;
        }
    }

  *out_access = live_access;
  *out_policy = live_policy;
  *out_line   = live_line;
  return OS_RESULT_OK;
}

#ifdef CONFIG_OS_DMA
static os_result stm32h7_apply_dma_topology(
    const os_memory_window *windows,
    uint32_t window_count,
    const os_onchip_heap_table_header *tbl)
{
  os_memory_window *tmp_windows;
  os_memory_topology topo;
  os_result res;
  uint32_t i;

  tmp_windows = kmm_zalloc((size_t)window_count * sizeof(os_memory_window));
  if (tmp_windows == NULL)
    {
      return MEM_RES(OS_NO_MEMORY);
    }

  for (i = 0u; i < window_count; i++)
    {
      tmp_windows[i] = windows[i];
      res = stm32h7_inspect_window_live(windows[i].cpu_base,
                                        windows[i].size,
                                        windows[i].access,
                                        &tmp_windows[i].access,
                                        &tmp_windows[i].cache_policy,
                                        &tmp_windows[i].cache_line_bytes);
      if (res.code != OS_OK)
        {
          kmm_free(tmp_windows);
          return res;
        }
    }

  memset(&topo, 0, sizeof(topo));
  topo.windows      = tmp_windows;
  topo.window_count = window_count;
  topo.cache_ops    = &g_stm32h7_cache_ops;
  topo.heaps        = &g_stm32h7_axi_heap;
  topo.heap_count   = 1u;

  res = os_dma_set_memory_topology(&topo);
  kmm_free(tmp_windows);
  if (res.code != OS_OK)
    {
      return res;
    }

  return os_dma_apply_onchip_heaps(tbl);
}
#endif

static os_result stm32h7_validate_windows(const os_memory_window *windows,
                                          uint32_t window_count)
{
  uint32_t i;

  if (windows == NULL || window_count == 0u ||
      (size_t)window_count > (SIZE_MAX / sizeof(os_memory_window)))
    {
      return MEM_RES(OS_CONFIG_CONFLICT);
    }

  for (i = 0u; i < window_count; i++)
    {
      if (windows[i].name == NULL || windows[i].name[0] == '\0' ||
          windows[i].size == 0u ||
          windows[i].cpu_base > UINTPTR_MAX - (windows[i].size - 1u) ||
          windows[i].dma_base > UINTPTR_MAX - (windows[i].size - 1u))
        {
          return MEM_RES(OS_INVALID_ARGUMENT);
        }
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_apply_memory_windows(const os_memory_window *windows,
                                              uint32_t window_count)
{
  irqstate_t flags;
  os_result res;
  bool was_initialized;
#ifdef CONFIG_OS_DMA
  const os_onchip_heap_table_header *tbl;
#endif

  /* Validate all incoming descriptors (and on-chip heap table under DMA)
   * strictly before retiring live external MPU regions (R10..R13).
   */
  OS_TRY(stm32h7_validate_windows(windows, window_count));

  flags = spin_lock_irqsave(&g_stm32h7_mem_lock);
  was_initialized = g_stm32h7_initialized;
#ifdef CONFIG_OS_DMA
  tbl = g_stm32h7_onchip_heaps;
#endif
  spin_unlock_irqrestore(&g_stm32h7_mem_lock, flags);

#ifdef CONFIG_OS_DMA
  if (tbl == NULL)
    {
      return MEM_RES(OS_CONFIG_CONFLICT);
    }

  OS_TRY(os_dma_validate_onchip_heap_table(tbl));
#endif

  /* On DTB fallback or reboot re-sync, retire dynamic external MPU regions
   * (R10..R13) before inspecting live policies so stale mappings from an
   * aborted boot cannot leak into the fallback DTB's memory topology.
   */
  if (was_initialized)
    {
      stm32h7_mpu_reset_external_regions();
    }

#ifdef CONFIG_OS_DMA
  res = stm32h7_apply_dma_topology(windows, window_count, tbl);
  if (res.code != OS_OK)
    {
      return res;
    }
#else
  {
    uint32_t i;

    for (i = 0u; i < window_count; i++)
      {
        uint8_t live_access = 0u;
        uint8_t live_policy = 0u;
        uint16_t live_line = 0u;

        OS_TRY(stm32h7_inspect_window_live(windows[i].cpu_base,
                                           windows[i].size,
                                           windows[i].access,
                                           &live_access,
                                           &live_policy,
                                           &live_line));
      }
    res = OS_RESULT_OK;
  }
#endif

  flags = spin_lock_irqsave(&g_stm32h7_mem_lock);
  g_stm32h7_initialized = true;
  spin_unlock_irqrestore(&g_stm32h7_mem_lock, flags);
  return res;
}

os_result stm32h7_memory_refresh_window(uintptr_t cpu_base,
                                        size_t size,
                                        uint8_t desired_access)
{
  uint8_t live_access = OS_MEMORY_ACCESS_NONE;
  uint8_t live_policy = OS_CACHE_POLICY_NONE;
  uint16_t live_line = 0u;
  irqstate_t flags;
  bool initialized;

  flags = spin_lock_irqsave(&g_stm32h7_mem_lock);
  initialized = g_stm32h7_initialized;
  spin_unlock_irqrestore(&g_stm32h7_mem_lock, flags);

  if (!initialized)
    {
      return MEM_RES(OS_INVALID_CONTEXT);
    }

  if (size == 0u)
    {
      return MEM_RES(OS_INVALID_ARGUMENT);
    }

  OS_TRY(stm32h7_inspect_window_live(cpu_base, size, desired_access,
                                     &live_access, &live_policy, &live_line));

#ifdef CONFIG_OS_DMA
  return os_dma_update_window_policy(cpu_base,
                                     size,
                                     live_access,
                                     live_policy,
                                     live_line);
#else
  (void)live_access;
  (void)live_policy;
  (void)live_line;
  return OS_RESULT_OK;
#endif
}

os_result stm32h7_memory_initialize(const os_platform_boot_desc *boot_desc)
{
  irqstate_t flags;

  if (boot_desc == NULL ||
      boot_desc->memory_windows == NULL ||
      boot_desc->memory_window_count == 0u)
    {
      return MEM_RES(OS_CONFIG_CONFLICT);
    }

  flags = spin_lock_irqsave(&g_stm32h7_mem_lock);
  g_stm32h7_onchip_heaps = boot_desc->onchip_heaps;
  spin_unlock_irqrestore(&g_stm32h7_mem_lock, flags);

  os_platform_set_memory_sync_hook(stm32h7_apply_memory_windows);
  return stm32h7_apply_memory_windows(boot_desc->memory_windows,
                                        boot_desc->memory_window_count);
}
