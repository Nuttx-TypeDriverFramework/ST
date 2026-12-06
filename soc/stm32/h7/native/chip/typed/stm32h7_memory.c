/* STM32H7 multi-master DMA & live MPU/SCB cache-policy topology registration */
#include <nuttx/config.h>
#include <nuttx/kmalloc.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/platform.h>
#include <arch/chip/stm32h7_cache.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define MEM_RES(c) ((os_result){ (c), OS_DOMAIN_MEMORY, 0u, 0u })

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
/* Orthogonal multi-heap architecture (3-tier priority):
 *  - Preference 0: "axi_heap" (NuttX KRN_HEAP on on-chip AXI SRAM) for general
 *    DMA1/DMA2/MDMA/SDMMC/USB bounce without touching specialized small SRAMs.
 *  - Preference 1: External RAM heaps (e.g. "sdram_heap") mounted dynamically
 *    via os_dma_register_heap() by runtime/application policy (Path B).
 *  - Preference 2: Dedicated on-chip SRAM heaps populated by Post-Link ELF
 *    patching in g_os_onchip_heaps (exact free slices after SHF_ALLOC deduction).
 */
static const os_dma_heap_desc g_stm32h7_axi_heap =
{
  .name         = "axi_heap",
  .cpu_base     = 0u,
  .dma_base     = 0u,
  .size         = 0u,
  .master_mask  = STM32H7_KRN_HEAP_MASTERS_MASK,
  .preference   = 0u,
  .use_krn_heap = true
};
#endif

static spinlock_t g_stm32h7_mem_lock = SP_UNLOCKED;
static const os_onchip_heap_table_header *g_stm32h7_onchip_heaps;
static bool g_stm32h7_initialized;

static os_result stm32h7_apply_memory_windows(const os_memory_window *windows,
                                              uint32_t window_count)
{
  irqstate_t flags;
  os_result res = OS_RESULT_OK;
  bool was_initialized;
  uint32_t i;

  if (windows == NULL || window_count == 0u)
    {
      return MEM_RES(OS_CONFIG_CONFLICT);
    }

  /* On DTB fallback or reboot re-sync, retire dynamic external-RAM MPU regions
   * (R10/R11) before inspecting live MPU policies so stale SDRAM mappings from
   * an aborted boot cannot leak into the fallback DTB's memory topology.
   */
  flags = spin_lock_irqsave(&g_stm32h7_mem_lock);
  was_initialized = g_stm32h7_initialized;
  spin_unlock_irqrestore(&g_stm32h7_mem_lock, flags);
  if (was_initialized)
    {
      stm32h7_mpu_reset_external_ram_regions();
    }

#ifdef CONFIG_OS_DMA
  {
    os_memory_window *tmp_windows;
    const os_onchip_heap_table_header *tbl;
    os_memory_topology topo;

    if ((size_t)window_count > (SIZE_MAX / sizeof(os_memory_window)))
      {
        return MEM_RES(OS_CONFIG_CONFLICT);
      }

    tmp_windows = kmm_zalloc((size_t)window_count * sizeof(os_memory_window));
    if (tmp_windows == NULL)
      {
        return MEM_RES(OS_NO_MEMORY);
      }

    for (i = 0u; i < window_count; i++)
      {
        const os_memory_window *src = &windows[i];
        os_memory_window *dst = &tmp_windows[i];
        uint8_t live_access = src->access;
        uint8_t live_policy = OS_CACHE_POLICY_NONE;
        uint16_t live_line = 0u;

        /* Cortex-M7 ITCM (0x00000000) & DTCM (0x20000000) bypass L1 D-Cache.
         * Flash (0x08000000), on-chip SRAMs (>= 0x24000000), and any declared
         * external memory windows (e.g. OCTOSPI1 0x90000000 / FMC 0xC0000000..0xD1FFFFFF)
         * are inspected purely via SCB & MPU control registers without touching
         * the window's address space, so uninitialized external controllers
         * guarded by MPU Region 0 (AP == 0 / NO_ACCESS) cleanly report
         * OS_MEMORY_ACCESS_NONE + OS_CACHE_POLICY_NONE and never fault.
         */
        if (src->size > 0u &&
            (src->cpu_base == 0x08000000u || src->cpu_base >= 0x24000000u))
          {
            uint8_t mpu_access = OS_MEMORY_ACCESS_NONE;
            res = stm32h7_query_mpu_window_policy(
                src->cpu_base, src->size, &mpu_access, &live_policy, &live_line);
            if (res.code != OS_OK)
              {
                kmm_free(tmp_windows);
                return res;
              }

            if (mpu_access == OS_MEMORY_ACCESS_NONE)
              {
                live_access = OS_MEMORY_ACCESS_NONE;
              }
            else
              {
                live_access = (uint8_t)(src->access & mpu_access);
              }
          }

        *dst = *src;
        dst->access = live_access;
        dst->cache_policy = live_policy;
        dst->cache_line_bytes = live_line;
      }

    flags = spin_lock_irqsave(&g_stm32h7_mem_lock);
    tbl = g_stm32h7_onchip_heaps;
    spin_unlock_irqrestore(&g_stm32h7_mem_lock, flags);

    if (tbl == NULL)
      {
        kmm_free(tmp_windows);
        return MEM_RES(OS_CONFIG_CONFLICT);
      }

    /* Fail fast before mutating topology if Post-Link patch_onchip_heaps.py
     * did not stamp a valid v3 table.
     */
    res = os_dma_validate_onchip_heap_table(tbl);
    if (res.code != OS_OK)
      {
        kmm_free(tmp_windows);
        return res;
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

    /* Register all Post-Link derived on-chip SRAM heaps, deriving each heap's
     * name directly from its enclosing /memory-windows Resource Tree window.
     */
    res = os_dma_apply_onchip_heaps(tbl);
    if (res.code != OS_OK)
      {
        return res;
      }
  }
#else
  for (i = 0u; i < window_count; i++)
    {
      const os_memory_window *src = &windows[i];

      if (src->size > 0u &&
          (src->cpu_base == 0x08000000u || src->cpu_base >= 0x24000000u))
        {
          uint8_t mpu_access = OS_MEMORY_ACCESS_NONE;
          uint8_t live_policy = OS_CACHE_POLICY_NONE;
          uint16_t live_line = 0u;

          OS_TRY(stm32h7_query_mpu_window_policy(
              src->cpu_base, src->size, &mpu_access, &live_policy, &live_line));
        }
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
  uint8_t live_access = desired_access;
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

  if (cpu_base == 0x08000000u || cpu_base >= 0x24000000u)
    {
      uint8_t mpu_access = OS_MEMORY_ACCESS_NONE;
      OS_TRY(stm32h7_query_mpu_window_policy(
          cpu_base, size, &mpu_access, &live_policy, &live_line));
      if (mpu_access == OS_MEMORY_ACCESS_NONE)
        {
          live_access = OS_MEMORY_ACCESS_NONE;
        }
      else
        {
          live_access = (uint8_t)(desired_access & mpu_access);
        }
    }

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
