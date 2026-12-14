/* Initial SRAM heap placement exported to NuttX memory manager */
#include <nuttx/config.h>
#include <nuttx/arch.h>

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef CONFIG_HEAP_COLORATION
#  ifndef HEAP_COLOR
#    define HEAP_COLOR 'h'
#  endif
#endif

extern const uintptr_t g_idle_topstack;
extern uint8_t _eram[];

void up_allocate_heap(void **heap_start, size_t *heap_size)
{
  uintptr_t eram = (uintptr_t)_eram;
  size_t size = (eram > g_idle_topstack) ?
                (size_t)(eram - g_idle_topstack) : 0u;

  *heap_start = (void *)g_idle_topstack;
  *heap_size = size;
#ifdef CONFIG_HEAP_COLORATION
  if (size > 0u)
    {
      memset(*heap_start, HEAP_COLOR, size);
    }
#endif
}

#if defined(CONFIG_MM_REGIONS) && (CONFIG_MM_REGIONS > 1)
void arm_addregion(void)
{
}
#endif
