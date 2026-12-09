#ifndef __H7_MOCK_NUTTX_CACHE_H
#define __H7_MOCK_NUTTX_CACHE_H

#include <stdint.h>

static inline void up_invalidate_dcache(uintptr_t start, uintptr_t end)
{
  (void)start;
  (void)end;
}

static inline void up_invalidate_icache_all(void)
{
}

#endif /* __H7_MOCK_NUTTX_CACHE_H */
