#ifndef __H7_MOCK_NUTTX_KMALLOC_H
#define __H7_MOCK_NUTTX_KMALLOC_H

#include <stddef.h>
#include <stdlib.h>

static inline void *kmm_zalloc(size_t size)
{
  return calloc(1u, size);
}

static inline void kmm_free(void *ptr)
{
  free(ptr);
}

#endif /* __H7_MOCK_NUTTX_KMALLOC_H */
