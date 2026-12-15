#ifndef __H7_MOCK_NUTTX_WQUEUE_H
#define __H7_MOCK_NUTTX_WQUEUE_H

#include <nuttx/clock.h>
#include <nuttx/compiler.h>
#include <stdbool.h>
#include <stdint.h>
#include <time.h>

#ifndef LPWORK
#  define LPWORK 1
#endif

#ifndef MSEC2TICK
#  define MSEC2TICK(msec) ((clock_t)(msec))
#endif

typedef void (*worker_t)(void *arg);

struct work_s
{
  worker_t worker;
  void    *arg;
  int      qid;
  bool     queued;
};

int work_queue(int qid, struct work_s *work, worker_t worker,
               void *arg, clock_t delay);
int work_cancel_sync(int qid, struct work_s *work);

#endif /* __H7_MOCK_NUTTX_WQUEUE_H */
