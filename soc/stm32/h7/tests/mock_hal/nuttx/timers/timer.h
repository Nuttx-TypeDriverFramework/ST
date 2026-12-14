#ifndef __H7_MOCK_NUTTX_TIMERS_TIMER_H
#define __H7_MOCK_NUTTX_TIMERS_TIMER_H

#include <stdbool.h>
#include <stdint.h>

typedef bool (*tccb_t)(uint32_t *next_interval, void *arg);

struct timer_status_s
{
  uint32_t flags;
  uint32_t timeout;
  uint32_t timeleft;
};

struct timer_lowerhalf_s;

struct timer_ops_s
{
  int  (*start)(struct timer_lowerhalf_s *lower);
  int  (*stop)(struct timer_lowerhalf_s *lower);
  int  (*getstatus)(struct timer_lowerhalf_s *lower, struct timer_status_s *status);
  int  (*settimeout)(struct timer_lowerhalf_s *lower, uint32_t timeout);
  void (*setcallback)(struct timer_lowerhalf_s *lower, tccb_t callback, void *arg);
  int  (*ioctl)(struct timer_lowerhalf_s *lower, int cmd, unsigned long arg);
  int  (*maxtimeout)(struct timer_lowerhalf_s *lower, uint32_t *maxtimeout);
};

struct timer_lowerhalf_s
{
  const struct timer_ops_s *ops;
};

#endif /* __H7_MOCK_NUTTX_TIMERS_TIMER_H */
