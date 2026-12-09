#ifndef __H7_MOCK_SYSLOG_H
#define __H7_MOCK_SYSLOG_H

#define LOG_ERR  3
#define LOG_WARN 4
#define LOG_INFO 6

static inline void syslog(int priority, const char *fmt, ...)
{
  (void)priority;
  (void)fmt;
}

#endif /* __H7_MOCK_SYSLOG_H */
