#ifndef HOST_STUB_CH_H
#define HOST_STUB_CH_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

typedef uint32_t systime_t;
typedef int32_t msg_t;
typedef struct ch_thread thread_t;
typedef struct {
  int dummy;
} threads_queue_t;
typedef struct {
  int dummy;
} BaseSequentialStream;
typedef uint32_t eventmask_t;
typedef uint32_t tprio_t;

#define FALSE 0
#define TRUE 1
#define MSG_OK ((msg_t)0)
#define MSG_RESET ((msg_t)-2)
#define TIME_INFINITE ((systime_t)-1)
#define NORMALPRIO 64
#define CH_CFG_ST_FREQUENCY 100000u

#define MS2ST(msec) ((systime_t)((((uint64_t)(msec)) * CH_CFG_ST_FREQUENCY + 999ULL) / 1000ULL))
#define US2ST(usec) ((systime_t)((((uint64_t)(usec)) * CH_CFG_ST_FREQUENCY + 999999ULL) / 1000000ULL))
#define S2ST(sec) ((systime_t)((uint64_t)(sec) * CH_CFG_ST_FREQUENCY))

#define THD_WORKING_AREA(s, n) uint8_t s[(n)]
#define THD_FUNCTION(tname, arg) void tname(void *arg)

extern systime_t host_systime;
static inline systime_t chVTGetSystemTimeX(void) { return host_systime; }
static inline void chSysInit(void) {}
static inline void chRegSetThreadName(const char *name) { (void)name; }
static inline thread_t *chThdCreateStatic(void *wsp, size_t size, tprio_t prio, void (*pf)(void *), void *arg) {
  (void)wsp; (void)size; (void)prio; (void)pf; (void)arg;
  return NULL;
}
#ifdef HOST_CUSTOM_THREAD_HOOKS
thread_t *chThdGetSelfX(void);
#else
static inline thread_t *chThdGetSelfX(void) { return NULL; }
#endif
#ifdef HOST_CUSTOM_OSAL_HOOKS
void chThdSleepMilliseconds(uint32_t ms);
void osalSysLock(void);
void osalSysUnlock(void);
void osalThreadDequeueNextI(threads_queue_t *tqp, msg_t msg);
msg_t osalThreadEnqueueTimeoutS(threads_queue_t *tqp, systime_t time);
void osalOsRescheduleS(void);
#else
static inline void chThdSleepMilliseconds(uint32_t ms) { (void)ms; }
static inline void osalSysLock(void) {}
static inline void osalSysUnlock(void) {}
static inline void osalThreadDequeueNextI(threads_queue_t *tqp, msg_t msg) { (void)tqp; (void)msg; }
static inline msg_t osalThreadEnqueueTimeoutS(threads_queue_t *tqp, systime_t time) { (void)tqp; (void)time; return MSG_OK; }
static inline void osalOsRescheduleS(void) {}
#endif
static inline void osalThreadQueueObjectInit(threads_queue_t *tqp) { (void)tqp; }

extern void host_wfi_hook(void);
#define __WFI() host_wfi_hook()
static inline void chThdSleep(systime_t ticks) {
  host_systime += ticks;
  host_wfi_hook();
}
#define __STATIC_INLINE static inline

static inline uint32_t __ROR(uint32_t op1, uint32_t op2) {
  op2 &= 31u;
  return op2 ? ((op1 >> op2) | (op1 << (32u - op2))) : op1;
}

static inline int16_t __REVSH(int16_t val) {
  uint16_t u = (uint16_t)val;
  return (int16_t)((u >> 8) | (u << 8));
}

#endif
