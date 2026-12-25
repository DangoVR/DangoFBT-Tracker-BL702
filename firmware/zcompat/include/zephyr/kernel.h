/*
 * Zephyr kernel API subset on FreeRTOS (BL702 port of the upstream nRF firmware).
 *
 * Time base: kernel ticks are 32768 Hz like the nRF RTC build (CONFIG_SYS_CLOCK_TICKS_PER_SEC),
 * derived from the 1 MHz BL702 mtimer. Hardware "cycles" are the same 32768 Hz ticks.
 * Priorities: Zephyr p (lower = more urgent, negative = cooperative) -> FreeRTOS 24 - p.
 */
#ifndef ZCOMPAT_KERNEL_H_
#define ZCOMPAT_KERNEL_H_

#include <errno.h>
#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/sys/atomic.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>
#include <zephyr/toolchain.h>
#include <zephyr/types.h>
#include <zephyr/irq.h>
#include <zephyr/logging/log.h>
#include <zephyr/init.h>
#include <zephyr/device.h>

#include "FreeRTOS.h"
#include "event_groups.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"
#include "timers.h"

#ifndef CONFIG_SYS_CLOCK_TICKS_PER_SEC
#define CONFIG_SYS_CLOCK_TICKS_PER_SEC 32768
#endif
#ifndef CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC
#define CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC 32768
#endif

/* ------------------------------------------------------------------ time */
typedef int64_t k_ticks_t;
typedef struct {
    k_ticks_t ticks;
} k_timeout_t;

#define K_TICKS_FOREVER ((k_ticks_t)-1)
#define Z_TIMEOUT_TICKS(t) ((k_timeout_t){ .ticks = (t) })
#define K_NO_WAIT Z_TIMEOUT_TICKS(0)
#define K_FOREVER Z_TIMEOUT_TICKS(K_TICKS_FOREVER)
#define K_TICKS(t) Z_TIMEOUT_TICKS((k_ticks_t)(t))
#define K_USEC(t) Z_TIMEOUT_TICKS(k_us_to_ticks_ceil64((uint64_t)(t)))
#define K_NSEC(t) K_USEC((t) / 1000)
#define K_MSEC(t) Z_TIMEOUT_TICKS(k_ms_to_ticks_ceil64((uint64_t)(t)))
#define K_SECONDS(s) K_MSEC((s)*1000)
#define K_MINUTES(m) K_SECONDS((m)*60)
#define K_HOURS(h) K_MINUTES((h)*60)
/* Absolute timeouts are encoded like Zephyr: ticks = -2 - absolute */
#define K_TIMEOUT_ABS_TICKS(t) Z_TIMEOUT_TICKS(-2 - (k_ticks_t)(t))
#define K_TIMEOUT_ABS_MS(t) K_TIMEOUT_ABS_TICKS(k_ms_to_ticks_ceil64(t))
#define K_TIMEOUT_EQ(a, b) ((a).ticks == (b).ticks)

#define Z_HZ_ticks CONFIG_SYS_CLOCK_TICKS_PER_SEC

static inline uint64_t k_us_to_ticks_floor64(uint64_t t) { return (t * Z_HZ_ticks) / 1000000ULL; }
static inline uint64_t k_us_to_ticks_ceil64(uint64_t t) { return (t * Z_HZ_ticks + 999999ULL) / 1000000ULL; }
static inline uint64_t k_us_to_ticks_near64(uint64_t t) { return (t * Z_HZ_ticks + 500000ULL) / 1000000ULL; }
static inline uint32_t k_us_to_ticks_floor32(uint32_t t) { return (uint32_t)k_us_to_ticks_floor64(t); }
static inline uint32_t k_us_to_ticks_ceil32(uint32_t t) { return (uint32_t)k_us_to_ticks_ceil64(t); }
static inline uint32_t k_us_to_ticks_near32(uint32_t t) { return (uint32_t)k_us_to_ticks_near64(t); }
static inline uint64_t k_ms_to_ticks_floor64(uint64_t t) { return (t * Z_HZ_ticks) / 1000ULL; }
static inline uint64_t k_ms_to_ticks_ceil64(uint64_t t) { return (t * Z_HZ_ticks + 999ULL) / 1000ULL; }
static inline uint64_t k_ms_to_ticks_near64(uint64_t t) { return (t * Z_HZ_ticks + 500ULL) / 1000ULL; }
static inline uint32_t k_ms_to_ticks_floor32(uint32_t t) { return (uint32_t)k_ms_to_ticks_floor64(t); }
static inline uint32_t k_ms_to_ticks_ceil32(uint32_t t) { return (uint32_t)k_ms_to_ticks_ceil64(t); }
static inline uint32_t k_ms_to_ticks_near32(uint32_t t) { return (uint32_t)k_ms_to_ticks_near64(t); }
static inline uint64_t k_ticks_to_us_floor64(uint64_t t) { return (t * 1000000ULL) / Z_HZ_ticks; }
static inline uint64_t k_ticks_to_us_ceil64(uint64_t t) { return (t * 1000000ULL + Z_HZ_ticks - 1) / Z_HZ_ticks; }
static inline uint64_t k_ticks_to_us_near64(uint64_t t) { return (t * 1000000ULL + Z_HZ_ticks / 2) / Z_HZ_ticks; }
static inline uint32_t k_ticks_to_us_floor32(uint32_t t) { return (uint32_t)k_ticks_to_us_floor64(t); }
static inline uint32_t k_ticks_to_us_ceil32(uint32_t t) { return (uint32_t)k_ticks_to_us_ceil64(t); }
static inline uint32_t k_ticks_to_us_near32(uint32_t t) { return (uint32_t)k_ticks_to_us_near64(t); }
static inline uint64_t k_ticks_to_ms_floor64(uint64_t t) { return (t * 1000ULL) / Z_HZ_ticks; }
static inline uint64_t k_ticks_to_ms_ceil64(uint64_t t) { return (t * 1000ULL + Z_HZ_ticks - 1) / Z_HZ_ticks; }
static inline uint64_t k_ticks_to_ms_near64(uint64_t t) { return (t * 1000ULL + Z_HZ_ticks / 2) / Z_HZ_ticks; }
static inline uint32_t k_ticks_to_ms_floor32(uint32_t t) { return (uint32_t)k_ticks_to_ms_floor64(t); }
static inline uint32_t k_ticks_to_ms_ceil32(uint32_t t) { return (uint32_t)k_ticks_to_ms_ceil64(t); }
static inline uint32_t k_ticks_to_ms_near32(uint32_t t) { return (uint32_t)k_ticks_to_ms_near64(t); }
static inline uint64_t k_ticks_to_ns_floor64(uint64_t t) { return (t * 1000000000ULL) / Z_HZ_ticks; }
/* cycles == ticks (32768 Hz) */
static inline uint32_t k_cyc_to_us_floor32(uint32_t c) { return k_ticks_to_us_floor32(c); }
static inline uint32_t k_cyc_to_us_near32(uint32_t c) { return k_ticks_to_us_near32(c); }
static inline uint32_t k_cyc_to_us_ceil32(uint32_t c) { return k_ticks_to_us_ceil32(c); }
static inline uint64_t k_cyc_to_us_floor64(uint64_t c) { return k_ticks_to_us_floor64(c); }
static inline uint64_t k_cyc_to_us_near64(uint64_t c) { return k_ticks_to_us_near64(c); }
static inline uint64_t k_cyc_to_ns_floor64(uint64_t c) { return k_ticks_to_ns_floor64(c); }
static inline uint32_t k_cyc_to_ms_floor32(uint32_t c) { return k_ticks_to_ms_floor32(c); }
static inline uint64_t k_cyc_to_ms_floor64(uint64_t c) { return k_ticks_to_ms_floor64(c); }
static inline uint32_t k_us_to_cyc_ceil32(uint32_t t) { return k_us_to_ticks_ceil32(t); }
static inline uint32_t k_us_to_cyc_floor32(uint32_t t) { return k_us_to_ticks_floor32(t); }
static inline uint32_t k_ms_to_cyc_ceil32(uint32_t t) { return k_ms_to_ticks_ceil32(t); }
static inline uint64_t k_cyc_to_ticks_floor64(uint64_t c) { return c; }
static inline uint64_t k_ticks_to_cyc_floor64(uint64_t t) { return t; }
static inline uint32_t sys_clock_hw_cycles_per_sec(void) { return CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC; }

uint64_t zc_time_us(void);              /* 1 MHz mtimer, 64-bit */
int64_t k_uptime_ticks(void);
static inline int64_t k_uptime_get(void) { return (int64_t)k_ticks_to_ms_floor64((uint64_t)k_uptime_ticks()); }
static inline uint32_t k_uptime_get_32(void) { return (uint32_t)k_uptime_get(); }
static inline int64_t k_uptime_seconds(void) { return k_uptime_get() / 1000; }
static inline int64_t k_uptime_delta(int64_t *reftime)
{
    int64_t uptime = k_uptime_get(), delta = uptime - *reftime;
    *reftime = uptime;
    return delta;
}
static inline uint32_t k_cycle_get_32(void) { return (uint32_t)k_uptime_ticks(); }
static inline uint64_t k_cycle_get_64(void) { return (uint64_t)k_uptime_ticks(); }
static inline uint32_t sys_clock_tick_get_32(void) { return (uint32_t)k_uptime_ticks(); }
static inline int64_t sys_clock_tick_get(void) { return k_uptime_ticks(); }
static inline uint32_t sys_clock_cycle_get_32(void) { return (uint32_t)k_uptime_ticks(); }
/* Remaining relative ticks of a timeout from now (FOREVER -> -1). */
k_ticks_t zc_timeout_rel_ticks(k_timeout_t t);
TickType_t zc_timeout_to_os(k_timeout_t t);
/* Wake a task (notification count). Never switches tasks inside irq_lock():
 * this RISC-V port yields with ecall, which would run the woken task at once,
 * with interrupts on, in the middle of the caller's critical section. */
void zc_notify_give(TaskHandle_t task);
k_timeout_t sys_timepoint_calc_dummy(void);

void k_busy_wait(uint32_t usec_to_wait);
int32_t k_sleep(k_timeout_t timeout);
static inline int32_t k_msleep(int32_t ms) { return k_sleep(K_MSEC(ms)); }
int32_t k_usleep(int32_t us);
static inline void k_yield(void) { taskYIELD(); }

/* ------------------------------------------------------------------ ISR / locks */
bool k_is_in_isr(void);
static inline bool k_is_pre_kernel(void) { return xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED; }

struct k_spinlock {
    int dummy;
};
typedef struct {
    unsigned int key;
} k_spinlock_key_t;
static inline k_spinlock_key_t k_spin_lock(struct k_spinlock *l)
{
    (void)l;
    k_spinlock_key_t k = { irq_lock() };
    return k;
}
static inline void k_spin_unlock(struct k_spinlock *l, k_spinlock_key_t key)
{
    (void)l;
    irq_unlock(key.key);
}
static inline int k_spin_trylock(struct k_spinlock *l, k_spinlock_key_t *k)
{
    *k = k_spin_lock(l);
    return 0;
}
#define K_SPINLOCK(lck) for (k_spinlock_key_t __k = k_spin_lock(lck), *__i = &__k; __i; k_spin_unlock(lck, __k), __i = NULL)

static inline void k_sched_lock(void) { vTaskSuspendAll(); }
static inline void k_sched_unlock(void) { (void)xTaskResumeAll(); }

/* ------------------------------------------------------------------ threads */
#define K_ESSENTIAL BIT(0)
#define K_FP_REGS BIT(1)
#define K_USER BIT(2)
#define K_INHERIT_PERMS BIT(3)
#define K_LOWEST_APPLICATION_THREAD_PRIO 14
#define K_HIGHEST_APPLICATION_THREAD_PRIO (-16)
#define K_PRIO_COOP(x) (-(16 - (x)))
#define K_PRIO_PREEMPT(x) (x)
#define K_IDLE_PRIO 15

typedef void (*k_thread_entry_t)(void *p1, void *p2, void *p3);

#define ZC_STACK_EXTRA 640 /* FreeRTOS context+FP frame (~264 B; ISRs use xISRStackTop) + 256 B printk/LOG format buffer */

struct k_thread {
    StaticTask_t tcb;
    TaskHandle_t handle;
    k_thread_entry_t entry;
    void *p1, *p2, *p3;
    int prio;
    uint32_t delay_ms;
    const char *name;
    SemaphoreHandle_t join;
    StaticSemaphore_t *join_buf; /* Only threads joined by another task need storage. */
    volatile bool done;
    volatile bool parked; /* entry returned; the FreeRTOS task is suspended for reuse */
};
typedef struct k_thread *k_tid_t;
typedef StackType_t k_thread_stack_t;

/* newlib vsnprintf alone needs several hundred bytes: tiny nRF stacks (256 B log threads) get a floor */
#define ZC_STACK_MIN 768
#define K_THREAD_STACK_LEN(size)                                                                                  \
    ((((size) < ZC_STACK_MIN ? ZC_STACK_MIN : (size)) + ZC_STACK_EXTRA + sizeof(StackType_t) - 1) / sizeof(StackType_t))
#define K_THREAD_STACK_DEFINE(sym, size) StackType_t __aligned(16) sym[K_THREAD_STACK_LEN(size)]
#define K_KERNEL_STACK_DEFINE(sym, size) K_THREAD_STACK_DEFINE(sym, size)
#define K_THREAD_STACK_ARRAY_DEFINE(sym, n, size) StackType_t __aligned(16) sym[n][K_THREAD_STACK_LEN(size)]
#define K_THREAD_STACK_SIZEOF(sym) sizeof(sym)
#define K_KERNEL_STACK_SIZEOF(sym) sizeof(sym)
#define K_THREAD_STACK_EXTERN(sym) extern StackType_t sym[]

int zc_prio_to_os(int zprio);
k_tid_t k_thread_create(struct k_thread *new_thread, k_thread_stack_t *stack, size_t stack_size,
                        k_thread_entry_t entry, void *p1, void *p2, void *p3, int prio, uint32_t options,
                        k_timeout_t delay);
k_tid_t k_current_get(void);
void k_thread_abort(k_tid_t thread);
int k_thread_join(struct k_thread *thread, k_timeout_t timeout);
int k_thread_name_set(k_tid_t thread, const char *str);
const char *k_thread_name_get(k_tid_t thread);
void k_thread_priority_set(k_tid_t thread, int prio);
int k_thread_priority_get(k_tid_t thread);
void k_thread_start(k_tid_t thread);
void k_thread_suspend(k_tid_t thread);
void k_thread_resume(k_tid_t thread);
void k_wakeup(k_tid_t thread);

/* Static threads: registered by constructors, started by zc_start_static_threads(). */
struct zc_static_thread {
    struct k_thread *thread;
    StackType_t *stack;
    size_t stack_bytes;
    k_thread_entry_t entry;
    void *p1, *p2, *p3;
    int prio;
    int32_t delay_ms;
    const char *name;
    struct zc_static_thread *next;
};
void zc_register_static_thread(struct zc_static_thread *t);
void zc_start_static_threads(void);

#define K_THREAD_DEFINE(_tname, _stack_size, _entry, _p1, _p2, _p3, _prio, _options, _delay)          \
    static K_THREAD_STACK_DEFINE(_k_thread_stack_##_tname, _stack_size);                                \
    static struct k_thread _k_thread_obj_##_tname;                                                      \
    static struct zc_static_thread _k_thread_reg_##_tname = {                                           \
        .thread = &_k_thread_obj_##_tname,                                                              \
        .stack = _k_thread_stack_##_tname,                                                              \
        .stack_bytes = sizeof(_k_thread_stack_##_tname),                                                \
        .entry = (k_thread_entry_t)(_entry),                                                            \
        .p1 = (void *)(_p1),                                                                            \
        .p2 = (void *)(_p2),                                                                            \
        .p3 = (void *)(_p3),                                                                            \
        .prio = (_prio),                                                                                \
        .delay_ms = (_delay),                                                                           \
        .name = #_tname,                                                                                \
    };                                                                                                  \
    __attribute__((constructor)) static void _k_thread_ctor_##_tname(void)                              \
    {                                                                                                   \
        zc_register_static_thread(&_k_thread_reg_##_tname);                                             \
    }                                                                                                   \
    const k_tid_t _tname = &_k_thread_obj_##_tname

/* ------------------------------------------------------------------ mutex / sem */
struct k_mutex {
    StaticSemaphore_t buf;
    SemaphoreHandle_t h;
};
#define Z_MUTEX_INITIALIZER(obj) { 0 }
#define K_MUTEX_DEFINE(name) struct k_mutex name = Z_MUTEX_INITIALIZER(name)
int k_mutex_init(struct k_mutex *mutex);
int k_mutex_lock(struct k_mutex *mutex, k_timeout_t timeout);
int k_mutex_unlock(struct k_mutex *mutex);

#define K_SEM_MAX_LIMIT UINT_MAX
struct k_sem {
    StaticSemaphore_t buf;
    SemaphoreHandle_t h;
    unsigned int initial;
    unsigned int limit;
};
#define Z_SEM_INITIALIZER(obj, initial_count, count_limit) { .h = NULL, .initial = (initial_count), .limit = (count_limit) }
#define K_SEM_DEFINE(name, initial_count, count_limit) struct k_sem name = Z_SEM_INITIALIZER(name, initial_count, count_limit)
int k_sem_init(struct k_sem *sem, unsigned int initial_count, unsigned int limit);
int k_sem_take(struct k_sem *sem, k_timeout_t timeout);
void k_sem_give(struct k_sem *sem);
void k_sem_reset(struct k_sem *sem);
unsigned int k_sem_count_get(struct k_sem *sem);

/* ------------------------------------------------------------------ msgq */
struct k_msgq {
    StaticQueue_t buf;
    QueueHandle_t h;
    size_t msg_size;
    uint32_t max_msgs;
    char *buffer_start;
};
struct k_msgq_attrs {
    size_t msg_size;
    uint32_t max_msgs;
    uint32_t used_msgs;
};
#define Z_MSGQ_INITIALIZER(obj, q_buffer, q_msg_size, q_max_msgs) \
    { .h = NULL, .msg_size = (q_msg_size), .max_msgs = (q_max_msgs), .buffer_start = (char *)(q_buffer) }
#define STRUCT_SECTION_ITERABLE(struct_type, varname) struct struct_type varname
#define K_MSGQ_DEFINE(q_name, q_msg_size, q_max_msgs, q_align)                                   \
    static char __aligned(4) _k_fifo_buf_##q_name[(q_max_msgs) * (q_msg_size)];                  \
    struct k_msgq q_name = Z_MSGQ_INITIALIZER(q_name, _k_fifo_buf_##q_name, q_msg_size, q_max_msgs)
void k_msgq_init(struct k_msgq *msgq, char *buffer, size_t msg_size, uint32_t max_msgs);
int k_msgq_put(struct k_msgq *msgq, const void *data, k_timeout_t timeout);
int k_msgq_get(struct k_msgq *msgq, void *data, k_timeout_t timeout);
int k_msgq_peek(struct k_msgq *msgq, void *data);
void k_msgq_purge(struct k_msgq *msgq);
uint32_t k_msgq_num_used_get(struct k_msgq *msgq);
uint32_t k_msgq_num_free_get(struct k_msgq *msgq);
void k_msgq_get_attrs(struct k_msgq *msgq, struct k_msgq_attrs *attrs);

/* ------------------------------------------------------------------ work queues */
struct k_work;
struct k_work_q;
typedef void (*k_work_handler_t)(struct k_work *work);
enum {
    K_WORK_RUNNING = BIT(0),
    K_WORK_CANCELING = BIT(1),
    K_WORK_QUEUED = BIT(2),
    K_WORK_DELAYED = BIT(3),
    K_WORK_FLUSHING = BIT(4),
};
struct k_work {
    k_work_handler_t handler;
    struct k_work_q *queue;
    volatile uint32_t flags;
};
struct k_work_delayable {
    struct k_work work;
    StaticTimer_t tbuf;
    TimerHandle_t timer;
    struct k_work_q *queue;
};
struct k_work_q {
    struct k_thread thread;
    StaticQueue_t qbuf;
    QueueHandle_t q;
    struct k_work *qstore[16];
    const char *name;
};
struct k_work_queue_config {
    const char *name;
    bool no_yield;
    bool essential;
};
struct k_work_sync {
    int dummy;
};
#define Z_WORK_INITIALIZER(work_handler) { .handler = (work_handler) }
#define K_WORK_DEFINE(work, work_handler) struct k_work work = Z_WORK_INITIALIZER(work_handler)
#define Z_WORK_DELAYABLE_INITIALIZER(work_handler) { .work = { .handler = (work_handler) } }
#define K_WORK_DELAYABLE_DEFINE(work, work_handler) struct k_work_delayable work = Z_WORK_DELAYABLE_INITIALIZER(work_handler)
extern struct k_work_q k_sys_work_q;
void k_work_init(struct k_work *work, k_work_handler_t handler);
int k_work_submit(struct k_work *work);
int k_work_submit_to_queue(struct k_work_q *queue, struct k_work *work);
int k_work_busy_get(const struct k_work *work);
static inline bool k_work_is_pending(const struct k_work *work) { return (k_work_busy_get(work) & (K_WORK_QUEUED | K_WORK_DELAYED)) != 0; }
bool k_work_cancel_sync(struct k_work *work, struct k_work_sync *sync);
int k_work_cancel(struct k_work *work);
bool k_work_flush(struct k_work *work, struct k_work_sync *sync);
void k_work_init_delayable(struct k_work_delayable *dwork, k_work_handler_t handler);
static inline struct k_work_delayable *k_work_delayable_from_work(struct k_work *work)
{
    return CONTAINER_OF(work, struct k_work_delayable, work);
}
int k_work_schedule(struct k_work_delayable *dwork, k_timeout_t delay);
int k_work_schedule_for_queue(struct k_work_q *queue, struct k_work_delayable *dwork, k_timeout_t delay);
int k_work_reschedule(struct k_work_delayable *dwork, k_timeout_t delay);
int k_work_reschedule_for_queue(struct k_work_q *queue, struct k_work_delayable *dwork, k_timeout_t delay);
int k_work_cancel_delayable(struct k_work_delayable *dwork);
bool k_work_cancel_delayable_sync(struct k_work_delayable *dwork, struct k_work_sync *sync);
int k_work_delayable_busy_get(const struct k_work_delayable *dwork);
static inline bool k_work_delayable_is_pending(const struct k_work_delayable *dwork) { return k_work_delayable_busy_get(dwork) != 0; }
k_ticks_t k_work_delayable_remaining_get(const struct k_work_delayable *dwork);
void k_work_queue_init(struct k_work_q *queue);
void k_work_queue_start(struct k_work_q *queue, k_thread_stack_t *stack, size_t stack_size, int prio,
                        const struct k_work_queue_config *cfg);

/* ------------------------------------------------------------------ timers */
struct k_timer;
typedef void (*k_timer_expiry_t)(struct k_timer *timer);
typedef void (*k_timer_stop_t)(struct k_timer *timer);
struct k_timer {
    StaticTimer_t tbuf;
    TimerHandle_t h;
    k_timer_expiry_t expiry_fn;
    k_timer_stop_t stop_fn;
    k_timeout_t period;
    volatile uint32_t status;
    void *user_data;
    bool first;
};
#define Z_TIMER_INITIALIZER(obj, expiry, stop) { .h = NULL, .expiry_fn = (expiry), .stop_fn = (stop) }
#define K_TIMER_DEFINE(name, expiry_fn, stop_fn) struct k_timer name = Z_TIMER_INITIALIZER(name, expiry_fn, stop_fn)
void k_timer_init(struct k_timer *timer, k_timer_expiry_t expiry_fn, k_timer_stop_t stop_fn);
void k_timer_start(struct k_timer *timer, k_timeout_t duration, k_timeout_t period);
void k_timer_stop(struct k_timer *timer);
uint32_t k_timer_status_get(struct k_timer *timer);
uint32_t k_timer_status_sync(struct k_timer *timer);
k_ticks_t k_timer_remaining_ticks(const struct k_timer *timer);
static inline uint32_t k_timer_remaining_get(struct k_timer *timer) { return k_ticks_to_ms_floor32((uint32_t)k_timer_remaining_ticks(timer)); }
static inline void k_timer_user_data_set(struct k_timer *timer, void *user_data) { timer->user_data = user_data; }
static inline void *k_timer_user_data_get(const struct k_timer *timer) { return timer->user_data; }

/* ------------------------------------------------------------------ events */
struct k_event {
    StaticEventGroup_t buf;
    EventGroupHandle_t h;
};
#define Z_EVENT_INITIALIZER(obj) { .h = NULL }
#define K_EVENT_DEFINE(name) struct k_event name = Z_EVENT_INITIALIZER(name)
void k_event_init(struct k_event *event);
uint32_t k_event_post(struct k_event *event, uint32_t events);
uint32_t k_event_set(struct k_event *event, uint32_t events);
uint32_t k_event_clear(struct k_event *event, uint32_t events);
uint32_t k_event_wait(struct k_event *event, uint32_t events, bool reset, k_timeout_t timeout);
uint32_t k_event_wait_all(struct k_event *event, uint32_t events, bool reset, k_timeout_t timeout);
uint32_t k_event_test(struct k_event *event, uint32_t events_mask);

/* ------------------------------------------------------------------ memory */
void *k_malloc(size_t size);
void *k_calloc(size_t nmemb, size_t size);
void k_free(void *ptr);

/* ------------------------------------------------------------------ fatal */
#define K_ERR_CPU_EXCEPTION 0
#define K_ERR_SPURIOUS_IRQ 1
#define K_ERR_STACK_CHK_FAIL 2
#define K_ERR_KERNEL_OOPS 3
#define K_ERR_KERNEL_PANIC 4
#define k_oops() zc_fatal(K_ERR_KERNEL_OOPS)
#define k_panic() zc_fatal(K_ERR_KERNEL_PANIC)
FUNC_NORETURN void zc_fatal(unsigned int reason);

#endif
