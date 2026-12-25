/* Zephyr kernel API on FreeRTOS: implementation (see zephyr/kernel.h). */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>

#include <zephyr/kernel.h>

#include "bflb_mtimer.h"
#include "bl702_glb.h"

#define OS_HZ configTICK_RATE_HZ

/* ------------------------------------------------------------------ time */
uint64_t zc_time_us(void)
{
    return bflb_mtimer_get_time_us();
}

int64_t k_uptime_ticks(void)
{
    /* 32768 / 1e6 = 512 / 15625 */
    return (int64_t)((zc_time_us() * 512ULL) / 15625ULL);
}

k_ticks_t zc_timeout_rel_ticks(k_timeout_t t)
{
    if (t.ticks == K_TICKS_FOREVER) {
        return -1;
    }
    if (t.ticks < -1) {
        k_ticks_t rel = (-2 - t.ticks) - k_uptime_ticks();
        return rel > 0 ? rel : 0;
    }
    return t.ticks;
}

TickType_t zc_timeout_to_os(k_timeout_t t)
{
    k_ticks_t rel = zc_timeout_rel_ticks(t);
    if (rel < 0) {
        return portMAX_DELAY;
    }
    if (rel == 0) {
        return 0;
    }
    /* ceil(rel * OS_HZ / 32768) + 1 so that at least the requested time passes */
    uint64_t os = ((uint64_t)rel * OS_HZ + CONFIG_SYS_CLOCK_TICKS_PER_SEC - 1) / CONFIG_SYS_CLOCK_TICKS_PER_SEC + 1;
    return os >= portMAX_DELAY ? portMAX_DELAY - 1 : (TickType_t)os;
}

void k_busy_wait(uint32_t usec)
{
    uint64_t end = zc_time_us() + usec;
    while (zc_time_us() < end) {
    }
}

#define ZC_PRECISE_SLEEP_MAX_TICKS 656 /* 20 ms */

int32_t k_sleep(k_timeout_t timeout)
{
    if (k_is_pre_kernel()) {
        k_ticks_t rel = zc_timeout_rel_ticks(timeout);
        if (rel > 0) {
            k_busy_wait(k_ticks_to_us_ceil32((uint32_t)rel));
        }
        return 0;
    }
    if (timeout.ticks == K_TICKS_FOREVER) {
        vTaskSuspend(NULL);
        return INT32_MAX;
    }
    /*
     * Short sleeps end on time: Zephyr's 32768 Hz tick lets the fork's TDMA code sleep to within a
     * few ticks of a slot (4-tick wake lead, 6-tick late tolerance), which a round-up to the 100 us
     * OS tick plus one would overshoot. Sleep whole OS ticks short of the deadline, spin the rest.
     */
    k_ticks_t rel = zc_timeout_rel_ticks(timeout);
    if (rel > 0 && rel <= ZC_PRECISE_SLEEP_MAX_TICKS) {
        uint64_t end = zc_time_us() + k_ticks_to_us_ceil32((uint32_t)rel);
        uint32_t os_ticks = (uint32_t)(((uint64_t)rel * OS_HZ) / CONFIG_SYS_CLOCK_TICKS_PER_SEC);
        /* wakes on the os_ticks-th tick edge: never past the deadline. A sleep must always block
         * (callers poll lower-priority work with tiny sleeps), so sub-tick requests take one tick. */
        vTaskDelay(os_ticks > 0 ? os_ticks : 1);
        while (zc_time_us() < end) {
        }
        return 0;
    }
    TickType_t d = zc_timeout_to_os(timeout);
    if (d == 0) {
        taskYIELD();
        return 0;
    }
    vTaskDelay(d);
    return 0;
}

int32_t k_usleep(int32_t us)
{
    if (us <= 0) {
        taskYIELD();
        return 0;
    }
    return k_sleep(K_USEC(us));
}

/* ------------------------------------------------------------------ ISR state */
volatile uint32_t zc_isr_nesting; /* BL702-PORT-DEBUG: exported for the esb TX probe */

extern void __real_interrupt_entry(void);
#if ZC_DIAGNOSTICS
volatile uint32_t zc_isr_us; /* BL702-PORT-DEBUG: total time in interrupt handlers */
#endif
void __wrap_interrupt_entry(void)
{
#if ZC_DIAGNOSTICS
    uint32_t t0 = zc_isr_nesting ? 0 : (uint32_t)bflb_mtimer_get_time_us();
#endif
    zc_isr_nesting++;
    __real_interrupt_entry();
    zc_isr_nesting--;
#if ZC_DIAGNOSTICS
    if (!zc_isr_nesting) {
        zc_isr_us += (uint32_t)bflb_mtimer_get_time_us() - t0;
    }
#endif
}

bool k_is_in_isr(void)
{
    return zc_isr_nesting != 0;
}

/* ------------------------------------------------------------------ threads */
int zc_prio_to_os(int zprio)
{
    int p = 24 - zprio;
    if (p < 1) {
        p = 1;
    }
    if (p > configMAX_PRIORITIES - 2) {
        p = configMAX_PRIORITIES - 2;
    }
    return p;
}

/*
 * A Zephyr thread whose entry returns is dead, and its k_thread object/stack may be handed to
 * k_thread_create again right away (sensor.c: scan thread -> join -> loop thread on the same
 * object). FreeRTOS keeps a self-deleted static TCB on xTasksWaitingTermination until the idle
 * task runs, so recreating it there corrupts the kernel lists. Instead the task parks itself
 * (suspended) and k_thread_create on a parked object reuses the live task.
 */
static void zc_thread_park(struct k_thread *t)
{
    taskENTER_CRITICAL();
    t->done = true;
    t->parked = true;
    taskEXIT_CRITICAL();
    if (t->join) {
        xSemaphoreGive(t->join);
    }
    vTaskSuspend(NULL);
}

static __attribute__((noreturn)) void zc_thread_run_forever(struct k_thread *t)
{
    for (;;) {
        if (t->delay_ms) {
            vTaskDelay(pdMS_TO_TICKS(t->delay_ms));
        }
        t->entry(t->p1, t->p2, t->p3);
        zc_thread_park(t);
    }
}

static void zc_thread_trampoline(void *arg)
{
    struct k_thread *t = arg;
    vTaskSetThreadLocalStoragePointer(NULL, 0, t);
    zc_thread_run_forever(t);
}

static void zc_thread_set_delay(struct k_thread *t, k_timeout_t delay)
{
    if (delay.ticks == K_TICKS_FOREVER) {
        t->delay_ms = 0;
    } else {
        t->delay_ms = (uint32_t)k_ticks_to_ms_ceil64((uint64_t)zc_timeout_rel_ticks(delay));
    }
}

k_tid_t k_thread_create(struct k_thread *t, k_thread_stack_t *stack, size_t stack_size, k_thread_entry_t entry,
                        void *p1, void *p2, void *p3, int prio, uint32_t options, k_timeout_t delay)
{
    (void)options;
    if (t->handle && t->parked) {
        /* reuse: wait until the old run has actually suspended itself */
        while (eTaskGetState(t->handle) != eSuspended) {
            vTaskDelay(1);
        }
        t->entry = entry;
        t->p1 = p1;
        t->p2 = p2;
        t->p3 = p3;
        t->prio = prio;
        t->done = false;
        t->parked = false;
        if (t->join) (void)xSemaphoreTake(t->join, 0); /* consume the previous run's completion */
        zc_thread_set_delay(t, delay);
        vTaskPrioritySet(t->handle, zc_prio_to_os(prio));
        if (delay.ticks != K_TICKS_FOREVER) {
            vTaskResume(t->handle);
        }
        return t;
    }
    t->entry = entry;
    t->p1 = p1;
    t->p2 = p2;
    t->p3 = p3;
    t->prio = prio;
    t->done = false;
    t->parked = false;
    if (!t->name) {
        t->name = "zthread";
    }
    if (t->join_buf) t->join = xSemaphoreCreateBinaryStatic(t->join_buf);
    zc_thread_set_delay(t, delay);
    t->handle = xTaskCreateStatic(zc_thread_trampoline, t->name, stack_size / sizeof(StackType_t), t,
                                  zc_prio_to_os(prio), stack, &t->tcb);
    if (delay.ticks == K_TICKS_FOREVER) {
        vTaskSuspend(t->handle);
    }
    return t;
}

static struct k_thread zc_foreign_threads[4];

k_tid_t k_current_get(void)
{
    TaskHandle_t h = xTaskGetCurrentTaskHandle();
    struct k_thread *t = pvTaskGetThreadLocalStoragePointer(h, 0);
    if (t) {
        return t;
    }
    /* Tasks we did not create (timer daemon, idle, main): give each a stable dummy. */
    for (size_t i = 0; i < ARRAY_SIZE(zc_foreign_threads); i++) {
        if (zc_foreign_threads[i].handle == h) {
            return &zc_foreign_threads[i];
        }
        if (zc_foreign_threads[i].handle == NULL) {
            zc_foreign_threads[i].handle = h;
            zc_foreign_threads[i].name = pcTaskGetName(h);
            vTaskSetThreadLocalStoragePointer(h, 0, &zc_foreign_threads[i]);
            return &zc_foreign_threads[i];
        }
    }
    return &zc_foreign_threads[0];
}

void k_thread_abort(k_tid_t t)
{
    if (!t || !t->handle) {
        return;
    }
    TaskHandle_t h = t->handle;
    if (h == xTaskGetCurrentTaskHandle()) {
        /* self-abort: park like a normal return (never self-delete a reusable static task); a later
         * k_thread_create resumes it with the new entry, never back into the aborted code */
        zc_thread_park(t);
        zc_thread_run_forever(t);
    }
    t->done = true;
    t->parked = false;
    t->handle = NULL; /* deleting another static task frees it immediately: next create starts fresh */
    vTaskDelete(h);
    if (t->join) {
        xSemaphoreGive(t->join);
    }
}

int k_thread_join(struct k_thread *t, k_timeout_t timeout)
{
    if (t->done) {
        return 0;
    }
    if (!t->join) {
        return -EINVAL;
    }
    if (xSemaphoreTake(t->join, zc_timeout_to_os(timeout)) != pdTRUE) {
        return timeout.ticks == 0 ? -EBUSY : -EAGAIN;
    }
    xSemaphoreGive(t->join);
    return 0;
}

int k_thread_name_set(k_tid_t t, const char *str)
{
    if (t) {
        t->name = str;
    }
    return 0;
}

const char *k_thread_name_get(k_tid_t t)
{
    return t ? t->name : "";
}

void k_thread_priority_set(k_tid_t t, int prio)
{
    if (t && t->handle) {
        t->prio = prio;
        vTaskPrioritySet(t->handle, zc_prio_to_os(prio));
    }
}

int k_thread_priority_get(k_tid_t t)
{
    return t ? t->prio : 0;
}

void k_thread_start(k_tid_t t)
{
    if (t && t->handle) {
        vTaskResume(t->handle);
    }
}

void k_thread_suspend(k_tid_t t)
{
    if (t && t->handle) {
        vTaskSuspend(t->handle);
    }
}

void k_thread_resume(k_tid_t t)
{
    if (t && t->handle) {
        vTaskResume(t->handle);
    }
}

void k_wakeup(k_tid_t t)
{
    if (t && t->handle) {
        xTaskAbortDelay(t->handle);
    }
}

static struct zc_static_thread *zc_static_list;

void zc_register_static_thread(struct zc_static_thread *t)
{
    t->next = zc_static_list;
    zc_static_list = t;
}

void zc_start_static_threads(void)
{
    for (struct zc_static_thread *s = zc_static_list; s; s = s->next) {
        s->thread->name = s->name;
        k_thread_create(s->thread, s->stack, s->stack_bytes, s->entry, s->p1, s->p2, s->p3, s->prio, 0,
                        s->delay_ms < 0 ? K_FOREVER : K_MSEC(s->delay_ms));
    }
}

/* ------------------------------------------------------------------ mutex */
static void zc_lazy_mutex(struct k_mutex *m)
{
    if (!m->h) {
        vTaskEnterCritical();
        if (!m->h) {
            m->h = xSemaphoreCreateRecursiveMutexStatic(&m->buf);
        }
        vTaskExitCritical();
    }
}

int k_mutex_init(struct k_mutex *m)
{
    m->h = NULL;
    zc_lazy_mutex(m);
    return 0;
}

int k_mutex_lock(struct k_mutex *m, k_timeout_t timeout)
{
    zc_lazy_mutex(m);
    if (k_is_pre_kernel()) {
        return 0;
    }
    if (xSemaphoreTakeRecursive(m->h, zc_timeout_to_os(timeout)) != pdTRUE) {
        return timeout.ticks == 0 ? -EBUSY : -EAGAIN;
    }
    return 0;
}

int k_mutex_unlock(struct k_mutex *m)
{
    zc_lazy_mutex(m);
    if (k_is_pre_kernel()) {
        return 0;
    }
    return xSemaphoreGiveRecursive(m->h) == pdTRUE ? 0 : -EPERM;
}

/* ------------------------------------------------------------------ semaphore */
static void zc_lazy_sem(struct k_sem *s)
{
    if (!s->h) {
        unsigned int key = irq_lock();
        if (!s->h) {
            unsigned int limit = s->limit ? s->limit : 1;
            if (limit > 0x7fffffffu) {
                limit = 0x7fffffffu;
            }
            s->h = xSemaphoreCreateCountingStatic(limit, s->initial, &s->buf);
        }
        irq_unlock(key);
    }
}

int k_sem_init(struct k_sem *s, unsigned int initial, unsigned int limit)
{
    s->h = NULL;
    s->initial = initial;
    s->limit = limit;
    zc_lazy_sem(s);
    return 0;
}

int k_sem_take(struct k_sem *s, k_timeout_t timeout)
{
    zc_lazy_sem(s);
    if (k_is_in_isr()) {
        BaseType_t w = pdFALSE;
        int r = xSemaphoreTakeFromISR(s->h, &w) == pdTRUE ? 0 : -EBUSY;
        portYIELD_FROM_ISR(w);
        return r;
    }
    if (xSemaphoreTake(s->h, zc_timeout_to_os(timeout)) != pdTRUE) {
        return timeout.ticks == 0 ? -EBUSY : -EAGAIN;
    }
    return 0;
}

/* Interrupts masked in task context means irq_lock() (or an equivalent) is held. */
static bool zc_masked_task(void)
{
    unsigned long m;
    __asm__ volatile("csrr %0, mstatus" : "=r"(m));
    return !k_is_in_isr() && !(m & 8);
}

/* In a critical section use the FromISR form: the switch is latched
 * (xYieldPending) and taken at the next tick (100 us) or yield. */
void zc_notify_give(TaskHandle_t task)
{
    if (!task) return;
    if (!k_is_in_isr() && !zc_masked_task()) {
        xTaskNotifyGive(task);
        return;
    }
    BaseType_t w = pdFALSE;
    vTaskNotifyGiveFromISR(task, &w);
    if (k_is_in_isr()) portYIELD_FROM_ISR(w);
}

void k_sem_give(struct k_sem *s)
{
    zc_lazy_sem(s);
    if (k_is_in_isr() || zc_masked_task()) {
        BaseType_t w = pdFALSE;
        xSemaphoreGiveFromISR(s->h, &w);
        if (k_is_in_isr()) portYIELD_FROM_ISR(w);
    } else {
        xSemaphoreGive(s->h);
    }
}

void k_sem_reset(struct k_sem *s)
{
    zc_lazy_sem(s);
    while (xSemaphoreTake(s->h, 0) == pdTRUE) {
    }
}

unsigned int k_sem_count_get(struct k_sem *s)
{
    zc_lazy_sem(s);
    return (unsigned int)uxSemaphoreGetCount(s->h);
}

/* ------------------------------------------------------------------ msgq */
static void zc_lazy_msgq(struct k_msgq *q)
{
    if (!q->h) {
        unsigned int key = irq_lock();
        if (!q->h) {
            q->h = xQueueCreateStatic(q->max_msgs, q->msg_size, (uint8_t *)q->buffer_start, &q->buf);
        }
        irq_unlock(key);
    }
}

void k_msgq_init(struct k_msgq *q, char *buffer, size_t msg_size, uint32_t max_msgs)
{
    q->h = NULL;
    q->buffer_start = buffer;
    q->msg_size = msg_size;
    q->max_msgs = max_msgs;
    zc_lazy_msgq(q);
}

int k_msgq_put(struct k_msgq *q, const void *data, k_timeout_t timeout)
{
    zc_lazy_msgq(q);
    if (k_is_in_isr()) {
        BaseType_t w = pdFALSE;
        int r = xQueueSendFromISR(q->h, data, &w) == pdTRUE ? 0 : -ENOMSG;
        portYIELD_FROM_ISR(w);
        return r;
    }
    if (xQueueSend(q->h, data, zc_timeout_to_os(timeout)) != pdTRUE) {
        return timeout.ticks == 0 ? -ENOMSG : -EAGAIN;
    }
    return 0;
}

int k_msgq_get(struct k_msgq *q, void *data, k_timeout_t timeout)
{
    zc_lazy_msgq(q);
    if (k_is_in_isr()) {
        BaseType_t w = pdFALSE;
        int r = xQueueReceiveFromISR(q->h, data, &w) == pdTRUE ? 0 : -ENOMSG;
        portYIELD_FROM_ISR(w);
        return r;
    }
    if (xQueueReceive(q->h, data, zc_timeout_to_os(timeout)) != pdTRUE) {
        return timeout.ticks == 0 ? -ENOMSG : -EAGAIN;
    }
    return 0;
}

int k_msgq_peek(struct k_msgq *q, void *data)
{
    zc_lazy_msgq(q);
    if (k_is_in_isr()) {
        return xQueuePeekFromISR(q->h, data) == pdTRUE ? 0 : -ENOMSG;
    }
    return xQueuePeek(q->h, data, 0) == pdTRUE ? 0 : -ENOMSG;
}

void k_msgq_purge(struct k_msgq *q)
{
    zc_lazy_msgq(q);
    xQueueReset(q->h);
}

uint32_t k_msgq_num_used_get(struct k_msgq *q)
{
    zc_lazy_msgq(q);
    return k_is_in_isr() ? (uint32_t)uxQueueMessagesWaitingFromISR(q->h) : (uint32_t)uxQueueMessagesWaiting(q->h);
}

uint32_t k_msgq_num_free_get(struct k_msgq *q)
{
    return q->max_msgs - k_msgq_num_used_get(q);
}

void k_msgq_get_attrs(struct k_msgq *q, struct k_msgq_attrs *attrs)
{
    attrs->msg_size = q->msg_size;
    attrs->max_msgs = q->max_msgs;
    attrs->used_msgs = k_msgq_num_used_get(q);
}

/* ------------------------------------------------------------------ events */
static void zc_lazy_event(struct k_event *e)
{
    if (!e->h) {
        unsigned int key = irq_lock();
        if (!e->h) {
            e->h = xEventGroupCreateStatic(&e->buf);
        }
        irq_unlock(key);
    }
}

void k_event_init(struct k_event *e)
{
    e->h = NULL;
    zc_lazy_event(e);
}

uint32_t k_event_post(struct k_event *e, uint32_t events)
{
    zc_lazy_event(e);
    events &= 0x00ffffffu;
    if (k_is_in_isr()) {
        BaseType_t w = pdFALSE;
        uint32_t prev = xEventGroupGetBitsFromISR(e->h);
        xEventGroupSetBitsFromISR(e->h, events, &w);
        portYIELD_FROM_ISR(w);
        return prev;
    }
    uint32_t prev = xEventGroupGetBits(e->h);
    xEventGroupSetBits(e->h, events);
    return prev;
}

uint32_t k_event_set(struct k_event *e, uint32_t events)
{
    zc_lazy_event(e);
    uint32_t prev = xEventGroupGetBits(e->h);
    xEventGroupClearBits(e->h, 0x00ffffffu & ~events);
    xEventGroupSetBits(e->h, events & 0x00ffffffu);
    return prev;
}

uint32_t k_event_clear(struct k_event *e, uint32_t events)
{
    zc_lazy_event(e);
    return xEventGroupClearBits(e->h, events & 0x00ffffffu);
}

uint32_t k_event_wait(struct k_event *e, uint32_t events, bool reset, k_timeout_t timeout)
{
    zc_lazy_event(e);
    if (reset) {
        xEventGroupClearBits(e->h, 0x00ffffffu);
    }
    uint32_t got = xEventGroupWaitBits(e->h, events & 0x00ffffffu, pdFALSE, pdFALSE, zc_timeout_to_os(timeout));
    return got & events;
}

uint32_t k_event_wait_all(struct k_event *e, uint32_t events, bool reset, k_timeout_t timeout)
{
    zc_lazy_event(e);
    if (reset) {
        xEventGroupClearBits(e->h, 0x00ffffffu);
    }
    uint32_t got = xEventGroupWaitBits(e->h, events & 0x00ffffffu, pdFALSE, pdTRUE, zc_timeout_to_os(timeout));
    return ((got & events) == events) ? got & events : 0;
}

uint32_t k_event_test(struct k_event *e, uint32_t events_mask)
{
    zc_lazy_event(e);
    return xEventGroupGetBits(e->h) & events_mask;
}

/* ------------------------------------------------------------------ memory */
void *k_malloc(size_t size)
{
    return pvPortMalloc(size);
}

void *k_calloc(size_t nmemb, size_t size)
{
    void *p = pvPortMalloc(nmemb * size);
    if (p) {
        memset(p, 0, nmemb * size);
    }
    return p;
}

void k_free(void *ptr)
{
    if (ptr) {
        vPortFree(ptr);
    }
}

FUNC_NORETURN void zc_fatal(unsigned int reason)
{
    (void)reason;
    zc_boot_strap_wait_release();
    GLB_SW_POR_Reset();
    for (;;) {
    }
}
