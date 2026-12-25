/* Zephyr work queues and k_timer on FreeRTOS queues and software timers. */
#include <zephyr/kernel.h>

#ifndef CONFIG_SYSTEM_WORKQUEUE_STACK_SIZE
#define CONFIG_SYSTEM_WORKQUEUE_STACK_SIZE 2048
#endif
#ifndef CONFIG_SYSTEM_WORKQUEUE_PRIORITY
#define CONFIG_SYSTEM_WORKQUEUE_PRIORITY -1
#endif

struct k_work_q k_sys_work_q;
static K_THREAD_STACK_DEFINE(sys_work_q_stack, CONFIG_SYSTEM_WORKQUEUE_STACK_SIZE);

static void work_q_main(void *p1, void *p2, void *p3)
{
    struct k_work_q *q = p1;
    struct k_work *w;
    (void)p2;
    (void)p3;
    for (;;) {
        if (xQueueReceive(q->q, &w, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        unsigned int key = irq_lock();
        if (!(w->flags & K_WORK_QUEUED)) {
            irq_unlock(key); /* cancelled while queued */
            continue;
        }
        w->flags = (w->flags & ~K_WORK_QUEUED) | K_WORK_RUNNING;
        irq_unlock(key);
        w->handler(w);
        key = irq_lock();
        w->flags &= ~K_WORK_RUNNING;
        irq_unlock(key);
    }
}

void k_work_queue_init(struct k_work_q *q)
{
    q->q = xQueueCreateStatic(ARRAY_SIZE(q->qstore), sizeof(struct k_work *), (uint8_t *)q->qstore, &q->qbuf);
}

void k_work_queue_start(struct k_work_q *q, k_thread_stack_t *stack, size_t stack_size, int prio,
                        const struct k_work_queue_config *cfg)
{
    if (!q->q) {
        k_work_queue_init(q);
    }
    q->name = cfg && cfg->name ? cfg->name : "workq";
    q->thread.name = q->name;
    k_thread_create(&q->thread, stack, stack_size, work_q_main, q, NULL, NULL, prio, 0, K_NO_WAIT);
}

void zc_sys_work_q_start(void)
{
    struct k_work_queue_config cfg = { .name = "sysworkq" };
    k_work_queue_start(&k_sys_work_q, sys_work_q_stack, sizeof(sys_work_q_stack), CONFIG_SYSTEM_WORKQUEUE_PRIORITY,
                       &cfg);
}

void k_work_init(struct k_work *work, k_work_handler_t handler)
{
    work->handler = handler;
    work->queue = NULL;
    work->flags = 0;
}

int k_work_submit_to_queue(struct k_work_q *queue, struct k_work *work)
{
    if (!queue) {
        queue = &k_sys_work_q;
    }
    if (!queue->q) {
        k_work_queue_init(queue);
    }
    unsigned int key = irq_lock();
    if (work->flags & K_WORK_QUEUED) {
        irq_unlock(key);
        return 0;
    }
    work->flags |= K_WORK_QUEUED;
    work->queue = queue;
    irq_unlock(key);
    BaseType_t ok;
    if (k_is_in_isr()) {
        BaseType_t w = pdFALSE;
        ok = xQueueSendFromISR(queue->q, &work, &w);
        portYIELD_FROM_ISR(w);
    } else {
        ok = xQueueSend(queue->q, &work, 0);
    }
    if (ok != pdTRUE) {
        key = irq_lock();
        work->flags &= ~K_WORK_QUEUED;
        irq_unlock(key);
        return -EBUSY;
    }
    return 1;
}

int k_work_submit(struct k_work *work)
{
    return k_work_submit_to_queue(&k_sys_work_q, work);
}

int k_work_busy_get(const struct k_work *work)
{
    return (int)(work->flags & (K_WORK_RUNNING | K_WORK_QUEUED | K_WORK_DELAYED | K_WORK_CANCELING));
}

int k_work_cancel(struct k_work *work)
{
    unsigned int key = irq_lock();
    work->flags &= ~K_WORK_QUEUED; /* queue entry is skipped by the worker */
    int busy = (int)(work->flags & K_WORK_RUNNING);
    irq_unlock(key);
    return busy;
}

bool k_work_cancel_sync(struct k_work *work, struct k_work_sync *sync)
{
    (void)sync;
    bool pending = k_work_busy_get(work) != 0;
    k_work_cancel(work);
    while (work->flags & K_WORK_RUNNING) {
        if (k_current_get() == &work->queue->thread) {
            break;
        }
        vTaskDelay(1);
    }
    return pending;
}

bool k_work_flush(struct k_work *work, struct k_work_sync *sync)
{
    (void)sync;
    bool waited = false;
    while (work->flags & (K_WORK_QUEUED | K_WORK_RUNNING)) {
        waited = true;
        vTaskDelay(1);
    }
    return waited;
}

/* ---- delayable */
static void dwork_timer_cb(TimerHandle_t t)
{
    struct k_work_delayable *dw = pvTimerGetTimerID(t);
    unsigned int key = irq_lock();
    dw->work.flags &= ~K_WORK_DELAYED;
    irq_unlock(key);
    k_work_submit_to_queue(dw->queue, &dw->work);
}

void k_work_init_delayable(struct k_work_delayable *dw, k_work_handler_t handler)
{
    k_work_init(&dw->work, handler);
    dw->timer = NULL;
    dw->queue = NULL;
}

static void dwork_lazy(struct k_work_delayable *dw)
{
    if (!dw->timer) {
        unsigned int key = irq_lock();
        if (!dw->timer) {
            dw->timer = xTimerCreateStatic("dw", 1, pdFALSE, dw, dwork_timer_cb, &dw->tbuf);
        }
        irq_unlock(key);
    }
}

static int dwork_arm(struct k_work_q *queue, struct k_work_delayable *dw, k_timeout_t delay)
{
    dw->queue = queue ? queue : &k_sys_work_q;
    TickType_t d = zc_timeout_to_os(delay);
    if (delay.ticks == K_TICKS_FOREVER) {
        return 0;
    }
    if (d == 0) {
        return k_work_submit_to_queue(dw->queue, &dw->work);
    }
    dwork_lazy(dw);
    unsigned int key = irq_lock();
    dw->work.flags |= K_WORK_DELAYED;
    irq_unlock(key);
    if (k_is_in_isr()) {
        BaseType_t w = pdFALSE;
        xTimerChangePeriodFromISR(dw->timer, d, &w);
        portYIELD_FROM_ISR(w);
    } else {
        xTimerChangePeriod(dw->timer, d, portMAX_DELAY); /* also starts it */
    }
    return 1;
}

int k_work_schedule_for_queue(struct k_work_q *queue, struct k_work_delayable *dw, k_timeout_t delay)
{
    if (dw->work.flags & (K_WORK_DELAYED | K_WORK_QUEUED)) {
        return 0;
    }
    return dwork_arm(queue, dw, delay);
}

int k_work_schedule(struct k_work_delayable *dw, k_timeout_t delay)
{
    return k_work_schedule_for_queue(&k_sys_work_q, dw, delay);
}

int k_work_reschedule_for_queue(struct k_work_q *queue, struct k_work_delayable *dw, k_timeout_t delay)
{
    if (dw->timer && (dw->work.flags & K_WORK_DELAYED)) {
        if (k_is_in_isr()) {
            BaseType_t w = pdFALSE;
            xTimerStopFromISR(dw->timer, &w);
        } else {
            xTimerStop(dw->timer, portMAX_DELAY);
        }
        unsigned int key = irq_lock();
        dw->work.flags &= ~K_WORK_DELAYED;
        irq_unlock(key);
    }
    if (dw->work.flags & K_WORK_QUEUED) {
        k_work_cancel(&dw->work);
    }
    return dwork_arm(queue, dw, delay);
}

int k_work_reschedule(struct k_work_delayable *dw, k_timeout_t delay)
{
    return k_work_reschedule_for_queue(&k_sys_work_q, dw, delay);
}

int k_work_cancel_delayable(struct k_work_delayable *dw)
{
    if (dw->timer) {
        if (k_is_in_isr()) {
            BaseType_t w = pdFALSE;
            xTimerStopFromISR(dw->timer, &w);
        } else {
            xTimerStop(dw->timer, portMAX_DELAY);
        }
    }
    unsigned int key = irq_lock();
    dw->work.flags &= ~K_WORK_DELAYED;
    irq_unlock(key);
    return k_work_cancel(&dw->work);
}

bool k_work_cancel_delayable_sync(struct k_work_delayable *dw, struct k_work_sync *sync)
{
    bool pending = k_work_delayable_busy_get(dw) != 0;
    k_work_cancel_delayable(dw);
    if (dw->work.queue) {
        k_work_cancel_sync(&dw->work, sync);
    }
    return pending;
}

int k_work_delayable_busy_get(const struct k_work_delayable *dw)
{
    return k_work_busy_get(&dw->work);
}

k_ticks_t k_work_delayable_remaining_get(const struct k_work_delayable *dw)
{
    if (!dw->timer || !(dw->work.flags & K_WORK_DELAYED)) {
        return 0;
    }
    TickType_t now = xTaskGetTickCount();
    TickType_t exp = xTimerGetExpiryTime(dw->timer);
    TickType_t rem = exp - now;
    return (k_ticks_t)(((uint64_t)rem * CONFIG_SYS_CLOCK_TICKS_PER_SEC) / configTICK_RATE_HZ);
}

/* ---- k_timer */
static void ktimer_cb(TimerHandle_t t)
{
    struct k_timer *kt = pvTimerGetTimerID(t);
    kt->status++;
    if (kt->first && kt->period.ticks != 0 && kt->period.ticks != K_TICKS_FOREVER) {
        kt->first = false;
        TickType_t p = zc_timeout_to_os(kt->period) - 1;
        if (p == 0) {
            p = 1;
        }
        vTimerSetReloadMode(t, pdTRUE);
        xTimerChangePeriod(t, p, 0);
    }
    if (kt->expiry_fn) {
        kt->expiry_fn(kt);
    }
}

void k_timer_init(struct k_timer *t, k_timer_expiry_t expiry_fn, k_timer_stop_t stop_fn)
{
    t->h = NULL;
    t->expiry_fn = expiry_fn;
    t->stop_fn = stop_fn;
    t->status = 0;
    t->user_data = NULL;
}

static void ktimer_lazy(struct k_timer *t)
{
    if (!t->h) {
        unsigned int key = irq_lock();
        if (!t->h) {
            t->h = xTimerCreateStatic("kt", 1, pdFALSE, t, ktimer_cb, &t->tbuf);
        }
        irq_unlock(key);
    }
}

void k_timer_start(struct k_timer *t, k_timeout_t duration, k_timeout_t period)
{
    ktimer_lazy(t);
    if (duration.ticks == K_TICKS_FOREVER) {
        return;
    }
    t->period = period;
    t->status = 0;
    t->first = true;
    TickType_t d = zc_timeout_to_os(duration);
    if (d == 0) {
        d = 1;
    }
    vTimerSetReloadMode(t->h, pdFALSE);
    if (k_is_in_isr()) {
        BaseType_t w = pdFALSE;
        xTimerChangePeriodFromISR(t->h, d, &w);
        portYIELD_FROM_ISR(w);
    } else {
        xTimerChangePeriod(t->h, d, portMAX_DELAY);
    }
}

void k_timer_stop(struct k_timer *t)
{
    if (!t->h) {
        return;
    }
    bool active = xTimerIsTimerActive(t->h) != pdFALSE;
    if (k_is_in_isr()) {
        BaseType_t w = pdFALSE;
        xTimerStopFromISR(t->h, &w);
    } else {
        xTimerStop(t->h, portMAX_DELAY);
    }
    if (active && t->stop_fn) {
        t->stop_fn(t);
    }
}

uint32_t k_timer_status_get(struct k_timer *t)
{
    unsigned int key = irq_lock();
    uint32_t s = t->status;
    t->status = 0;
    irq_unlock(key);
    return s;
}

uint32_t k_timer_status_sync(struct k_timer *t)
{
    while (t->h && xTimerIsTimerActive(t->h) && t->status == 0) {
        vTaskDelay(1);
    }
    return k_timer_status_get(t);
}

k_ticks_t k_timer_remaining_ticks(const struct k_timer *t)
{
    if (!t->h || !xTimerIsTimerActive(t->h)) {
        return 0;
    }
    TickType_t rem = xTimerGetExpiryTime(t->h) - xTaskGetTickCount();
    return (k_ticks_t)(((uint64_t)rem * CONFIG_SYS_CLOCK_TICKS_PER_SEC) / configTICK_RATE_HZ);
}
