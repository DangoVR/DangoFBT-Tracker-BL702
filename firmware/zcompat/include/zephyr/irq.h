#ifndef ZCOMPAT_IRQ_H_
#define ZCOMPAT_IRQ_H_
#include <stdbool.h>
#include <stdint.h>

/*
 * irq_lock/irq_unlock: in task context use the FreeRTOS critical section (so FreeRTOS API calls
 * inside nest correctly); in ISR context mask MIE directly. Keys: bit 31 set = ISR-style key
 * carrying the previous MIE bit; 0 = task-style key.
 */
bool k_is_in_isr(void);
void vTaskEnterCritical(void);
void vTaskExitCritical(void);

static inline unsigned int irq_lock(void)
{
    if (k_is_in_isr()) {
        unsigned long m;
        __asm__ volatile("csrrci %0, mstatus, 8" : "=r"(m)::"memory");
        return 0x80000000u | (unsigned int)(m & 8);
    }
    vTaskEnterCritical();
    return 0;
}

static inline void irq_unlock(unsigned int key)
{
    if (key & 0x80000000u) {
        if (key & 8) {
            __asm__ volatile("csrsi mstatus, 8" ::: "memory");
        }
        return;
    }
    vTaskExitCritical();
}

#define IRQ_CONNECT(irq, prio, isr, arg, flags) ((void)0)
#define IRQ_DIRECT_CONNECT(irq, prio, isr, flags) ((void)0)
#define ISR_DIRECT_DECLARE(name) static inline int name##_body(void); int name(void) { return name##_body(); } static inline int name##_body(void)
#define ISR_DIRECT_PM() ((void)0)
static inline void irq_enable(unsigned int irq) { (void)irq; }
static inline void irq_disable(unsigned int irq) { (void)irq; }
static inline int irq_is_enabled(unsigned int irq) { (void)irq; return 0; }

#endif
