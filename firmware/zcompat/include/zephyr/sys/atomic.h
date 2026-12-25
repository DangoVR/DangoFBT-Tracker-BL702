#ifndef ZCOMPAT_SYS_ATOMIC_H_
#define ZCOMPAT_SYS_ATOMIC_H_
#include <stdbool.h>
#include <stdint.h>

typedef long atomic_t;
typedef atomic_t atomic_val_t;
typedef void *atomic_ptr_t;
typedef atomic_ptr_t atomic_ptr_val_t;

#define ATOMIC_INIT(i) (i)
#define ATOMIC_PTR_INIT(p) (p)
#define ATOMIC_BITS (sizeof(atomic_val_t) * 8)
#define ATOMIC_MASK(bit) (1UL << ((unsigned long)(bit) & (ATOMIC_BITS - 1U)))
#define ATOMIC_ELEM(addr, bit) ((addr) + ((bit) / ATOMIC_BITS))
#define ATOMIC_BITMAP_SIZE(num_bits) (1 + ((num_bits)-1) / ATOMIC_BITS)
#define ATOMIC_DEFINE(name, num_bits) atomic_t name[ATOMIC_BITMAP_SIZE(num_bits)]

/* BL702 (E24): RAM rejects AMO/LR/SC (store access fault), so atomics are single-core
 * read-modify-write sections with machine interrupts masked. Valid from tasks and ISRs. */
static inline unsigned long zc_atomic_lock(void)
{
    unsigned long m;
    __asm__ volatile("csrrci %0, mstatus, 8" : "=r"(m)::"memory");
    return m;
}
static inline void zc_atomic_unlock(unsigned long m)
{
    __asm__ volatile("csrs mstatus, %0" ::"r"(m & 8UL) : "memory");
}
#define ZC_ATOMIC_RMW(t, expr)                                                                                    \
    ({                                                                                                            \
        unsigned long _k = zc_atomic_lock();                                                                     \
        atomic_val_t _old = *(volatile atomic_t *)(t);                                                            \
        *(volatile atomic_t *)(t) = (expr);                                                                       \
        zc_atomic_unlock(_k);                                                                                    \
        _old;                                                                                                     \
    })
static inline bool atomic_cas(atomic_t *target, atomic_val_t old_value, atomic_val_t new_value)
{
    unsigned long k = zc_atomic_lock();
    bool ok = *(volatile atomic_t *)target == old_value;
    if (ok) {
        *(volatile atomic_t *)target = new_value;
    }
    zc_atomic_unlock(k);
    return ok;
}
static inline bool atomic_ptr_cas(atomic_ptr_t *target, atomic_ptr_val_t old_value, atomic_ptr_val_t new_value)
{
    unsigned long k = zc_atomic_lock();
    bool ok = *(void *volatile *)target == old_value;
    if (ok) {
        *(void *volatile *)target = new_value;
    }
    zc_atomic_unlock(k);
    return ok;
}
static inline atomic_val_t atomic_add(atomic_t *t, atomic_val_t v) { return ZC_ATOMIC_RMW(t, _old + v); }
static inline atomic_val_t atomic_sub(atomic_t *t, atomic_val_t v) { return ZC_ATOMIC_RMW(t, _old - v); }
static inline atomic_val_t atomic_inc(atomic_t *t) { return atomic_add(t, 1); }
static inline atomic_val_t atomic_dec(atomic_t *t) { return atomic_sub(t, 1); }
static inline atomic_val_t atomic_get(const atomic_t *t) { return *(const volatile atomic_t *)t; }
static inline atomic_ptr_val_t atomic_ptr_get(const atomic_ptr_t *t) { return *(void *const volatile *)t; }
static inline atomic_val_t atomic_set(atomic_t *t, atomic_val_t v) { return ZC_ATOMIC_RMW(t, v); }
static inline atomic_ptr_val_t atomic_ptr_set(atomic_ptr_t *t, atomic_ptr_val_t v)
{
    unsigned long k = zc_atomic_lock();
    void *o = *(void *volatile *)t;
    *(void *volatile *)t = v;
    zc_atomic_unlock(k);
    return o;
}
static inline atomic_val_t atomic_clear(atomic_t *t) { return atomic_set(t, 0); }
static inline atomic_ptr_val_t atomic_ptr_clear(atomic_ptr_t *t) { return atomic_ptr_set(t, 0); }
static inline atomic_val_t atomic_or(atomic_t *t, atomic_val_t v) { return ZC_ATOMIC_RMW(t, _old | v); }
static inline atomic_val_t atomic_xor(atomic_t *t, atomic_val_t v) { return ZC_ATOMIC_RMW(t, _old ^ v); }
static inline atomic_val_t atomic_and(atomic_t *t, atomic_val_t v) { return ZC_ATOMIC_RMW(t, _old & v); }
static inline atomic_val_t atomic_nand(atomic_t *t, atomic_val_t v) { return ZC_ATOMIC_RMW(t, ~(_old & v)); }
static inline bool atomic_test_bit(const atomic_t *target, int bit)
{
    return (1 & (atomic_get(ATOMIC_ELEM(target, bit)) >> (bit & (ATOMIC_BITS - 1)))) != 0;
}
static inline bool atomic_test_and_clear_bit(atomic_t *target, int bit)
{
    atomic_val_t mask = ATOMIC_MASK(bit);
    return (atomic_and(ATOMIC_ELEM(target, bit), ~mask) & mask) != 0;
}
static inline bool atomic_test_and_set_bit(atomic_t *target, int bit)
{
    atomic_val_t mask = ATOMIC_MASK(bit);
    return (atomic_or(ATOMIC_ELEM(target, bit), mask) & mask) != 0;
}
static inline void atomic_clear_bit(atomic_t *target, int bit) { (void)atomic_and(ATOMIC_ELEM(target, bit), ~ATOMIC_MASK(bit)); }
static inline void atomic_set_bit(atomic_t *target, int bit) { (void)atomic_or(ATOMIC_ELEM(target, bit), ATOMIC_MASK(bit)); }
static inline void atomic_set_bit_to(atomic_t *target, int bit, bool val)
{
    if (val) {
        atomic_set_bit(target, bit);
    } else {
        atomic_clear_bit(target, bit);
    }
}
#endif
