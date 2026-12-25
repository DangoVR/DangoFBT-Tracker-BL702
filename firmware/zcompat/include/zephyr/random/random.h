#ifndef ZCOMPAT_RANDOM_RANDOM_H_
#define ZCOMPAT_RANDOM_RANDOM_H_
#include <stddef.h>
#include <stdint.h>
uint32_t sys_rand32_get(void);
void sys_rand_get(void *dst, size_t len);
int sys_csrand_get(void *dst, size_t len);
static inline uint8_t sys_rand8_get(void) { return (uint8_t)sys_rand32_get(); }
static inline uint16_t sys_rand16_get(void) { return (uint16_t)sys_rand32_get(); }
static inline uint64_t sys_rand64_get(void) { return ((uint64_t)sys_rand32_get() << 32) | sys_rand32_get(); }
#endif
