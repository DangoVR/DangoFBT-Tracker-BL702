#ifndef ZCOMPAT_FATAL_H_
#define ZCOMPAT_FATAL_H_
#include <zephyr/kernel.h>
struct arch_esf {
    struct {
        uint32_t pc;
        uint32_t lr;
    } basic;
};
typedef struct arch_esf z_arch_esf_t;
FUNC_NORETURN void k_fatal_halt(unsigned int reason);
#endif
