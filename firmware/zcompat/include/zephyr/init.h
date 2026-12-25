#ifndef ZCOMPAT_INIT_H_
#define ZCOMPAT_INIT_H_
#include <zephyr/toolchain.h>

#ifndef CONFIG_KERNEL_INIT_PRIORITY_DEFAULT
#define CONFIG_KERNEL_INIT_PRIORITY_DEFAULT 40
#endif
#ifndef CONFIG_KERNEL_INIT_PRIORITY_DEVICE
#define CONFIG_KERNEL_INIT_PRIORITY_DEVICE 50
#endif
#ifndef CONFIG_APPLICATION_INIT_PRIORITY
#define CONFIG_APPLICATION_INIT_PRIORITY 90
#endif
#ifndef CONFIG_KERNEL_INIT_PRIORITY_OBJECTS
#define CONFIG_KERNEL_INIT_PRIORITY_OBJECTS 30
#endif

/* Levels as integers so they sort: run by zc_run_sys_init() in a task before static threads. */
#define ZC_INIT_LEVEL_EARLY 0
#define ZC_INIT_LEVEL_PRE_KERNEL_1 1
#define ZC_INIT_LEVEL_PRE_KERNEL_2 2
#define ZC_INIT_LEVEL_POST_KERNEL 3
#define ZC_INIT_LEVEL_APPLICATION 4
#define ZC_INIT_LEVEL_SMP 5

struct zc_sys_init {
    int (*fn)(void);
    int level;
    int prio;
    const char *name;
    struct zc_sys_init *next;
};
void zc_register_sys_init(struct zc_sys_init *e);
void zc_run_sys_init(void);

#define Z_SYS_INIT_CAT2(a, b) a##b
#define Z_SYS_INIT_CAT(a, b) Z_SYS_INIT_CAT2(a, b)
#define SYS_INIT_NAMED(_iname, _init_fn, _level, _prio)                              \
    static struct zc_sys_init Z_SYS_INIT_CAT(_zc_init_, _iname) = {                 \
        .fn = (_init_fn), .level = ZC_INIT_LEVEL_##_level, .prio = (_prio), .name = #_iname \
    };                                                                              \
    __attribute__((constructor)) static void Z_SYS_INIT_CAT(_zc_init_ctor_, _iname)(void) \
    {                                                                               \
        zc_register_sys_init(&Z_SYS_INIT_CAT(_zc_init_, _iname));                   \
    }
#define SYS_INIT(_init_fn, _level, _prio) SYS_INIT_NAMED(_init_fn, _init_fn, _level, _prio)

#endif
