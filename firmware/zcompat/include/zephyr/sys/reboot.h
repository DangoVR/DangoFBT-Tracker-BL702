#ifndef ZCOMPAT_SYS_REBOOT_H_
#define ZCOMPAT_SYS_REBOOT_H_
#include <zephyr/toolchain.h>
#define SYS_REBOOT_WARM 0
#define SYS_REBOOT_COLD 1
FUNC_NORETURN void sys_reboot(int type);
#endif
