#ifndef ZCOMPAT_SYS_POWEROFF_H_
#define ZCOMPAT_SYS_POWEROFF_H_
/* BL702: platform implementation (no wake source wired: halts until reset / power cycle). */
__attribute__((noreturn)) void sys_poweroff(void);
#endif
