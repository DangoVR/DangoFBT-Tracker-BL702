#ifndef ZCOMPAT_SYS_PRINTK_H_
#define ZCOMPAT_SYS_PRINTK_H_
#include <stdarg.h>
#include <stddef.h>
#include <zephyr/toolchain.h>
void printk(const char *fmt, ...) __printf_like(1, 2);
void vprintk(const char *fmt, va_list ap);
int snprintk(char *str, size_t size, const char *fmt, ...) __printf_like(3, 4);
int vsnprintk(char *str, size_t size, const char *fmt, va_list ap);
#endif
