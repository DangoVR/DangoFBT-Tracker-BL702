#ifndef SLIMENRF_CONSOLE
#define SLIMENRF_CONSOLE

#include <stdint.h>

#if CONFIG_USE_DANGOFBT_CONSOLE
int console_serial_start(void);
#else
static inline int console_serial_start(void)
{
	return 0;
}

#endif

#endif
