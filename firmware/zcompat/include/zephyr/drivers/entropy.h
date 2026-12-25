#ifndef ZCOMPAT_DRIVERS_ENTROPY_H_
#define ZCOMPAT_DRIVERS_ENTROPY_H_
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/random/random.h>
static inline int entropy_get_entropy(const struct device *dev, uint8_t *buffer, uint16_t length)
{
    (void)dev;
    sys_rand_get(buffer, length);
    return 0;
}
#endif
