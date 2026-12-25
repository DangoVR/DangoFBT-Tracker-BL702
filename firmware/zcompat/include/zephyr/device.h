#ifndef ZCOMPAT_DEVICE_H_
#define ZCOMPAT_DEVICE_H_
#include <stdbool.h>
#include <stddef.h>
#include <zephyr/devicetree.h>

/* Named pseudo devices: the platform registers the few nodes the fork code asks for. */
struct device {
    const char *name;
    const void *api;
    void *data;
    const void *config;
    bool ready;
};

const struct device *zc_device_get(const char *node);
static inline bool device_is_ready(const struct device *dev) { return dev && dev->ready; }
const struct device *device_get_binding(const char *name);

/* Each node used with DEVICE_DT_GET needs ZC_DEVICE_DECLARE(node) in zc_devicetree.h and a
 * ZC_DEVICE_DEFINE in the platform. */
#define Z_DEV_SYM2(node) __zc_dev_##node
#define Z_DEV_SYM(node) Z_DEV_SYM2(node)
#define ZC_DEVICE_DECLARE(node) extern const struct device Z_DEV_SYM(node)
#define DEVICE_DT_GET(node) (&Z_DEV_SYM(node))
#define DEVICE_DT_GET_OR_NULL(node) (&Z_DEV_SYM(node))
#define DEVICE_DT_GET_ONE(compat) zc_device_get(#compat)
#define DEVICE_DT_GET_ANY(compat) zc_device_get(#compat)

#include <zephyr/kernel.h>

#endif
