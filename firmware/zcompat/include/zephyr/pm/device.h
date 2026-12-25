#ifndef ZCOMPAT_PM_DEVICE_H_
#define ZCOMPAT_PM_DEVICE_H_
#include <zephyr/device.h>
enum pm_device_action { PM_DEVICE_ACTION_SUSPEND, PM_DEVICE_ACTION_RESUME, PM_DEVICE_ACTION_TURN_OFF, PM_DEVICE_ACTION_TURN_ON };
enum pm_device_state { PM_DEVICE_STATE_ACTIVE, PM_DEVICE_STATE_SUSPENDED, PM_DEVICE_STATE_OFF };
static inline int pm_device_action_run(const struct device *dev, enum pm_device_action action) { (void)dev; (void)action; return 0; }
static inline int pm_device_state_get(const struct device *dev, enum pm_device_state *state) { (void)dev; *state = PM_DEVICE_STATE_ACTIVE; return 0; }
#endif
