/* Zephyr flash driver API subset over bflb_flash (absolute flash offsets, 4 KiB erase pages). */
#ifndef ZCOMPAT_DRIVERS_FLASH_H_
#define ZCOMPAT_DRIVERS_FLASH_H_
#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>
#include <zephyr/device.h>

struct flash_parameters {
    size_t write_block_size;
    uint8_t erase_value;
    uint32_t caps;
};
struct flash_pages_info {
    off_t start_offset;
    size_t size;
    uint32_t index;
};

extern const struct device zc_flash_dev;

int flash_read(const struct device *dev, off_t offset, void *data, size_t len);
int flash_write(const struct device *dev, off_t offset, const void *data, size_t len);
int flash_erase(const struct device *dev, off_t offset, size_t size);
int flash_flatten(const struct device *dev, off_t offset, size_t size);
const struct flash_parameters *flash_get_parameters(const struct device *dev);
size_t flash_get_write_block_size(const struct device *dev);
int flash_get_page_info_by_offs(const struct device *dev, off_t offset, struct flash_pages_info *info);
int flash_get_page_info_by_idx(const struct device *dev, uint32_t page_index, struct flash_pages_info *info);
size_t flash_get_page_count(const struct device *dev);
static inline int flash_write_protection_set(const struct device *dev, bool enable) { (void)dev; (void)enable; return 0; }
#endif
