/* Fixed partitions on the M0sense 512 KiB flash (see firmware/boards/m0sense/partition_cfg_512K.toml). */
#ifndef ZCOMPAT_STORAGE_FLASH_MAP_H_
#define ZCOMPAT_STORAGE_FLASH_MAP_H_
#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>
#include <zephyr/drivers/flash.h>

#define ZC_PARTITION_OFFSET_storage_partition 0x78000
#define ZC_PARTITION_SIZE_storage_partition 0x7000
#define ZC_PARTITION_ID_storage_partition 1
#define ZC_PARTITION_OFFSET_slot0_partition 0x10000
#define ZC_PARTITION_SIZE_slot0_partition 0x68000
#define ZC_PARTITION_ID_slot0_partition 2

#define PARTITION_DEVICE(label) (&zc_flash_dev)
#define Z_PART_OFF(label) ZC_PARTITION_OFFSET_##label
#define Z_PART_SIZE(label) ZC_PARTITION_SIZE_##label
#define Z_PART_ID(label) ZC_PARTITION_ID_##label
#define PARTITION_OFFSET(label) Z_PART_OFF(label)
#define PARTITION_SIZE(label) Z_PART_SIZE(label)
#define PARTITION_ID(label) Z_PART_ID(label)
#define PARTITION_EXISTS(label) 1
#define FIXED_PARTITION_DEVICE(label) PARTITION_DEVICE(label)
#define FIXED_PARTITION_OFFSET(label) PARTITION_OFFSET(label)
#define FIXED_PARTITION_SIZE(label) PARTITION_SIZE(label)
#define FIXED_PARTITION_ID(label) PARTITION_ID(label)
#define FIXED_PARTITION_EXISTS(label) 1
#define PARTITION_NODE_OFFSET(node) 0x10000
#define PARTITION_NODE_SIZE(node) 0x68000

struct flash_area {
    uint8_t fa_id;
    uint8_t fa_device_id;
    off_t fa_off;
    size_t fa_size;
    const struct device *fa_dev;
};
int flash_area_open(uint8_t id, const struct flash_area **fa);
static inline void flash_area_close(const struct flash_area *fa) { (void)fa; }
int flash_area_read(const struct flash_area *fa, off_t off, void *dst, size_t len);
int flash_area_write(const struct flash_area *fa, off_t off, const void *src, size_t len);
int flash_area_erase(const struct flash_area *fa, off_t off, size_t len);
static inline int flash_area_flatten(const struct flash_area *fa, off_t off, size_t len) { return flash_area_erase(fa, off, len); }
#endif
