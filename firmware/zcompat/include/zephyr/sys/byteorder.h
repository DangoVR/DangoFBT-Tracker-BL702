#ifndef ZCOMPAT_SYS_BYTEORDER_H_
#define ZCOMPAT_SYS_BYTEORDER_H_
#include <stddef.h>
#include <stdint.h>

#define sys_cpu_to_le16(x) ((uint16_t)(x))
#define sys_cpu_to_le32(x) ((uint32_t)(x))
#define sys_cpu_to_le64(x) ((uint64_t)(x))
#define sys_le16_to_cpu(x) ((uint16_t)(x))
#define sys_le32_to_cpu(x) ((uint32_t)(x))
#define sys_le64_to_cpu(x) ((uint64_t)(x))
#define sys_cpu_to_be16(x) __builtin_bswap16(x)
#define sys_cpu_to_be32(x) __builtin_bswap32(x)
#define sys_be16_to_cpu(x) __builtin_bswap16(x)
#define sys_be32_to_cpu(x) __builtin_bswap32(x)

static inline void sys_put_be16(uint16_t val, uint8_t dst[2]) { dst[0] = val >> 8; dst[1] = val; }
static inline void sys_put_be24(uint32_t val, uint8_t dst[3]) { dst[0] = val >> 16; dst[1] = val >> 8; dst[2] = val; }
static inline void sys_put_be32(uint32_t val, uint8_t dst[4]) { sys_put_be16(val >> 16, dst); sys_put_be16(val, &dst[2]); }
static inline void sys_put_be64(uint64_t val, uint8_t dst[8]) { sys_put_be32(val >> 32, dst); sys_put_be32(val, &dst[4]); }
static inline void sys_put_le16(uint16_t val, uint8_t dst[2]) { dst[0] = val; dst[1] = val >> 8; }
static inline void sys_put_le24(uint32_t val, uint8_t dst[3]) { dst[0] = val; dst[1] = val >> 8; dst[2] = val >> 16; }
static inline void sys_put_le32(uint32_t val, uint8_t dst[4]) { sys_put_le16(val, dst); sys_put_le16(val >> 16, &dst[2]); }
static inline void sys_put_le48(uint64_t val, uint8_t dst[6]) { sys_put_le32(val, dst); sys_put_le16(val >> 32, &dst[4]); }
static inline void sys_put_le64(uint64_t val, uint8_t dst[8]) { sys_put_le32(val, dst); sys_put_le32(val >> 32, &dst[4]); }
static inline uint16_t sys_get_be16(const uint8_t src[2]) { return ((uint16_t)src[0] << 8) | src[1]; }
static inline uint32_t sys_get_be24(const uint8_t src[3]) { return ((uint32_t)src[0] << 16) | ((uint32_t)src[1] << 8) | src[2]; }
static inline uint32_t sys_get_be32(const uint8_t src[4]) { return ((uint32_t)sys_get_be16(&src[0]) << 16) | sys_get_be16(&src[2]); }
static inline uint64_t sys_get_be64(const uint8_t src[8]) { return ((uint64_t)sys_get_be32(&src[0]) << 32) | sys_get_be32(&src[4]); }
static inline uint16_t sys_get_le16(const uint8_t src[2]) { return ((uint16_t)src[1] << 8) | src[0]; }
static inline uint32_t sys_get_le24(const uint8_t src[3]) { return ((uint32_t)src[2] << 16) | ((uint32_t)src[1] << 8) | src[0]; }
static inline uint32_t sys_get_le32(const uint8_t src[4]) { return ((uint32_t)sys_get_le16(&src[2]) << 16) | sys_get_le16(&src[0]); }
static inline uint64_t sys_get_le48(const uint8_t src[6]) { return ((uint64_t)sys_get_le16(&src[4]) << 32) | sys_get_le32(&src[0]); }
static inline uint64_t sys_get_le64(const uint8_t src[8]) { return ((uint64_t)sys_get_le32(&src[4]) << 32) | sys_get_le32(&src[0]); }
static inline void sys_memcpy_swap(void *dst, const void *src, size_t length)
{
    uint8_t *pdst = (uint8_t *)dst;
    const uint8_t *psrc = (const uint8_t *)src + (length - 1);
    for (; length > 0; length--) {
        *pdst++ = *psrc--;
    }
}
#endif
