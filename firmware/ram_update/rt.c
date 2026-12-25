#include "zc_ram_image.h"

/* Freestanding runtime for both RAM engines. */
uint32_t worker_us(void) { return *(volatile uint32_t *)0x0200bff8; }
void *memcpy(void *dst, const void *src, size_t n) {
    uint8_t *d = dst; const uint8_t *s = src;
    while (n--) *d++ = *s++;
    return dst;
}
void *memset(void *dst, int c, size_t n) {
    uint8_t *d = dst;
    while (n--) *d++ = c;
    return dst;
}
int memcmp(const void *x, const void *y, size_t n) {
    const uint8_t *a = x, *b = y;
    while (n--) { int d = *a++ - *b++; if (d) return d; }
    return 0;
}
