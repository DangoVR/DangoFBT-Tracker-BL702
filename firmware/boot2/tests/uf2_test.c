/* Host test for the boot2 UF2 logic (firmware/boot2/uf2.c, the same source boot2 builds). From the repo root:
 *   cc -std=c11 -Wall -Wextra -Werror -O1 -fsanitize=address,undefined -Ifw/boot2 firmware/boot2/tests/uf2_test.c firmware/boot2/uf2.c -o /tmp/uf2_test
 *   /tmp/uf2_test [FILE.uf2 ...]
 * Each optional FILE.uf2 (build outputs: boot2, tracker, receiver, RAM-engine region) is fed through the same
 * path in shuffled order with junk and duplicates and must complete; boot2 files must pass the boot2 checks. */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "uf2.h"

#define FLASH_SIZE 0x80000u
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "%s:%d: CHECK(%s) failed\n", __FILE__, __LINE__, #c); exit(1); } } while (0)

/* ------------------------------------------------------------------ NOR flash model */
static uint8_t flash[FLASH_SIZE];
static int fail_after = -1; /* fail the Nth flash op from now (0 = next), -1 = never */
struct op { char kind; uint32_t addr, len; };
static struct op ops[65536];
static int nops;

static int flash_op(char kind, uint32_t addr, uint32_t len)
{
    CHECK(nops < (int)(sizeof(ops) / sizeof(ops[0])));
    ops[nops++] = (struct op){ kind, addr, len };
    /* uf2.c itself never touches boot2, the partition tables, PSM or factory data */
    CHECK(addr >= UF2_APP_BASE && addr + len <= UF2_REGION_END && len > 0);
    if (fail_after == 0) {
        fail_after = -1;
        return -1;
    }
    if (fail_after > 0) {
        fail_after--;
    }
    return 0;
}

int uf2_port_erase(uint32_t addr, uint32_t len)
{
    CHECK(addr % UF2_SECTOR == 0 && len == UF2_SECTOR);
    if (flash_op('E', addr, len)) {
        return -1;
    }
    memset(flash + addr, 0xFF, len);
    return 0;
}

int uf2_port_write(uint32_t addr, const uint8_t *data, uint32_t len)
{
    if (flash_op('W', addr, len)) {
        return -1;
    }
    for (uint32_t i = 0; i < len; i++) {
        CHECK(flash[addr + i] == 0xFF || data[i] == 0xFF); /* never program a byte that was not erased */
        flash[addr + i] &= data[i];
    }
    return 0;
}

uint32_t uf2_port_crc32(const uint8_t *p, uint32_t n)
{
    uint32_t c = 0xFFFFFFFFu;
    while (n--) {
        c ^= *p++;
        for (int k = 0; k < 8; k++) {
            c = (c >> 1) ^ (0xEDB88320u & -(c & 1));
        }
    }
    return ~c;
}

/* ------------------------------------------------------------------ SHA-256 (FIPS 180-4) */
#define ROR(x, n) (((x) >> (n)) | ((x) << (32 - (n))))
static const uint32_t K[64] = {
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98,
    0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786,
    0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8,
    0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
    0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819,
    0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a,
    0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
    0xc67178f2,
};

static void sha_block(uint32_t h[8], const uint8_t *p)
{
    uint32_t w[64], v[8];
    for (int i = 0; i < 16; i++) {
        w[i] = (uint32_t)p[4 * i] << 24 | p[4 * i + 1] << 16 | p[4 * i + 2] << 8 | p[4 * i + 3];
    }
    for (int i = 16; i < 64; i++) {
        uint32_t s0 = ROR(w[i - 15], 7) ^ ROR(w[i - 15], 18) ^ (w[i - 15] >> 3);
        uint32_t s1 = ROR(w[i - 2], 17) ^ ROR(w[i - 2], 19) ^ (w[i - 2] >> 10);
        w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    memcpy(v, h, sizeof(v));
    for (int i = 0; i < 64; i++) {
        uint32_t t1 = v[7] + (ROR(v[4], 6) ^ ROR(v[4], 11) ^ ROR(v[4], 25)) + ((v[4] & v[5]) ^ (~v[4] & v[6])) + K[i] + w[i];
        uint32_t t2 = (ROR(v[0], 2) ^ ROR(v[0], 13) ^ ROR(v[0], 22)) + ((v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]));
        memmove(v + 1, v, 7 * sizeof(v[0]));
        v[4] += t1;
        v[0] = t1 + t2;
    }
    for (int i = 0; i < 8; i++) {
        h[i] += v[i];
    }
}

void uf2_port_sha256(const uint8_t *data, uint32_t len, uint8_t out[32])
{
    uint32_t h[8] = { 0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19 };
    uint8_t tail[128] = { 0 };
    uint32_t full = len & ~63u, rest = len - full, tl = rest < 56 ? 64 : 128;
    for (uint32_t i = 0; i < full; i += 64) {
        sha_block(h, data + i);
    }
    memcpy(tail, data + full, rest);
    tail[rest] = 0x80;
    for (int i = 0; i < 8; i++) {
        tail[tl - 1 - i] = (uint8_t)((uint64_t)len * 8 >> (8 * i));
    }
    for (uint32_t i = 0; i < tl; i += 64) {
        sha_block(h, tail + i);
    }
    for (int i = 0; i < 32; i++) {
        out[i] = h[i / 4] >> (24 - 8 * (i % 4));
    }
}

const char uf2_info_txt[] = "UF2 Bootloader test\r\nFamily: 0x11de784a\r\n";

/* ------------------------------------------------------------------ UF2 helpers */
static uint8_t ram[UF2_RAM_SIZE];

static void wr32(uint8_t *p, uint32_t v)
{
    p[0] = v;
    p[1] = v >> 8;
    p[2] = v >> 16;
    p[3] = v >> 24;
}

static uint32_t rd32(const uint8_t *p)
{
    return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;
}

static void block(uint8_t *b, uint32_t flags, uint32_t addr, uint32_t len, uint32_t no, uint32_t n, uint32_t family,
                  const uint8_t *data)
{
    memset(b, 0, 512);
    wr32(b, 0x0A324655);
    wr32(b + 4, 0x9E5D5157);
    wr32(b + 8, flags);
    wr32(b + 12, addr);
    wr32(b + 16, len);
    wr32(b + 20, no);
    wr32(b + 24, n);
    wr32(b + 28, family);
    if (data) {
        memcpy(b + 32, data, len > 476 ? 476 : len);
    }
    wr32(b + 508, 0x0AB16F30);
}

/* A UF2 file for image at base, 256-byte payloads, last block short (as uf2.py writes). */
static uint8_t *make_file(uint32_t base, const uint8_t *image, uint32_t len, uint32_t *count)
{
    uint32_t n = (len + 255) / 256;
    uint8_t *f = malloc(n * 512);
    for (uint32_t i = 0; i < n; i++) {
        uint32_t l = len - i * 256 < 256 ? len - i * 256 : 256;
        block(f + i * 512, 0x2000, base + i * 256, l, i, n, UF2_FAMILY_BL702, image + i * 256);
    }
    *count = n;
    return f;
}

static uint32_t rng = 12345;
static uint32_t rnd(void)
{
    rng = rng * 1103515245u + 12345u;
    return rng >> 8;
}

static void fill_random(uint8_t *p, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        p[i] = rnd();
    }
}

static uint8_t junk[4][512];

static void make_junk(void)
{
    memset(junk[0], 0, 512);                       /* zeroed FAT sector */
    fill_random(junk[1], 512);                     /* Spotlight / .fseventsd data */
    block(junk[2], 0x2000, UF2_APP_BASE, 256, 0, 1, 0xE48BFF56, junk[1]); /* RP2040 family */
    block(junk[3], 0x0000, UF2_APP_BASE, 256, 0, 1, UF2_FAMILY_BL702, junk[1]); /* no family flag */
}

/*
 * Feed a whole file in random order with junk and duplicates in between, check the header-last order,
 * return the result of the final block.
 */
static enum uf2_result feed_shuffled(const uint8_t *file, uint32_t n)
{
    uint32_t *order = malloc(n * sizeof(*order));
    enum uf2_result r = UF2_IGNORED;
    for (uint32_t i = 0; i < n; i++) {
        order[i] = i;
    }
    for (uint32_t i = n - 1; i > 0; i--) {
        uint32_t j = rnd() % (i + 1), t = order[i];
        order[i] = order[j];
        order[j] = t;
    }
    for (uint32_t i = 0; i < n; i++) {
        if (rnd() % 4 == 0) {
            CHECK(uf2_write_block(junk[rnd() % 4]) == UF2_IGNORED);
        }
        if (i > 0 && rnd() % 8 == 0) { /* a duplicate of an earlier block */
            CHECK(uf2_write_block(file + order[rnd() % i] * 512) == UF2_DUPLICATE);
        }
        r = uf2_write_block(file + order[i] * 512);
        if (i + 1 < n) {
            CHECK(r == UF2_ACCEPTED);
        }
    }
    free(order);
    return r;
}

/* Header sectors are erased before any other op on that window and programmed only at the end. */
static void check_header_last(int first_op, uint32_t hdr)
{
    int erase_at = -1, write_at = -1, first_body = -1, last_body = -1;
    for (int i = first_op; i < nops; i++) {
        int in_hdr = ops[i].addr >= hdr && ops[i].addr < hdr + UF2_SECTOR;
        int in_win = hdr == UF2_APP_BASE ? ops[i].addr < UF2_REGION_BASE : ops[i].addr >= UF2_REGION_BASE;
        if (in_hdr && ops[i].kind == 'E') {
            CHECK(erase_at < 0);
            erase_at = i;
        } else if (in_hdr) {
            CHECK(write_at < 0 && ops[i].len == UF2_SECTOR);
            write_at = i;
        } else if (in_win) {
            if (first_body < 0) {
                first_body = i;
            }
            last_body = i;
        }
    }
    CHECK(erase_at >= 0 && write_at > erase_at);
    CHECK(first_body < 0 || (erase_at < first_body && last_body < write_at));
}

static void check_erased_once(int first_op)
{
    for (int i = first_op; i < nops; i++) {
        for (int j = i + 1; j < nops && ops[i].kind == 'E'; j++) {
            CHECK(!(ops[j].kind == 'E' && ops[j].addr == ops[i].addr));
        }
    }
}

/* ------------------------------------------------------------------ boot2 image synthesis */
static uint32_t make_boot2(uint8_t *img, uint32_t body_len)
{
    uint32_t off = 0x2000, len = off + body_len;
    memset(img, 0xFF, len);
    memset(img, 0, 0xB0);
    memcpy(img, "BFNP", 4);
    wr32(img + 4, 1);
    memcpy(img + 0x08, "FCFG", 4);
    fill_random(img + 0x0C, 0x54);
    wr32(img + 0x60, uf2_port_crc32(img + 0x0C, 0x54));
    memcpy(img + 0x64, "PCFG", 4);
    fill_random(img + 0x68, 8);
    wr32(img + 0x70, uf2_port_crc32(img + 0x68, 8));
    wr32(img + 0x74, 0x30310);
    wr32(img + 0x78, body_len);
    wr32(img + 0x7C, 0x23000000);
    wr32(img + 0x80, off);
    fill_random(img + off, body_len);
    uf2_port_sha256(img + off, body_len, img + 0x84);
    wr32(img + 0xAC, uf2_port_crc32(img, 0xAC));
    return len;
}

static void reheader(uint8_t *img)
{
    wr32(img + 0xAC, uf2_port_crc32(img, 0xAC));
}

/* ------------------------------------------------------------------ tests */
static void test_junk_and_malformed(void)
{
    uint8_t b[512], data[476] = { 0 };
    int before = nops;
    uf2_init(ram);
    for (int i = 0; i < 4; i++) {
        CHECK(uf2_write_block(junk[i]) == UF2_IGNORED);
    }
    block(b, 0x2000 | 0x1000, UF2_APP_BASE, 256, 0, 1, UF2_FAMILY_BL702, data); /* file container */
    CHECK(uf2_write_block(b) == UF2_IGNORED);
    block(b, 0x2000, UF2_APP_BASE, 256, 0, 1, UF2_FAMILY_BL702, data);
    b[508] ^= 1; /* end magic */
    CHECK(uf2_write_block(b) == UF2_IGNORED);

    struct { uint32_t addr, len, no, n; } bad[] = {
        { UF2_APP_BASE, 256, 1, 1 },                /* blockNo >= numBlocks */
        { UF2_APP_BASE, 0, 0, 1 },                  /* empty payload */
        { UF2_APP_BASE, 477, 0, 1 },                /* payload too long */
        { UF2_APP_BASE, 256, 0, UF2_MAX_BLOCKS + 1 },
        { UF2_APP_BASE, 256, 0, 0 },
        { 0xE000, 256, 0, 4 },                      /* partition tables */
        { 0xF000, 256, 0, 4 },
        { 0xFF00, 0x200, 0, 4 },                    /* straddles partition table / app */
        { 0xDF00, 0x200, 0, 4 },                    /* straddles boot2 / partition table */
        { 0x67F00, 0x200, 0, 4 },                   /* straddles app / region */
        { 0x77F00, 0x200, 0, 4 },                   /* straddles region / PSM */
        { 0x78000, 256, 0, 4 },                     /* PSM */
        { 0x7F000, 256, 0, 4 },                     /* factory */
        { 0xFFFFFF00, 0x200, 0, 4 },                /* wraps around */
        { 0x23000000, 256, 0, 4 },                  /* XIP address, not a flash offset */
    };
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        block(b, 0x2000, bad[i].addr, bad[i].len, bad[i].no, bad[i].n, UF2_FAMILY_BL702, data);
        CHECK(uf2_write_block(b) == UF2_REJECTED);
    }
    CHECK(nops == before);
}

static void test_window(uint32_t base, uint32_t len)
{
    uint8_t *image = malloc(len);
    uint32_t n;
    fill_random(image, len);
    if (base == UF2_REGION_BASE) {
        memcpy(image, "OTAW", 4);
    } else {
        memcpy(image, "BFNP", 4);
    }
    uint8_t *file = make_file(base, image, len, &n);
    fill_random(flash, FLASH_SIZE); /* old contents everywhere */
    uf2_init(ram);
    int first = nops;
    CHECK(feed_shuffled(file, n) == UF2_DONE_APP);
    CHECK(memcmp(flash + base, image, len) == 0);
    CHECK(ops[first].kind == 'E' && ops[first].addr == base); /* header invalidated first */
    CHECK(ops[nops - 1].kind == 'W' && ops[nops - 1].addr == base); /* and written last */
    check_header_last(first, base);
    check_erased_once(first);
    /* After completion boot2 resets; until then every block is ignored and nothing is touched. */
    first = nops;
    CHECK(uf2_write_block(file) == UF2_IGNORED && nops == first);
    uf2_init(ram); /* after the reset the next file starts afresh */
    CHECK(uf2_write_block(file) == (n == 1 ? UF2_DONE_APP : UF2_ACCEPTED));
    free(file);
    free(image);
}

static void test_header_held_until_complete(void)
{
    uint32_t len = 0x9000, n;
    uint8_t *image = malloc(len);
    fill_random(image, len);
    uint8_t *file = make_file(UF2_APP_BASE, image, len, &n);
    fill_random(flash, FLASH_SIZE);
    uf2_init(ram);
    /* everything but the very first (header) block and one body block */
    for (uint32_t i = 1; i < n - 1; i++) {
        CHECK(uf2_write_block(file + i * 512) == UF2_ACCEPTED);
    }
    for (uint32_t i = 0; i < UF2_SECTOR; i++) {
        CHECK(flash[UF2_APP_BASE + i] == 0xFF); /* boot header invalid while the body is incomplete */
    }
    CHECK(uf2_write_block(file) == UF2_ACCEPTED); /* header block: still held */
    CHECK(flash[UF2_APP_BASE] == 0xFF);
    CHECK(uf2_write_block(file + (n - 1) * 512) == UF2_DONE_APP);
    CHECK(memcmp(flash + UF2_APP_BASE, image, len) == 0);
    /* The host may replay blocks before the reset: nothing more is erased or written. */
    int done_ops = nops;
    CHECK(uf2_write_block(file) == UF2_IGNORED);
    CHECK(uf2_write_block(file + (n - 1) * 512) == UF2_IGNORED);
    CHECK(nops == done_ops && memcmp(flash + UF2_APP_BASE, image, len) == 0);

    /* A different file (other numBlocks) mid-way drops the first; the header stays erased. */
    uint8_t *file2 = make_file(UF2_APP_BASE, image, len - 256, &n);
    uf2_init(ram);
    for (uint32_t i = 0; i < 5; i++) {
        CHECK(uf2_write_block(file + i * 512) == UF2_ACCEPTED);
    }
    for (uint32_t i = 0; i < 5; i++) {
        CHECK(uf2_write_block(file2 + (n - 1 - i) * 512) == UF2_ACCEPTED);
    }
    CHECK(flash[UF2_APP_BASE] == 0xFF);
    free(file2);
    free(file);
    free(image);
}

static void test_combined_and_not_main_flash(void)
{
    /* One file: app (0x3000) + region (0x2100) + a NOT_MAIN_FLASH block, shuffled. */
    uint32_t alen = 0x3000, rlen = 0x2100, na = alen / 256, nr = (rlen + 255) / 256, n = na + nr + 1;
    uint8_t *a = malloc(alen), *r = malloc(rlen), *file = malloc(n * 512);
    fill_random(a, alen);
    fill_random(r, rlen);
    for (uint32_t i = 0; i < na; i++) {
        block(file + i * 512, 0x2000, UF2_APP_BASE + i * 256, 256, i, n, UF2_FAMILY_BL702, a + i * 256);
    }
    for (uint32_t i = 0; i < nr; i++) {
        uint32_t l = rlen - i * 256 < 256 ? rlen - i * 256 : 256;
        block(file + (na + i) * 512, 0x2000, UF2_REGION_BASE + i * 256, l, na + i, n, UF2_FAMILY_BL702, r + i * 256);
    }
    block(file + (n - 1) * 512, 0x2001, 0x90000000, 256, n - 1, n, UF2_FAMILY_BL702, a);
    fill_random(flash, FLASH_SIZE);
    uf2_init(ram);
    int first = nops;
    CHECK(feed_shuffled(file, n) == UF2_DONE_APP);
    CHECK(memcmp(flash + UF2_APP_BASE, a, alen) == 0 && memcmp(flash + UF2_REGION_BASE, r, rlen) == 0);
    check_header_last(first, UF2_APP_BASE);
    check_header_last(first, UF2_REGION_BASE);
    check_erased_once(first);
    free(a);
    free(r);
    free(file);
}

static void test_unaligned_payloads(void)
{
    /* 476-byte payloads cross sector boundaries, including out of the held header sector. */
    uint32_t len = 0x5000, n = (len + 475) / 476;
    uint8_t *image = malloc(len), *file = malloc(n * 512);
    fill_random(image, len);
    for (uint32_t i = 0; i < n; i++) {
        uint32_t l = len - i * 476 < 476 ? len - i * 476 : 476;
        block(file + i * 512, 0x2000, UF2_APP_BASE + i * 476, l, i, n, UF2_FAMILY_BL702, image + i * 476);
    }
    fill_random(flash, FLASH_SIZE);
    uf2_init(ram);
    int first = nops;
    CHECK(feed_shuffled(file, n) == UF2_DONE_APP);
    CHECK(memcmp(flash + UF2_APP_BASE, image, len) == 0);
    check_header_last(first, UF2_APP_BASE);
    check_erased_once(first);
    free(image);
    free(file);
}

static void test_flash_error(void)
{
    uint32_t len = 0x3000, n;
    uint8_t *image = malloc(len);
    fill_random(image, len);
    uint8_t *file = make_file(UF2_APP_BASE, image, len, &n);
    uf2_init(ram);
    CHECK(uf2_write_block(file + 20 * 512) == UF2_ACCEPTED); /* header erase + body erase + write */
    fail_after = 0;
    CHECK(uf2_write_block(file + 40 * 512) == UF2_FLASH_ERROR);
    CHECK(flash[UF2_APP_BASE] == 0xFF);
    free(file);
    free(image);
}

static void test_boot2(void)
{
    static uint8_t img[UF2_BOOT2_END];
    uint32_t len = make_boot2(img, 0x9000), n;
    CHECK(uf2_check_boot2(img, len) == 0);
    uint8_t *file = make_file(0, img, len, &n);
    uf2_init(ram);
    int first = nops;
    CHECK(feed_shuffled(file, n) == UF2_DONE_BOOT2);
    CHECK(nops == first); /* staged in RAM only */
    uint32_t staged_len;
    const uint8_t *staged = uf2_boot2_image(&staged_len);
    CHECK(staged_len == len && memcmp(staged, img, len) == 0);
    /* A replayed tail block during the commit delay leaves the checked image as it was. */
    CHECK(uf2_write_block(file + (n - 1) * 512) == UF2_IGNORED);
    CHECK(uf2_write_block(file) == UF2_IGNORED);
    staged = uf2_boot2_image(&staged_len);
    CHECK(staged_len == len && memcmp(staged, img, len) == 0 && uf2_check_boot2(staged, staged_len) == 0);
    free(file);

    /* Pre-checks: each defect is caught before anything could be copied to 0x0. */
    struct { const char *what; uint32_t off; uint8_t xor; int fix_crc; } defects[] = {
        { "magic", 0x00, 0x01, 1 },
        { "header crc", 0xAC, 0x01, 0 },
        { "flash cfg magic", 0x08, 0x01, 1 },
        { "flash cfg crc", 0x10, 0x01, 1 },
        { "clock cfg magic", 0x64, 0x01, 1 },
        { "clock cfg crc", 0x6A, 0x01, 1 },
        { "sign bits", 0x74, 0x01, 1 },
        { "encrypt bits", 0x74, 0x04, 1 },
        { "segmented image", 0x75, 0x01, 1 },
        { "not loaded in boot", 0x75, 0x04, 1 },
        { "unaligned body offset", 0x80, 0x02, 1 },
        { "entry", 0x7C, 0x10, 1 },
        { "body hash", 0x84, 0x01, 1 },
        { "body byte", 0x2000 + 0x100, 0x01, 0 },
        { "img_len too long", 0x7A, 0x01, 1 },
        { "offset inside header", 0x81, 0x20, 1 },
    };
    for (size_t i = 0; i < sizeof(defects) / sizeof(defects[0]); i++) {
        static uint8_t bad[UF2_BOOT2_END];
        memcpy(bad, img, len);
        bad[defects[i].off] ^= defects[i].xor;
        if (defects[i].fix_crc) {
            reheader(bad);
        }
        if (defects[i].off == 0x81) { /* offset 0x2000 -> 0x0000 */
            wr32(bad + 0x80, 0x40);
            reheader(bad);
        }
        CHECK(uf2_check_boot2(bad, len) != 0);
        file = make_file(0, bad, len, &n);
        uf2_init(ram);
        first = nops;
        CHECK(feed_shuffled(file, n) == UF2_BAD_BOOT2);
        CHECK(nops == first);
        free(file);
    }
    /* SDK placeholder hash (0xdeadbeef, hash-ignore bit set) is refused: uf2.py must fill the real one. */
    {
        static uint8_t bad[UF2_BOOT2_END];
        memcpy(bad, img, len);
        memset(bad + 0x84, 0, 32);
        wr32(bad + 0x84, 0xDEADBEEF);
        reheader(bad);
        CHECK(uf2_check_boot2(bad, len) != 0);
    }
    /* Truncated file (missing blocks) never completes. */
    file = make_file(0, img, len, &n);
    uf2_init(ram);
    for (uint32_t i = 0; i + 1 < n; i++) {
        CHECK(uf2_write_block(file + i * 512) == UF2_ACCEPTED);
    }
    free(file);
    /* Full 0xE000 image fits; one more byte would be a window violation. */
    len = make_boot2(img, UF2_BOOT2_END - 0x2000);
    CHECK(uf2_check_boot2(img, len) == 0);
    file = make_file(0, img, len, &n);
    uf2_init(ram);
    CHECK(feed_shuffled(file, n) == UF2_DONE_BOOT2);
    free(file);

    /* boot2 + app in one file: app headers written, then the boot2 verdict. */
    len = make_boot2(img, 0x3000);
    uint32_t alen = 0x2000, nb = (len + 255) / 256, na = alen / 256;
    n = nb + na;
    uint8_t *app = malloc(alen);
    fill_random(app, alen);
    file = malloc(n * 512);
    for (uint32_t i = 0; i < nb; i++) {
        uint32_t l = len - i * 256 < 256 ? len - i * 256 : 256;
        block(file + i * 512, 0x2000, i * 256, l, i, n, UF2_FAMILY_BL702, img + i * 256);
    }
    for (uint32_t i = 0; i < na; i++) {
        block(file + (nb + i) * 512, 0x2000, UF2_APP_BASE + i * 256, 256, nb + i, n, UF2_FAMILY_BL702, app + i * 256);
    }
    fill_random(flash, FLASH_SIZE);
    uf2_init(ram);
    first = nops;
    CHECK(feed_shuffled(file, n) == UF2_DONE_BOOT2);
    CHECK(memcmp(flash + UF2_APP_BASE, app, alen) == 0);
    check_header_last(first, UF2_APP_BASE);
    free(file);
    free(app);
}

static void test_fat(void)
{
    uint8_t s[512];
    uf2_read_sector(0, s);
    CHECK(s[510] == 0x55 && s[511] == 0xAA);
    uint32_t bps = s[11] | s[12] << 8, spc = s[13], rsv = s[14] | s[15] << 8, nfat = s[16];
    uint32_t root = s[17] | s[18] << 8, total = s[19] | s[20] << 8, fatsz = s[22] | s[23] << 8;
    CHECK(bps == 512 && total == UF2_DISK_SECTORS && memcmp(s + 54, "FAT16   ", 8) == 0);
    uint32_t data_lba = rsv + nfat * fatsz + root * 32 / 512;
    uint32_t clusters = (total - data_lba) / spc;
    CHECK(clusters >= 4085 && clusters < 65525);        /* FAT16 by cluster count, as hosts decide */
    CHECK(fatsz * 512 / 2 >= clusters + 2);
    CHECK(memcmp(s + 43, UF2_VOLUME_LABEL, 11) == 0);
    for (uint32_t f = 0; f < nfat; f++) {
        uf2_read_sector(rsv + f * fatsz, s);
        CHECK(rd32(s) == 0xFFFFFFF8u && s[4] == 0xFF && s[5] == 0xFF && s[6] == 0);
        uf2_read_sector(rsv + f * fatsz + 1, s);
        for (int i = 0; i < 512; i++) {
            CHECK(s[i] == 0);
        }
    }
    uf2_read_sector(rsv + nfat * fatsz, s);
    CHECK(memcmp(s, UF2_VOLUME_LABEL, 11) == 0 && s[11] == 0x08);
    CHECK(memcmp(s + 32, "INFO_UF2TXT", 11) == 0 && (s[32 + 26] | s[32 + 27] << 8) == 2);
    CHECK(rd32(s + 32 + 28) == strlen(uf2_info_txt));
    uf2_read_sector(data_lba, s);
    CHECK(memcmp(s, uf2_info_txt, strlen(uf2_info_txt)) == 0);
    uf2_read_sector(data_lba + 1, s);
    CHECK(s[0] == 0);
}

static void test_file(const char *path)
{
    FILE *f = fopen(path, "rb");
    CHECK(f);
    fseek(f, 0, SEEK_END);
    long size = ftell(f);
    fseek(f, 0, SEEK_SET);
    CHECK(size > 0 && size % 512 == 0);
    uint8_t *file = malloc(size);
    CHECK(fread(file, 1, size, f) == (size_t)size);
    fclose(f);
    uint32_t n = size / 512, base = rd32(file + 12);
    for (uint32_t i = 0; i < n; i++) {
        CHECK(rd32(file + i * 512 + 24) == n && rd32(file + i * 512 + 20) == i);
    }
    fill_random(flash, FLASH_SIZE);
    uf2_init(ram);
    int first = nops;
    enum uf2_result r = feed_shuffled(file, n);
    if (base == 0) {
        uint32_t len;
        const uint8_t *img = uf2_boot2_image(&len);
        CHECK(r == UF2_DONE_BOOT2 && nops == first);
        printf("%s: boot2 %u bytes staged, boot header and body SHA-256 good\n", path, (unsigned)len);
        (void)img;
    } else {
        CHECK(r == UF2_DONE_APP);
        check_header_last(first, base);
        check_erased_once(first);
        for (uint32_t i = 0; i < n; i++) {
            const uint8_t *b = file + i * 512;
            CHECK(memcmp(flash + rd32(b + 12), b + 32, rd32(b + 16)) == 0);
        }
        printf("%s: %u blocks at 0x%x written, header last\n", path, (unsigned)n, (unsigned)base);
    }
    free(file);
}

int main(int argc, char **argv)
{
    make_junk();
    test_junk_and_malformed();
    test_window(UF2_APP_BASE, 0x58000);           /* full app slot */
    test_window(UF2_APP_BASE, 0x1234);
    test_window(UF2_APP_BASE, 100);               /* header-only image, one block */
    test_window(UF2_REGION_BASE, 0x10000);        /* full region */
    test_window(UF2_REGION_BASE, 0x2345);
    test_header_held_until_complete();
    test_combined_and_not_main_flash();
    test_unaligned_payloads();
    test_flash_error();
    test_boot2();
    test_fat();
    for (int i = 1; i < argc; i++) {
        test_file(argv[i]);
    }
    printf("uf2_test: all checks passed (%d flash ops modelled)\n", nops);
    return 0;
}
