/*
 * DangoFBT boot2 UF2 drive, see uf2.h.
 *
 * A "file" is the set of UF2 blocks sharing one numBlocks value; blocks may arrive in any order and
 * more than once, interleaved with the host's own FAT and metadata writes (ignored). A block with a
 * different numBlocks starts a new file and drops the old one.
 *
 * App and RAM-engine region: the first block that lands in a window erases the window's first sector
 * (the app's boot header, the region's OTAW header) so a half-written image never looks valid. Data
 * for that sector is held in RAM; every other sector is erased on first touch and programmed as the
 * blocks come in. Only once all numBlocks blocks are in are the held header sectors programmed.
 *
 * boot2 (0x0..0xDFFF): staged in RAM only. When the file is complete the image must pass
 * uf2_check_boot2() before the caller may copy it to flash.
 */
#include <string.h>

#include "uf2.h"

#define UF2_MAGIC0    0x0A324655u
#define UF2_MAGIC1    0x9E5D5157u
#define UF2_MAGIC_END 0x0AB16F30u
#define UF2_FLAG_NOT_MAIN_FLASH 0x00000001u
#define UF2_FLAG_FILE_CONTAINER 0x00001000u
#define UF2_FLAG_FAMILY_ID      0x00002000u

#define WIN_BOOT2  0
#define WIN_APP    1
#define WIN_REGION 2
#define BODY_SECTORS ((UF2_REGION_END - UF2_APP_BASE) / UF2_SECTOR)

static struct {
    uint8_t *boot2;     /* [0, UF2_BOOT2_END) staged boot2 */
    uint8_t *header[2]; /* held first sector of the app / region window */
    uint32_t num_blocks; /* current file, 0 = none */
    uint32_t received;
    uint32_t boot2_end; /* staged boot2 length, 0 = file has no boot2 blocks */
    uint8_t touched;    /* bit 0 app window, bit 1 region window */
    uint8_t done;       /* a file completed: accept nothing more until uf2_init (the caller resets) */
    uint32_t erased[(BODY_SECTORS + 31) / 32];
    uint8_t seen[UF2_MAX_BLOCKS / 8];
} s;

static uint32_t rd32(const uint8_t *p)
{
    return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void wr16(uint8_t *p, uint32_t v)
{
    p[0] = v;
    p[1] = v >> 8;
}

static void wr32(uint8_t *p, uint32_t v)
{
    wr16(p, v);
    wr16(p + 2, v >> 16);
}

void uf2_init(uint8_t *ram)
{
    memset(&s, 0, sizeof(s));
    s.boot2 = ram;
    s.header[0] = ram + UF2_BOOT2_END;
    s.header[1] = ram + UF2_BOOT2_END + UF2_SECTOR;
}

static void start_file(uint32_t num_blocks)
{
    uint8_t *boot2 = s.boot2, *h0 = s.header[0], *h1 = s.header[1];

    memset(&s, 0, sizeof(s));
    s.boot2 = boot2;
    s.header[0] = h0;
    s.header[1] = h1;
    s.num_blocks = num_blocks;
    memset(boot2, 0xFF, UF2_RAM_SIZE);
}

/* Which window holds [addr, addr + len), -1 if none does entirely. len is 1..476. */
static int window(uint32_t addr, uint32_t len)
{
    if (addr < UF2_BOOT2_END && len <= UF2_BOOT2_END - addr) {
        return WIN_BOOT2;
    }
    if (addr >= UF2_APP_BASE && addr < UF2_REGION_BASE && len <= UF2_REGION_BASE - addr) {
        return WIN_APP;
    }
    if (addr >= UF2_REGION_BASE && addr < UF2_REGION_END && len <= UF2_REGION_END - addr) {
        return WIN_REGION;
    }
    return -1;
}

static int erase_once(uint32_t sector)
{
    uint32_t i = (sector - UF2_APP_BASE) / UF2_SECTOR;

    if (s.erased[i / 32] & (1u << (i % 32))) {
        return 0;
    }
    s.erased[i / 32] |= 1u << (i % 32);
    return uf2_port_erase(sector, UF2_SECTOR);
}

static int store(int win, uint32_t addr, const uint8_t *data, uint32_t len)
{
    if (win == WIN_BOOT2) {
        memcpy(s.boot2 + addr, data, len);
        if (addr + len > s.boot2_end) {
            s.boot2_end = addr + len;
        }
        return 0;
    }

    int h = win - WIN_APP;
    uint32_t base = h ? UF2_REGION_BASE : UF2_APP_BASE;

    if (!(s.touched & (1u << h))) {
        s.touched |= 1u << h;
        if (erase_once(base)) { /* invalidate the old header before any body byte changes */
            return -1;
        }
    }
    while (len) {
        uint32_t sector = addr & ~(UF2_SECTOR - 1);
        uint32_t n = sector + UF2_SECTOR - addr;

        if (n > len) {
            n = len;
        }
        if (sector == base) {
            memcpy(s.header[h] + (addr - base), data, n);
        } else if (erase_once(sector) || uf2_port_write(addr, data, n)) {
            return -1;
        }
        addr += n;
        data += n;
        len -= n;
    }
    return 0;
}

static enum uf2_result finish(void)
{
    enum uf2_result r = UF2_DONE_APP;

    for (int h = 0; h < 2; h++) {
        if ((s.touched & (1u << h)) &&
            uf2_port_write(h ? UF2_REGION_BASE : UF2_APP_BASE, s.header[h], UF2_SECTOR)) {
            r = UF2_FLASH_ERROR;
        }
    }
    if (r == UF2_DONE_APP && s.boot2_end) {
        r = uf2_check_boot2(s.boot2, s.boot2_end) ? UF2_BAD_BOOT2 : UF2_DONE_BOOT2;
    }
    s.num_blocks = 0; /* a later file starts afresh; the staged boot2 stays readable */
    s.done = r == UF2_DONE_APP || r == UF2_DONE_BOOT2;
    return r;
}

enum uf2_result uf2_write_block(const uint8_t *b)
{
    if (rd32(b) != UF2_MAGIC0 || rd32(b + 4) != UF2_MAGIC1 || rd32(b + 508) != UF2_MAGIC_END) {
        return UF2_IGNORED;
    }

    uint32_t flags = rd32(b + 8), addr = rd32(b + 12), len = rd32(b + 16);
    uint32_t no = rd32(b + 20), n = rd32(b + 24);
    int win = -1;

    if (!(flags & UF2_FLAG_FAMILY_ID) || rd32(b + 28) != UF2_FAMILY_BL702 || (flags & UF2_FLAG_FILE_CONTAINER)) {
        return UF2_IGNORED;
    }
    if (s.done) {
        return UF2_IGNORED; /* a replayed block must not restart staging behind a pending commit */
    }
    if (n == 0 || n > UF2_MAX_BLOCKS || no >= n || len == 0 || len > 476) {
        return UF2_REJECTED;
    }
    if (!(flags & UF2_FLAG_NOT_MAIN_FLASH)) {
        win = window(addr, len);
        if (win < 0) {
            return UF2_REJECTED;
        }
    }
    if (s.num_blocks != n) {
        start_file(n);
    }
    if (s.seen[no / 8] & (1u << (no % 8))) {
        return UF2_DUPLICATE;
    }
    if (win >= 0 && store(win, addr, b + 32, len)) {
        s.num_blocks = 0;
        return UF2_FLASH_ERROR;
    }
    s.seen[no / 8] |= 1u << (no % 8);
    if (++s.received < n) {
        return UF2_ACCEPTED;
    }
    return finish();
}

const uint8_t *uf2_boot2_image(uint32_t *len)
{
    *len = s.boot2_end;
    return s.boot2;
}

/*
 * BL702 boot header (176 bytes): "BFNP", revision, flash cfg ("FCFG" + 84 bytes + CRC32), clock cfg
 * ("PCFG" + 8 bytes + CRC32), boot cfg, image length, entry, image offset, SHA-256 of the image body,
 * two reserved words, CRC32 of the 172 bytes before it. The ROM checks the three magics and CRCs and,
 * unless the hash-ignore bit is set, the body hash. A staged boot2 must carry a real hash regardless.
 */
int uf2_check_boot2(const uint8_t *img, uint32_t len)
{
    uint8_t digest[32];

    if (len < 0xB0 || len > UF2_BOOT2_END || memcmp(img, "BFNP", 4)) {
        return -1;
    }
    if (uf2_port_crc32(img, 0xAC) != rd32(img + 0xAC)) {
        return -2;
    }
    if (memcmp(img + 0x08, "FCFG", 4) || uf2_port_crc32(img + 0x0C, 0x54) != rd32(img + 0x60) ||
        memcmp(img + 0x64, "PCFG", 4) || uf2_port_crc32(img + 0x68, 0x08) != rd32(img + 0x70)) {
        return -3;
    }

    uint32_t cfg = rd32(img + 0x74), img_len = rd32(img + 0x78), entry = rd32(img + 0x7C), off = rd32(img + 0x80);

    /* As the ROM boots boot2: no sign/encrypt, no_segment set, notLoadInBoot clear, word-aligned body. */
    if ((cfg & 0x50Fu) != 0x100u || (off & 3u) || entry != 0x23000000u || off < 0xB0 || img_len == 0 ||
        img_len > len || off > len - img_len) {
        return -4;
    }
    uf2_port_sha256(img + off, img_len, digest);
    if (memcmp(digest, img + 0x84, 32)) {
        return -5;
    }
    return 0;
}

/*
 * FAT16 volume: boot sector, two FATs of 32 sectors, a 64-entry root directory (4 sectors), then data
 * at cluster 2 with one sector per cluster. The only file is INFO_UF2.TXT in cluster 2.
 */
#define FAT_SECTORS  32u
#define ROOT_ENTRIES 64u
#define FAT1_LBA     1u
#define ROOT_LBA     (FAT1_LBA + 2 * FAT_SECTORS)
#define DATA_LBA     (ROOT_LBA + ROOT_ENTRIES * 32 / 512)

static void dir_entry(uint8_t *e, const char *name11, uint8_t attr, uint16_t cluster, uint32_t size)
{
    memcpy(e, name11, 11);
    e[11] = attr;
    wr16(e + 26, cluster);
    wr32(e + 28, size);
}

void uf2_read_sector(uint32_t lba, uint8_t *buf)
{
    memset(buf, 0, 512);
    if (lba == 0) {
        static const uint8_t jump_oem[11] = { 0xEB, 0x3C, 0x90, 'S', 'L', 'I', 'M', 'E', 'U', 'F', '2' };
        memcpy(buf, jump_oem, 11);
        wr16(buf + 11, 512);                  /* bytes per sector */
        buf[13] = 1;                          /* sectors per cluster */
        wr16(buf + 14, 1);                    /* reserved sectors */
        buf[16] = 2;                          /* FATs */
        wr16(buf + 17, ROOT_ENTRIES);
        wr16(buf + 19, UF2_DISK_SECTORS);
        buf[21] = 0xF8;                       /* fixed media */
        wr16(buf + 22, FAT_SECTORS);
        wr16(buf + 24, 1);                    /* sectors per track */
        wr16(buf + 26, 1);                    /* heads */
        buf[36] = 0x80;                       /* drive number */
        buf[38] = 0x29;                       /* extended boot signature */
        wr32(buf + 39, 0x00B1702Bu);          /* volume serial */
        memcpy(buf + 43, UF2_VOLUME_LABEL, 11);
        memcpy(buf + 54, "FAT16   ", 8);
        buf[510] = 0x55;
        buf[511] = 0xAA;
    } else if (lba == FAT1_LBA || lba == FAT1_LBA + FAT_SECTORS) {
        wr16(buf, 0xFFF8);                    /* media */
        wr16(buf + 2, 0xFFFF);
        wr16(buf + 4, 0xFFFF);                /* cluster 2: INFO_UF2.TXT, one cluster */
    } else if (lba == ROOT_LBA) {
        dir_entry(buf, UF2_VOLUME_LABEL, 0x08, 0, 0);
        dir_entry(buf + 32, "INFO_UF2TXT", 0x01, 2, strlen(uf2_info_txt));
    } else if (lba == DATA_LBA) {
        memcpy(buf, uf2_info_txt, strlen(uf2_info_txt));
    }
}
