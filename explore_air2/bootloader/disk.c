/*
 * The USB drive: an emulated FAT32 volume, laid out exactly like the PIC32 CutcutGo bootloader's
 * (../../cutcutgo_bl.X/src/fat32.c, by virtualabs), and UF2 blocks written to it go to flash.
 * Fields are written byte by byte: the PIC24 traps on misaligned 16-bit accesses.
 */
#include <xc.h>
#include <string.h>
#include "board.h"
#include "disk.h"

#define UF2_MAGIC0      0x0A324655UL
#define UF2_MAGIC1      0x9E5D5157UL
#define UF2_MAGICEND    0x0AB16F30UL

/* Sector numbers of the volume (partition at LBA 1, 32 reserved sectors, 2 FATs of 2048). */
#define LBA_MBR         0UL
#define LBA_VBR         1UL
#define LBA_FSINFO      2UL
#define LBA_VBR_BACKUP  7UL
#define LBA_FSI_BACKUP  8UL
#define LBA_FAT1        33UL
#define LBA_FAT2        2081UL
#define LBA_ROOT        4129UL

static uint8_t fake_fat[12] = { 0xF8, 0xFF, 0xFF, 0x0F, 0xFF, 0xFF, 0xFF, 0x0F, 0xF8, 0xFF, 0xFF, 0x0F };

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void gen_mbr(uint8_t *b)
{
    uint8_t *e = b + 446;
    e[0] = 0x80;
    e[1] = 0; e[2] = 2; e[3] = 0;
    e[4] = 0x0C;                                    /* FAT32, LBA */
    e[5] = 161; e[6] = 58; e[7] = 32;
    put32(e + 8, 1);
    put32(e + 12, 0x200000UL);
    b[510] = 0x55; b[511] = 0xAA;
}

static void gen_vbr(uint8_t *b)
{
    b[0] = 0xEB; b[1] = 0x58; b[2] = 0x90;
    memcpy(b + 3, "MSDOS5.0", 8);
    put16(b + 11, 512);
    b[13] = 8;                                      /* sectors per cluster */
    put16(b + 14, 32);                              /* reserved sectors */
    b[16] = 2;                                      /* FATs */
    b[21] = 0xF8;
    put16(b + 24, 63);
    put16(b + 26, 64);
    put32(b + 32, 0x1FF000UL);                      /* total sectors */
    put32(b + 36, 2048);                            /* sectors per FAT */
    put32(b + 44, 2);                               /* root directory cluster */
    put16(b + 48, 1);                               /* FSInfo sector */
    put16(b + 50, 6);                               /* backup boot sector */
    b[64] = 0x80;
    b[66] = 0x29;
    put32(b + 67, 0x0BADF00DUL);
    memcpy(b + 71, "NO NAME    ", 11);
    memcpy(b + 82, "FAT32   ", 8);
    b[510] = 0x55; b[511] = 0xAA;
}

static void gen_fsinfo(uint8_t *b)
{
    put32(b + 0, 0x41615252UL);
    put32(b + 484, 0x61417272UL);
    put32(b + 488, 261626UL);
    put32(b + 492, 2);
    put32(b + 508, 0xAA550000UL);
}

void disk_read(uint32_t lba, uint8_t *b)
{
    memset(b, 0, 512);
    switch (lba)
    {
    case LBA_MBR: gen_mbr(b); break;
    case LBA_VBR: case LBA_VBR_BACKUP: gen_vbr(b); break;
    case LBA_FSINFO: case LBA_FSI_BACKUP: gen_fsinfo(b); break;
    case LBA_FAT1: case LBA_FAT2: memcpy(b, fake_fat, sizeof fake_fat); break;
    case LBA_ROOT: memcpy(b, "CUTCUTGO   ", 11); b[11] = 0x08; break;   /* volume label */
    default: break;                                                     /* everything else reads 0 */
    }
}

/* ---------- flash ---------- */
static void flash_erase_page(uint32_t pc)
{
    TBLPAG = (uint16_t)(pc >> 16);
    __builtin_tblwtl((uint16_t)pc, 0);              /* sets the address */
    NVMCON = 0x4042;                                /* page erase */
    __builtin_write_NVM();
    while (NVMCONbits.WR) { }
}

/* One row (64 instructions) from 256 bytes of hex-format data (lo, mid, hi, phantom). */
static void flash_write_row(uint32_t pc, const uint8_t *d)
{
    uint16_t off = (uint16_t)pc;
    NVMCON = 0x4001;                                /* row program */
    TBLPAG = (uint16_t)(pc >> 16);
    for (uint8_t i = 0; i < 64u; i++, d += 4, off += 2)
    {
        __builtin_tblwtl(off, (uint16_t)d[0] | ((uint16_t)d[1] << 8));
        __builtin_tblwth(off, d[2]);
    }
    __builtin_write_NVM();
    while (NVMCONbits.WR) { }
}

static bool flash_row_matches(uint32_t pc, const uint8_t *d)
{
    uint16_t off = (uint16_t)pc;
    TBLPAG = (uint16_t)(pc >> 16);
    for (uint8_t i = 0; i < 64u; i++, d += 4, off += 2)
    {
        if (__builtin_tblrdl(off) != ((uint16_t)d[0] | ((uint16_t)d[1] << 8))) { return false; }
        if ((__builtin_tblrdh(off) & 0xFFu) != d[2]) { return false; }
    }
    return true;
}

static bool row_blank(const uint8_t *d)
{
    for (uint8_t i = 0; i < 64u; i++, d += 4)
        if ((d[0] & d[1] & d[2]) != 0xFFu) { return false; }
    return true;
}

/* ---------- UF2 ---------- */
#define APP_PAGES       ((APP_END - APP_BASE) / FLASH_PAGE)
#define MAX_BLOCKS      ((APP_END - APP_BASE) / FLASH_ROW)
static uint8_t  page_erased[(APP_PAGES + 7u) / 8u];
static uint8_t  block_seen[(MAX_BLOCKS + 7u) / 8u];
static uint16_t blocks_expected, blocks_done;
static uint8_t  first_row[256];                     /* the row at APP_BASE, written last */
static bool     first_row_held;
static bool     upload_done;
static uint32_t now_ms, done_ms, last_write_ms;
uint16_t        disk_verify_errors;

static void erase_once(uint32_t pc)
{
    uint16_t pg = (uint16_t)((pc - APP_BASE) / FLASH_PAGE);
    if (page_erased[pg >> 3] & (1u << (pg & 7u))) { return; }
    flash_erase_page(pc & ~(FLASH_PAGE - 1u));
    page_erased[pg >> 3] |= (uint8_t)(1u << (pg & 7u));
}

static void write_row(uint32_t pc, const uint8_t *d)
{
    erase_once(pc);
    if (row_blank(d)) { return; }
    flash_write_row(pc, d);
    if (!flash_row_matches(pc, d)) { disk_verify_errors++; }
}

static void uf2_block(const uint8_t *b)
{
    uint32_t addr = get32(b + 12), size = get32(b + 16), no = get32(b + 20), n = get32(b + 24);
    uint32_t pc = addr / 2u;

    if ((size != 256u) || (addr & 0xFFu) || (n == 0u) || (n > MAX_BLOCKS) || (no >= n)) { return; }
    if (blocks_expected == 0u)
    {
        blocks_expected = (uint16_t)n;
        erase_once(APP_BASE);                       /* no valid app until the upload completes */
        LED_BLUE(1);                                /* purple while writing */
    }
    if (block_seen[no >> 3] & (1u << (no & 7u))) { return; }
    block_seen[no >> 3] |= (uint8_t)(1u << (no & 7u));

    if ((pc >= APP_BASE) && ((pc + FLASH_ROW) <= APP_END))
    {
        if (pc == APP_BASE) { memcpy(first_row, b + 32, 256); first_row_held = true; }
        else { write_row(pc, b + 32); }
        LED_PAUSE_TOGGLE();
    }
    if (++blocks_done >= blocks_expected)
    {
        if (first_row_held) { write_row(APP_BASE, first_row); }
        LED_BLUE(0);
        LED_PAUSE(1);
        upload_done = true;
        done_ms = now_ms;
    }
}

void disk_write(uint32_t lba, const uint8_t *b)
{
    last_write_ms = now_ms;
    if ((lba == LBA_FAT1) || (lba == LBA_FAT2)) { memcpy(fake_fat, b, sizeof fake_fat); return; }
    if ((get32(b) == UF2_MAGIC0) && (get32(b + 4) == UF2_MAGIC1) && (get32(b + 508) == UF2_MAGICEND) &&
        (get32(b + 28) == UF2_FAMILYID) && !upload_done)
    {
        uf2_block(b);
    }
}

void disk_tick_ms(uint32_t ms) { now_ms = ms; }

bool disk_upload_started(void) { return blocks_expected != 0u; }

/* The PC still writes the file's FAT and directory after the last block: wait for 1 s of quiet
 * (at most 5 s), or Windows reports the drive as gone (error 0x800701B1). */
bool disk_upload_finished(uint32_t ms)
{
    if (!upload_done) { return false; }
    return ((ms - last_write_ms) >= 1000u) || ((ms - done_ms) >= 5000u);
}
