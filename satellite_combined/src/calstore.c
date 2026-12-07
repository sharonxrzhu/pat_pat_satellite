// Calibration record in flash. AI-written, see README.md.
#include "calstore.h"

#include <stddef.h>
#include <string.h>

#include "hardware/flash.h"
#include "hardware/regs/addressmap.h"
#include "pico/flash.h"

#define MAGIC 0x50434C31u // "PCL1"
#define VERSION 3u // 2: v2 hardware, eight wing sensors' gains added; 3: back to four wing sensors (2 per wing)

_Static_assert(sizeof(calrec_t) <= FLASH_PAGE_SIZE, "one flash page");
_Static_assert(CALSTORE_OFFSET >= 0x2000u + 2u * 1900u * 1024u, "inside the A/B slots of partitions.json");
_Static_assert(CALSTORE_OFFSET + FLASH_SECTOR_SIZE <= PICO_FLASH_SIZE_BYTES - 3u * FLASH_SECTOR_SIZE,
               "overlaps the Bluetooth bank");

static uint32_t crc32(const uint8_t *p, size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        c ^= p[i];
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return ~c;
}

bool calstore_load(calrec_t *r) {
    // Past the cache and the address translation: with A/B slots the XIP window starts at the running slot
    memcpy(r, (const void *)(XIP_NOCACHE_NOALLOC_NOTRANSLATE_BASE + CALSTORE_OFFSET), sizeof *r);
    return r->magic == MAGIC && r->version == VERSION && r->crc == crc32((const uint8_t *)r, offsetof(calrec_t, crc));
}

static uint8_t page[FLASH_PAGE_SIZE] __attribute__((aligned(4)));

static void write_job(void *arg) { // core 1 parked, interrupts off
    flash_range_erase(CALSTORE_OFFSET, FLASH_SECTOR_SIZE);
    if (arg) flash_range_program(CALSTORE_OFFSET, page, FLASH_PAGE_SIZE);
}

bool calstore_save(calrec_t *r) {
    r->magic = MAGIC;
    r->version = VERSION;
    r->crc = crc32((const uint8_t *)r, offsetof(calrec_t, crc));
    memset(page, 0xFF, sizeof page);
    memcpy(page, r, sizeof *r);
    if (flash_safe_execute(write_job, page, 100) != PICO_OK) return false;
    calrec_t back;
    return calstore_load(&back) && !memcmp(&back, r, sizeof back);
}

bool calstore_erase(void) {
    return flash_safe_execute(write_job, NULL, 100) == PICO_OK;
}
