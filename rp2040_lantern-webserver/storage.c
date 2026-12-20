#include "storage.h"
#include <string.h>
#include "hardware/flash.h"
#include "hardware/regs/addressmap.h"
#include "pico/flash.h"
#include "pico/stdlib.h"
#define OFFSET (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)
bool storage_load(settings_t *s) {
    const uint8_t *p = (const uint8_t *)(XIP_BASE + OFFSET);
    if (memcmp(p, "LNT1", 4)) return false;
    for (unsigned i = 4; i < 7; ++i)
        if ((unsigned)p[i] + p[i+3] != 255) return false;
    if (p[4] > 100 || p[5] > 100 || p[6] > 1) return false;
    *s = (settings_t){p[4], p[5], p[6] != 0};
    return true;
}
static void __not_in_flash_func(write_page)(void *page) {
    flash_range_erase(OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(OFFSET, page, FLASH_PAGE_SIZE);
}
bool storage_save(const settings_t *s) {
    if (s->brightness > 100 || s->intensity > 100) return false;
    uint8_t page[FLASH_PAGE_SIZE];
    memset(page, 255, sizeof(page));
    memcpy(page, "LNT1", 4);
    page[4] = s->brightness; page[5] = s->intensity; page[6] = s->enabled;
    for (unsigned i = 4; i < 7; ++i) page[i+3] = 255 - page[i];
    if (!memcmp((const void *)(XIP_BASE + OFFSET), page, sizeof(page))) return true;
    if (flash_safe_execute(write_page, page, 100) != PICO_OK) return false;
    return !memcmp((const void *)(XIP_BASE + OFFSET), page, sizeof(page));
}
