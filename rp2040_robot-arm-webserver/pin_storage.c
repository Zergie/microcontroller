#include "pin_storage.h"
#include "board_config.h"
#include <stdint.h>
#include <string.h>
#include "hardware/flash.h"
#include "hardware/regs/addressmap.h"
#include "pico/flash.h"
#include "pico/stdlib.h"
#define OFFSET (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)
bool pin_storage_valid(const unsigned pins[4]) {
    for (unsigned i = 0; i < 4; ++i) {
        unsigned p = pins[i];
        if ((p < 16 || p > 21)) return false;
        for (unsigned j = 0; j < i; ++j)
            if ((p % 16) == (pins[j] % 16)) return false;
    }
    return true;
}
bool pin_storage_load(unsigned pins[4]) {
    struct servo_config config[4];
    if (!servo_config_load(config)) return false;
    for (unsigned i = 0; i < 4; ++i) pins[i] = config[i].pin;
    return true;
}
bool servo_config_valid(const struct servo_config config[4]) {
    unsigned pins[4];
    for (unsigned i = 0; i < 4; ++i) {
        pins[i] = config[i].pin;
        if (config[i].min_us < 500 || config[i].max_us > 2500 ||
            config[i].min_us >= config[i].max_us ||
            config[i].step_us < 1 || config[i].step_us > 150) return false;
    }
    return pin_storage_valid(pins);
}
bool servo_config_load(struct servo_config config[4]) {
    const uint8_t *data = (const uint8_t *)(XIP_BASE + OFFSET);
    bool legacy = memcmp(data, "ARP1", 4) == 0;
    bool has_speed = memcmp(data, "ARC3", 4) == 0;
    if (!legacy && !has_speed && memcmp(data, "ARC2", 4)) return false;
    for (unsigned i = 0; i < 4; ++i) {
        if ((unsigned)data[4+i] + data[8+i] != 255) return false;
        config[i].pin = data[4+i];
        config[i].min_us = 500;
        config[i].max_us = 2500;
        config[i].step_us = ARM_STEP_US;
        if (has_speed) {
            unsigned offset = 44 + i * 4;
            for (unsigned j = 0; j < 2; ++j)
                if ((unsigned)data[offset+j] + data[offset+2+j] != 255) return false;
            config[i].step_us = data[offset] | ((unsigned)data[offset+1] << 8);
            // Earlier firmware allowed 100000 us/s. Keep its limits and pins,
            // but migrate the stored speed to the new 7500 us/s ceiling.
            if (config[i].step_us > 2000) return false;
            if (config[i].step_us > 150) config[i].step_us = 150;
        }
        if (!legacy) {
            unsigned offset = 12 + i * 8;
            for (unsigned j = 0; j < 4; ++j)
                if ((unsigned)data[offset+j] + data[offset+4+j] != 255) return false;
            config[i].min_us = data[offset] | ((unsigned)data[offset+1] << 8);
            config[i].max_us = data[offset+2] | ((unsigned)data[offset+3] << 8);
        }
    }
    return servo_config_valid(config);
}
static void __not_in_flash_func(write_page)(void *data) {
    flash_range_erase(OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(OFFSET, data, FLASH_PAGE_SIZE);
}
bool pin_storage_save(const unsigned pins[4]) {
    if (!pin_storage_valid(pins)) return false;
    struct servo_config config[4];
    if (!servo_config_load(config)) {
        for (unsigned i = 0; i < 4; ++i) {
            config[i].min_us = 500; config[i].max_us = 2500;
            config[i].step_us = ARM_STEP_US;
        }
    }
    for (unsigned i = 0; i < 4; ++i) config[i].pin = pins[i];
    return servo_config_save(config);
}
bool servo_config_save(const struct servo_config config[4]) {
    if (!servo_config_valid(config)) return false;
    uint8_t page[FLASH_PAGE_SIZE];
    memset(page, 255, sizeof(page));
    memcpy(page, "ARC3", 4);
    for (unsigned i = 0; i < 4; ++i) {
        page[4+i] = config[i].pin; page[8+i] = 255-config[i].pin;
        unsigned offset = 12 + i * 8;
        page[offset] = config[i].min_us & 255;
        page[offset+1] = config[i].min_us >> 8;
        page[offset+2] = config[i].max_us & 255;
        page[offset+3] = config[i].max_us >> 8;
        for (unsigned j = 0; j < 4; ++j) page[offset+4+j] = 255-page[offset+j];
        offset = 44 + i * 4;
        page[offset] = config[i].step_us & 255;
        page[offset+1] = config[i].step_us >> 8;
        for (unsigned j = 0; j < 2; ++j) page[offset+2+j] = 255-page[offset+j];
    }
    if (!memcmp((const void *)(XIP_BASE + OFFSET), page, sizeof(page))) return true;
    if (flash_safe_execute(write_page, page, 100) != PICO_OK) return false;
    return memcmp((const void *)(XIP_BASE + OFFSET), page, sizeof(page)) == 0;
}
