#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "pin_storage.h"
#include "hardware/flash.h"
uint8_t fake_flash[PICO_FLASH_SIZE_BYTES];
static unsigned writes;
static bool fail_write;
void flash_range_erase(uint32_t offset, size_t length) {
    assert(offset == 4096 && length == 4096);
    memset(fake_flash + offset, 255, length);
}
void flash_range_program(uint32_t offset, const uint8_t *data, size_t length) {
    assert(offset == 4096 && length == 256);
    memcpy(fake_flash + offset, data, length); ++writes;
}
int flash_safe_execute(void (*callback)(void *), void *data, uint32_t timeout) {
    (void)timeout;
    if (fail_write) return -1;
    callback(data); return 0;
}
int main(void) {
    memset(fake_flash, 255, sizeof(fake_flash));
    struct servo_config config[4] = {{16, 500, 2500, 25}, {17, 800, 2200, 10}, {18, 1600, 2000, 1}, {19, 500, 1200, 150}}, loaded[4];
    assert(!servo_config_load(loaded));
    assert(servo_config_save(config));
    assert(servo_config_load(loaded));
    assert(memcmp(config, loaded, sizeof(config)) == 0);
    assert(servo_config_save(config) && writes == 1);
    unsigned pins[4] = {20, 21, 18, 19};
    assert(pin_storage_save(pins));
    assert(servo_config_load(loaded));
    assert(loaded[0].pin == 20 && loaded[1].min_us == 800);
    assert(loaded[0].step_us == 25 && loaded[3].step_us == 150);
    // Firmware replacement writes application flash only, preserving settings.
    memset(fake_flash,0x42,4096);
    assert(servo_config_load(loaded) && loaded[1].min_us==800 && loaded[1].max_us==2200);
    // Migrate a valid old speed without losing any servo limits or pins.
    uint8_t *speed=fake_flash+4096+44;
    speed[0]=2000&255;speed[1]=2000>>8;speed[2]=255-speed[0];speed[3]=255-speed[1];
    assert(servo_config_load(loaded) && loaded[0].step_us==150 && loaded[1].min_us==800);
    assert(servo_config_save(config));
    config[0].step_us = 0; assert(!servo_config_save(config));
    config[0].step_us = 151; assert(!servo_config_save(config));
    config[0].step_us = 25;
    config[0].min_us = 2500;
    assert(!servo_config_save(config));
    config[0].min_us = 500;
    fail_write = true;
    assert(servo_config_save(config)); // Identical saves do not touch flash.
    config[0].min_us = 600;
    assert(!servo_config_save(config));
    config[0].min_us = 500;
    fail_write = false;
    fake_flash[4096 + 12] ^= 1;
    assert(!servo_config_load(loaded));
    // Existing pin-only records retain assignments and get full pulse limits.
    uint8_t *record = fake_flash + 4096;
    memset(record, 255, FLASH_SECTOR_SIZE);
    memcpy(record, "ARP1", 4);
    for (unsigned i = 0; i < 4; ++i) { record[4+i] = pins[i]; record[8+i] = 255-pins[i]; }
    assert(servo_config_load(loaded));
    assert(loaded[0].pin == 20 && loaded[0].min_us == 500 && loaded[0].max_us == 2500);
    assert(servo_config_save(loaded));
    assert(memcmp(record, "ARC3", 4) == 0);
    assert(loaded[0].step_us == 50);
    // Previous limit records retain their travel limits and use the old speed.
    loaded[0].min_us = 800; loaded[0].step_us = 50;
    assert(servo_config_save(loaded));
    memcpy(record, "ARC2", 4);
    assert(servo_config_load(loaded));
    assert(loaded[0].min_us == 800 && loaded[0].step_us == 50);
    assert(servo_config_save(loaded));
    record[44] ^= 1;
    assert(!servo_config_load(loaded));
    puts("storage tests passed");
}
