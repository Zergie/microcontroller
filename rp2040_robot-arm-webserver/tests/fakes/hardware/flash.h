#ifndef FAKE_FLASH_H
#define FAKE_FLASH_H
#include <stdint.h>
#include <stddef.h>
#define FLASH_SECTOR_SIZE 4096
#define FLASH_PAGE_SIZE 256
#ifndef PICO_FLASH_SIZE_BYTES
#define PICO_FLASH_SIZE_BYTES 8192
#endif
#define __not_in_flash_func(name) name
void flash_range_erase(uint32_t offset, size_t length);
void flash_range_program(uint32_t offset, const uint8_t *data, size_t length);
#endif
