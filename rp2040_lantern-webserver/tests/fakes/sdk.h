#ifndef LANTERN_FAKE_SDK_H
#define LANTERN_FAKE_SDK_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#define FLASH_SECTOR_SIZE 4096
#define FLASH_PAGE_SIZE 256
#define PICO_FLASH_SIZE_BYTES 8192
extern uint8_t fake_flash[PICO_FLASH_SIZE_BYTES];
#define XIP_BASE ((uintptr_t)fake_flash)
#define PICO_OK 0
#define __not_in_flash_func(name) name
typedef int pio_sm_config;
typedef int PIO;
#define pio0 0
#define PIO_FIFO_JOIN_TX 0
#define clk_sys 0
extern unsigned ws2812_program;
uint64_t time_us_64(void);
unsigned pio_claim_unused_sm(PIO pio, bool required);
unsigned pio_add_program(PIO pio, const void *program);
void pio_gpio_init(PIO pio, unsigned pin);
void pio_sm_set_consecutive_pindirs(PIO pio, unsigned sm, unsigned pin, unsigned count, bool out);
pio_sm_config ws2812_program_get_default_config(unsigned offset);
void sm_config_set_sideset_pins(pio_sm_config *c, unsigned pin);
void sm_config_set_out_shift(pio_sm_config *c, bool right, bool autopull, unsigned bits);
void sm_config_set_fifo_join(pio_sm_config *c, unsigned join);
void sm_config_set_clkdiv(pio_sm_config *c, float divisor);
unsigned clock_get_hz(unsigned clock);
void pio_sm_init(PIO pio, unsigned sm, unsigned offset, const pio_sm_config *c);
void pio_sm_set_enabled(PIO pio, unsigned sm, bool enabled);
bool pio_sm_is_tx_fifo_empty(PIO pio, unsigned sm);
void pio_sm_put(PIO pio, unsigned sm, uint32_t word);
void flash_range_erase(unsigned offset, size_t count);
void flash_range_program(unsigned offset, const uint8_t *data, size_t count);
int flash_safe_execute(void (*write)(void *), void *data, unsigned timeout);
#endif
