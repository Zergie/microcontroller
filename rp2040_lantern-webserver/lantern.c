#include "lantern.h"
#include "storage.h"
#include <stdio.h>
#include <string.h>
#include "hardware/clocks.h"
#include "pico/stdlib.h"
#include "system_control.h"
#include "ws2812.pio.h"
#define PIXEL_PIN 2
static settings_t settings = {35, 65, true};
static settings_t saved;
static bool has_saved, rebooting;
static flame_t flame;
static unsigned sm;
static uint64_t next_frame, last_save;
static void prepare_bootsel(void) { rebooting = true; }
void lantern_init(void) {
    has_saved = storage_load(&settings);
    saved = settings;
    flame_init(&flame, (uint32_t)time_us_64());
    sm = pio_claim_unused_sm(pio0, true);
    unsigned offset = pio_add_program(pio0, &ws2812_program);
    pio_gpio_init(pio0, PIXEL_PIN);
    pio_sm_set_consecutive_pindirs(pio0, sm, PIXEL_PIN, 1, true);
    pio_sm_config c = ws2812_program_get_default_config(offset);
    sm_config_set_sideset_pins(&c, PIXEL_PIN);
    sm_config_set_out_shift(&c, false, true, 24);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
    sm_config_set_clkdiv(&c, (float)clock_get_hz(clk_sys) / 8000000);
    pio_sm_init(pio0, sm, offset, &c);
    pio_sm_set_enabled(pio0, sm, true);
    system_set_bootsel_prepare(prepare_bootsel);
}
void lantern_poll(void) {
    uint64_t now = time_us_64();
    if (now < next_frame || !pio_sm_is_tx_fifo_empty(pio0, sm)) return;
    next_frame = now + 25000; // 40 fps; >300 us reset after the 150 us frame.
    rgb_t frame[LED_COUNT];
    settings_t active = settings;
    if (rebooting) active.enabled = false;
    flame_render(&flame, &active, frame);
    // Five words fit in the joined eight-word FIFO without blocking USB polling.
    for (unsigned i = 0; i < LED_COUNT; ++i)
        pio_sm_put(pio0, sm, ((uint32_t)frame[i].g << 24) |
                   ((uint32_t)frame[i].r << 16) | ((uint32_t)frame[i].b << 8));
}
bool lantern_snapshot(char *b, size_t n) {
    bool dirty = !has_saved || settings.brightness != saved.brightness ||
        settings.intensity != saved.intensity || settings.enabled != saved.enabled;
    int size = snprintf(b, n, "{\"brightness\":%u,\"intensity\":%u,\"enabled\":%s,\"saved\":%s}",
        settings.brightness, settings.intensity, settings.enabled ? "true" : "false", dirty ? "false" : "true");
    return size >= 0 && (size_t)size < n;
}
int lantern_command(const char *uri) {
    if (strncmp(uri, "/api/lantern/", 13)) return 404;
    if (rebooting) return 409;
    const char *command = uri + 13;
    if (!strcmp(command, "save")) {
        uint64_t now = time_us_64();
        if (last_save && now - last_save < 5000000) return 409;
        if (!storage_save(&settings)) return 500;
        saved = settings; has_saved = true; last_save = now;
        return 200;
    }
    const char *value = strrchr(command, '/');
    if (!value || !value[1]) return 400;
    unsigned number = 0;
    for (const char *p = value+1; *p; ++p) {
        if (*p < '0' || *p > '9' || number > 100) return 400;
        number = number * 10 + (unsigned)(*p-'0');
    }
    if (number > 100) return 400;
    if (value-command == 10 && !strncmp(command, "brightness", 10)) settings.brightness = (uint8_t)number;
    else if (value-command == 9 && !strncmp(command, "intensity", 9)) settings.intensity = (uint8_t)number;
    else if (value-command == 7 && !strncmp(command, "enabled", 7) && number <= 1) settings.enabled = number;
    else return 400;
    return 200;
}
