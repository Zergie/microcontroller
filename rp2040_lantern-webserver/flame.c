#include "flame.h"
static unsigned random_byte(flame_t *f) {
    f->random ^= f->random << 13;
    f->random ^= f->random >> 17;
    f->random ^= f->random << 5;
    return f->random & 255;
}
void flame_init(flame_t *f, uint32_t seed) {
    f->random = seed ? seed : 1;
    f->gust = 180;
    for (unsigned i = 0; i < LED_COUNT; ++i) f->heat[i] = 180;
}
void flame_render(flame_t *f, const settings_t *s, rgb_t frame[LED_COUNT]) {
    // Shared slow gust ties the flame together; local heat gives each face life.
    f->gust += ((int)random_byte(f) - f->gust) / 8;
    for (unsigned i = 0; i < LED_COUNT; ++i) {
        int target = (f->gust + (int)random_byte(f)) / 2;
        f->heat[i] += (target - f->heat[i]) / (i == 0 ? 8 : 3);
        int heat = 225 - (225 - f->heat[i]) * s->intensity / 100;
        if (i == 0) heat = 170 + heat / 3; // Steady golden pool below the lantern.
        unsigned scale = s->enabled ? s->brightness : 0;
        frame[i].r = (uint8_t)(heat * scale / 100);
        frame[i].g = (uint8_t)((heat * (55 + heat / 4) / 255) * scale / 100);
        frame[i].b = (uint8_t)((heat * heat / 8192) * scale / 100);
    }
}
