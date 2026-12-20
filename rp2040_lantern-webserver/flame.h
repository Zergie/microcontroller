#ifndef LANTERN_FLAME_H
#define LANTERN_FLAME_H
#include <stdbool.h>
#include <stdint.h>
#define LED_COUNT 5
typedef struct { uint8_t r, g, b; } rgb_t;
typedef struct { uint8_t brightness, intensity; bool enabled; } settings_t;
typedef struct { uint32_t random; int heat[LED_COUNT]; int gust; } flame_t;
void flame_init(flame_t *flame, uint32_t seed);
void flame_render(flame_t *flame, const settings_t *settings, rgb_t frame[LED_COUNT]);
#endif
