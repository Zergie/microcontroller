#ifndef PIN_STORAGE_H
#define PIN_STORAGE_H
#include <stdbool.h>
struct servo_config { unsigned pin, min_us, max_us, step_us; };
bool servo_config_valid(const struct servo_config config[4]);
bool servo_config_load(struct servo_config config[4]);
bool servo_config_save(const struct servo_config config[4]);
bool pin_storage_valid(const unsigned pins[4]);
bool pin_storage_load(unsigned pins[4]);
bool pin_storage_save(const unsigned pins[4]);
#endif
