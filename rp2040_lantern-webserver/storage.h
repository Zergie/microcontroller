#ifndef LANTERN_STORAGE_H
#define LANTERN_STORAGE_H
#include "flame.h"
bool storage_load(settings_t *settings);
bool storage_save(const settings_t *settings);
#endif
