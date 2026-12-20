#ifndef LANTERN_H
#define LANTERN_H
#include <stddef.h>
#include "flame.h"
void lantern_init(void);
void lantern_poll(void);
bool lantern_snapshot(char *buffer, size_t capacity);
int lantern_command(const char *uri);
#endif
