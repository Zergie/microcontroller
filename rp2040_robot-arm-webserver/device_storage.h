#ifndef DEVICE_STORAGE_H
#define DEVICE_STORAGE_H
#include <stdbool.h>
#include <stddef.h>
int device_storage_command(const char *uri);
bool device_storage_snapshot(char *out, size_t capacity);
#endif
