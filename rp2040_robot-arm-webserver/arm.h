#ifndef ARM_H
#define ARM_H
#include <stdbool.h>
#include <stddef.h>
void arm_init(void);
void arm_poll(void);
int arm_command(const char *uri);
bool arm_snapshot(char *out, size_t capacity);
#endif
