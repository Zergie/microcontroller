#include <stdint.h>
extern uint8_t fake_flash[];
#define XIP_BASE ((uintptr_t)fake_flash)
