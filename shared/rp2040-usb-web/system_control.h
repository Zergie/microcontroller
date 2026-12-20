#ifndef SYSTEM_CONTROL_H
#define SYSTEM_CONTROL_H

void system_request_bootsel(void);
// Optional application cleanup, invoked once when BOOTSEL is requested.
void system_set_bootsel_prepare(void (*prepare)(void));
void system_control_update(void);

#endif
