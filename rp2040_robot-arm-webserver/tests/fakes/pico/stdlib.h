#include <stdint.h>
#include <stdbool.h>
#define GPIO_OUT 1
#define GPIO_FUNC_PWM 4
uint64_t time_us_64(void);
typedef uint64_t absolute_time_t;
static inline absolute_time_t make_timeout_time_ms(unsigned ms) { return time_us_64() + (uint64_t)ms * 1000; }
static inline bool time_reached(absolute_time_t deadline) { return time_us_64() >= deadline; }
void gpio_init(unsigned pin);
void gpio_put(unsigned pin, bool value);
void gpio_set_dir(unsigned pin, bool value);
void gpio_set_function(unsigned pin, unsigned fn);
