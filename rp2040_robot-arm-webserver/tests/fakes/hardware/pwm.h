#include <stdbool.h>
typedef struct { unsigned wrap; float divider; } pwm_config;
static inline pwm_config pwm_get_default_config(void) { return (pwm_config){0}; }
static inline void pwm_config_set_clkdiv(pwm_config *c, float d) { c->divider = d; }
static inline void pwm_config_set_wrap(pwm_config *c, unsigned w) { c->wrap = w; }
static inline unsigned pwm_gpio_to_slice_num(unsigned p) { return p / 2; }
void pwm_init(unsigned slice, const pwm_config *config, bool start);
void pwm_set_enabled(unsigned slice, bool value);
void pwm_set_gpio_level(unsigned pin, unsigned value);
