#include "arm.h"
#include "pin_storage.h"
#include "board_config.h"
#include "system_control.h"
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"
#include <stdio.h>
#include <string.h>

static struct axis {
    const char *name;
    unsigned pin, min, neutral, max, current, target, step;
} axes[] = {
#define AXIS(name, pin, low, center, high) {name, pin, low, center, high, center, center, ARM_STEP_US},
    ARM_AXES(AXIS)
#undef AXIS
};
#define COUNT (sizeof(axes) / sizeof(axes[0]))
static bool enabled;
static unsigned enabled_mask;
static const char *off_reason="startup";
static bool rebooting;
static uint64_t tick;
static uint64_t now_ms(void) { return time_us_64() / 1000; }
static void disable(const char *reason) {
    off_reason=reason;
    enabled = false;
    enabled_mask = 0;
    for (unsigned i = 0; i < COUNT; ++i) {
        pwm_set_gpio_level(axes[i].pin, 0);
        axes[i].target = axes[i].current;
    }
}
static void prepare_bootsel(void) {
    rebooting = true;
    disable("bootloader");
}
void arm_init(void) {
    rebooting = false;
    system_set_bootsel_prepare(prepare_bootsel);
    enabled = false;
    enabled_mask = 0;
    unsigned saved[4];
    if (pin_storage_load(saved))
        for (unsigned i = 0; i < COUNT; ++i) axes[i].pin = saved[i];
    struct servo_config config[4];
    if (servo_config_load(config))
        for (unsigned i = 0; i < COUNT; ++i) {
            axes[i].min = config[i].min_us;
            axes[i].max = config[i].max_us;
            axes[i].step = config[i].step_us;
        }
    for (unsigned i = 0; i < COUNT; ++i) {
        struct axis *a = &axes[i];
        a->current = a->target = a->neutral;
        if (a->current < a->min) a->current = a->target = a->min;
        if (a->current > a->max) a->current = a->target = a->max;
        gpio_init(a->pin);
        gpio_put(a->pin, 0);
        gpio_set_dir(a->pin, GPIO_OUT);
        pwm_config cfg = pwm_get_default_config();
        pwm_config_set_clkdiv(&cfg, (float)clock_get_hz(clk_sys) / 1000000.0f);
        pwm_config_set_wrap(&cfg, 19999);
        pwm_init(pwm_gpio_to_slice_num(a->pin), &cfg, false);
        pwm_set_gpio_level(a->pin, 0);
        gpio_set_function(a->pin, GPIO_FUNC_PWM);
        pwm_set_enabled(pwm_gpio_to_slice_num(a->pin), true);
    }
    tick = now_ms();
}
void arm_poll(void) {
    uint64_t now = now_ms();
    if (now - tick < 20) return;
    tick = now;
    if (!enabled) return;
    for (unsigned i = 0; i < COUNT; ++i) {
        struct axis *a = &axes[i];
        if (!(enabled_mask & (1u << i))) continue;
        if (a->current < a->target) {
            unsigned d = a->target - a->current;
            a->current += d < a->step ? d : a->step;
        } else if (a->current > a->target) {
            unsigned d = a->current - a->target;
            a->current -= d < a->step ? d : a->step;
        }
        pwm_set_gpio_level(a->pin, a->current);
    }
}
// Strict decimal path parsing: no signs, whitespace, suffixes or overflow.
static bool number(const char **p, unsigned *n) {
    unsigned value = 0, digits = 0;
    while (**p >= '0' && **p <= '9') {
        if (++digits > 5) return false;
        value = value * 10 + (unsigned)(*(*p)++ - '0');
    }
    *n = value;
    return digits != 0;
}
int arm_command(const char *uri) {
    if (strcmp(uri, "/api/arm/disable") == 0) { disable("command"); return 200; }
    if (rebooting) return 409;
    const char enable_prefix[] = "/api/arm/enable/";
    if (strncmp(uri, enable_prefix, sizeof(enable_prefix)-1) == 0) {
        const char *p = uri + sizeof(enable_prefix)-1;
        unsigned id;
        if (!number(&p, &id) || *p || id >= COUNT) return 400;
        disable("selection");
        enabled_mask = 1u << id;
        enabled = true;
        off_reason="none";
        pwm_set_gpio_level(axes[id].pin, axes[id].current);
        return 200;
    }
    if (strcmp(uri, "/api/arm/enable") == 0) {
        enabled = true;
        off_reason="none";
        enabled_mask = (1u << COUNT)-1;
        for (unsigned i = 0; i < COUNT; ++i)
            pwm_set_gpio_level(axes[i].pin, axes[i].current);
        return 200;
    }
    if (strcmp(uri, "/api/arm/stop") == 0) {
        for (unsigned i = 0; i < COUNT; ++i) axes[i].target = axes[i].current;
        return 200;
    }
    if (strcmp(uri, "/api/arm/stop-position") == 0) {
        for (unsigned i = 0; i < 3; ++i) axes[i].target = axes[i].current;
        return 200;
    }
    if (strcmp(uri, "/api/arm/stop-gripper") == 0) {
        axes[3].target = axes[3].current;
        return 200;
    }
    const char limit_prefix[] = "/api/arm/limit/";
    if (strncmp(uri, limit_prefix, sizeof(limit_prefix)-1) == 0) {
        const char *p = uri + sizeof(limit_prefix)-1;
        unsigned id;
        if (!number(&p, &id) || *p++ != '/' || id >= COUNT) return 400;
        bool minimum = strcmp(p, "min") == 0;
        bool reset = strcmp(p, "reset") == 0;
        if (!minimum && !reset && strcmp(p, "max") != 0) return 400;
        struct servo_config config[4];
        for (unsigned i = 0; i < COUNT; ++i)
            config[i] = (struct servo_config){axes[i].pin, axes[i].min, axes[i].max, axes[i].step};
        if (reset) { config[id].min_us = 500; config[id].max_us = 2500; }
        else if (minimum) config[id].min_us = axes[id].current;
        else config[id].max_us = axes[id].current;
        if (!servo_config_valid(config)) return 400;
        if (!servo_config_save(config)) return 503;
        axes[id].min = config[id].min_us;
        axes[id].max = config[id].max_us;
        // Hold the captured position; discard a previous target beyond the new limit.
        axes[id].target = axes[id].current;
        return 200;
    }
    const char config_prefix[] = "/api/arm/config/";
    const char speed_prefix[] = "/api/arm/config-speed/";
    bool with_speed = strncmp(uri, speed_prefix, sizeof(speed_prefix)-1) == 0;
    if (with_speed || strncmp(uri, config_prefix, sizeof(config_prefix)-1) == 0) {
        if (enabled) return 409;
        struct servo_config config[4];
        const char *p = uri + (with_speed ? sizeof(speed_prefix)-1 : sizeof(config_prefix)-1);
        for (unsigned i = 0; i < 4; ++i) {
            if (!number(&p, &config[i].pin) || *p++ != '/' ||
                !number(&p, &config[i].min_us) || *p++ != '/' ||
                !number(&p, &config[i].max_us)) return 400;
            config[i].step_us = axes[i].step;
            if (with_speed && (*p++ != '/' || !number(&p, &config[i].step_us))) return 400;
            if (i < 3 && *p++ != '/') return 400;
        }
        if (*p || !servo_config_valid(config)) return 400;
        if (!servo_config_save(config)) return 503;
        for (unsigned i = 0; i < 4; ++i) {
            pwm_set_gpio_level(axes[i].pin, 0);
            gpio_init(axes[i].pin);
        }
        arm_init();
        off_reason="configuration";
        return 200;
    }
    const char pin_prefix[] = "/api/arm/pins/";
    if (strncmp(uri, pin_prefix, sizeof(pin_prefix)-1) == 0) {
        if (enabled) return 409;
        unsigned pins[4];
        const char *p = uri + sizeof(pin_prefix)-1;
        for (unsigned i = 0; i < 4; ++i) {
            if (!number(&p, &pins[i])) return 400;
            if (i < 3) { if (*p++ != '/') return 400; }
        }
        if (*p || !pin_storage_valid(pins)) return 400;
        unsigned old[4];
        for (unsigned i = 0; i < 4; ++i) old[i] = axes[i].pin;
        bool changed = false;
        for (unsigned i = 0; i < 4; ++i) changed |= old[i] != pins[i];
        if (!changed) return 200;
        if (!pin_storage_save(pins)) return 503;
        for (unsigned i = 0; i < 4; ++i) {
            pwm_set_gpio_level(old[i], 0);
            gpio_init(old[i]);
        }
        for (unsigned i = 0; i < 4; ++i) axes[i].pin = pins[i];
        arm_init();
        off_reason="configuration";
        return 200;
    }
    const char pose_prefix[] = "/api/arm/pose/";
    const char enable_pose_prefix[] = "/api/arm/enable-pose/";
    bool enable_pose = strncmp(uri, enable_pose_prefix, sizeof(enable_pose_prefix)-1) == 0;
    if (enable_pose || strncmp(uri, pose_prefix, sizeof(pose_prefix)-1) == 0) {
        const char *p = uri + (enable_pose ? sizeof(enable_pose_prefix)-1 : sizeof(pose_prefix)-1);
        unsigned pulses[4];
        for (unsigned i = 0; i < 3; ++i) {
            if (!number(&p, &pulses[i]) || pulses[i] < axes[i].min || pulses[i] > axes[i].max) return 400;
            if (i < 2 && *p++ != '/') return 400;
        }
        unsigned count = 3;
        if (*p == '/') {
            ++p;
            if (!number(&p, &pulses[3]) || pulses[3] < axes[3].min || pulses[3] > axes[3].max) return 400;
            count = 4;
        }
        if (*p) return 400;
        if (enable_pose && count != COUNT) return 400;
        unsigned mask = (1u << count)-1;
        if (!enable_pose && (enabled_mask & mask) != mask) return 409;
        for (unsigned i = 0; i < count; ++i) axes[i].target = pulses[i];
        if (enable_pose) {
            enabled = true;
            enabled_mask = mask;
            off_reason = "none";
            for (unsigned i = 0; i < COUNT; ++i)
                pwm_set_gpio_level(axes[i].pin, axes[i].current);
        }
        return 200;
    }
    const char prefix[] = "/api/arm/move/";
    if (strncmp(uri, prefix, sizeof(prefix) - 1) != 0) return 404;
    const char *p = uri + sizeof(prefix) - 1;
    unsigned id, pulse;
    if (!number(&p, &id) || *p++ != '/' || !number(&p, &pulse) || *p || id >= COUNT)
        return 400;
    if (pulse < axes[id].min || pulse > axes[id].max) return 400;
    if (!(enabled_mask & (1u << id))) return 409;
    axes[id].target = pulse;
    return 200;
}
bool arm_snapshot(char *out, size_t capacity) {
    int n = snprintf(out, capacity, "{\"enabled\":%s,\"off_reason\":\"%s\",\"uptime_ms\":%llu,\"axes\":[",
        enabled ? "true" : "false",off_reason,(unsigned long long)now_ms());
    if (n < 0 || (size_t)n >= capacity) return false;
    size_t used = (size_t)n;
    for (unsigned i = 0; i < COUNT; ++i) {
        struct axis *a = &axes[i];
        n = snprintf(out + used, capacity - used,
            "%s{\"id\":%u,\"name\":\"%s\",\"gpio\":%u,\"min_us\":%u,\"max_us\":%u,\"current_us\":%u,\"target_us\":%u,\"step_us\":%u,\"enabled\":%s}",
            i ? "," : "", i, a->name, a->pin, a->min, a->max, a->current, a->target, a->step, (enabled_mask & (1u<<i))?"true":"false");
        if (n < 0 || (size_t)n >= capacity - used) return false;
        used += (size_t)n;
    }
    return snprintf(out + used, capacity - used, "]}") == 2 && capacity - used > 2;
}
