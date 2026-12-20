#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "arm.h"
#include "pin_storage.h"
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "system_control.h"
static uint64_t now;
static unsigned levels[30];
static unsigned resets;
static unsigned stored_pins[4];
static bool stored;
static struct servo_config stored_config[4];
static bool config_stored;
static bool fail_save;
bool servo_config_valid(const struct servo_config config[4]) {
    unsigned pins[4];
    for (unsigned i = 0; i < 4; ++i) {
        pins[i] = config[i].pin;
        if (config[i].min_us < 500 || config[i].max_us > 2500 ||
            config[i].min_us >= config[i].max_us ||
            config[i].step_us < 1 || config[i].step_us > 150) return false;
    }
    return pin_storage_valid(pins);
}
bool servo_config_load(struct servo_config config[4]) {
    if (config_stored) memcpy(config, stored_config, sizeof(stored_config));
    return config_stored;
}
bool servo_config_save(const struct servo_config config[4]) {
    if(fail_save)return false;
    memcpy(stored_config, config, sizeof(stored_config)); config_stored = true;
    for (unsigned i = 0; i < 4; ++i) stored_pins[i] = config[i].pin;
    stored = true; return true;
}
bool pin_storage_valid(const unsigned pins[4]) {
    for (unsigned i = 0; i < 4; ++i) {
        if ((pins[i] < 16 || pins[i] > 21)) return false;
        for (unsigned j = 0; j < i; ++j)
            if (pins[i] % 16 == pins[j] % 16) return false;
    }
    return true;
}
bool pin_storage_load(unsigned pins[4]) {
    if (stored) memcpy(pins, stored_pins, sizeof(stored_pins));
    return stored;
}
bool pin_storage_save(const unsigned pins[4]) {
    memcpy(stored_pins, pins, sizeof(stored_pins)); stored = true; return true;
}
void reset_usb_boot(unsigned gpio_mask, unsigned disable_mask) {
    assert(gpio_mask == 0 && disable_mask == 0);
    ++resets;
}
uint64_t time_us_64(void) { return now; }
void gpio_init(unsigned p) { (void)p; }
void gpio_put(unsigned p, bool v) { (void)p; (void)v; }
void gpio_set_dir(unsigned p, bool v) { (void)p; (void)v; }
void gpio_set_function(unsigned p, unsigned f) { (void)p; (void)f; }
void pwm_init(unsigned s, const pwm_config *c, bool start) {
    (void)s; assert(!start); assert(c->wrap == 19999); assert(c->divider == 125);
}
void pwm_set_enabled(unsigned s, bool v) { (void)s; assert(v); }
void pwm_set_gpio_level(unsigned p, unsigned v) { levels[p] = v; }
int main(void) {
    arm_init();
    assert(arm_command("/api/arm/pins/16/16/18/19") == 400);
    assert(arm_command("/api/arm/pins/22/17/18/19") == 400);
    assert(arm_command("/api/arm/pins/16/17/18") == 400);
    assert(arm_command("/api/arm/pins/16/17/18/19") == 200);
    for (unsigned p = 16; p <= 19; ++p) assert(levels[p] == 0);
    assert(arm_command("/api/arm/enable-pose/1600/1700/1800") == 400);
    assert(arm_command("/api/arm/enable-pose/1600/1700/1800/2501") == 400);
    for (unsigned p = 16; p <= 19; ++p) assert(levels[p] == 0);
    assert(arm_command("/api/arm/enable-pose/1600/1700/1800/1900") == 200);
    char enabled_pose[1024], rejected_pose[1024];
    assert(arm_snapshot(enabled_pose,sizeof(enabled_pose)));
    assert(strstr(enabled_pose,"\"target_us\":1900"));
    assert(arm_command("/api/arm/enable-pose/500/500/500/2501") == 400);
    assert(arm_snapshot(rejected_pose,sizeof(rejected_pose)));
    assert(strcmp(enabled_pose,rejected_pose)==0);
    now+=20000;arm_poll();
    for(unsigned p=16;p<=19;++p)assert(levels[p]==1550);
    assert(arm_command("/api/arm/disable")==200);
    arm_init();
    for(unsigned id=0;id<4;++id){
        char uri[64];snprintf(uri,sizeof(uri),"/api/arm/enable/%u",id);
        assert(arm_command(uri)==200);
        for(unsigned other=0;other<4;++other)assert(levels[16+other]==(other==id?1500u:0u));
        snprintf(uri,sizeof(uri),"/api/arm/move/%u/1600",(id+1)%4);
        assert(arm_command(uri)==409);
        assert(arm_command("/api/arm/pose/1500/1500/1500")==409);
        assert(arm_command("/api/arm/pose/1500/1500/1500/1500")==409);
        snprintf(uri,sizeof(uri),"/api/arm/move/%u/1600",id);
        assert(arm_command(uri)==200);
        now+=20000;arm_poll();assert(levels[16+id]==1550);
        for(unsigned other=0;other<4;++other)if(other!=id)assert(levels[16+other]==0);
        assert(arm_command("/api/arm/disable")==200);
        arm_init();
    }
    assert(arm_command("/api/arm/enable/4")==400);
    assert(arm_command("/api/arm/enable/1x")==400);
    assert(arm_command("/api/arm/enable/1")==200);
    assert(arm_command("/api/arm/move/1/2500")==200);
    now+=20000;arm_poll();assert(levels[17]==1550);
    now+=3000000;arm_poll();
    assert(levels[17]==1600);
    for(unsigned p=16;p<=19;++p)if(p!=17)assert(levels[p]==0);
    char diagnostic[1024];assert(arm_snapshot(diagnostic,sizeof(diagnostic)));
    assert(strstr(diagnostic,"\"enabled\":true"));
    assert(strstr(diagnostic,"\"target_us\":2500"));
    assert(!strstr(diagnostic,"lease_")&&!strstr(diagnostic,"timeout"));
    for(unsigned i=0;i<20;++i){now+=20000;arm_poll();}
    assert(levels[17]==2500);
    now+=3600000000ULL;arm_poll();assert(levels[17]==2500);
    assert(arm_command("/api/arm/keepalive")==404);
    for(unsigned p=16;p<=19;++p)if(p!=17)assert(levels[p]==0);
    arm_init();
    assert(arm_command("/api/arm/move/0/1510") == 409);
    assert(arm_command("/api/arm/enable") == 200);
    assert(levels[16] == 1500);
    assert(arm_command("/api/arm/pose/1550/1450/1600") == 200);
    char pose_snapshot[1024]; assert(arm_snapshot(pose_snapshot,sizeof(pose_snapshot)));
    assert(arm_command("/api/arm/pose/1500/1500/2501") == 400);
    char unchanged[1024]; assert(arm_snapshot(unchanged,sizeof(unchanged)));
    assert(strcmp(pose_snapshot,unchanged)==0);
    assert(arm_command("/api/arm/pose/1500/1500") == 400);
    assert(arm_command("/api/arm/pose/1500/1500/1500x") == 400);
    assert(arm_command("/api/arm/pose/1500/1500/1500/1800") == 200);
    char four_axis[1024]; assert(arm_snapshot(four_axis,sizeof(four_axis)));
    assert(strstr(four_axis,"\"target_us\":1800"));
    const char *bad_poses[] = {"/api/arm/pose/1600/1600/1600/2501",
        "/api/arm/pose/1600/1600/1600/", "/api/arm/pose/1600/1600/1600/1800x",
        "/api/arm/pose/1600/1600/1600/1800/1900"};
    for(unsigned i=0;i<sizeof(bad_poses)/sizeof(bad_poses[0]);++i) {
        assert(arm_command(bad_poses[i])==400);
        assert(arm_snapshot(unchanged,sizeof(unchanged)));
        assert(strcmp(four_axis,unchanged)==0);
    }
    assert(arm_command("/api/arm/stop-position")==200);
    assert(arm_snapshot(unchanged,sizeof(unchanged)));
    assert(strstr(unchanged,"\"target_us\":1800")); // Gripper target survives joystick release.
    assert(arm_command("/api/arm/pose/1600/1700/1800/1900")==200);
    assert(arm_command("/api/arm/stop-gripper")==200);
    assert(arm_snapshot(unchanged,sizeof(unchanged)));
    assert(strstr(unchanged,"\"target_us\":1600"));
    assert(strstr(unchanged,"\"target_us\":1700"));
    assert(strstr(unchanged,"\"target_us\":1800"));
    assert(arm_command("/api/arm/stop-position")==200);
    for(unsigned i=0;i<3;++i){
        char target[30];snprintf(target,sizeof(target),"\"target_us\":%u",levels[16+i]);
        assert(strstr(unchanged,target));
    }
    assert(arm_command("/api/arm/stop") == 200);
    const char *bad[] = {"/api/arm/move/4/1500", "/api/arm/move/-1/1500",
      "/api/arm/move/0/2501", "/api/arm/move/0/499", "/api/arm/move/0/1500x",
      "/api/arm/move/0/", "/api/arm/move/0", "/api/arm/move/999999999999/1500"};
    for (unsigned i = 0; i < sizeof(bad)/sizeof(bad[0]); ++i) assert(arm_command(bad[i]) == 400);
    for (unsigned id = 0; id < 4; ++id) {
        char uri[64];
        snprintf(uri, sizeof(uri), "/api/arm/move/%u/500", id);
        assert(arm_command(uri) == 200);
        snprintf(uri, sizeof(uri), "/api/arm/move/%u/2500", id);
        assert(arm_command(uri) == 200);
    }
    assert(arm_command("/api/arm/stop") == 200);
    assert(arm_command("/api/arm/move/0/1600") == 200);
    now += 20000; arm_poll(); assert(levels[16] == 1550);
    assert(arm_command("/api/arm/stop") == 200);
    now += 20000; arm_poll(); assert(levels[16] == 1550);
    now += 3000000;
    assert(arm_command("/api/arm/keepalive") == 404);
    assert(levels[16] == 1550);
    assert(arm_command("/api/arm/enable") == 200);
    assert(levels[16] == 1550);
    now += 3000000; arm_poll(); assert(levels[16] == 1550);
    assert(arm_command("/api/arm/disable") == 200);
    assert(arm_command("/unknown") == 404);
    char out[1024]; assert(arm_snapshot(out, sizeof(out)));
    assert(strstr(out, "\"enabled\":false"));
    assert(arm_command("/api/arm/pins/20/21/18/19") == 200);
    assert(stored && stored_pins[0] == 20);
    arm_init();
    assert(arm_snapshot(out, sizeof(out)) && strstr(out, "\"gpio\":20"));
    assert(arm_command("/api/arm/enable") == 200);
    assert(arm_command("/api/arm/pins/16/17/18/19") == 409);
    assert(arm_command("/api/arm/disable") == 200);
    assert(arm_command("/api/arm/pins/16/17/18/19") == 200);
    char tiny[2]; assert(!arm_snapshot(tiny, sizeof(tiny)));
    assert(arm_command("/api/arm/limit/0/min") == 200);
    assert(stored_config[0].min_us == 1500);
    assert(arm_command("/api/arm/limit/0/max") == 400);
    assert(arm_command("/api/arm/limit/4/min") == 400);
    assert(arm_command("/api/arm/limit/0/minx") == 400);
    fail_save=true;
    assert(arm_command("/api/arm/limit/1/max") == 503);
    fail_save=false;
    assert(arm_snapshot(out,sizeof(out)) && strstr(out,"\"max_us\":2500"));
    assert(arm_command("/api/arm/limit/1/max") == 200);
    arm_init();
    assert(arm_snapshot(out,sizeof(out)) && strstr(out,"\"min_us\":1500"));
    assert(strstr(out,"\"max_us\":1500"));
    assert(stored_config[2].min_us == 500 && stored_config[2].max_us == 2500);
    assert(stored_config[2].pin == 18 && stored_config[2].step_us == 50);
    fail_save=true;
    assert(arm_command("/api/arm/limit/0/reset") == 503);
    fail_save=false;
    assert(stored_config[0].min_us == 1500);
    assert(arm_command("/api/arm/limit/0/reset") == 200);
    assert(stored_config[0].min_us == 500 && stored_config[0].max_us == 2500);
    assert(stored_config[1].max_us == 1500);
    assert(stored_config[0].pin == 16 && stored_config[0].step_us == 50);
    arm_init();
    assert(arm_snapshot(out,sizeof(out)) && strstr(out,"\"min_us\":500"));
    assert(arm_command("/api/arm/limit/0/resetx") == 400);
    assert(arm_command("/api/arm/config-speed/16/500/2500/25/17/500/2500/10/18/500/2500/5/19/500/2500/5") == 200);
    arm_init();
    assert(arm_snapshot(out, sizeof(out)) && strstr(out, "\"step_us\":25"));
    assert(arm_command("/api/arm/enable") == 200);
    assert(arm_command("/api/arm/move/0/1600") == 200);
    assert(arm_command("/api/arm/move/1/1400") == 200);
    now += 20000; arm_poll();
    assert(levels[16] == 1525 && levels[17] == 1490);
    assert(arm_command("/api/arm/move/0/1530") == 200);
    now += 20000; arm_poll(); assert(levels[16] == 1530);
    assert(arm_command("/api/arm/move/0/1600") == 200);
    assert(arm_command("/api/arm/limit/0/min") == 200);
    assert(stored_config[0].min_us == 1530);
    assert(arm_snapshot(out,sizeof(out)) && strstr(out,"\"target_us\":1530"));
    assert(arm_command("/api/arm/limit/0/reset") == 200);
    assert(levels[16] == 1530);
    assert(arm_snapshot(out,sizeof(out)) && strstr(out,"\"target_us\":1530"));
    assert(arm_command("/api/arm/disable") == 200);
    assert(arm_command("/api/arm/config-speed/16/500/2500/0/17/500/2500/5/18/500/2500/5/19/500/2500/5") == 400);
    assert(arm_command("/api/arm/config-speed/16/500/2500/2001/17/500/2500/5/18/500/2500/5/19/500/2500/5") == 400);
    assert(arm_command("/api/arm/config-speed/16/500/2500/151/17/500/2500/5/18/500/2500/5/19/500/2500/5") == 400);
    assert(arm_command("/api/arm/config-speed/16/500/2500/25") == 400);
    assert(arm_command("/api/arm/config/16/1800/2000/17/500/2500/18/500/2500/19/500/2500") == 200);
    assert(stored_config[0].step_us == 25);
    arm_init();
    assert(arm_snapshot(out, sizeof(out)) && strstr(out, "\"min_us\":1800"));
    assert(strstr(out, "\"current_us\":1800"));
    assert(arm_command("/api/arm/config/16/2000/1800/17/500/2500/18/500/2500/19/500/2500") == 400);
    assert(arm_command("/api/arm/config/16/499/2000/17/500/2500/18/500/2500/19/500/2500") == 400);
    assert(arm_command("/api/arm/config/16/500/2501/17/500/2500/18/500/2500/19/500/2500") == 400);
    assert(arm_command("/api/arm/config/16/500/2500/16/500/2500/18/500/2500/19/500/2500") == 400);
    assert(arm_command("/api/arm/config/16/500/2500") == 400);
    assert(arm_command("/api/arm/enable") == 200);
    assert(arm_command("/api/arm/move/0/1700") == 400);
    assert(arm_command("/api/arm/config/16/500/2500/17/500/2500/18/500/2500/19/500/2500") == 409);
    system_request_bootsel();
    system_control_update(); assert(resets == 0);
    for (unsigned p = 16; p <= 19; ++p) assert(levels[p] == 0);
    now += 1499999; system_control_update(); assert(resets == 0);
    ++now; system_control_update(); assert(resets == 1);
    assert(arm_command("/api/arm/enable") == 409);
    assert(arm_command("/api/arm/move/0/1500") == 409);
    now += 20000; arm_poll();
    for (unsigned p = 16; p <= 19; ++p) assert(levels[p] == 0);
    puts("arm tests passed");
}
