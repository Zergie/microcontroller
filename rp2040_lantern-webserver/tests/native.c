#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "sdk.h"
#include "lantern.h"
#include "storage.h"
#include "web_http.h"
uint8_t fake_flash[PICO_FLASH_SIZE_BYTES];
unsigned ws2812_program;
static uint64_t now = 1;
static unsigned erases, words;
static bool fail_write;
static void (*prepare)(void);
static uint32_t output[LED_COUNT];
uint64_t time_us_64(void) { return now; }
void system_set_bootsel_prepare(void (*callback)(void)) { prepare = callback; }
unsigned pio_claim_unused_sm(PIO p, bool r) { (void)p; (void)r; return 0; }
unsigned pio_add_program(PIO p, const void *v) { (void)p; (void)v; return 0; }
void pio_gpio_init(PIO p, unsigned pin) { (void)p; assert(pin == 2); }
void pio_sm_set_consecutive_pindirs(PIO p, unsigned s, unsigned pin, unsigned c, bool o) { (void)p;(void)s;(void)pin;(void)c;(void)o; }
pio_sm_config ws2812_program_get_default_config(unsigned o) { (void)o; return 0; }
void sm_config_set_sideset_pins(pio_sm_config *c, unsigned p) { (void)c;(void)p; }
void sm_config_set_out_shift(pio_sm_config *c, bool r, bool a, unsigned b) { (void)c;(void)r;(void)a;assert(b==24); }
void sm_config_set_fifo_join(pio_sm_config *c, unsigned j) { (void)c;(void)j; }
void sm_config_set_clkdiv(pio_sm_config *c, float d) { (void)c;assert(d>0); }
unsigned clock_get_hz(unsigned c) { (void)c;return 125000000; }
void pio_sm_init(PIO p, unsigned s, unsigned o, const pio_sm_config *c) { (void)p;(void)s;(void)o;(void)c; }
void pio_sm_set_enabled(PIO p, unsigned s, bool e) { (void)p;(void)s;(void)e; }
bool pio_sm_is_tx_fifo_empty(PIO p, unsigned s) { (void)p;(void)s;return true; }
void pio_sm_put(PIO p, unsigned s, uint32_t w) { (void)p;(void)s;output[words++%LED_COUNT]=w; }
void flash_range_erase(unsigned o, size_t n) { assert(o==4096 && n==4096);memset(fake_flash+o,255,n);++erases; }
void flash_range_program(unsigned o, const uint8_t *d, size_t n) { assert(o==4096 && n==256);memcpy(fake_flash+o,d,n); }
int flash_safe_execute(void (*w)(void *), void *d, unsigned t) { (void)t;if(fail_write)return -1;w(d);return 0; }
int web_http_text(struct fs_file *f, const char *r) { f->data=r;return 1; }
int web_http_json(struct fs_file *f, size_t n, bool (*write)(char *,size_t)) { static char b[512];assert(n<=sizeof(b));assert(write(b,n));f->data=b;return 1; }
static void animation_test(void) {
    flame_t f; flame_init(&f, 7);
    settings_t s={100,100,true}; rgb_t frame[LED_COUNT];
    bool varies=false, differs=false; unsigned previous=0;
    for(unsigned tick=0;tick<10000;++tick) {
        flame_render(&f,&s,frame);
        for(unsigned i=0;i<LED_COUNT;++i) assert(frame[i].r>=frame[i].g && frame[i].g>=frame[i].b);
        if(tick && previous!=frame[1].r) varies=true;
        if(frame[1].r!=frame[2].r) differs=true;
        previous=frame[1].r;
    }
    assert(varies && differs);
    s.enabled=false;flame_render(&f,&s,frame);
    for(unsigned i=0;i<LED_COUNT;++i) assert(!frame[i].r && !frame[i].g && !frame[i].b);
    s.enabled=true;s.brightness=0;flame_render(&f,&s,frame);
    for(unsigned i=0;i<LED_COUNT;++i) assert(!frame[i].r && !frame[i].g && !frame[i].b);
}
int main(void) {
    animation_test();
    memset(fake_flash,255,sizeof(fake_flash));
    settings_t s;
    assert(!storage_load(&s));
    s=(settings_t){42,83,true};assert(storage_save(&s));assert(erases==1);
    assert(storage_save(&s));assert(erases==1);
    memset(&s,0,sizeof(s));assert(storage_load(&s));assert(s.brightness==42 && s.intensity==83 && s.enabled);
    fake_flash[4100]^=1;assert(!storage_load(&s));
    lantern_init();char b[256];assert(lantern_snapshot(b,sizeof(b)));assert(strstr(b,"\"brightness\":35"));
    const char *response=NULL;
    assert(app_http_command("/api/lantern/brightness/58",&response)==200);
    assert(!strcmp(response,"/api/lantern.json"));
    assert(lantern_command("/api/lantern/intensity/81")==200);
    assert(lantern_command("/api/lantern/brightness/101")==400);
    assert(lantern_command("/api/lantern/brightness/-1")==400);
    assert(lantern_command("/api/lantern/brightness/999999999999999999999")==400);
    assert(lantern_command("/api/lantern/enabled/2")==400);
    assert(lantern_command("/api/lantern/enabled/1x")==400);
    assert(lantern_command("/other")==404);
    assert(lantern_command("/api/lantern/save")==200);
    assert(storage_load(&s) && s.brightness==58 && s.intensity==81);
    assert(lantern_command("/api/lantern/save")==409);
    now+=5000000;fail_write=true;
    assert(lantern_command("/api/lantern/brightness/59")==200);
    assert(lantern_command("/api/lantern/save")==500);fail_write=false;
    struct fs_file file={0};assert(!app_http_open(&file,"/api/lantern/brightness/12"));
    assert(app_http_open(&file,"/_api/500"));assert(strstr(file.data,"500 Internal"));
    assert(app_http_open(&file,"/api/lantern.json"));assert(strstr(file.data,"\"brightness\":59"));
    lantern_poll();assert(words==5);lantern_poll();assert(words==5);
    prepare();assert(lantern_command("/api/lantern/enabled/1")==409);
    now+=25000;lantern_poll();assert(words==10);
    for(unsigned i=0;i<LED_COUNT;++i) assert(output[i]==0);
    puts("Lantern animation, storage, commands, GET safety, timing and reboot cleanup passed.");
}
