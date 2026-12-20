#include "device_storage.h"
#include "hardware/flash.h"
#include "hardware/regs/addressmap.h"
#include "pico/flash.h"
#include "pico/stdlib.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// Two alternating banks precede the existing, independent servo settings sector.
#define BANK_SIZE (3 * FLASH_SECTOR_SIZE)
#define START (PICO_FLASH_SIZE_BYTES - 2 * BANK_SIZE - FLASH_SECTOR_SIZE)
#define POS_MAX 11000u
#define CAL_MAX 1000u
struct record {
    uint32_t magic, revision, length[2], checksum;
    uint8_t data[POS_MAX + CAL_MAX];
};
_Static_assert(sizeof(struct record) <= BANK_SIZE, "Storage bank too small");
static uint8_t staging[POS_MAX];
static uint32_t upload_token, upload_length, upload_received, upload_revision, upload_key;
static bool uploading;
_Alignas(uint32_t) static uint8_t write_buffer[BANK_SIZE];
static unsigned write_offset;
static uint32_t crc(const struct record *r) {
    uint32_t value = 0xffffffffu;
    const uint8_t *bytes = (const uint8_t *)r;
    for (size_t i = 0; i < sizeof(*r); ++i) {
        if (i >= offsetof(struct record, checksum) && i < offsetof(struct record, checksum)+4) continue;
        value ^= bytes[i];
        for (unsigned bit=0;bit<8;++bit) value = (value>>1) ^ (0xedb88320u & (0u-(value&1u)));
    }
    return ~value;
}
static const struct record *bank(unsigned index) {
    return (const struct record *)(XIP_BASE + START + index * BANK_SIZE);
}
static bool valid(const struct record *r) {
    return r->magic == 0x34545341u && r->length[0] <= POS_MAX && r->length[1] <= CAL_MAX && r->checksum == crc(r);
}
static const struct record *latest(void) {
    const struct record *a=bank(0), *b=bank(1);
    bool av=valid(a), bv=valid(b);
    if (!av) return bv ? b : NULL;
    return bv && (int32_t)(b->revision-a->revision)>0 ? b : a;
}
static bool decimal(const char **p, uint32_t *value) {
    if (**p<'0'||**p>'9') return false;
    uint32_t n=0;
    while (**p>='0'&&**p<='9') {
        unsigned digit=(unsigned)(*(*p)++-'0');
        if(n>(UINT32_MAX-digit)/10) return false;
        n=n*10+digit;
    }
    *value=n;return true;
}
static int hex(char ch) {
    if(ch>='0'&&ch<='9')return ch-'0';
    if(ch>='a'&&ch<='f')return ch-'a'+10;
    return -1;
}
static void __not_in_flash_func(write_bank)(void *unused) {
    (void)unused;
    flash_range_erase(write_offset,BANK_SIZE);
    flash_range_program(write_offset,write_buffer,BANK_SIZE);
}
int device_storage_command(const char *uri) {
    const char prefix[]="/api/arm/storage/";
    if(strncmp(uri,prefix,sizeof(prefix)-1))return 404;
    const char *p=uri+sizeof(prefix)-1;
    const struct record *old=latest();
    uint32_t revision=old?old->revision:0, token;
    if(!strncmp(p,"begin/",6)) {
        p+=6;uint32_t key,length,expected;
        if(!decimal(&p,&key)||*p++!='/'||!decimal(&p,&length)||*p++!='/'||
           !decimal(&p,&expected)||*p++!='/'||!decimal(&p,&token)||*p||key>1||
           length>(key?CAL_MAX:POS_MAX))return 400;
        if(expected!=revision)return 409;
        // An active upload cannot be replaced by another browser for 15 seconds.
        // The token and exact offset prevent interleaving chunks.
        static uint64_t started;
        if(uploading && time_us_64()-started<15000000u)return 409;
        started=time_us_64();
        upload_token=token;upload_key=key;upload_length=length;
        upload_revision=revision;upload_received=0;uploading=true;return 200;
    }
    bool part=!strncmp(p,"part/",5), save=!strncmp(p,"save/",5);
    if(!part&&!save)return 404;
    p+=5;
    if(!decimal(&p,&token))return 400;
    if(!uploading||token!=upload_token)return 409;
    if(part) {
        uint32_t offset;
        if(*p++!='/'||!decimal(&p,&offset)||*p++!='/')return 400;
        size_t length=strlen(p);
        if(length==0||length>160||length%2||offset!=upload_received||length/2>upload_length-upload_received)return 400;
        for(size_t i=0;i<length;++i)if(hex(p[i])<0)return 400;
        for(size_t i=0;i<length;i+=2)staging[upload_received++]=(uint8_t)((hex(p[i])<<4)|hex(p[i+1]));
        return 200;
    }
    if(*p)return 400;
    if(revision!=upload_revision||upload_received!=upload_length)return 409;
    if(old && old->length[upload_key]==upload_length &&
       !memcmp(old->data+(upload_key?POS_MAX:0),staging,upload_length)) { uploading=false;return 200; }
    memset(write_buffer,255,sizeof(write_buffer));
    struct record *next=(struct record *)write_buffer;
    if(old)memcpy(next,old,sizeof(*next));
    else {memset(next,0,sizeof(*next));next->magic=0x34545341u;}
    next->revision=revision+1;
    next->length[upload_key]=upload_length;
    memcpy(next->data+(upload_key?POS_MAX:0),staging,upload_length);
    next->checksum=crc(next);
    write_offset=START+(old==bank(0)?BANK_SIZE:0);
    uploading=false;
    if(flash_safe_execute(write_bank,NULL,100)!=PICO_OK)return 503;
    return valid((const struct record *)(XIP_BASE+write_offset))?200:503;
}
bool device_storage_snapshot(char *out,size_t capacity) {
    const struct record *r=latest();
    int n=snprintf(out,capacity,"{\"revision\":%lu,\"values\":[",(unsigned long)(r?r->revision:0));
    if(n<0||(size_t)n>=capacity)return false;
    size_t used=(size_t)n;
    const char digits[]="0123456789abcdef";
    for(unsigned key=0;key<2;++key) {
        unsigned length=r?r->length[key]:0;
        if(used+2*length+8>=capacity)return false;
        if(key)out[used++]=',';
        if(!length){memcpy(out+used,"null",4);used+=4;continue;}
        out[used++]='"';
        for(unsigned i=0;i<length;++i){unsigned byte=r->data[(key?POS_MAX:0)+i];out[used++]=digits[byte>>4];out[used++]=digits[byte&15];}
        out[used++]='"';
    }
    memcpy(out+used,"]}",3);return true;
}
