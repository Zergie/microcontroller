#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "device_storage.h"
#include "hardware/flash.h"
uint8_t fake_flash[PICO_FLASH_SIZE_BYTES];
static unsigned writes;
static bool fail, torn;
static uint64_t now;
uint64_t time_us_64(void){return now;}
void flash_range_erase(uint32_t offset,size_t length){
    assert(offset>=PICO_FLASH_SIZE_BYTES-28672 && offset+length<=PICO_FLASH_SIZE_BYTES-4096);
    memset(fake_flash+offset,255,length);
}
void flash_range_program(uint32_t offset,const uint8_t *data,size_t length){
    assert(length==12288);memcpy(fake_flash+offset,data,torn?length/2:length);++writes;
}
int flash_safe_execute(void(*callback)(void *),void *data,uint32_t timeout){
    (void)timeout;if(fail)return -1;callback(data);return 0;
}
static void begin(unsigned key,unsigned length,unsigned revision,unsigned token){
    char uri[100];snprintf(uri,sizeof(uri),"/api/arm/storage/begin/%u/%u/%u/%u",key,length,revision,token);
    assert(device_storage_command(uri)==200);
}
static void part(const char *hex,unsigned token){
    char uri[220];snprintf(uri,sizeof(uri),"/api/arm/storage/part/%u/0/%s",token,hex);
    assert(device_storage_command(uri)==200);
}
int main(void){
    memset(fake_flash,255,sizeof(fake_flash));memset(fake_flash+PICO_FLASH_SIZE_BYTES-4096,0x55,4096);
    char snapshot[24100];assert(device_storage_snapshot(snapshot,sizeof(snapshot)));
    assert(strstr(snapshot,"\"revision\":0"));
    assert(device_storage_command("/api/arm/storage/begin/0/11001/0/1")==400);
    begin(0,2,0,1);
    assert(device_storage_command("/api/arm/storage/part/2/0/5b5d")==409);
    assert(device_storage_command("/api/arm/storage/part/1/1/5b5d")==400);
    assert(device_storage_command("/api/arm/storage/part/1/0/zz")==400);
    assert(device_storage_command("/api/arm/storage/save/1")==409);
    part("5b5d",1);assert(device_storage_command("/api/arm/storage/save/1")==200);
    assert(device_storage_snapshot(snapshot,sizeof(snapshot)));assert(strstr(snapshot,"[\"5b5d\",null]"));
    assert(device_storage_command("/api/arm/storage/begin/1/4/0/2")==409);
    begin(1,4,1,2);part("6e756c6c",2);assert(device_storage_command("/api/arm/storage/save/2")==200);
    assert(device_storage_snapshot(snapshot,sizeof(snapshot)));assert(strstr(snapshot,"[\"5b5d\",\"6e756c6c\"]"));
    begin(1,4,2,3);part("6e756c6c",3);assert(device_storage_command("/api/arm/storage/save/3")==200);assert(writes==2);
    // Failed or torn writes leave the other bank and both previous values intact.
    begin(0,2,2,4);part("7b7d",4);fail=true;assert(device_storage_command("/api/arm/storage/save/4")==503);fail=false;
    begin(0,2,2,5);part("7b7d",5);torn=true;assert(device_storage_command("/api/arm/storage/save/5")==503);torn=false;
    assert(device_storage_snapshot(snapshot,sizeof(snapshot)));assert(strstr(snapshot,"\"revision\":2"));assert(strstr(snapshot,"5b5d"));
    begin(0,2,2,6);part("7b7d",6);assert(device_storage_command("/api/arm/storage/save/6")==200);
    memset(fake_flash,0x42,PICO_FLASH_SIZE_BYTES-28672); // Firmware replacement.
    assert(device_storage_snapshot(snapshot,sizeof(snapshot)));assert(strstr(snapshot,"[\"7b7d\",\"6e756c6c\"]"));
    for(unsigned i=PICO_FLASH_SIZE_BYTES-4096;i<PICO_FLASH_SIZE_BYTES;++i)assert(fake_flash[i]==0x55);
    assert(!device_storage_snapshot(snapshot,10));
    puts("device storage persistence and interrupted-write tests passed");
}
