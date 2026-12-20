#include <string.h>
#include "arm.h"
#include "device_storage.h"
#include "web_http.h"
int app_http_open(struct fs_file *file, const char *uri) {
    if (strcmp(uri, "/api/arm/storage.json") == 0) return web_http_json(file, 24100, device_storage_snapshot);
    if (strcmp(uri, "/api/arm.json") == 0) return web_http_json(file, 1024, arm_snapshot);
    if (strcmp(uri, "/_api/409") == 0) return web_http_text(file,
        "HTTP/1.0 409 Conflict\r\nContent-Type: application/json\r\nCache-Control: no-store\r\n\r\n{\"error\":\"Servos disabled or bootloader reboot pending.\"}");
    return 0;
}
int app_http_command(const char *uri, const char **response_uri) {
    if (strncmp(uri,"/api/arm/storage/",17)==0) {
        int status=device_storage_command(uri);
        if(status==200)*response_uri=strstr(uri,"/save/")?"/api/arm/storage.json":"/api/arm.json";
        return status;
    }
    int status = arm_command(uri);
    if (status == 200) *response_uri = "/api/arm.json";
    return status;
}
