#include <string.h>
#include "lantern.h"
#include "web_http.h"
int app_http_open(struct fs_file *file, const char *uri) {
    if (!strcmp(uri, "/api/lantern.json")) return web_http_json(file, 256, lantern_snapshot);
    if (!strcmp(uri, "/_api/500")) return web_http_text(file,
        "HTTP/1.0 500 Internal Server Error\r\nContent-Type: application/json\r\nCache-Control: no-store\r\n\r\n{\"error\":\"Could not save settings to flash.\"}");
    if (!strcmp(uri, "/_api/409")) return web_http_text(file,
        "HTTP/1.0 409 Conflict\r\nContent-Type: application/json\r\nCache-Control: no-store\r\n\r\n{\"error\":\"Wait five seconds between saves; commands are disabled during reboot.\"}");
    return 0;
}
int app_http_command(const char *uri, const char **response_uri) {
    int status = lantern_command(uri);
    if (status == 200) *response_uri = "/api/lantern.json";
    return status;
}
