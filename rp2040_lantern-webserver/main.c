#include "lantern.h"
#include "network_runtime.h"
int main(void) {
    lantern_init();
    if (!network_runtime_init("rp2040")) return -1;
    while (true) {
        lantern_poll();
        network_runtime_poll();
    }
}
