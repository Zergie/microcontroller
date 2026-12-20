#include "arm.h"
#include "network_runtime.h"
int main(void) {
    arm_init();
    if (!network_runtime_init("rp2040")) return -1;
    while (true) {
        arm_poll();
        network_runtime_poll();
    }
}
