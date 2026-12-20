#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H
// GPIO number, minimum/neutral/maximum pulse in microseconds.
// Extended servo pulse range; calibrate mechanical travel before using endpoints.
#define ARM_AXES(X) \
    X("Base",    16, 500, 1500, 2500) \
    X("Shoulder", 17, 500, 1500, 2500) \
    X("Elbow",   18, 500, 1500, 2500) \
    X("Gripper", 19, 500, 1500, 2500)
// Default: 50 microseconds per 20 ms = 2500 microseconds/second.
#define ARM_STEP_US 50
#endif
