#ifndef SPEED_H
#define SPEED_H

int calculate_speed(
    int slots,
    float wheel_radius,
    float time_between_slots,
    float gear_ratio,
    float *rpm,
    float *speed
);

#endif
