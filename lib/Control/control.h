#ifndef CONTROL_H
#define CONTROL_H

typedef struct {
    float distance_mm;
    float time_s;
} leg_t;

void  ctrl_start(leg_t first, leg_t second);
float ctrl_step(float travelled_mm, float elapsed_s, float dt_s);

int   ctrl_segment(void);
float ctrl_total_distance(void);
float ctrl_total_time(void);

float ctrl_duty_for_speed(float v_mm_s);
float ctrl_max_speed(void);

#endif
