#include "control.h"


// Calibration
#define N_POINTS 8
static const float cal_duty[N_POINTS]  = { 35.0f, 40.0f, 50.0f, 60.0f, 70.0f, 80.0f, 90.0f, 100.0f };
static const float cal_speed[N_POINTS] = { 105.0f, 190.0f, 320.0f, 405.0f, 512.0f, 538.0f, 550.0f, 650.0f };

#define MIN_RUN_DUTY   32.0f

// Tuning
#define KP_POS         0.30f     // duty % per mm of position error
#define KI_POS         0.03f     // duty % per (mm * s) of accumulated error
#define I_LIMIT_DUTY   30.0f     // the integral term may not exceed +/- this many duty %

static leg_t leg[2];
static int   leg_count = 1;
static int   current_leg = 0;
static float integral = 0.0f;

static float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

float ctrl_max_speed(void)
{
    return cal_speed[N_POINTS - 1];
}

float ctrl_duty_for_speed(float v)
{
    if (v <= 0.0f) return 0.0f;
    if (v < cal_speed[0]) return cal_duty[0] * v / cal_speed[0];

    for (int i = 1; i < N_POINTS; i++) {
        if (v <= cal_speed[i]) {
            float f = (v - cal_speed[i - 1]) / (cal_speed[i] - cal_speed[i - 1]);
            return cal_duty[i - 1] + f * (cal_duty[i] - cal_duty[i - 1]);
        }
    }
    return 100.0f;
}

void ctrl_start(leg_t first, leg_t second)
{
    leg[0] = first;
    if (leg[0].time_s < 0.1f) leg[0].time_s = 0.1f;

    if (second.distance_mm > 0.0f && second.time_s > 0.0f) {
        leg[1] = second;
        if (leg[1].time_s < 0.1f) leg[1].time_s = 0.1f;
        leg_count = 2;
    } else {
        leg[1].distance_mm = 0.0f;
        leg[1].time_s = 1.0f;
        leg_count = 1;
    }

    current_leg = 0;
    integral = 0.0f;
}

int ctrl_segment(void)
{
    return current_leg;
}

float ctrl_total_distance(void)
{
    return leg[0].distance_mm + (leg_count == 2 ? leg[1].distance_mm : 0.0f);
}

float ctrl_total_time(void)
{
    return leg[0].time_s + (leg_count == 2 ? leg[1].time_s : 0.0f);
}

float ctrl_step(float travelled_mm, float elapsed_s, float dt_s)
{
    float x_ref;
    float v_ff;

    if (leg_count == 1 || elapsed_s < leg[0].time_s) {
        float t = (elapsed_s < leg[0].time_s) ? elapsed_s : leg[0].time_s;
        x_ref = leg[0].distance_mm * t / leg[0].time_s;
        v_ff  = leg[0].distance_mm / leg[0].time_s;
    } else {
        if (current_leg == 0) {
            current_leg = 1;
            integral = 0.0f;
        }
        float t = elapsed_s - leg[0].time_s;
        if (t > leg[1].time_s) t = leg[1].time_s;
        x_ref = leg[0].distance_mm + leg[1].distance_mm * t / leg[1].time_s;
        v_ff  = leg[1].distance_mm / leg[1].time_s;
    }

    float err = x_ref - travelled_mm;

    integral += err * dt_s;
    integral = clampf(integral, -I_LIMIT_DUTY / KI_POS, I_LIMIT_DUTY / KI_POS);

    float duty = ctrl_duty_for_speed(v_ff) + KP_POS * err + KI_POS * integral;

    duty = clampf(duty, 0.0f, 100.0f);
    if (duty < MIN_RUN_DUTY) duty = 0.0f;
    return duty;
}
