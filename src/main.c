#include <avr/io.h>
#include <util/delay.h>
#include <stdint.h>
#include "config.h"
#include "usart.h"
#include "timebase.h"
#include "speed.h"
#include "encoder.h"
#include "voltage.h"
#include "motor.h"
#include "control.h"

#define EV_START_BUTTON       0xA1
#define EV_DUTY_SLIDER        0xA2
#define EV_DISTANCE_SLIDER_1  0xA3
#define EV_TIME_SLIDER_1      0xA4
#define EV_DISTANCE_SLIDER_2  0xA5
#define EV_TIME_SLIDER_2      0xA6
#define EV_START_BUTTON_TEST  0xA7

#define PAGE_START  "pageStart"
#define PAGE_SPEED  "pageSpeed"
#define PAGE_TEST   "pageTest"

#define CTRL_PERIOD_MS     100UL    // how often the speed is measured and the display updated
#define SLIDER_MAX         100U
#define DISTANCE_STEP_MM   100.0f   // one step of a distance slider = 0.1 m
#define SPEED_HEADROOM     0.95f    // refuse runs that need more than this part of the top speed, so the car can still catch up if it falls behind
#define TIMEOUT_FACTOR     2.0f     // stop a test that takes longer than
#define TIMEOUT_MARGIN_S   5.0f     // (planned time * factor + margin)

static uint8_t  manual_active = 0;
static uint8_t  manual_duty = 0;

static leg_t    test_leg[2];
static uint8_t  test_active = 0;
static uint8_t  test_shown_leg = 0;
static float    test_total_mm = 0.0f;
static float    test_total_s = 0.0f;
static uint32_t test_start_ms = 0;

static float    period_ms = 0.0f;
static float    rpm = 0.0f;
static float    speed_mm_s = 0.0f;

static uint32_t last_tick_ms = 0;

static uint8_t duty_to_percent(float duty)
{
    return (uint8_t)(duty + 0.5f);
}

static float slider_value(uint8_t raw)
{
    return (raw > SLIDER_MAX) ? (float)SLIDER_MAX : (float)raw;
}

static void show_speed_idle(void)
{
    nex_cmd(PAGE_SPEED ".t0.txt=\"Waiting for encoder...\"");
    nex_cmd(PAGE_SPEED ".t1.txt=\"RPM: --\"");
    nex_cmd(PAGE_SPEED ".t2.txt=\"Speed: --\"");
}

static void measure_speed(void)
{
    if (encoder_get_period_ms(&period_ms) &&
        calculate_speed(ENCODER_SLOTS, WHEEL_RADIUS_MM, period_ms / 1000.0f,
                        GEAR_RATIO, &rpm, &speed_mm_s) == 0) {
        return;
    }
    rpm = 0.0f;
    speed_mm_s = 0.0f;
}

// Manual mode
static void manual_start(void)
{
    manual_active = 1;
    encoder_start();
    motor_set_duty(manual_duty);
    rpm = 0.0f;
    speed_mm_s = 0.0f;
    period_ms = 0.0f;
    last_tick_ms = millis();

    nex_cmd(PAGE_START ".b0.txt=\"Stop\"");
    show_speed_idle();
    nex_cmd(PAGE_SPEED ".t3.txt=\"RUNNING\"");
}

static void manual_stop(void)
{
    manual_active = 0;
    encoder_stop();
    motor_stop();

    nex_cmd(PAGE_START ".b0.txt=\"Start\"");
    nex_cmd(PAGE_SPEED ".t3.txt=\"PAUSED\"");
    show_speed_idle();
}

static void manual_set_duty(uint8_t raw)
{
    manual_duty = (raw > 100U) ? 100U : raw;
    nex_cmd(PAGE_START ".t0.txt=\"Speed: %u%%\"", manual_duty);
    if (manual_active) {
        motor_set_duty(manual_duty);
    }
}

static void manual_tick(void)
{
    nex_cmd(PAGE_SPEED ".t0.txt=\"Period: %.2f ms\"", period_ms);
    nex_cmd(PAGE_SPEED ".t1.txt=\"RPM: %.2f\"", rpm);
    nex_cmd(PAGE_SPEED ".t2.txt=\"Speed: %.2f mm/s\"", speed_mm_s);
}

// Distance mode
static void set_leg_distance(uint8_t leg, uint8_t raw)
{
    test_leg[leg].distance_mm = slider_value(raw) * DISTANCE_STEP_MM;
    nex_cmd(PAGE_TEST ".t%u.txt=\"Distance %u: %.2f m\"",
            2U * leg, leg + 1U, test_leg[leg].distance_mm / 1000.0f);
}

static void set_leg_time(uint8_t leg, uint8_t raw)
{
    test_leg[leg].time_s = slider_value(raw);
    nex_cmd(PAGE_TEST ".t%u.txt=\"Time %u: %.2f s\"",
            2U * leg + 1U, leg + 1U, test_leg[leg].time_s);
}

static void test_halt(void)
{
    test_active = 0;
    motor_stop();
    encoder_stop();
    nex_cmd(PAGE_TEST ".b0.txt=\"Start\"");
}

static void test_start(void)
{
    leg_t first = test_leg[0];
    leg_t second = test_leg[1];
    uint8_t two_legs = (second.distance_mm > 0.0f && second.time_s > 0.0f);

    if (first.distance_mm <= 0.0f || first.time_s <= 0.0f) {
        nex_cmd(PAGE_TEST ".t4.txt=\"Set distance and time 1\"");
        return;
    }
    if (!two_legs && (second.distance_mm > 0.0f || second.time_s > 0.0f)) {
        nex_cmd(PAGE_TEST ".t4.txt=\"Set both distance 2 and time 2\"");
        return;
    }

    float v_limit = SPEED_HEADROOM * ctrl_max_speed();
    if (first.distance_mm / first.time_s > v_limit) {
        nex_cmd(PAGE_TEST ".t4.txt=\"Leg 1 too fast for motor\"");
        return;
    }
    if (two_legs && second.distance_mm / second.time_s > v_limit) {
        nex_cmd(PAGE_TEST ".t4.txt=\"Leg 2 too fast for motor\"");
        return;
    }

    ctrl_start(first, second);
    test_total_mm = ctrl_total_distance();
    test_total_s = ctrl_total_time();
    test_shown_leg = 0;
    speed_mm_s = 0.0f;
    test_active = 1;

    encoder_start();
    test_start_ms = millis();
    last_tick_ms = test_start_ms;
    motor_set_duty(duty_to_percent(ctrl_duty_for_speed(first.distance_mm / first.time_s)));

    nex_cmd(PAGE_TEST ".b0.txt=\"Stop\"");
    if (two_legs) nex_cmd(PAGE_TEST ".t4.txt=\"Running 1/2\"");
    else          nex_cmd(PAGE_TEST ".t4.txt=\"Running\"");
}

static void test_tick(uint32_t now, float dt_s)
{
    float elapsed_s = (float)(now - test_start_ms) / 1000.0f;
    float travelled_mm = encoder_get_count() * MM_PER_PULSE;

    nex_cmd(PAGE_TEST ".t5.txt=\"%.0f/%.0f mm  %.0f mm/s\"",
            travelled_mm, test_total_mm, speed_mm_s);

    if (travelled_mm >= test_total_mm) {
        test_halt();
        nex_cmd(PAGE_TEST ".t4.txt=\"Done in %.1f s\"", elapsed_s);
    } else if (elapsed_s > test_total_s * TIMEOUT_FACTOR + TIMEOUT_MARGIN_S) {
        test_halt();
        nex_cmd(PAGE_TEST ".t4.txt=\"Timeout after %.1f s\"", elapsed_s);
    } else {
        motor_set_duty(duty_to_percent(ctrl_step(travelled_mm, elapsed_s, dt_s)));

        if (ctrl_segment() != test_shown_leg) {
            test_shown_leg = (uint8_t)ctrl_segment();
            nex_cmd(PAGE_TEST ".t4.txt=\"Running 2/2\"");
        }
    }
}

//Display stuff
static void handle_event(uint8_t id, uint8_t value)
{
    switch (id) {
        case EV_START_BUTTON:
            if (manual_active)      manual_stop();
            else if (!test_active)  manual_start();
            break;

        case EV_START_BUTTON_TEST:
            if (test_active) {
                test_halt();
                nex_cmd(PAGE_TEST ".t4.txt=\"Stopped\"");
            } else if (!manual_active) {
                test_start();
            }
            break;

        case EV_DUTY_SLIDER:         manual_set_duty(value);    break;
        case EV_DISTANCE_SLIDER_1:   set_leg_distance(0, value); break;
        case EV_TIME_SLIDER_1:       set_leg_time(0, value);     break;
        case EV_DISTANCE_SLIDER_2:   set_leg_distance(1, value); break;
        case EV_TIME_SLIDER_2:       set_leg_time(1, value);     break;

        default:
            break;
    }
}


int main(void)
{
    uart_init();
    encoder_init();
    motor_init();
    timebase_init();

    show_speed_idle();
    nex_cmd(PAGE_SPEED ".t3.txt=\"PAUSED\"");
    nex_cmd(PAGE_START ".h0.val=%u", manual_duty);
    nex_cmd(PAGE_START ".t0.txt=\"Speed: %u%%\"", manual_duty);

    while (1) {
        uint8_t event_id;
        uint8_t event_value;
        while (nex_event(&event_id, &event_value)) {
            handle_event(event_id, event_value);
        }

        uint32_t now = millis();
        if (now - last_tick_ms >= CTRL_PERIOD_MS) {
            float dt_s = (float)(now - last_tick_ms) / 1000.0f;
            last_tick_ms = now;

            if (manual_active || test_active) measure_speed();
            if (manual_active)                manual_tick();
            if (test_active)                  test_tick(now, dt_s);

            nex_cmd(PAGE_SPEED ".t4.txt=\"Voltage: %.2f V\"", voltage());
        }

        _delay_ms(10);
    }
}
