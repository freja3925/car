#include <avr/io.h>
#include <avr/interrupt.h>
#include <stdint.h>
#include "encoder.h"

#define ENCODER_DDR    DDRB
#define ENCODER_PORT   PORTB
#define ENCODER_PINREG PINB
#define ENCODER_BIT    0

#define ENCODER_COUNT_LEVEL     1U
#define ENCODER_DEBOUNCE_MS     5U
#define ENCODER_SETTLED_PULSES  4U
#define ENCODER_TIMEOUT_MS      2000UL

static volatile uint32_t now_ms = 0;
static volatile uint32_t last_pulse_ms = 0;
static volatile uint32_t latest_period_ms = 0;
static volatile uint32_t pulse_count = 0;
static volatile uint8_t  valid_periods = 0;
static volatile uint8_t  encoder_running = 0;

static uint8_t stable_level = 0;
static uint8_t differing_samples = 0;

static inline uint8_t read_pin(void)
{
    return (ENCODER_PINREG & _BV(ENCODER_BIT)) ? 1U : 0U;
}

static void reset_measurement(void)
{
    last_pulse_ms = 0;
    latest_period_ms = 0;
    pulse_count = 0;
    valid_periods = 0;
    encoder_running = 0;
    differing_samples = 0;
    stable_level = read_pin();
}

void encoder_tick_1ms(void)
{
    now_ms++;

    if (!encoder_running) return;

    uint8_t level = read_pin();

    if (level == stable_level) {
        differing_samples = 0;
        return;
    }
    if (++differing_samples < ENCODER_DEBOUNCE_MS) return;

    differing_samples = 0;
    stable_level = level;
    if (level != ENCODER_COUNT_LEVEL) return;

    uint32_t t = now_ms;
    uint8_t had_previous_pulse = (pulse_count > 0);

    if (valid_periods >= ENCODER_SETTLED_PULSES &&
        (t - last_pulse_ms) * 5UL < latest_period_ms * 3UL) {
        return;
    }

    pulse_count++;
    if (had_previous_pulse) {
        latest_period_ms = t - last_pulse_ms;
        if (valid_periods < 255U) valid_periods++;
    }
    last_pulse_ms = t;
}

void encoder_init(void)
{
    uint8_t old_sreg = SREG;
    cli();

    ENCODER_DDR  &= (uint8_t)~_BV(ENCODER_BIT);
    ENCODER_PORT |= _BV(ENCODER_BIT);
    reset_measurement();

    SREG = old_sreg;
}

void encoder_start(void)
{
    uint8_t old_sreg = SREG;
    cli();

    reset_measurement();
    encoder_running = 1;

    SREG = old_sreg;
}

void encoder_stop(void)
{
    uint8_t old_sreg = SREG;
    cli();
    encoder_running = 0;
    SREG = old_sreg;
}

uint32_t encoder_get_count(void)
{
    uint8_t old_sreg = SREG;
    cli();
    uint32_t count = pulse_count;
    SREG = old_sreg;
    return count;
}

uint8_t encoder_get_period_ms(float *period_ms)
{
    if (period_ms == 0) return 0;

    uint8_t old_sreg = SREG;
    cli();
    uint8_t  running = encoder_running;
    uint8_t  valid   = (valid_periods > 0);
    uint32_t period  = latest_period_ms;
    uint32_t last    = last_pulse_ms;
    uint32_t now     = now_ms;
    SREG = old_sreg;

    if (!running || !valid || (uint32_t)(now - last) > ENCODER_TIMEOUT_MS) {
        *period_ms = 0.0f;
        return 0;
    }

    *period_ms = (float)period;
    return 1;
}
