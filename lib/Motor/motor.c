#include <avr/io.h>
#include <stdint.h>
#include "motor.h"

#define MOTOR_PORT  PORTD
#define MOTOR_DDR   DDRD
#define MOTOR_BIT   PD6

static void pwm_disconnect(void)
{
    TCCR0A &= ~(_BV(COM0A1) | _BV(COM0A0));
}

void motor_init(void)
{
    MOTOR_PORT &= ~_BV(MOTOR_BIT);
    MOTOR_DDR  |= _BV(MOTOR_BIT);

    TCCR0A = _BV(WGM01) | _BV(WGM00);
    TCCR0B = _BV(CS01) | _BV(CS00);

    TCNT0 = 0;
    OCR0A = 0;
}

void motor_stop(void)
{
    pwm_disconnect();
    MOTOR_PORT &= ~_BV(MOTOR_BIT);
}

void motor_set_duty(uint8_t percent)
{
    if (percent == 0) {
        motor_stop();
    } else if (percent >= 100) {
        pwm_disconnect();
        MOTOR_PORT |= _BV(MOTOR_BIT);
    } else {
        OCR0A = (uint8_t)(((uint16_t)percent * 256U) / 100U - 1U);
        TCCR0A &= ~_BV(COM0A0);
        TCCR0A |= _BV(COM0A1);
    }
}
