#include <avr/io.h>
#include <avr/interrupt.h>
#include <stdint.h>
#include "config.h"
#include "timebase.h"
#include "encoder.h"

static volatile uint32_t ms_ticks = 0;

ISR(TIMER2_COMPA_vect)
{
    ms_ticks++;
    encoder_tick_1ms();
}

void timebase_init(void)
{
    TCCR2A = _BV(WGM21);
    TCCR2B = _BV(CS22) | _BV(CS20);
    OCR2A  = 124;
    TIMSK2 = _BV(OCIE2A);
}

uint32_t millis(void)
{
    uint8_t sreg = SREG;
    cli();
    uint32_t t = ms_ticks;
    SREG = sreg;
    return t;
}
