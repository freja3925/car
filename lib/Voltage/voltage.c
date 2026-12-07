#include <avr/io.h>
#include <stdint.h>
#include "voltage.h"

#define VOLTAGE_ADC_CHANNEL  0
#define VOLTAGE_REF_V        5.0f
#define ADC_STEPS            1024.0f

float voltage(void)
{
    static uint8_t adc_started = 0;

    if (!adc_started) {
        ADMUX  = _BV(REFS0) | VOLTAGE_ADC_CHANNEL;
        ADCSRB = 0;
        ADCSRA = _BV(ADEN) | _BV(ADSC) | _BV(ADATE) | _BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0);
        while (!(ADCSRA & _BV(ADIF)));
        adc_started = 1;
    }

    return ADC * VOLTAGE_REF_V / ADC_STEPS;
}
