#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>

void encoder_init(void);
void encoder_start(void);
void encoder_stop(void);

void encoder_tick_1ms(void);

uint32_t encoder_get_count(void);
uint8_t  encoder_get_period_ms(float *period_ms);

#endif
