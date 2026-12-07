#ifndef CONFIG_H
#define CONFIG_H

#include <math.h>

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#define BAUD 9600UL

#define ENCODER_SLOTS    8U
#define WHEEL_RADIUS_MM  32.0f
#define GEAR_RATIO       4.0f

#define MM_PER_PULSE  (2.0f * (float)M_PI * WHEEL_RADIUS_MM / ((float)ENCODER_SLOTS * GEAR_RATIO))

#endif
