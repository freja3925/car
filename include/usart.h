#ifndef USART_H
#define USART_H

#include <stdint.h>
#include <avr/pgmspace.h>

void uart_init(void);

void nex_cmd_P(const char *fmt_P, ...);
#define nex_cmd(fmt, ...)  nex_cmd_P(PSTR(fmt), ##__VA_ARGS__)

int nex_event(uint8_t *id, uint8_t *value);

#endif
