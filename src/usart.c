#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/pgmspace.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdint.h>
#include "config.h"
#include <util/setbaud.h>
#include <util/delay.h>
#include "usart.h"

#define NEX_CMD_MAX   80
#define RX_SIZE       64

static volatile uint8_t rx_buf[RX_SIZE];
static volatile uint8_t rx_head = 0;
static volatile uint8_t rx_tail = 0;

ISR(USART_RX_vect)
{
    uint8_t byte = UDR0;
    uint8_t next = (uint8_t)((rx_head + 1U) % RX_SIZE);

    if (next != rx_tail) {
        rx_buf[rx_head] = byte;
        rx_head = next;
    }
}

int nex_event(uint8_t *id, uint8_t *value)
{
    static uint8_t frame[4];
    static uint8_t frame_len = 0;
    static uint8_t ff_count = 0;

    if (id == NULL || value == NULL) return 0;

    while (rx_tail != rx_head) {
        uint8_t byte = rx_buf[rx_tail];
        rx_tail = (uint8_t)((rx_tail + 1U) % RX_SIZE);

        if (byte == 0xFF) {
            if (++ff_count == 3U) {
                uint8_t length = frame_len;
                ff_count = 0;
                frame_len = 0;

                if (length >= 1U) {
                    *id = frame[0];
                    *value = (length >= 2U) ? frame[1] : 0U;
                    return 1;
                }
            }
        } else {
            ff_count = 0;
            if (frame_len < sizeof(frame)) {
                frame[frame_len++] = byte;
            } else {
                frame_len = 0;
            }
        }
    }

    return 0;
}

static void send_byte(uint8_t byte)
{
    loop_until_bit_is_set(UCSR0A, UDRE0);
    UDR0 = byte;
}

static void send_end(void)
{
    send_byte(0xFF);
    send_byte(0xFF);
    send_byte(0xFF);
}

static void send_text(const char *s)
{
    while (*s) send_byte((uint8_t)*s++);
}

void nex_cmd_P(const char *fmt_P, ...)
{
    char buf[NEX_CMD_MAX];
    va_list args;

    va_start(args, fmt_P);
    vsnprintf_P(buf, sizeof(buf), fmt_P, args);
    va_end(args);

    send_text(buf);
    send_end();
}

void uart_init(void)
{
    UBRR0H = UBRRH_VALUE;
    UBRR0L = UBRRL_VALUE;

#if USE_2X
    UCSR0A |= _BV(U2X0);
#else
    UCSR0A &= ~_BV(U2X0);
#endif

    UCSR0C = _BV(UCSZ01) | _BV(UCSZ00);
    UCSR0B = _BV(RXEN0) | _BV(TXEN0) | _BV(RXCIE0);
    sei();

    _delay_ms(500);
    send_end();
    _delay_ms(100);
}
