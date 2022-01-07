#ifndef UART_H
#define UART_H

#include <stdint.h>

void uart_init(uint32_t baud);
void uart_putc(char c);
void uart_puts(const char *s);
void uart_dec(int32_t n);

/* -1 when nothing has arrived */
int uart_read(void);

#endif
