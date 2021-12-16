#ifndef CLOCK_H
#define CLOCK_H

#include <stdint.h>

#define HCLK	180000000u
#define PCLK1	(HCLK / 4)
#define TIMCLK1	(HCLK / 2)
#define TIMCLK2	HCLK

void clock_init(void);

uint32_t millis(void);
void delay_ms(uint32_t ms);

/* resets the chip, which releases the motor, if not fed for about 100 ms */
void watchdog_start(void);
void watchdog_feed(void);

#endif
