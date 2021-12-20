#include "hall.h"
#include "clock.h"
#include "config.h"
#include "gpio.h"
#include "motor.h"

#define CEN		BIT(0)
#define URS		BIT(2)
#define TI1S		BIT(7)
#define UG		BIT(0)
#define UIF		BIT(0)
#define CC1IF		BIT(1)
#define SMS_RESET	4
#define TS_TI1F_ED	(4 << 4)
#define CC1S_TRC	3
#define IC1F_MAX	(15 << 4)
#define CC1E		BIT(0)

static uint32_t gap[6];
static int next;
static int skip = 1;
static volatile int count;
static volatile float rpm;

void hall_init(void)
{
	RCC->APB1ENR |= TIM2EN;
	(void)RCC->APB1ENR;

	gpio_pull(GPIOA, 15, PULL_UP);
	gpio_pull(GPIOB, 3, PULL_UP);
	gpio_pull(GPIOB, 10, PULL_UP);
	gpio_af(GPIOA, 15, 1);
	gpio_af(GPIOB, 3, 1);
	gpio_af(GPIOB, 10, 1);

	/* any Hall edge captures the count and restarts it */
	TIM2->CR1 = URS;
	TIM2->CR2 = TI1S;
	TIM2->PSC = TIMCLK1 / 1000000 - 1;
	TIM2->ARR = STOP_US - 1;
	TIM2->CCMR[0] = CC1S_TRC | IC1F_MAX;
	TIM2->SMCR = TS_TI1F_ED | SMS_RESET;
	TIM2->CCER = CC1E;
	TIM2->EGR = UG;
	TIM2->SR = 0;
	TIM2->DIER = UIF | CC1IF;
	irq_enable(IRQ_TIM2);
	TIM2->CR1 |= CEN;
}

static int pins(void)
{
	return gpio_read(GPIOA, 15) | gpio_read(GPIOB, 3) << 1 | gpio_read(GPIOB, 10) << 2;
}

int hall_read(void)
{
	int h;

	do {
		h = pins();
	} while (h != pins());
	return h;
}

static void measure(uint32_t us)
{
	uint32_t sum = 0;
	int i;

	gap[next] = us;
	next = (next + 1) % 6;
	if (count < 6)
		count++;

	/* the sensors are never spaced evenly, a full set of six hides that */
	for (i = 1; i <= count; i++)
		sum += gap[(next + 6 - i) % 6];
	rpm = sum ? 60e6f * count / (6.0f * POLE_PAIRS * sum) : 0;
}

void tim2_isr(void)
{
	uint32_t sr = TIM2->SR;

	TIM2->SR = ~sr;
	if (sr & CC1IF)
		motor_hall(hall_read());

	if (sr & UIF) {
		count = 0;
		rpm = 0;
		skip = !(sr & CC1IF);
	} else if (sr & CC1IF) {
		if (!skip)
			measure(TIM2->CCR[0]);
		skip = 0;
	}
}

float hall_rpm(void)
{
	return rpm;
}

int hall_ready(void)
{
	return count == 6;
}
