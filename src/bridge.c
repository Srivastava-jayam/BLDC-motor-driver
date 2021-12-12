#include "bridge.h"
#include "clock.h"
#include "config.h"
#include "gpio.h"
#include "motor.h"

#define PERIOD		(TIMCLK2 / PWM_HZ)

/* the L6230 turns on 1.6 us late and off 0.8 us late, so its pulse sits 1.2 us behind */
#define LAG		(TIMCLK2 / 1000000 * 12 / 10)

#define CEN		BIT(0)
#define ARPE		BIT(7)
#define UG		BIT(0)
#define BIE		BIT(7)
#define BIF		BIT(7)
#define MMS_OC4REF	(7 << 4)
#define OC_PE		(1 << 3)
#define OC_PWM1		(6 << 4 | OC_PE)
#define OC_PWM2		(7 << 4 | OC_PE)
#define CC123E		0x111
#define OSSI		BIT(10)
#define BKE		BIT(12)
#define MOE		BIT(15)

/* EN1 to EN3 are PC10 to PC12 */
#define EN(ph)		BIT(10 + (ph))
#define EN_ALL		(EN(0) | EN(1) | EN(2))

#define DIAG		6	/* PA6 */

static const struct {
	uint8_t high, low;
} steps[6] = {
	{ 0, 1 }, { 0, 2 }, { 1, 2 }, { 1, 0 }, { 2, 0 }, { 2, 1 },
};

/* the Halls go 1 3 2 6 4 5 as the shaft turns, 0 and 7 never happen */
static const int8_t step_of[8] = { -1, 0, 2, 1, 4, 5, 3, -1 };

static const uint8_t maps[6][3] = {
	{ 0, 1, 2 }, { 1, 2, 0 }, { 2, 0, 1 },
	{ 0, 2, 1 }, { 2, 1, 0 }, { 1, 0, 2 },
};

static const uint8_t *map = maps[0];
static int reverse;
static int high;
static volatile uint32_t width;

void bridge_init(void)
{
	int i;

	RCC->APB2ENR |= TIM1EN;
	(void)RCC->APB2ENR;

	for (i = 0; i < 3; i++) {
		gpio_mode(GPIOC, 10 + i, GPIO_OUT);
		gpio_clear(GPIOC, 10 + i);
	}

	TIM1->CR1 = ARPE;
	TIM1->PSC = 0;
	TIM1->ARR = PERIOD - 1;
	TIM1->CCMR[0] = OC_PWM1 | OC_PWM1 << 8;
	/* channel 4 has no pin, it starts the ADC halfway through the pulse */
	TIM1->CCMR[1] = OC_PWM1 | OC_PWM2 << 8;
	TIM1->CCR[3] = LAG;
	TIM1->CR2 = MMS_OC4REF;
	TIM1->CCER = CC123E;
	TIM1->BDTR = OSSI | BKE;
	TIM1->EGR = UG;

	for (i = 8; i <= 10; i++) {
		gpio_speed(GPIOA, i, 1);
		gpio_af(GPIOA, i, 1);
	}
	gpio_pull(GPIOA, DIAG, PULL_UP);
	gpio_af(GPIOA, DIAG, 1);

	irq_enable(IRQ_TIM1_BRK);
	TIM1->CR1 |= CEN;
}

int bridge_on(void)
{
	if (!gpio_read(GPIOA, DIAG))
		return -1;
	TIM1->SR = ~BIF;
	TIM1->DIER = BIE;
	TIM1->BDTR |= MOE;
	return 0;
}

void bridge_off(void)
{
	GPIOC->BSRR = EN_ALL << 16;
	TIM1->BDTR &= ~MOE;
	width = 0;
	TIM1->CCR[0] = TIM1->CCR[1] = TIM1->CCR[2] = 0;
	TIM1->CCR[3] = LAG;
}

/* the L6230 pulls DIAG low when it is too hot or sees too much current */
void tim1_brk_isr(void)
{
	TIM1->DIER = 0;
	TIM1->SR = ~BIF;
	motor_trip(FAULT_DRIVER);
}

void bridge_duty(float permille)
{
	width = permille * (PERIOD / 1000.0f);
	TIM1->CCR[high] = width;
	TIM1->CCR[3] = width / 2 + LAG;
}

int bridge_step(int hall)
{
	int s = step_of[hall];
	int low, off;

	if (s < 0)
		return -1;

	high = map[reverse ? steps[s].low : steps[s].high];
	low = map[reverse ? steps[s].high : steps[s].low];
	off = 3 - high - low;

	TIM1->CCR[low] = 0;
	TIM1->CCR[off] = 0;
	TIM1->CCR[high] = width;
	GPIOC->BSRR = EN(high) | EN(low) | EN(off) << 16;
	return 0;
}

void bridge_map(int n)
{
	map = maps[n];
}

void bridge_reverse(int on)
{
	reverse = on;
}
