#include <math.h>

#include "sense.h"
#include "clock.h"
#include "config.h"
#include "gpio.h"
#include "motor.h"

#define JEOC		BIT(2)
#define JEOCIE		BIT(7)
#define SCAN		BIT(8)
#define ADON		BIT(0)
#define JEXT_TIM1_TRGO	(1 << 16)
#define JEXT_RISING	(1 << 20)
#define ADCPRE_DIV4	(1 << 16)

#define CH_CURRENT	11	/* PC1 */
#define CH_TEMP		14	/* PC4 */

/* 0.33 ohm shunt into a gain of 3, with JP1 and JP2 open */
#define MA_PER_COUNT	(3300.0f / 4095 / (0.33f * 3))

#define NTC_R25		10000.0f
#define NTC_BETA	3950.0f
#define NTC_PULLUP	10000.0f

/* running averages, scaled by 16 */
static volatile int current, temp;
static volatile int zero;
static volatile int trip = TRIP_MA / MA_PER_COUNT;

void sense_init(void)
{
	RCC->APB2ENR |= ADC1EN;
	(void)RCC->APB2ENR;

	gpio_mode(GPIOC, 1, GPIO_ANALOG);
	gpio_mode(GPIOC, 4, GPIO_ANALOG);

	ADC_CCR = ADCPRE_DIV4;
	ADC1->CR1 = SCAN | JEOCIE;
	/* 15 cycles for the current, 84 for the thermistor */
	ADC1->SMPR1 = 1 << (CH_CURRENT - 10) * 3 | 4 << (CH_TEMP - 10) * 3;
	ADC1->JSQR = 1 << 20 | CH_CURRENT << 10 | CH_TEMP << 15;
	ADC1->CR2 = ADON;
	delay_ms(1);
	irq_enable(IRQ_ADC);
	ADC1->CR2 = ADON | JEXT_TIM1_TRGO | JEXT_RISING;

	delay_ms(20);
	zero = current;
}

void adc_isr(void)
{
	static int over;
	int raw = ADC1->JDR[0];

	ADC1->SR = ~JEOC;
	current += raw - current / 16;
	temp += (int)ADC1->JDR[1] - temp / 16;

	/* three in a row, so one noisy sample is not enough */
	if (raw - zero / 16 <= trip)
		over = 0;
	else if (++over == 3)
		motor_trip(FAULT_CURRENT);
}

int sense_ma(void)
{
	return (current - zero) / 16.0f * MA_PER_COUNT;
}

int sense_temp(void)
{
	int raw = temp / 16;
	float r;

	if (raw < 40 || raw > 4000)
		return TEMP_BAD;
	r = NTC_PULLUP * raw / (4095 - raw);
	return 1 / (logf(r / NTC_R25) / NTC_BETA + 1 / 298.15f) - 273.15f;
}

void sense_trip(int ma)
{
	trip = ma / MA_PER_COUNT;
}
