#include "bridge.h"
#include "f446.h"

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;

int main(void);

void systick_isr(void);
void adc_isr(void);
void tim1_brk_isr(void);
void tim2_isr(void);
void usart2_isr(void);

void reset(void)
{
	uint32_t *src = &_sidata;
	uint32_t *dst = &_sdata;

	/* FPU on */
	SCB_CPACR |= 15 << 20;
	__asm__ volatile ("dsb\n\tisb");

	while (dst < &_edata)
		*dst++ = *src++;
	for (dst = &_sbss; dst < &_ebss; dst++)
		*dst = 0;

	main();
	for (;;)
		;
}

/* never leave a phase driven after a crash */
static void hang(void)
{
	bridge_off();
	for (;;)
		;
}

struct vectors {
	uint32_t *stack;
	void (*core[15])(void);
	void (*irq[IRQ_COUNT])(void);
};

__attribute__((section(".vectors"), used))
const struct vectors vectors = {
	.stack = &_estack,
	.core = {
		reset,
		hang,		/* nmi */
		hang,		/* hard fault */
		hang,		/* mem manage */
		hang,		/* bus fault */
		hang,		/* usage fault */
		0, 0, 0, 0,
		hang,		/* svc */
		hang,		/* debug monitor */
		0,
		hang,		/* pendsv */
		systick_isr,
	},
	.irq = {
		[0 ... 17] = hang,
		[IRQ_ADC] = adc_isr,
		[19 ... 23] = hang,
		[IRQ_TIM1_BRK] = tim1_brk_isr,
		[25 ... 27] = hang,
		[IRQ_TIM2] = tim2_isr,
		[29 ... 37] = hang,
		[IRQ_USART2] = usart2_isr,
		[39 ... IRQ_COUNT - 1] = hang,
	},
};
