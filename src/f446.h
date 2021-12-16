#ifndef F446_H
#define F446_H

#include <stdint.h>

/* addresses and offsets from RM0390, core registers from PM0214 */

typedef volatile uint32_t reg;

struct gpio {
	reg MODER, OTYPER, OSPEEDR, PUPDR, IDR, ODR, BSRR, LCKR, AFR[2];
};

struct rcc {
	reg CR, PLLCFGR, CFGR, CIR;
	reg AHB1RSTR, AHB2RSTR, AHB3RSTR, res0;
	reg APB1RSTR, APB2RSTR, res1[2];
	reg AHB1ENR, AHB2ENR, AHB3ENR, res2;
	reg APB1ENR, APB2ENR;
};

struct pwr {
	reg CR, CSR;
};

struct flash {
	reg ACR, KEYR, OPTKEYR, SR, CR, OPTCR;
};

struct tim {
	reg CR1, CR2, SMCR, DIER, SR, EGR, CCMR[2], CCER;
	reg CNT, PSC, ARR, RCR, CCR[4], BDTR;
};

struct usart {
	reg SR, DR, BRR, CR1, CR2, CR3, GTPR;
};

struct adc {
	reg SR, CR1, CR2, SMPR1, SMPR2, JOFR[4], HTR, LTR;
	reg SQR[3], JSQR, JDR[4], DR;
};

struct iwdg {
	reg KR, PR, RLR, SR;
};

struct systick {
	reg CTRL, LOAD, VAL, CALIB;
};

#define TIM2	((struct tim *)0x40000000)
#define IWDG	((struct iwdg *)0x40003000)
#define USART2	((struct usart *)0x40004400)
#define PWR	((struct pwr *)0x40007000)
#define TIM1	((struct tim *)0x40010000)
#define ADC1	((struct adc *)0x40012000)
#define ADC_CCR	(*(reg *)0x40012304)
#define GPIOA	((struct gpio *)0x40020000)
#define GPIOB	((struct gpio *)0x40020400)
#define GPIOC	((struct gpio *)0x40020800)
#define RCC	((struct rcc *)0x40023800)
#define FLASH	((struct flash *)0x40023c00)

#define SYSTICK		((struct systick *)0xe000e010)
#define NVIC_ISER	((reg *)0xe000e100)
#define SCB_CPACR	(*(reg *)0xe000ed88)
#define DBG_APB1_FZ	(*(reg *)0xe0042008)

#define BIT(n)	(1u << (n))

/* RCC enable bits */
#define TIM2EN		BIT(0)
#define USART2EN	BIT(17)
#define PWREN		BIT(28)
#define TIM1EN		BIT(0)
#define ADC1EN		BIT(8)

enum {
	IRQ_ADC = 18,
	IRQ_TIM1_BRK = 24,
	IRQ_TIM2 = 28,
	IRQ_USART2 = 38,
	IRQ_COUNT = 97
};

static inline void irq_enable(int n)
{
	NVIC_ISER[n / 32] = BIT(n % 32);
}

static inline void irq_off(void)
{
#ifdef __arm__
	__asm__ volatile ("cpsid i" ::: "memory");
#endif
}

static inline void irq_on(void)
{
#ifdef __arm__
	__asm__ volatile ("cpsie i" ::: "memory");
#endif
}

#endif
