/*
 * Runs the control code from src/ against a model of a 24 V motor.
 *
 * sim <test> [file.csv]
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#include <windows.h>
#else
#include <sys/mman.h>
#endif

#include "bridge.h"
#include "clock.h"
#include "config.h"
#include "f446.h"
#include "hall.h"
#include "motor.h"
#include "sense.h"

#define DT		0.2e-6
#define COUNTS		36	/* timer counts per step */
#define PERIOD		(TIMCLK2 / PWM_HZ)
#define SUPPLY		24.0
#define DIODE		0.8
#define DEG		57.29578

/* L6230 delays in timer counts */
#define ON_DELAY	288
#define OFF_DELAY	144

void adc_isr(void);
void tim1_brk_isr(void);
void tim2_isr(void);

static struct {
	double r, l, ke, j;	/* per phase */
	double drag;
	double skew[3];		/* Hall placement error, electrical degrees */
} motor = { 1.25, 1.25e-3, 0.0265, 2e-5, 0.003, { 0, 0, 0 } };

static double now, amps[3], speed, angle, load, shunt, noise;
static double top, low;		/* highest and lowest RPM since mark() */
static double max_amps, max_ma;	/* real peak and measured average */
static int enabled, jammed, unplugged;
static uint32_t pwm, shadow[4];
static FILE *csv;
static int failed;

static void map_registers(void)
{
	static const struct {
		uintptr_t at;
		size_t size;
	} area[] = { { 0x40000000, 0x30000 }, { 0xe0000000, 0x10000 } };
	int i;

	for (i = 0; i < 2; i++) {
		void *want = (void *)area[i].at;
#ifdef _WIN32
		void *got = VirtualAlloc(want, area[i].size, MEM_RESERVE | MEM_COMMIT, PAGE_READWRITE);
#else
		void *got = mmap(want, area[i].size, PROT_READ | PROT_WRITE,
				 MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
#endif
		if (got != want) {
			fprintf(stderr, "cannot map %p\n", want);
			exit(2);
		}
	}
}

static double wrap(double deg)
{
	deg = fmod(deg, 360);
	return deg < 0 ? deg + 360 : deg;
}

static double electrical(void)
{
	return angle * POLE_PAIRS * DEG;
}

static double trapezoid(double deg)
{
	deg = wrap(deg);
	if (deg < 30)
		return deg / 30;
	if (deg < 150)
		return 1;
	if (deg < 210)
		return (180 - deg) / 30;
	if (deg < 330)
		return -1;
	return (deg - 360) / 30;
}

static int halls(void)
{
	double e = electrical() - 30;

	if (unplugged)
		return 7;
	return (wrap(e + 60 + motor.skew[0]) < 180)
		| (wrap(e - 60 + motor.skew[1]) < 180) << 1
		| (wrap(e - 180 + motor.skew[2]) < 180) << 2;
}

static void set_hall_pins(int h)
{
	GPIOA->IDR = (GPIOA->IDR & ~BIT(15)) | (h & 1) << 15;
	GPIOB->IDR = (h >> 1 & 1) << 3 | (h >> 2 & 1) << 10;
}

/* nothing acts on BSRR here, so pick up the enable pins by hand */
static void latch(void)
{
	uint32_t b = GPIOC->BSRR;

	enabled = (enabled & ~(b >> 26 & 7)) | (b >> 10 & 7);
	GPIOC->BSRR = 0;
}

static void step_motor(void)
{
	double volts[3], emf[3], mid = 0, sum = 0, torque = 0, drag;
	int live[3], n = 0, held = 0, i;
	int moe = !!(TIM1->BDTR & BIT(15));

	for (i = 0; i < 3; i++) {
		int on = enabled >> i & 1;
		int high = moe && shadow[i] > OFF_DELAY && pwm >= ON_DELAY &&
			pwm < shadow[i] + OFF_DELAY;

		emf[i] = motor.ke * speed * trapezoid(electrical() - 120 * i);
		live[i] = 1;
		held += on;
		if (on)
			volts[i] = high ? SUPPLY : 0;
		else if (amps[i] > 1e-4)
			volts[i] = -DIODE;
		else if (amps[i] < -1e-4)
			volts[i] = SUPPLY + DIODE;
		else
			live[i] = volts[i] = amps[i] = 0;
		if (live[i]) {
			mid += volts[i] - emf[i];
			n++;
		}
	}

	if (n < 2) {
		amps[0] = amps[1] = amps[2] = 0;
	} else {
		mid /= n;
		for (i = 0; i < 3; i++) {
			double was = amps[i];

			if (!live[i])
				continue;
			amps[i] += (volts[i] - emf[i] - mid - motor.r * was) / motor.l * DT;
			if (!(enabled >> i & 1) && was * amps[i] < 0)
				amps[i] = 0;
			sum += amps[i];
		}
		for (i = 0; i < 3; i++)
			if (enabled >> i & 1)
				amps[i] -= sum / held;
	}

	shunt = 0;
	for (i = 0; i < 3; i++) {
		torque += motor.ke * trapezoid(electrical() - 120 * i) * amps[i];
		if ((enabled >> i & 1) && volts[i] == 0)
			shunt -= amps[i];
		if (fabs(amps[i]) > max_amps)
			max_amps = fabs(amps[i]);
	}

	drag = motor.drag + load + 4e-6 * fabs(speed);
	if (jammed || (fabs(speed) < 0.5 && fabs(torque) < drag))
		speed = 0;
	else if (speed == 0)
		speed += (torque - copysign(drag, torque)) / motor.j * DT;
	else
		speed += (torque - copysign(drag, speed)) / motor.j * DT;
	angle += speed * DT;
}

static void step_adc(void)
{
	double v = shunt * 0.33 * 3 + noise * (rand() % 201 - 100) / 100.0;
	double raw = v / 3.3 * 4095;

	ADC1->JDR[0] = raw < 0 ? 0 : raw > 4095 ? 4095 : raw;
	ADC1->JDR[1] = 2047;
	adc_isr();
	latch();
}

static void step_us(void)
{
	static uint32_t us, since;
	static int seen = -1, settle;
	int h = halls();

	since++;
	if (h == seen) {
		settle = 0;
	} else if (++settle == 3) {	/* the timer's input filter */
		settle = 0;
		seen = h;
		set_hall_pins(h);
		TIM2->CCR[0] = since;
		TIM2->SR = BIT(1);
		since = 0;
		tim2_isr();
	}
	if (since > TIM2->ARR) {
		since = 0;
		TIM2->SR = BIT(0);
		tim2_isr();
	}
	latch();

	if (++us % 1000 == 0) {
		motor_tick();
		latch();
		if (hall_rpm() > top)
			top = hall_rpm();
		if (hall_rpm() < low)
			low = hall_rpm();
		if (sense_ma() > max_ma)
			max_ma = sense_ma();
		if (csv && us % 20000 == 0)
			fprintf(csv, "%u,%d,%d,%d,%d,%d,%d\n", us / 1000, motor_target(),
				(int)hall_rpm(), motor_duty(), sense_ma(), sense_temp(),
				motor_fault());
	}
}

static void step(void)
{
	static int n;
	uint32_t was = pwm;
	int i;

	pwm += COUNTS;
	if (pwm >= PERIOD) {
		pwm = 0;
		for (i = 0; i < 4; i++)
			shadow[i] = TIM1->CCR[i];
	}
	step_motor();
	if (was < shadow[3] && pwm >= shadow[3])
		step_adc();
	if (++n == 5) {
		n = 0;
		step_us();
	}
	now += DT;
}

static void wait(double s)
{
	double end = now + s;

	while (now < end)
		step();
}

void delay_ms(uint32_t ms)
{
	wait(ms / 1000.0);
}

static void mark(void)
{
	top = max_ma = max_amps = 0;
	low = 1e9;
}

static void check(int ok, const char *what)
{
	printf("  %-4s %s\n", ok ? "ok" : "FAIL", what);
	failed |= !ok;
}

static int start(void)
{
	int ret = motor_start();

	latch();
	return ret;
}

static int close_to(double want, double percent)
{
	return fabs(hall_rpm() - want) <= want * percent / 100;
}

static void go(int rpm, double s)
{
	motor_speed(rpm);
	mark();
	start();
	wait(s);
}

static void test_speed(void)
{
	noise = 0.01;
	go(1000, 3);
	check(close_to(1000, 1), "holds 1000 RPM");
	check(top < 1050, "overshoot under 5 percent");
	check(max_amps < 0.6, "gentle start");
	motor_speed(2000);
	mark();
	wait(3);
	check(close_to(2000, 1) && top < 2100, "steps up to 2000 RPM");
	mark();
	load = 0.012;
	wait(3);
	check(close_to(2000, 1) && low > 1800, "recovers from an added load");
	mark();
	load = 0;
	wait(3);
	check(close_to(2000, 1) && top < 2200, "recovers when the load goes");
}

static void test_range(void)
{
	go(MIN_RPM, 3);
	check(close_to(MIN_RPM, 5), "holds the lowest speed");
	motor_speed(3500);
	wait(6);
	check(close_to(3500, 2), "reaches 3500 RPM");
}

static void test_limit(void)
{
	go(2000, 4);
	motor_limit(300);
	load = 0.05;
	wait(0.1);
	mark();
	wait(0.3);
	check(max_ma < 375, "within 25 percent of the limit under a heavy load");
}

static void test_coast(void)
{
	go(1000, 3);
	motor_stop();
	latch();
	wait(0.05);
	check(hall_rpm() > 0 && start() < 0, "will not restart while turning");
	wait(3);
	check(hall_rpm() == 0, "speed reads zero after stopping");
	check(start() == 0, "restarts from standstill");
	wait(3);
	check(close_to(1000, 2), "back to speed");
}

static void test_reverse(void)
{
	bridge_reverse(1);
	go(1000, 3);
	check(close_to(1000, 1) && speed < 0, "runs backwards");
}

static void test_brake(void)
{
	go(1000, 3);
	load = 0.1;
	wait(1);
	check(motor_fault() == FAULT_STALL && !enabled, "stall when braked to a stop");
}

static void test_locked(void)
{
	jammed = 1;
	go(1000, 0.4);
	check(max_ma < 600, "current limited while stuck");
	wait(0.3);
	check(motor_fault() == FAULT_STALL && !enabled, "stall when it cannot start");
	check(start() < 0, "stays off until cleared");
	motor_clear();
	jammed = 0;
	start();
	wait(3);
	check(close_to(1000, 1), "runs again after clear");
}

static void test_short(void)
{
	double t;

	go(1000, 3);
	motor.r = 0.1;
	motor.l = 2e-5;
	t = now;
	while (!motor_fault() && now < t + 0.1)
		step();
	check(motor_fault() == FAULT_CURRENT && !enabled, "overcurrent on a shorted winding");
	check(now - t < 300e-6, "within 300 us");
}

static void test_trip(void)
{
	go(1000, 3);
	sense_trip(50);
	load = 0.005;
	wait(0.1);
	check(motor_fault() == FAULT_CURRENT && !enabled, "overcurrent at a lowered threshold");
}

static void test_hall(void)
{
	go(1000, 3);
	unplugged = 1;
	wait(0.01);
	check(motor_fault() == FAULT_HALL && !enabled, "Hall cable pulled out");
}

static void test_driver(void)
{
	go(1000, 3);
	GPIOA->IDR &= ~BIT(6);
	tim1_brk_isr();
	latch();
	check(motor_fault() == FAULT_DRIVER && !enabled, "driver fault pin");
	wait(3);
	motor_clear();
	start();
	check(motor_fault() == FAULT_DRIVER && !enabled, "will not start while it is still low");
}

static void test_motors(int n)
{
	static const double scale[4][4] = {
		{ 0.5, 0.5, 1, 1 }, { 2, 2, 1, 1 }, { 1, 1, 1, 4 }, { 1, 1, 0.7, 0.5 },
	};

	motor.r *= scale[n][0];
	motor.l *= scale[n][1];
	motor.ke *= scale[n][2];
	motor.j *= scale[n][3];
	motor.skew[0] = 5;
	motor.skew[2] = -5;
	noise = 0.02;
	printf("  R %.2f, L %.2f mH, Ke %.4f, J %.1e, Halls off by 5 degrees\n",
	       motor.r, motor.l * 1e3, motor.ke, motor.j);
	go(1000, 4);
	check(close_to(1000, 2), "holds 1000 RPM");
	check(top < 1150, "overshoot under 15 percent");
	motor_speed(2500);
	mark();
	wait(4);
	check(close_to(2500, 2) && top < 2750, "steps up to 2500 RPM");
}

int main(int argc, char **argv)
{
	static const struct {
		const char *name;
		void (*run)(void);
	} tests[] = {
		{ "speed", test_speed }, { "range", test_range }, { "limit", test_limit },
		{ "coast", test_coast }, { "reverse", test_reverse }, { "brake", test_brake },
		{ "locked", test_locked }, { "short", test_short }, { "trip", test_trip },
		{ "hall", test_hall }, { "driver", test_driver },
	};
	const char *name = argc > 1 ? argv[1] : "speed";
	unsigned i;

	if (argc > 2) {
		csv = fopen(argv[2], "w");
		if (!csv) {
			perror(argv[2]);
			return 2;
		}
		fprintf(csv, "ms,target,rpm,duty,ma,temp,fault\n");
	}

	map_registers();
	GPIOA->IDR = BIT(6);
	set_hall_pins(halls());
	bridge_init();
	latch();
	hall_init();
	sense_init();

	printf("%s\n", name);
	if (!strncmp(name, "motor", 5) && name[5] >= '1' && name[5] <= '4') {
		test_motors(name[5] - '1');
		return failed;
	}
	for (i = 0; i < sizeof tests / sizeof *tests; i++) {
		if (!strcmp(name, tests[i].name)) {
			tests[i].run();
			return failed;
		}
	}
	fprintf(stderr, "no such test\n");
	return 2;
}
