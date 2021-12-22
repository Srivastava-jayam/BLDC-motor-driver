#include <stdlib.h>
#include <string.h>

#include "bridge.h"
#include "clock.h"
#include "config.h"
#include "gpio.h"
#include "hall.h"
#include "motor.h"
#include "sense.h"
#include "uart.h"

#define LED	2	/* PB2, the red one on the driver board */
#define BUTTON	13	/* PC13 */

static const char *const names[] = {
	"none", "overcurrent", "overheat", "stall", "driver", "hall",
};

static int gains[3] = { KP * 1000 + 0.5f, KI * 1000 + 0.5f, KD * 1000 + 0.5f };
static int hot = HOT_C;
static int watch;

static int set(int *var, int n, int lo, int hi)
{
	if (n < lo || n > hi)
		return -1;
	*var = n;
	return 0;
}

static int gain(int which, int n)
{
	if (set(&gains[which], n, 0, 100000) < 0)
		return -1;
	motor_gains(gains[0] / 1000.0f, gains[1] / 1000.0f, gains[2] / 1000.0f);
	return 0;
}

static int command(char *s)
{
	char *arg = strchr(s, ' ');
	int n = -1;

	if (arg) {
		*arg++ = 0;
		n = atoi(arg);
	}

	if (!strcmp(s, "run"))
		return motor_start();
	if (!strcmp(s, "stop")) {
		motor_stop();
		return 0;
	}
	if (!strcmp(s, "clear")) {
		motor_clear();
		return 0;
	}
	if (!strcmp(s, "hall")) {
		watch = !watch;
		return 0;
	}
	if (!strcmp(s, "kp"))
		return gain(0, n);
	if (!strcmp(s, "ki"))
		return gain(1, n);
	if (!strcmp(s, "kd"))
		return gain(2, n);
	if (!strcmp(s, "hot"))
		return set(&hot, n, 20, 100);

	if (!strcmp(s, "speed") && n >= MIN_RPM && n <= MAX_RPM)
		motor_speed(n);
	else if (!strcmp(s, "limit") && n >= 50 && n <= TRIP_MA)
		motor_limit(n);
	else if (!strcmp(s, "trip") && n >= 50 && n <= TRIP_MA)
		sense_trip(n);
	else if (!strcmp(s, "map") && n >= 0 && n <= 5 && !motor_running())
		bridge_map(n);
	else if (!strcmp(s, "dir") && n >= 0 && n <= 1 && !motor_running())
		bridge_reverse(n);
	else
		return -1;
	return 0;
}

static void read_command(void)
{
	static char line[32];
	static unsigned len;
	int c;

	while ((c = uart_read()) >= 0) {
		if (c != '\r' && c != '\n') {
			if (len < sizeof line - 1)
				line[len++] = c;
			continue;
		}
		line[len] = 0;
		if (len)
			uart_puts(command(line) < 0 ? "no\n" : "ok\n");
		len = 0;
	}
}

/* ms,target,rpm,duty,mA,temp,fault */
static void report(uint32_t now)
{
	int v[] = {
		now, motor_target(), hall_rpm(), motor_duty(),
		sense_ma(), sense_temp(), motor_fault(),
	};
	unsigned i;

	for (i = 0; i < sizeof v / sizeof *v; i++) {
		if (i)
			uart_putc(',');
		uart_dec(v[i]);
	}
	uart_puts("\n");
}

int main(void)
{
	uint32_t now, sent = 0;
	int fault = FAULT_NONE;
	int h, hall = -1;
	int busy, was_busy = 0;

	bridge_init();
	clock_init();
	uart_init(115200);
	gpio_mode(GPIOB, LED, GPIO_OUT);
	gpio_mode(GPIOC, BUTTON, GPIO_IN);
	hall_init();
	sense_init();
	watchdog_start();
	uart_puts("ready\n");

	for (;;) {
		watchdog_feed();
		now = millis();
		read_command();

		if (!gpio_read(GPIOC, BUTTON))
			motor_stop();

		if (sense_temp() >= hot && !motor_fault()) {
			irq_off();
			motor_trip(FAULT_HOT);
			irq_on();
		}

		if (motor_fault() != fault) {
			fault = motor_fault();
			uart_puts("fault ");
			uart_dec(fault);
			uart_putc(' ');
			uart_puts(names[fault]);
			uart_puts("\n");
			if (fault)
				gpio_set(GPIOB, LED);
			else
				gpio_clear(GPIOB, LED);
		}

		h = hall_read();
		if (watch && h != hall) {
			hall = h;
			uart_puts("hall ");
			uart_dec(hall);
			uart_puts("\n");
		}

		if (now - sent >= 20) {
			sent = now;
			busy = motor_running() || hall_rpm() > 0;
			if (busy || was_busy)
				report(now);
			was_busy = busy;
		}
	}
}
