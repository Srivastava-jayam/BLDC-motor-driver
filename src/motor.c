#include "motor.h"
#include "bridge.h"
#include "config.h"
#include "f446.h"
#include "hall.h"
#include "sense.h"

enum { STOPPED, STARTING, RUNNING, FAULTED };

static volatile int state;
static volatile int fault;
static volatile int target = 1000;
static volatile int limit = LIMIT_MA;
static volatile float kp = KP, ki = KI, kd = KD;

static float duty, cap;
static float setpoint, integral, last;
static int still;
static int prev, prev2;

static float clamp(float x, float lo, float hi)
{
	return x < lo ? lo : x > hi ? hi : x;
}

int motor_start(void)
{
	int ret = -1;

	irq_off();
	if (state == STOPPED && hall_rpm() == 0) {
		ret = 0;
		still = 0;
		prev = prev2 = hall_read();
		duty = START_DUTY;
		cap = MAX_DUTY;
		if (bridge_on() < 0) {
			motor_trip(FAULT_DRIVER);
		} else {
			state = STARTING;
			bridge_duty(duty);
			if (bridge_step(prev) < 0)
				motor_trip(FAULT_HALL);
		}
	}
	irq_on();
	return ret;
}

void motor_stop(void)
{
	irq_off();
	if (motor_running())
		state = STOPPED;
	bridge_off();
	duty = 0;
	irq_on();
}

int motor_running(void)
{
	return state == STARTING || state == RUNNING;
}

void motor_trip(int why)
{
	if (state != FAULTED)
		fault = why;
	state = FAULTED;
	bridge_off();
	duty = 0;
}

int motor_fault(void)
{
	return fault;
}

void motor_clear(void)
{
	irq_off();
	if (state == FAULTED) {
		fault = FAULT_NONE;
		state = STOPPED;
	}
	irq_on();
}

void motor_hall(int h)
{
	if (h != prev) {
		/* rocking between two patterns is not turning */
		if (h != prev2)
			still = 0;
		prev2 = prev;
		prev = h;
	}

	if (motor_running() && bridge_step(h) < 0)
		motor_trip(FAULT_HALL);
}

static float pid(float rpm)
{
	float err = setpoint - rpm;
	float out;

	integral = clamp(integral + ki * err * 0.001f, 0, cap);
	out = kp * err + integral - kd * (rpm - last);
	last = rpm;
	return out;
}

void motor_tick(void)
{
	float rpm;
	int ma;

	if (!motor_running())
		return;
	if (++still > STALL_MS) {
		motor_trip(FAULT_STALL);
		return;
	}

	ma = sense_ma();
	if (ma > limit)
		cap = duty * limit / ma;
	else
		cap = clamp(cap + 1, 0, MAX_DUTY);

	rpm = hall_rpm();
	if (state == STARTING) {
		duty = clamp(duty + START_RAMP, 0, START_MAX);
		if (hall_ready()) {
			setpoint = last = rpm;
			integral = duty;
			state = RUNNING;
		}
	} else {
		setpoint += clamp(target - setpoint, -ACCEL, ACCEL);
		duty = pid(rpm);
	}
	duty = clamp(duty, 0, cap);
	bridge_duty(duty);
}

void motor_speed(int rpm)
{
	target = rpm;
}

void motor_limit(int ma)
{
	limit = ma;
}

void motor_gains(float p, float i, float d)
{
	kp = p;
	ki = i;
	kd = d;
}

int motor_target(void)
{
	return target;
}

int motor_duty(void)
{
	return duty;
}
