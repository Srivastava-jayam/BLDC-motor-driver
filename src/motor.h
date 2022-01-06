#ifndef MOTOR_H
#define MOTOR_H

enum {
	FAULT_NONE,
	FAULT_CURRENT,
	FAULT_HOT,
	FAULT_STALL,
	FAULT_DRIVER,
	FAULT_HALL
};

/* -1 if it is already running, still turning or has a fault */
int motor_start(void);
void motor_stop(void);
int motor_running(void);

void motor_trip(int why);
int motor_fault(void);
void motor_clear(void);

void motor_speed(int rpm);
void motor_limit(int ma);
void motor_gains(float p, float i, float d);

int motor_target(void);
int motor_duty(void);

/* called from the interrupts */
void motor_tick(void);
void motor_hall(int h);

#endif
