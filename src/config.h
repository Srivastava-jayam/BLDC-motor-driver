#ifndef CONFIG_H
#define CONFIG_H

#define POLE_PAIRS	4

#define PWM_HZ		20000

/* duty is in permille everywhere */
#define MAX_DUTY	950
#define START_DUTY	20
#define START_MAX	300
#define START_RAMP	0.5f	/* per ms */

#define MIN_RPM		200
#define MAX_RPM		4000
#define ACCEL		1.5f	/* rpm per ms */

#define KP		0.08f
#define KI		0.8f
#define KD		0.2f

/* the L6230 is rated for 1.4 A rms */
#define LIMIT_MA	500
#define TRIP_MA		1400
#define HOT_C		70
#define STALL_MS	500

/* no Hall change for this long means the shaft has stopped */
#define STOP_US		100000

#endif
