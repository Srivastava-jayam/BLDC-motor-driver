#ifndef BRIDGE_H
#define BRIDGE_H

void bridge_init(void);

/* -1 if the driver is holding its fault pin low */
int bridge_on(void);
void bridge_off(void);

void bridge_duty(float permille);

/* -1 if the Hall pattern is not a valid one */
int bridge_step(int hall);

/* which phase wire is on which output, 0 to 5 */
void bridge_map(int n);
void bridge_reverse(int on);

#endif
