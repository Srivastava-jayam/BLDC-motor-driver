#ifndef SENSE_H
#define SENSE_H

/* reported when the motor thermistor is loose or shorted */
#define TEMP_BAD	999

void sense_init(void);

int sense_ma(void);
int sense_temp(void);
void sense_trip(int ma);

#endif
