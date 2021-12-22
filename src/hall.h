#ifndef HALL_H
#define HALL_H

void hall_init(void);

/* H1 is bit 0, H3 is bit 2 */
int hall_read(void);

float hall_rpm(void);

/* true once the speed covers a whole electrical turn */
int hall_ready(void);

#endif
