#ifndef ULTRASONIC_H
#define ULTRASONIC_H

void  ultrasonic_init(void);
float ultrasonic_get_distance_cm(void);   /* filtered; returns -1.0f if no valid reading */

#endif
