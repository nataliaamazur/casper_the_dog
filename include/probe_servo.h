#ifndef PROBE_SERVO_H
#define PROBE_SERVO_H

#include <stdbool.h>

/* Servo that lowers/raises the soil probe (use the ESP32Servo library). */

void probe_servo_init(void);
void probe_servo_lower(void);        /* non-blocking */
void probe_servo_raise(void);        /* non-blocking */
bool probe_servo_is_moving(void);    /* true until the travel time has elapsed */
bool probe_servo_is_down(void);

#endif
