#ifndef ULTRASONIC_H
#define ULTRASONIC_H

#include <stdbool.h>

/* HC-SR04 ultrasonic distance sensor, non-blocking.
 *
 * ultrasonic_update() fires a measurement every ULTRASONIC_PERIOD_MS and the echo
 * is timed by an interrupt, so the loop (and the steppers) never wait for it.
 * The result is the median of the last few readings, which removes single
 * wrong echoes.
 *
 * WIRING: the HC-SR04 runs on 5 V and its ECHO output is 5 V. The ESP32 pins are
 * 3.3 V only, so ECHO needs a voltage divider (e.g. 1 kOhm in series, 2 kOhm to GND).
 * TRIG can be driven directly by the ESP32. */

void  ultrasonic_init(void);
void  ultrasonic_update(void);            // call every loop
bool  ultrasonic_is_present(void);        // false if the pins are still -1 in config.h
float ultrasonic_get_distance_cm(void);   // filtered; -1.0f if nothing seen within range
float ultrasonic_get_raw_cm(void);        // last single reading; -1.0f if no echo
unsigned long ultrasonic_get_count(void); // goes up by 1 with every finished measurement

#endif
