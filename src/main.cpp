/* TEMPORARY TEST for one motor + A4988: one revolution forward, pause, back, pause, repeat.
 * The original main.cpp was:
 *     #include <Arduino.h>
 *     #include "state_machine.h"
 *     void setup() { Serial.begin(115200); sm_init(); }
 *     void loop()  { sm_update(); }
 * (it is also in Git history). Restore it when the state machine exists. */
#include <Arduino.h>
#include "config.h"
#include "stepper.h"

static const long ONE_REV = (long)STEPS_PER_REV * MICROSTEPPING;

enum Phase { FORWARD, PAUSE_A, BACK, PAUSE_B };
static Phase phase = FORWARD;
static unsigned long t0 = 0;

void setup() {
    Serial.begin(115200);
    delay(1000);
    stepper_init();
    stepper_set_speed(0, 800);      /* start slow: steps per second */
    stepper_set_accel(0, 1600);
    stepper_enable_all(true);
    Serial.printf("Stepper test: %ld steps = 1 revolution\n", ONE_REV);
    stepper_move_to(0, ONE_REV);
}

void loop() {
    stepper_update();               /* must be called very often, never use delay() here */

    switch (phase) {
    case FORWARD:
        if (!stepper_is_running(0)) {
            Serial.printf("Forward done, position = %ld\n", stepper_get_position(0));
            t0 = millis(); phase = PAUSE_A;
        }
        break;
    case PAUSE_A:
        if (millis() - t0 > 1000) { stepper_move_to(0, 0); phase = BACK; }
        break;
    case BACK:
        if (!stepper_is_running(0)) {
            Serial.printf("Back done, position = %ld\n", stepper_get_position(0));
            t0 = millis(); phase = PAUSE_B;
        }
        break;
    case PAUSE_B:
        if (millis() - t0 > 1000) { stepper_move_to(0, ONE_REV); phase = FORWARD; }
        break;
    }
}