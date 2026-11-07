#include <Arduino.h>
#include <AccelStepper.h>
#include "stepper.h"
#include "config.h"

/* Pins per motor. -1 = not connected yet.
 * TODO: fill in as the wiring is finalised. Avoid GPIO 0, 3, 45, 46 (boot pins),
 * 19/20 (USB) and 35-37 (PSRAM on the N16R8). GPIO 4 and 5 are safe choices. */
static const int STEP_PINS[NUM_MOTORS] = {  16, -1, -1, -1, -1, -1, -1, -1 };
static const int DIR_PINS[NUM_MOTORS]  = {  17, -1, -1, -1, -1, -1, -1, -1 };

static AccelStepper *motors[NUM_MOTORS];

static bool valid(int m) {
    return m >= 0 && m < NUM_MOTORS && motors[m] != nullptr;
}

void stepper_init(void) {
#if PIN_MOTOR_ENABLE >= 0
    pinMode(PIN_MOTOR_ENABLE, OUTPUT);
    digitalWrite(PIN_MOTOR_ENABLE, HIGH);          /* A4988 EN is active LOW: start disabled */
#endif
    for (int i = 0; i < NUM_MOTORS; i++) {
        if (STEP_PINS[i] < 0 || DIR_PINS[i] < 0) continue;   /* motor not wired yet */
        motors[i] = new AccelStepper(AccelStepper::DRIVER, STEP_PINS[i], DIR_PINS[i]);
        motors[i]->setMaxSpeed(MAX_STEP_SPEED);
        motors[i]->setAcceleration(MAX_STEP_ACCEL);
    }
}

void stepper_enable_all(bool enable) {
#if PIN_MOTOR_ENABLE >= 0
    digitalWrite(PIN_MOTOR_ENABLE, enable ? LOW : HIGH);
#else
    (void)enable;   /* EN pin not wired: the A4988 stays enabled by default */
#endif
}

void stepper_update(void) {
    for (int i = 0; i < NUM_MOTORS; i++)
        if (motors[i]) motors[i]->run();           /* generates step pulses when due */
}

void stepper_set_speed(int m, float steps_per_s) { if (valid(m)) motors[m]->setMaxSpeed(steps_per_s); }
void stepper_set_accel(int m, float steps_per_s2) { if (valid(m)) motors[m]->setAcceleration(steps_per_s2); }
void stepper_move_to(int m, long target)          { if (valid(m)) motors[m]->moveTo(target); }
void stepper_move_by(int m, long delta)           { if (valid(m)) motors[m]->move(delta); }
bool stepper_is_running(int m)                    { return valid(m) && motors[m]->distanceToGo() != 0; }

bool stepper_all_idle(void) {
    for (int i = 0; i < NUM_MOTORS; i++)
        if (stepper_is_running(i)) return false;
    return true;
}

bool stepper_is_present(int m)   { return valid(m); }
long stepper_get_position(int m) { return valid(m) ? motors[m]->currentPosition() : 0; }
void stepper_set_zero(int m)     { if (valid(m)) motors[m]->setCurrentPosition(0); }
void stepper_set_position(int m, long steps) { if (valid(m)) motors[m]->setCurrentPosition(steps); }

void stepper_stop_all(void) {
    for (int i = 0; i < NUM_MOTORS; i++)
        if (motors[i]) motors[i]->setCurrentPosition(motors[i]->currentPosition());  /* stops at once */
}