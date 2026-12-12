#include <Arduino.h>
#include "homing.h"
#include "config.h"
#include "stepper.h"
#include "limit_switch.h"
#include "leg.h"

/* Homes the motors one at a time (safer for the linkage, easier to debug).
  For each motor: drive slowly towards its switch -> when it clicks, declare
  "this step count = the home angle" -> back off a little.
  A motor with no switch configured is assumed to have been placed at its home
  angle by hand before power-up. */

typedef enum { H_IDLE, H_NEXT, H_CLEAR, H_SEEK, H_BACKOFF, H_DONE, H_FAILED } HomingState;

static HomingState st = H_IDLE;
static int cur = -1;

static void fail(const char *why) {
    stepper_stop_all();
    Serial.printf("[homing] motor %d FAILED: %s\n", cur, why);
    st = H_FAILED;
}

void homing_start(void) {
    for (int m = 0; m < NUM_MOTORS; m++) leg_set_motor_homed(m, false);
    cur = -1;
    st = H_NEXT;
    Serial.println("[homing] start");
}

void homing_update(void) {
    int dir = (cur >= 0) ? leg_motor_homing_dir(cur) : 0;

    switch (st) {
    case H_NEXT:
        cur++;
        if (cur >= NUM_MOTORS) { st = H_DONE; Serial.println("[homing] done"); return; }
        if (!stepper_is_present(cur)) return;          /* skip, next call moves on */
        dir = leg_motor_homing_dir(cur);

        if (!limit_switch_is_present(cur, SWITCH_FOLD)) {
            stepper_set_position(cur, leg_motor_home_steps(cur));
            leg_set_motor_homed(cur, true);
            Serial.printf("[homing] motor %d: no switch, ASSUMING it is at its home angle\n", cur);
            return;
        }
        stepper_set_speed(cur, HOMING_SPEED);
        stepper_set_accel(cur, HOMING_ACCEL);
        if (limit_switch_is_pressed(cur, SWITCH_FOLD)) {            /* already on the switch: move off first */
            stepper_move_by(cur, -dir * HOMING_BACKOFF_STEPS * 3);
            st = H_CLEAR;
        } else {
            stepper_move_by(cur, dir * HOMING_MAX_STEPS);
            st = H_SEEK;
        }
        Serial.printf("[homing] motor %d: seeking switch\n", cur);
        break;

    case H_CLEAR:
        if (stepper_is_running(cur)) break;
        if (limit_switch_is_pressed(cur, SWITCH_FOLD)) { fail("switch still pressed after moving off (stuck/wiring?)"); break; }
        stepper_move_by(cur, dir * HOMING_MAX_STEPS);
        st = H_SEEK;
        break;

    case H_SEEK:
        if (limit_switch_is_pressed(cur, SWITCH_FOLD)) {
            stepper_set_position(cur, leg_motor_home_steps(cur));   /* stops immediately */
            stepper_move_by(cur, -dir * HOMING_BACKOFF_STEPS);
            st = H_BACKOFF;
        } else if (!stepper_is_running(cur)) {
            fail("switch not found within HOMING_MAX_STEPS (wrong direction?)");
        }
        break;

    case H_BACKOFF:
        if (stepper_is_running(cur)) break;
        leg_set_motor_homed(cur, true);
        Serial.printf("[homing] motor %d homed, angle now %.1f deg\n", cur, leg_get_motor_angle(cur));
        st = H_NEXT;
        break;

    case H_IDLE: case H_DONE: case H_FAILED:
        break;
    }
}

bool homing_is_done(void)    { return st == H_DONE; }
bool homing_has_failed(void) { return st == H_FAILED; }
