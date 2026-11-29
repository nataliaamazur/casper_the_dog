#include <Arduino.h>
#include "state_machine.h"
#include "config.h"
#include "stepper.h"
#include "limit_switch.h"
#include "homing.h"
#include "leg.h"
#include "console.h"
#include "obstacle.h"
#include "gait.h"

/* INIT -> HOMING -> READY -> WALK <-> PROBE -> FINISH, ERROR from anywhere.
 *
 * For now WALK runs a TEMPORARY one-leg test: the foot traces a step-shaped
 * rectangle in the air (back -> lift -> forward -> down -> push back). When gait.cpp
 * exists, WALK calls gait_update() instead and this test code goes away. */

static RobotState state = STATE_INIT;
static ErrorCode  error = ERR_NONE;
static bool       home_requested = false;

// for obstacle avoidance 
static float avoid_turned_deg = 0;    // how far robot has turned while avoiding
static bool  avoid_passing    = false; // path is clear, now walking past the obstacle
static uint32_t avoid_wait_ms = 0;    // when the last turn finished

/* ---- temporary one-leg test ---- */
static int  test_leg = 0;
static int  test_cycles = 0;
static int  test_point = 0;
static bool test_requested = false;
static const int TEST_SUBDIV = 4;                 /* straight-line pieces per side */
static const int TEST_POINTS = 4 * TEST_SUBDIV;

static Point2D test_path(int i) {
    const float sx = LEG_STAND_X_MM, sy = LEG_STAND_Y_MM;
    const float L = STEP_LENGTH_MM / 2.0f, H = STEP_HEIGHT_MM;   /* y is DOWN, so lift = -H */
    const Point2D c[5] = { { sx - L, sy },        /* end of stance (foot back) */
                           { sx - L, sy - H },    /* lifted */
                           { sx + L, sy - H },    /* swung forward */
                           { sx + L, sy },        /* touch down */
                           { sx - L, sy } };      /* stance: push back */
    int side = i / TEST_SUBDIV;
    float t = (float)(i % TEST_SUBDIV + 1) / TEST_SUBDIV;
    return { c[side].x + (c[side + 1].x - c[side].x) * t,
             c[side].y + (c[side + 1].y - c[side].y) * t };
}

static void enter(RobotState s) {
    Serial.printf("[sm] %s -> %s\n", sm_state_str(state), sm_state_str(s));
    state = s;
}

static void stand_all_legs(void) {
    for (int l = 0; l < NUM_LEGS; l++) {
        if (!leg_is_homed(l)) continue;
        LegResult r = leg_set_foot(l, { LEG_STAND_X_MM, LEG_STAND_Y_MM });
        if (r != LEG_OK) Serial.printf("[sm] leg %d stand failed: %s\n", l, leg_result_str(r));
    }
}

void sm_init(void) {
    stepper_init();
    limit_switch_init();
    leg_init();
    obstacle_init();           // also starts the ultrasonic sensor
    console_init();
    state = STATE_INIT;
    error = ERR_NONE;
    home_requested = AUTO_HOME_ON_BOOT;
    Serial.println("[sm] INIT. Type 'help' in the serial monitor.");
}

void sm_update(void) {
    stepper_update();          /* keep this first and fast: it makes the step pulses */
    obstacle_update();         // non-blocking: triggers/reads the ultrasonic, updates the status
    console_update();

    switch (state) {
    case STATE_INIT:
        if (home_requested) {
            home_requested = false;
            stepper_enable_all(true);
            homing_start();
            enter(STATE_HOMING);
        }
        break;

    case STATE_HOMING:
        homing_update();
        if (homing_has_failed()) {
            sm_raise_error(ERR_HOMING_FAIL);
        } else if (homing_is_done()) {
            stand_all_legs();
            enter(STATE_READY);
        }
        break;

    case STATE_READY:
        if (test_requested) {
            test_requested = false;
            test_point = 0;
            enter(STATE_WALK);
        }
        break;

    case STATE_WALK:                           /* !!!TEMPORARY!!!: one-leg test */
        // TODO when the real gait walks the robot: on OBSTACLE_BLOCKED stop stepping forward,
        // turn by obstacle_get_avoid_turn_deg(), look again; on OBSTACLE_NEAR plan that turn.
        // (Not done here: this test only moves one leg in the air.)
        if (leg_is_moving(test_leg)) break;
        if (test_point >= TEST_POINTS) {
            test_point = 0;
            if (--test_cycles <= 0) {
                leg_set_foot(test_leg, { LEG_STAND_X_MM, LEG_STAND_Y_MM });
                enter(STATE_READY);
                break;
            }
        }
        if (obstacle_get_status() != OBSTACLE_CLEAR) {   // something ahead
            gait_stop();
            avoid_turned_deg = 0;                        // reset for this obstacle
            avoid_passing = false;
            avoid_wait_ms = millis();
            enter(STATE_AVOID);
            break;
        }        
        {
            Point2D p = test_path(test_point);
            LegResult r = leg_set_foot(test_leg, p);
            if (r != LEG_OK) {
                Serial.printf("[sm] test point (%.1f, %.1f): %s\n", p.x, p.y, leg_result_str(r));
                sm_raise_error(ERR_LEG_COMMAND);
                break;
            }
            test_point++;
        }
        break;

    case STATE_AVOID:                                             //NOTE: not linked to gait bc gait.cpp doesnt have the functions
        if (gait_is_busy()) { avoid_wait_ms = millis(); break; }  // wait for the turn / steps to finish

        if (avoid_passing) {                                   // walked past the obstacle
            enter(STATE_WALK);                                 
            break;
        }

        if (millis() - avoid_wait_ms < AVOID_SETTLE_MS) break; // let the sensor take new readings

        if (obstacle_get_status() == OBSTACLE_CLEAR) {         // free path -> walk 
            gait_walk_steps(AVOID_PASS_STEPS);
            avoid_passing = true;
        } else if (avoid_turned_deg >= AVOID_MAX_TURN_DEG) {   // turned 360 deg, nowhere to go
            sm_raise_error(ERR_OBSTACLE_BLOCKED);
        } else {                                               // still blocked -> turn a bit more
            gait_turn(obstacle_get_avoid_turn_deg());
            avoid_turned_deg += OBSTACLE_AVOID_TURN_DEG;
        }
        break;        

    case STATE_PROBE:          /* TODO: lower probe servo, wait, read soil sensor, log */
    case STATE_FINISH:         /* TODO: stand, report to PC */
        break;

    case STATE_ERROR:
        break;                 /* motors already stopped; wait for sm_clear_error() */
    }
}

RobotState sm_get_state(void) { return state; }
ErrorCode  sm_get_error(void) { return error; }

void sm_raise_error(ErrorCode code) {
    stepper_stop_all();        /* position counters are kept, so tracking survives an e-stop */
    error = code;
    Serial.printf("[sm] ERROR: %s\n", sm_error_str(code));
    if (state != STATE_ERROR) enter(STATE_ERROR);
}

void sm_clear_error(void) {
    if (state != STATE_ERROR) return;
    error = ERR_NONE;
    enter(leg_all_present_homed() ? STATE_READY : STATE_INIT);
}

void sm_request_home(void) {
    if (state == STATE_INIT || state == STATE_READY) {
        if (state == STATE_READY) enter(STATE_INIT);
        home_requested = true;
    } else {
        Serial.println("[sm] can only home from INIT or READY");
    }
}

void sm_request_leg_test(int leg, int cycles) {
    if (state != STATE_READY)  { Serial.println("[sm] test needs READY (home first)"); return; }
    if (!leg_is_homed(leg))    { Serial.printf("[sm] leg %d not homed/present\n", leg); return; }
    test_leg = leg;
    test_cycles = cycles > 0 ? cycles : 1;
    test_requested = true;
}

const char *sm_state_str(RobotState s) {
    switch (s) {
    case STATE_INIT:   return "INIT";
    case STATE_HOMING: return "HOMING";
    case STATE_READY:  return "READY";
    case STATE_WALK:   return "WALK";
    case STATE_AVOID:  return "AVOID";
    case STATE_PROBE:  return "PROBE";
    case STATE_FINISH: return "FINISH";
    case STATE_ERROR:  return "ERROR";
    }
    return "?";
}

const char *sm_error_str(ErrorCode e) {
    switch (e) {
    case ERR_NONE:             return "none";
    case ERR_LOW_BATTERY:      return "low battery";
    case ERR_TILT_EXCEEDED:    return "tilt exceeded";
    case ERR_WIFI_LOST:        return "wifi lost";
    case ERR_IMU_FAIL:         return "IMU failure";
    case ERR_HOMING_FAIL:      return "homing failed";
    case ERR_OBSTACLE_BLOCKED: return "obstacle blocked";
    case ERR_SOIL_SENSOR:      return "soil sensor";
    case ERR_MOTION_TIMEOUT:   return "motion timeout";
    case ERR_LEG_COMMAND:      return "leg command refused";
    case ERR_USER_STOP:        return "user stop";
    }
    return "?";
}
