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
#include "mission.h"
#include "imu.h"
#include "balance.h"

/* INIT -> HOMING -> READY -> WALK <-> PROBE -> FINISH, ERROR from anywhere.
 *
 * For now WALK runs a TEMPORARY one-leg test: the foot traces a step-shaped
 * rectangle in the air (back -> lift -> forward -> down -> push back). When gait.cpp
 * exists, WALK calls gait_update() instead and this test code goes away. */

static RobotState state = STATE_INIT;
static ErrorCode  error = ERR_NONE;
static bool       home_requested = false;
// ---- real walking ----
static bool  walk_requested = false;
static bool  walk_mode      = false;   // true = all legs walking, false = one-leg test
static int   walk_steps     = 0;
static float turn_deg       = 0.0f;    // 0 = walk forward

// ---- mission ----
static bool          mission_requested = false;
static bool          mission_running   = false;
static MissionAction action            = { ACTION_NONE, 0 };   // what the robot is doing right now
static unsigned long probe_start_ms    = 0;

// ---- obstacle avoidance ----
static int           walk_start_cycles = 0;       // gait cycle counter when this move started
static bool          obstacle_seen     = false;   // stop asked because of an obstacle
static bool          avoiding          = false;   // busy going around an obstacle
static float         avoid_turned_deg  = 0.0f;    // turned while looking for a free way (for the 360 deg limit)
static float         avoid_heading_deg = 0.0f;    // heading change since the robot first stopped (+ = left)
static float         avoid_dir         = 0.0f;    // +1 = go around on the left, -1 = right, 0 = not chosen yet
static float         avoid_side_mm     = 0.0f;    // how far out to the side it will go (fits in the field)

// Steps of going around an obstacle. Each one names the move the robot is doing now;
// STATE_AVOID starts the next move when this one is finished.
//
//        obstacle                       old heading ->
//           O        4. walk past  --------------->   5. back to the mission
//          ^            3. turn back
//          |         2. walk out sideways
//   robot stops      1. turn until the ultrasonic sees a free way
//
// Walking past with the obstacle BESIDE the body means the robot never turns in place
// close to it, so the 1 m long body can't swing into it.
typedef enum {
    AVOID_LOOK,        // 1. turning until the path ahead is clear
    AVOID_SIDESTEP,    // 2. walking out to the side
    AVOID_TURN_BACK,   // 3. turning back to the heading it had when it stopped
    AVOID_PASS         // 4. walking past the obstacle
} AvoidStep;
static AvoidStep     avoid_step        = AVOID_LOOK;
static unsigned long avoid_wait_ms     = 0;       // when the last avoid move ended

/* ---- temporary one-leg test ---- */
static int  test_leg = 0;
static int  test_cycles = 0;
static int  test_point = 0;
static bool test_requested = false;
static const int TEST_SUBDIV = 4;                 /* straight-line pieces per side */
static const int TEST_POINTS = 4 * TEST_SUBDIV;
static unsigned long start_walk_ms = 0;
static unsigned long last_gait_ms = 0;
static const unsigned long gait_cycle_ms = GAIT_CYCLE_MS;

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

// Starts the gait with all legs: a turn if turn_deg is not 0, otherwise walk_steps forward
static void start_walk(void) {
    gait_init();              // reset the clock first
    walk_start_cycles = gait_get_steps_completed();

    if (turn_deg != 0.0f) {
        gait_turn(turn_deg);
    } else {
        gait_walk_steps(walk_steps);
    }

    walk_mode    = true;
    last_gait_ms = 0;
    if (state != STATE_WALK) enter(STATE_WALK);
}

// Avoid move: walk this many mm forward (rounded up to whole gait cycles)
static void avoid_walk_mm(float mm) {
    int cycles = (int)ceilf(mm / WALK_MM_PER_CYCLE);
    Serial.printf("[avoid] walk %d cycles (%.0f mm)\n", cycles, mm);
    action     = { ACTION_WALK, (float)cycles };
    turn_deg   = 0.0f;
    walk_steps = cycles;
    start_walk();
}

// Avoid move: turn on the spot (+ = counter-clockwise)
static void avoid_turn(float deg) {
    Serial.printf("[avoid] turn %+.0f deg\n", deg);
    avoid_heading_deg += deg;
    action   = { ACTION_TURN, deg };
    turn_deg = deg;
    start_walk();
}

// Avoid move: walk past the obstacle along the old heading, but not out of the field.
// Less than one gait cycle of room: skip it and let the mission take over.
static bool avoid_pass(void) {
    float room = mission_room_m(mission_get_position().heading_deg, FIELD_KEEP_AHEAD_MM / 1000.0f) * 1000.0f;
    float mm   = fminf(AVOID_PASS_MM, room);
    if (mm < WALK_MM_PER_CYCLE) {
        Serial.println("[avoid] field edge ahead, no walk past");
        return false;
    }
    avoid_walk_mm(mm);
    return true;
}

static void next_mission_action(void);   // further down

// Back to the mission after going around
static void avoid_finish(void) {
    avoiding   = false;
    avoid_dir  = 0.0f;
    avoid_step = AVOID_LOOK;
    Serial.println("[avoid] passed, back to the mission");
    next_mission_action();                                // turns towards the point again
}

// Asks the mission what to do now, and starts doing it
static void next_mission_action(void) {
    action = mission_next_action();

    switch (action.type) {
    case ACTION_TURN:
        Serial.printf("[mission] turn %+.0f deg\n", action.value);
        turn_deg = action.value;
        start_walk();
        break;

    case ACTION_WALK:
        Serial.printf("[mission] walk %.0f cycles\n", action.value);
        turn_deg   = 0.0f;
        walk_steps = (int)action.value;
        start_walk();
        break;

    case ACTION_PROBE:
        stand_all_legs();
        probe_start_ms = millis();
        enter(STATE_PROBE);
        break;

    case ACTION_NONE:
    case ACTION_DONE:
        stand_all_legs();
        enter(STATE_FINISH);
        break;
    }
}

void sm_init(void) {
    stepper_init();
    bool switches_ok = limit_switch_init();
    leg_init();
    obstacle_init();           // also starts the ultrasonic sensor
    mission_init();
    console_init();
    imu_init();
    state = STATE_INIT;
    error = ERR_NONE;
    if (!switches_ok) sm_raise_error(ERR_SWITCH_EXPANDER);
    home_requested = AUTO_HOME_ON_BOOT;
    Serial.println("[sm] INIT. Type 'help' in the serial monitor.");
}

void sm_update(void) {
    stepper_update();          /* keep this first and fast: it makes the step pulses */
    limit_switch_update();     // read + debounce all switches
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
        if (mission_requested) {
            mission_requested = false;
            mission_running   = true;
            balance_init();
            next_mission_action();
            break;
        }

        if (walk_requested) {
            walk_requested = false;
            balance_init();
            start_walk();
            break;
        }

        if (test_requested) {
            test_requested = false;
            gait_init();
            gait_walk_steps(test_cycles);
            start_walk_ms = millis();
            last_gait_ms = 0;
            test_point = 0;
            enter(STATE_WALK);
        }
        break;

     case STATE_WALK:

        // ---------- real walking: all 4 legs ----------
        if (walk_mode) {

            // something ahead while walking forward
            if (turn_deg == 0.0f && obstacle_get_status() != OBSTACLE_CLEAR && !obstacle_seen) {
                if (!mission_running) {                    // plain 'w' walk: just stop
                    sm_raise_error(ERR_OBSTACLE_BLOCKED);
                    break;
                }
                obstacle_seen = true;
                gait_stop();                               // finish this cycle, then stand
                Serial.printf("[avoid] obstacle at %.0f cm, stopping\n", obstacle_get_distance_cm());
            }            

            if (millis() - last_gait_ms >= 20) {   // new targets 50 times a second
                last_gait_ms = millis();

                // balance: tilt -> height correction for each leg
                balance_update(imu_get_tilt());

                if (balance_is_unsafe()) {
                    walk_mode = false;
                    sm_raise_error(ERR_TILT_EXCEEDED);   // stops the motors
                    break;
                }

                for (int leg = 0; leg < NUM_LEGS; leg++) {
                    gait_set_leg_height_offset(leg, balance_get_leg_offset(leg));
                }

                // gait: where each foot should be now
                Point2D feet[NUM_LEGS];
                gait_update(feet);

                for (int leg = 0; leg < NUM_LEGS; leg++) {
                    if (!leg_is_present(leg)) continue;      // not wired yet, so we can test with fewer legs

                    LegResult r = leg_set_foot(leg, feet[leg]);

                    if (r != LEG_OK) {
                        Serial.printf("[sm] leg %d (%.1f, %.1f): %s\n", leg, feet[leg].x, feet[leg].y, leg_result_str(r));
                        walk_mode = false;
                        sm_raise_error(ERR_LEG_COMMAND);
                        break;
                    }
                }

                if (walk_mode && !gait_is_busy()) {   // all steps done
                    walk_mode = false;

                    if (mission_running) {
                        if (action.type == ACTION_WALK)                       // may have stopped early
                            action.value = gait_get_steps_completed() - walk_start_cycles;
                        mission_action_done(action);   // update the position

                        if (obstacle_seen) {               // stopped by an obstacle
                            if (!avoiding) {               // a new obstacle:
                                avoid_heading_deg = 0.0f;  //   remember this heading
                                avoid_dir         = 0.0f;  //   and pick a side again
                            }
                            avoid_turned_deg = 0.0f;   // look around again from here
                            avoiding      = true;
                            obstacle_seen = false;
                            avoid_step    = AVOID_LOOK;  // blocked again while going around: start over
                        }

                        if (avoiding) {                    // decide the next avoid move
                            avoid_wait_ms = millis();
                            enter(STATE_AVOID);
                        } else {
                            next_mission_action();
                        }
                    } else {
                        stand_all_legs();
                        enter(STATE_READY);
                    }
                }
            }

            break;
        }

        // ---------- one-leg test (command 't'), no balance ----------
        if (millis() - start_walk_ms >= (unsigned long)test_cycles * gait_cycle_ms) {
            leg_set_foot(test_leg, { LEG_STAND_X_MM, LEG_STAND_Y_MM });
            gait_stand();
            enter(STATE_READY);
            break;
        }

        if (millis() - last_gait_ms >= 20) {
            last_gait_ms = millis();

            Point2D feet[NUM_LEGS];
            gait_update(feet);

            LegResult r = leg_set_foot(test_leg, feet[test_leg]);

            if (r != LEG_OK) {
                Serial.printf("[sm] test point (%.1f, %.1f): %s\n", feet[test_leg].x, feet[test_leg].y, leg_result_str(r));
                sm_raise_error(ERR_LEG_COMMAND);
                break;
            }
            test_point++;
        }
        break;

    case STATE_AVOID:
        if (millis() - avoid_wait_ms < AVOID_SETTLE_MS) break;   // let the ultrasonic look again

        switch (avoid_step) {

        case AVOID_LOOK: {                                        // 1. find a free way
            if (avoid_turned_deg == 0.0f) {
                // Just stopped: how much room is there to the left and right of the heading
                // it had when it first stopped, before the body would leave the field?
                float old_heading = mission_get_position().heading_deg - avoid_heading_deg;
                float keep  = FIELD_KEEP_SIDE_MM / 1000.0f;
                float left  = mission_room_m(old_heading + 90.0f, keep) * 1000.0f;
                float right = mission_room_m(old_heading - 90.0f, keep) * 1000.0f;

                if (avoid_dir == 0.0f) avoid_dir = (left >= right) ? 1.0f : -1.0f;   // the side with more room
                avoid_side_mm = fminf(AVOID_SIDE_MM, avoid_dir > 0.0f ? left : right);
                Serial.printf("[avoid] room left %.0f mm, right %.0f mm -> go %s, %.0f mm out\n",
                              left, right, avoid_dir > 0.0f ? "left" : "right", avoid_side_mm);

                if (avoid_side_mm < AVOID_SIDE_MIN_MM) {          // can't get round inside the field
                    Serial.println("[avoid] not enough room to go around inside the field");
                    sm_raise_error(ERR_OBSTACLE_BLOCKED);
                    break;
                }
            }

            // Always turn at least once: the ultrasonic only sees +-15 deg, so after stopping
            // the obstacle can be just outside its cone ("clear") but still in front of the body.
            if (avoid_turned_deg > 0.0f && obstacle_get_status() == OBSTACLE_CLEAR) {
                // Free ahead: walk out far enough that the robot ends up avoid_side_mm to the
                // side of where it stopped. The sharper the turn, the shorter that walk.
                // (at least half of the sideways part, so a turn near 180 deg isn't endless)
                float s    = sinf(avoid_heading_deg * (float)M_PI / 180.0f);   // sinf needs radians
                float side = fmaxf(fabsf(s), 0.5f);
                float walk = avoid_side_mm / side;

                // Don't walk the front of the body out of the field
                float room = mission_room_m(mission_get_position().heading_deg, FIELD_KEEP_AHEAD_MM / 1000.0f) * 1000.0f;
                if (walk > room) walk = room;

                if (walk * fabsf(s) >= AVOID_SIDE_MIN_MM) {      // gets far enough out: go
                    avoid_step = AVOID_SIDESTEP;
                    avoid_walk_mm(walk);
                    break;
                }
                Serial.println("[avoid] free, but the field edge is too close that way: turn more");
            }

            if (avoid_turned_deg >= AVOID_MAX_TURN_DEG) {         // all the way round, nowhere to go
                sm_raise_error(ERR_OBSTACLE_BLOCKED);
            } else {                                              // still blocked: turn a bit more, towards the chosen side
                float turn = roundf(OBSTACLE_AVOID_TURN_DEG / GAIT_TURN_DEG_PER_STEP) * GAIT_TURN_DEG_PER_STEP;
                avoid_turned_deg += turn;
                avoid_turn(avoid_dir * turn);
            }
            break;
        }

        case AVOID_SIDESTEP: {                                    // 2. done: 3. face the old heading again
            float back = -avoid_heading_deg;
            while (back >  180.0f) back -= 360.0f;                // the short way round
            while (back < -180.0f) back += 360.0f;
            avoid_step = AVOID_TURN_BACK;
            if (back != 0.0f) {
                avoid_turn(back);
                avoid_heading_deg = 0.0f;
                break;
            }
            avoid_step = AVOID_PASS;                              // already facing that way
            if (!avoid_pass()) avoid_finish();
            break;
        }

        case AVOID_TURN_BACK:                                     // 3. done: 4. walk past the obstacle
            avoid_step = AVOID_PASS;                              // (if it is in the way, the walk stops and starts over)
            if (!avoid_pass()) avoid_finish();
            break;

        case AVOID_PASS:                                          // 4. done: 5. back to the mission
            avoid_finish();
            break;
        }
        break;

    case STATE_PROBE:
        // TODO: lower the probe, read the soil sensor, log it. For now the robot only stands still
        if (millis() - probe_start_ms >= PROBE_TIME_MS) {
            Position p = mission_get_position();
            Serial.printf("[mission] probed at (%.2f, %.2f) m\n", p.x_m, p.y_m);
            mission_action_done(action);               // counts the point, picks the next one
            next_mission_action();
        }
        break;

    case STATE_FINISH:         // TODO: report to the PC
        Serial.printf("[mission] finished, %d%% of the points probed\n", mission_get_completion_pct());
        mission_running = false;
        enter(STATE_READY);
        break;

    case STATE_ERROR:
        break;                 /* motors already stopped; wait for sm_clear_error() */
    }
}

RobotState sm_get_state(void) { return state; }
ErrorCode  sm_get_error(void) { return error; }

void sm_raise_error(ErrorCode code) {
    stepper_stop_all();        /* position counters are kept, so tracking survives an e-stop */
    walk_mode = false;         // stop walking
    mission_running   = false; // the mission must be started again from the corner
    mission_requested = false;
    obstacle_seen     = false; // forget any avoidance
    avoiding          = false;
    avoid_step        = AVOID_LOOK;
    avoid_dir         = 0.0f;
    gait_stand();              // reset the gait clock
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

void sm_request_walk(int steps) {
    if (state != STATE_READY)       { Serial.println("[sm] walk needs READY (home first)"); return; }
    if (!leg_all_present_homed())   { Serial.println("[sm] not all legs homed"); return; }
    walk_steps     = steps > 0 ? steps : 1;
    turn_deg       = 0.0f;
    walk_requested = true;
}

void sm_request_turn(float angle_deg) {
    if (state != STATE_READY)       { Serial.println("[sm] turn needs READY (home first)"); return; }
    if (!leg_all_present_homed())   { Serial.println("[sm] not all legs homed"); return; }
    turn_deg       = angle_deg;
    walk_requested = true;
}

void sm_request_mission(void) {
    if (state != STATE_READY)       { Serial.println("[sm] mission needs READY (home first)"); return; }
    if (!leg_all_present_homed())   { Serial.println("[sm] not all legs homed"); return; }
    if (!mission_start())           { Serial.println("[sm] no field yet, type: m <width> <height> <points>"); return; }
    mission_requested = true;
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
    case ERR_SWITCH_EXPANDER:  return "switch expander not found";
    }
    return "?";
}
