#include <Arduino.h>
#include <stdio.h>
#include <string.h>
#include "console.h"
#include "config.h"
#include "state_machine.h"
#include "stepper.h"
#include "limit_switch.h"
#include "leg.h"
#include "kinematics.h"
#include "ultrasonic.h"
#include "obstacle.h"
#include "mission.h"
#include "path_planner.h"
#include "demo.h"
#include "imu.h"

static char   line[64];
static size_t len = 0;

static bool     us_live = false;                 // 'u 1': print the distance continuously
static uint32_t us_last_print = 0;

static void help(void) {
    Serial.println(
        "Commands:\n"
        "  h                 home all configured motors\n"
        "  s                 STOP (emergency, -> ERROR)\n"
        "  r                 clear error\n"
        "  d <leg> <leg>     run the demo mission on chosen legs\n"
        "  p                 print motor steps / angles / foot positions / switches\n"
        "  e 0|1             disable / enable motor drivers\n"
        "  j <motor> <steps> jog a motor by raw steps (works un-homed, for calibration)\n"
        "  a <motor> <deg>   move one motor to an absolute joint angle (homed)\n"
        "  f <leg> <x> <y>   move a foot to (x, y) mm, y points down (READY only)\n"
        "  t <leg> <cycles>  step-in-the-air test on one leg (READY only)\n"
        "  k <x> <y>         kinematics check only (IK -> steps -> FK), nothing moves\n"
        "  u                 ultrasonic: print distance and obstacle status once\n"
        "  u 1 / u 0         ultrasonic: start / stop printing it 5x per second\n"
        "  w <cycles>        walk forward with all legs (home first)\n"
        "  m <w> <h>         mission: suggest how many points fit a (w x h) m field\n"
        "  m <w> <h> <n>     mission: plan n sample points\n"
        "  m                 mission: dry run, prints every action, nothing moves\n"
        "  g                 mission: GO, the robot really walks it (READY only)");
}

static void print_ultrasonic(void) {
    if (!ultrasonic_is_present()) { Serial.println("  ultrasonic: pins not set in config.h"); return; }
    float raw = ultrasonic_get_raw_cm(), cm = ultrasonic_get_distance_cm();
    char raw_s[16], cm_s[16];
    if (raw < 0) snprintf(raw_s, sizeof raw_s, "no echo"); else snprintf(raw_s, sizeof raw_s, "%.1f cm", raw);
    if (cm < 0)  snprintf(cm_s, sizeof cm_s, "nothing");   else snprintf(cm_s, sizeof cm_s, "%.1f cm", cm);
    Serial.printf("  ultrasonic: raw=%s filtered=%s -> %s\n",
                  raw_s, cm_s, obstacle_status_str(obstacle_get_status()));
}

static void print_status(void) {
    Serial.printf("state=%s error=%s\n", sm_state_str(sm_get_state()), sm_error_str(sm_get_error()));
    for (int m = 0; m < NUM_MOTORS; m++) {
        if (!stepper_is_present(m)) continue;
        Serial.printf("  motor %d: steps=%ld angle=%.1f deg homed=%d fold=%s stretch=%s\n",
                      m, stepper_get_position(m), leg_get_motor_angle(m), leg_is_motor_homed(m),
                      limit_switch_is_present(m, SWITCH_FOLD)
                          ? (limit_switch_is_pressed(m, SWITCH_FOLD) ? "PRESSED" : "open") : "none",
                      limit_switch_is_present(m, SWITCH_STRETCH)
                          ? (limit_switch_is_pressed(m, SWITCH_STRETCH) ? "PRESSED" : "open") : "none");
    }
    for (int l = 0; l < NUM_LEGS; l++) {
        if (!leg_is_present(l)) continue;
        Point2D f = leg_get_foot(l), t = leg_get_target_foot(l);
        Serial.printf("  leg %d: foot=(%.1f, %.1f) target=(%.1f, %.1f)%s\n",
                      l, f.x, f.y, t.x, t.y, leg_is_moving(l) ? " moving" : "");
    }
}

static void kin_check(float x, float y) {
    static const leg_geometry G = { LEG_MOTOR_SPACING, LEG_UPPER, LEG_LOWER };
    joint_angles a = SOLVE_IK(G, { x, y });
    if (!a.reachable) { Serial.println("  UNREACHABLE"); return; }
    Point2D fk = SOLVE_FK(G, a);
    Serial.printf("  theta1=%.1f deg theta2=%.1f deg  steps=%ld/%ld  FK=(%.2f, %.2f)\n",
                  a.theta_1 * 57.29578f, a.theta_2 * 57.29578f,
                  kin_angle_to_steps(a.theta_1), kin_angle_to_steps(a.theta_2), fk.x, fk.y);
}

static void report(LegResult r) {
    Serial.printf("  -> %s\n", leg_result_str(r));
}

// Plays the whole mission in memory and prints every action, nothing moves
static void mission_dry_run(void) {
    if (!mission_start()) { Serial.println("  no field yet, type: m <width> <height> <points>"); return; }

    float cycles = 0;                                // gait cycles so far, to estimate the time
    for (int i = 0; i < 1000; i++) {                 // limit, so a bug can't leave the robot hanging
        MissionAction a = mission_next_action();
        Position p = mission_get_position();

        if (a.type == ACTION_TURN) {
            Serial.printf("  TURN  %+.0f deg\n", a.value);
            cycles += fabsf(a.value) / GAIT_TURN_DEG_PER_STEP;
        } else if (a.type == ACTION_WALK) {
            Serial.printf("  WALK  %.0f cycles\n", a.value);
            cycles += a.value;
        } else if (a.type == ACTION_PROBE) {
            Serial.printf("  PROBE at (%.2f, %.2f) m\n", p.x_m, p.y_m);
        } else {
            Serial.printf("  DONE  at (%.2f, %.2f) m, %d%% probed, about %.1f min of walking\n",
                          p.x_m, p.y_m, mission_get_completion_pct(), cycles * GAIT_CYCLE_MS / 60000.0f);
            return;
        }
        mission_action_done(a);                      // pretend the robot did it
    }
    Serial.println("  stopped after 1000 actions, something is wrong");
}

static void mission_command(const char *args) {
    float w, h; int n;
    int count = sscanf(args, "%f %f %d", &w, &h, &n);   // how many numbers were typed

    if (count < 2) { mission_dry_run(); return; }

    if (w <= 0 || h <= 0 || w > MAX_FIELD_SIZE_M || h > MAX_FIELD_SIZE_M) {
        Serial.printf("  field must be between 0 and %.0f m per side, got %.1f x %.1f. Try again.\n",
                      MAX_FIELD_SIZE_M, w, h);
        return;
    }
    if (count == 2) {
        Serial.printf("  suggested: %d points (allowed %d-%d). Type 'm %.1f %.1f <points>' to plan.\n",
                      planner_suggest_points(w, h), MIN_SAMPLE_POINTS, MAX_SAMPLE_POINTS, w, h);
        return;
    }
    if (!mission_set_field(w, h, n)) {
        Serial.printf("  points must be %d-%d, got %d. Try again.\n", MIN_SAMPLE_POINTS, MAX_SAMPLE_POINTS, n);
        return;
    }
    Serial.printf("  planned %d points in a %.1f x %.1f m field. Type 'm' for a dry run.\n", n, w, h);
}

static void execute(char *cmd) {
    int i1, i2; float f1, f2;
    RobotState st = sm_get_state();

    switch (cmd[0]) {
    case 'h': if (strncmp(cmd, "help", 4) == 0) help(); else sm_request_home(); break;
    case '?': help(); break;
    case 's': sm_raise_error(ERR_USER_STOP); break;
    case 'r': sm_clear_error(); break;
    case 'p': print_status(); break;
    case 'e':
        if (sscanf(cmd + 1, "%d", &i1) == 1) { stepper_enable_all(i1 != 0); Serial.println(i1 ? "  enabled" : "  disabled"); }
        break;
    case 'j':
        if (sscanf(cmd + 1, "%d %d", &i1, &i2) != 2) break;
        if (st != STATE_INIT && st != STATE_READY) { Serial.println("  jog only in INIT/READY"); break; }
        if (!stepper_is_present(i1)) { Serial.println("  no such motor"); break; }
        stepper_enable_all(true);
        stepper_set_speed(i1, HOMING_SPEED);
        stepper_set_accel(i1, HOMING_ACCEL);
        stepper_move_by(i1, i2);
        break;
    case 'a':
        if (sscanf(cmd + 1, "%d %f", &i1, &f1) != 2) break;
        if (st != STATE_READY) { Serial.println("  needs READY"); break; }
        report(leg_set_motor_angle(i1, f1));
        break;
    case 'f':
        if (sscanf(cmd + 1, "%d %f %f", &i1, &f1, &f2) != 3) break;
        if (st != STATE_READY) { Serial.println("  needs READY"); break; }
        report(leg_set_foot(i1, { f1, f2 }));
        break;
    case 't':
        if (sscanf(cmd + 1, "%d %d", &i1, &i2) == 2) sm_request_leg_test(i1, i2);
        break;
    case 'w':
        if (sscanf(cmd + 1, "%d", &i1) == 1) sm_request_walk(i1);
        break;
    case 'q':
        if (sscanf(cmd + 1, "%f", &f1) == 1) sm_request_turn(f1);
        break;
    case 'd':
{
    int legs[2];
    int n = sscanf(cmd + 1, "%d %d", &legs[0], &legs[1]);   // how many legs were typed
    if (n <= 0) { legs[0] = 3; n = 1; }                       // "d" alone = leg 3
    demo_start(legs, n, 0);                                   // 0 = MISSION_STEPS
    break;
    } 
    case 'x':
        demo_stop();
        break;
    case 'i':
        {Tilt t = imu_get_tilt();
        Serial.printf("  roll=%.1f pitch=%.1f\n", t.roll_deg, t.pitch_deg);
        break;}
    case 'k':
        if (sscanf(cmd + 1, "%f %f", &f1, &f2) == 2) kin_check(f1, f2);
        break;
    case 'm':
        if (st != STATE_INIT && st != STATE_READY) { Serial.println("  mission only in INIT/READY"); break; }
        mission_command(cmd + 1);
        break;
    case 'g': sm_request_mission(); break;
    case 'u':
        if (sscanf(cmd + 1, "%d", &i1) == 1) us_live = (i1 != 0);
        else print_ultrasonic();
        break;
    default:
        Serial.println("  unknown command, type 'help'");
    }
}

void console_init(void) { len = 0; }

void console_update(void) {
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            line[len] = '\0';
            if (len) { Serial.printf("> %s\n", line); execute(line); }
            len = 0;
        } else if (len < sizeof(line) - 1) {
            line[len++] = c;
        }
    }

    if (us_live && millis() - us_last_print >= 200) {
        us_last_print = millis();
        print_ultrasonic();
    }
}
