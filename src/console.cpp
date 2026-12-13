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
        "  p                 print motor steps / angles / foot positions / switches\n"
        "  e 0|1             disable / enable motor drivers\n"
        "  j <motor> <steps> jog a motor by raw steps (works un-homed, for calibration)\n"
        "  a <motor> <deg>   move one motor to an absolute joint angle (homed)\n"
        "  f <leg> <x> <y>   move a foot to (x, y) mm, y points down (READY only)\n"
        "  t <leg> <cycles>  step-in-the-air test on one leg (READY only)\n"
        "  k <x> <y>         kinematics check only (IK -> steps -> FK), nothing moves\n"
        "  u                 ultrasonic: print distance and obstacle status once\n"
        "  u 1 / u 0         ultrasonic: start / stop printing it 5x per second");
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
    case 'k':
        if (sscanf(cmd + 1, "%f %f", &f1, &f2) == 2) kin_check(f1, f2);
        break;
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
