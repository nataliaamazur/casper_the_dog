/* FAKE hardware for the laptop simulation: replaces stepper.cpp, limit_switch.cpp
 * and the Arduino core. Implements the same headers, so leg.cpp, homing.cpp,
 * state_machine.cpp and console.cpp compile unchanged.
 *
 * Each motor has a TRUE position (where it physically is) and a COUNTER (what the
 * robot code believes, i.e. AccelStepper's currentPosition). Before homing they
 * disagree; homing should make them agree. The switch is pressed when the true
 * position reaches the motor's home step count. Motion follows a trapezoidal
 * speed profile like AccelStepper (max speed + acceleration). */

#include <Arduino.h>
#include <string>
#include <deque>
#include "sim.h"
#include "config.h"
#include "stepper.h"
#include "limit_switch.h"
#include "leg.h"
#include "ultrasonic.h"
#include "imu.h"

SimSerial Serial;

static double sim_time_s = 0.0;
uint32_t millis(void)      { return (uint32_t)(sim_time_s * 1000.0); }
void     delay(uint32_t ms) { sim_advance(ms / 1000.0f); }

/* ---------------- fake serial input ---------------- */
static std::deque<char> rx;
int SimSerial::available(void) { return (int)rx.size(); }
int SimSerial::read(void) {
    if (rx.empty()) return -1;
    char c = rx.front(); rx.pop_front(); return c;
}
void sim_feed_command(const char *line) {
    for (const char *p = line; *p; p++) rx.push_back(*p);
    rx.push_back('\n');
}

/* ---------------- fake motors ---------------- */
struct SimMotor {
    bool   present;
    double pos;          /* true position in steps (continuous) */
    long   offset;       /* counter = true + offset */
    long   target;       /* in counter units */
    double v;            /* steps/s, signed */
    float  vmax, accel;
};
static SimMotor mot[NUM_MOTORS];

static bool ok(int m) { return m >= 0 && m < NUM_MOTORS && mot[m].present; }
static long true_steps(int m) { return lround(mot[m].pos); }
static long counter(int m)    { return true_steps(m) + mot[m].offset; }

void sim_init(void) { sim_init_motors(SIM_FIRST_MOTOR, SIM_LAST_MOTOR); }

void sim_init_motors(int first, int last) {
    for (int m = 0; m < NUM_MOTORS; m++) {
        SimMotor &s = mot[m];
        s.present = (m >= first && m <= last);
        /* true position: a bit away from the switch, counter starts at 0 (unknown) */
        s.pos    = leg_motor_home_steps(m) - leg_motor_homing_dir(m) * SIM_START_OFFSET_STEPS;
        s.offset = -lround(s.pos);
        s.target = 0;
        s.v = 0; s.vmax = MAX_STEP_SPEED; s.accel = MAX_STEP_ACCEL;
    }
}

long sim_true_steps(int m) { return (m >= 0 && m < NUM_MOTORS) ? true_steps(m) : 0; }

void sim_advance(float dt) {
    for (int m = 0; m < NUM_MOTORS; m++) {
        SimMotor &s = mot[m];
        if (!s.present) continue;
        double togo = (double)s.target - (s.pos + s.offset);
        if (fabs(togo) < 0.5 && fabs(s.v) * dt < 1.0) { s.pos = s.target - s.offset; s.v = 0; continue; }
        double dir  = togo > 0 ? 1.0 : -1.0;
        double vdes = dir * fmin(s.vmax, sqrt(2.0 * s.accel * fabs(togo)));   /* brake in time */
        double dv   = s.accel * dt;
        if (s.v < vdes) s.v = fmin(s.v + dv, vdes); else s.v = fmax(s.v - dv, vdes);
        double step = s.v * dt;
        if (fabs(step) >= fabs(togo) && step * togo > 0) { s.pos = s.target - s.offset; s.v = 0; }
        else s.pos += step;
    }
    sim_time_s += dt;
}

/* ---- stepper.h, same behaviour as stepper.cpp/AccelStepper ---- */
void stepper_init(void) {}
void stepper_enable_all(bool) {}
void stepper_update(void) {}                         /* physics runs in sim_advance() */
void stepper_set_speed(int m, float v)  { if (ok(m)) mot[m].vmax = v; }
void stepper_set_accel(int m, float a)  { if (ok(m)) mot[m].accel = a; }
void stepper_move_to(int m, long t)     { if (ok(m)) mot[m].target = t; }
void stepper_move_by(int m, long d)     { if (ok(m)) mot[m].target = counter(m) + d; }
bool stepper_is_running(int m)          { return ok(m) && mot[m].target != counter(m); }
bool stepper_all_idle(void) {
    for (int m = 0; m < NUM_MOTORS; m++) if (stepper_is_running(m)) return false;
    return true;
}
bool stepper_is_present(int m)          { return ok(m); }
long stepper_get_position(int m)        { return ok(m) ? counter(m) : 0; }
void stepper_set_zero(int m)            { stepper_set_position(m, 0); }
void stepper_set_position(int m, long steps) {      /* AccelStepper::setCurrentPosition: also stops */
    if (!ok(m)) return;
    mot[m].pos = true_steps(m);
    mot[m].offset = steps - true_steps(m);
    mot[m].target = steps;
    mot[m].v = 0;
}
void stepper_stop_all(void) {
    for (int m = 0; m < NUM_MOTORS; m++) if (ok(m)) stepper_set_position(m, counter(m));
}

// ---- limit_switch.h: fold switch pressed once the true position reaches it, no stretch switch ---- 
bool limit_switch_init(void) { return true; }
void limit_switch_update(void) {}
bool limit_switch_is_present(int m, SwitchEnd e) { return ok(m) && e == SWITCH_FOLD; }
bool limit_switch_is_pressed(int m, SwitchEnd e) {
    if (!ok(m) || e != SWITCH_FOLD) return false;
    long past = (true_steps(m) - leg_motor_home_steps(m)) * leg_motor_homing_dir(m);
    return past >= 0;
}
const char *limit_switch_end_str(SwitchEnd e) { return e == SWITCH_FOLD ? "fold" : "stretch"; }

// ---- ultrasonic.h: fake sensor, fed by the 3D simulation ----
// Works like ultrasonic.cpp: each reading goes into a median filter of the last 5,
// and "no echo" (-1) counts as very far away.
static const int US_MEDIAN_N = 5;
static bool          us_on = false;
static float         us_hist[US_MEDIAN_N] = { -1, -1, -1, -1, -1 };
static int           us_pos   = 0;
static float         us_raw   = -1.0f;
static float         us_filt  = -1.0f;
static unsigned long us_count = 0;

void sim_enable_ultrasonic(bool on) { us_on = on; }

void sim_ultrasonic_reading(float cm) {
    us_raw = cm;
    us_hist[us_pos] = cm;
    us_pos = (us_pos + 1) % US_MEDIAN_N;

    float v[US_MEDIAN_N];                                       // sorted copy, -1 -> very far
    for (int i = 0; i < US_MEDIAN_N; i++) v[i] = us_hist[i] < 0 ? 1e9f : us_hist[i];
    for (int i = 1; i < US_MEDIAN_N; i++)
        for (int j = i; j > 0 && v[j - 1] > v[j]; j--) { float t = v[j]; v[j] = v[j - 1]; v[j - 1] = t; }
    float m = v[US_MEDIAN_N / 2];
    us_filt = m > 400.0f ? -1.0f : m;
    us_count++;
}

void  ultrasonic_init(void) {}
void  ultrasonic_update(void) {}                                // readings come from sim_ultrasonic_reading()
bool  ultrasonic_is_present(void) { return us_on; }
float ultrasonic_get_distance_cm(void) { return us_filt; }
float ultrasonic_get_raw_cm(void) { return us_raw; }
unsigned long ultrasonic_get_count(void) { return us_count; }

// ---- imu.h: fake IMU, the 3D simulation sets the values with sim_set_imu() ----
// The one-leg simulation never calls it, so there the robot always looks level.
static float imu_roll = 0, imu_pitch = 0, imu_heading = 0, imu_heading_zero = 0;

void sim_set_imu(float roll_deg, float pitch_deg, float heading_deg) {
    imu_roll = roll_deg;  imu_pitch = pitch_deg;  imu_heading = heading_deg;
}

bool  imu_init(void)      { return true; }
void  imu_calibrate(void) {}
void  imu_update(void)    {}
Tilt  imu_get_tilt(void)  { Tilt t; t.roll_deg = imu_roll; t.pitch_deg = imu_pitch; return t; }
float imu_get_heading_deg(void) { return imu_heading - imu_heading_zero; }
void  imu_reset_heading(void)   { imu_heading_zero = imu_heading; }
