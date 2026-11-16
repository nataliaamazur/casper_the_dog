#include <Arduino.h>
#include <math.h>
#include "leg.h"
#include "config.h"
#include "kinematics.h"
#include "stepper.h"

static const float D2R = 0.01745329252f;
static const float R2D = 57.2957795131f;

static const leg_geometry GEOM = { LEG_MOTOR_SPACING, LEG_UPPER, LEG_LOWER };

/* ===================== CALIBRATION (TODO: measure on the real robot) =====================
 *
 * Kinematics frame (from kinematics.cpp): motor A at x = -spacing/2, motor B at +spacing/2,
 * y points DOWN towards the ground, angles measured from +x. In the standing pose the
 * upper links cross (that's the scissor): theta_1 ~ 37 deg, theta_2 ~ 143 deg.
 *
 * MOTOR_DIR:  +1 if a positive step count turns the joint towards a LARGER angle, else -1.
 *             Check with the console: "j 0 20" and see which way it turns.
 *             Motors on the right side are usually mirrored -> probably -1 there.
 * LEG_X_SIGN: -1 for legs whose "forward" is the kinematics' -x (mirrored side).
 * HOME_ANGLE: the joint angle at the exact moment the microswitch clicks.
 * HOMING_ANGLE_DIR: which way the joint angle changes when moving towards the switch.
 * MIN/MAX:    safe range of each joint; anything outside is refused.                      */
static const int8_t MOTOR_DIR[NUM_MOTORS]               = { +1, +1,  +1, +1,  +1, +1,  +1, +1 };
static const int8_t LEG_X_SIGN[NUM_LEGS]                = { +1, +1, +1, +1 };
static const float  HOME_ANGLE_DEG[MOTORS_PER_LEG]      = {  17.33f, 162.67f };  /* A, B. TEMPORARY: = standing pose (foot 230 mm below the motors), place the leg there by hand before "h" while no switches are wired */
static const int8_t HOMING_ANGLE_DIR[MOTORS_PER_LEG]    = {  -1,    +1     };
static const float  MIN_ANGLE_DEG[MOTORS_PER_LEG]       = {   0.0f,  90.0f };
static const float  MAX_ANGLE_DEG[MOTORS_PER_LEG]       = {  90.0f, 180.0f };
/* ======================================================================================== */

static bool    homed[NUM_MOTORS];
static Point2D target_foot[NUM_LEGS];

static inline int  motor_of(int leg, int joint) { return leg * MOTORS_PER_LEG + joint; }
static inline int  joint_of(int motor)          { return motor % MOTORS_PER_LEG; }
static inline bool leg_ok(int leg)              { return leg >= 0 && leg < NUM_LEGS; }
static inline bool motor_ok(int m)              { return m >= 0 && m < NUM_MOTORS; }

static long angle_to_motor_steps(int m, float deg) {
    return MOTOR_DIR[m] * kin_angle_to_steps(deg * D2R);
}

static float motor_steps_to_angle(int m, long steps) {
    return kin_steps_to_angle(steps * MOTOR_DIR[m]) * R2D;
}

static bool within_limits(int m, float deg) {
    int j = joint_of(m);
    return deg >= MIN_ANGLE_DEG[j] && deg <= MAX_ANGLE_DEG[j];
}

void leg_init(void) {
    for (int m = 0; m < NUM_MOTORS; m++) homed[m] = false;
    for (int l = 0; l < NUM_LEGS; l++)  target_foot[l] = { LEG_STAND_X_MM, LEG_STAND_Y_MM };
}

const char *leg_result_str(LegResult r) {
    switch (r) {
    case LEG_OK:              return "ok";
    case LEG_ERR_BAD_INDEX:   return "bad leg/motor index";
    case LEG_ERR_NO_MOTOR:    return "motor not configured (pins = -1 in stepper.cpp)";
    case LEG_ERR_NOT_HOMED:   return "not homed";
    case LEG_ERR_UNREACHABLE: return "foot position unreachable";
    case LEG_ERR_JOINT_LIMIT: return "outside joint limits";
    }
    return "?";
}

bool leg_is_present(int leg) {
    return leg_ok(leg) && stepper_is_present(motor_of(leg, JOINT_A))
                       && stepper_is_present(motor_of(leg, JOINT_B));
}

/* Both motors get speed/accel scaled by their share of the distance, so they start
 * and finish together. Otherwise the foot path bends badly on a 5-bar linkage. */
LegResult leg_set_joint_angles(int leg, float a_deg, float b_deg) {
    if (!leg_ok(leg))         return LEG_ERR_BAD_INDEX;
    if (!leg_is_present(leg)) return LEG_ERR_NO_MOTOR;
    int ma = motor_of(leg, JOINT_A), mb = motor_of(leg, JOINT_B);
    if (!homed[ma] || !homed[mb]) return LEG_ERR_NOT_HOMED;
    if (isnan(a_deg) || isnan(b_deg)) return LEG_ERR_UNREACHABLE;
    if (!within_limits(ma, a_deg) || !within_limits(mb, b_deg)) return LEG_ERR_JOINT_LIMIT;

    long ta = angle_to_motor_steps(ma, a_deg);
    long tb = angle_to_motor_steps(mb, b_deg);
    long da = labs(ta - stepper_get_position(ma));
    long db = labs(tb - stepper_get_position(mb));
    long dmax = da > db ? da : db;

    float ra = dmax ? (float)da / dmax : 1.0f;
    float rb = dmax ? (float)db / dmax : 1.0f;
    if (ra < 0.02f) ra = 0.02f;   /* AccelStepper does not like zero speed/accel */
    if (rb < 0.02f) rb = 0.02f;

    stepper_set_speed(ma, LEG_MOVE_SPEED * ra);  stepper_set_accel(ma, LEG_MOVE_ACCEL * ra);
    stepper_set_speed(mb, LEG_MOVE_SPEED * rb);  stepper_set_accel(mb, LEG_MOVE_ACCEL * rb);
    stepper_move_to(ma, ta);
    stepper_move_to(mb, tb);
    return LEG_OK;
}

LegResult leg_set_foot(int leg, Point2D foot) {
    if (!leg_ok(leg)) return LEG_ERR_BAD_INDEX;
    Point2D k = { foot.x * LEG_X_SIGN[leg], foot.y };
    joint_angles ja = SOLVE_IK(GEOM, k);
    if (!ja.reachable) return LEG_ERR_UNREACHABLE;
    LegResult r = leg_set_joint_angles(leg, ja.theta_1 * R2D, ja.theta_2 * R2D);
    if (r == LEG_OK) target_foot[leg] = foot;
    return r;
}

LegResult leg_set_motor_angle(int m, float deg) {
    if (!motor_ok(m))             return LEG_ERR_BAD_INDEX;
    if (!stepper_is_present(m))   return LEG_ERR_NO_MOTOR;
    if (!homed[m])                return LEG_ERR_NOT_HOMED;
    if (!within_limits(m, deg))   return LEG_ERR_JOINT_LIMIT;
    stepper_set_speed(m, LEG_MOVE_SPEED);
    stepper_set_accel(m, LEG_MOVE_ACCEL);
    stepper_move_to(m, angle_to_motor_steps(m, deg));
    return LEG_OK;
}

bool leg_is_moving(int leg) {
    return leg_ok(leg) && (stepper_is_running(motor_of(leg, JOINT_A)) ||
                           stepper_is_running(motor_of(leg, JOINT_B)));
}

float leg_get_motor_angle(int m) {
    return motor_ok(m) ? motor_steps_to_angle(m, stepper_get_position(m)) : NAN;
}

Point2D leg_get_foot(int leg) {
    Point2D p = { NAN, NAN };
    if (!leg_ok(leg)) return p;
    joint_angles ja = { leg_get_motor_angle(motor_of(leg, JOINT_A)) * D2R,
                        leg_get_motor_angle(motor_of(leg, JOINT_B)) * D2R, true };
    p = SOLVE_FK(GEOM, ja);
    p.x *= LEG_X_SIGN[leg];
    return p;
}

Point2D leg_get_target_foot(int leg) {
    return leg_ok(leg) ? target_foot[leg] : Point2D{ NAN, NAN };
}

void leg_set_motor_homed(int m, bool h) { if (motor_ok(m)) homed[m] = h; }
bool leg_is_motor_homed(int m)          { return motor_ok(m) && homed[m]; }

bool leg_is_homed(int leg) {
    return leg_ok(leg) && homed[motor_of(leg, JOINT_A)] && homed[motor_of(leg, JOINT_B)];
}

bool leg_all_present_homed(void) {
    bool any = false;
    for (int m = 0; m < NUM_MOTORS; m++) {
        if (!stepper_is_present(m)) continue;
        any = true;
        if (!homed[m]) return false;
    }
    return any;
}

long leg_motor_home_steps(int m) {
    return motor_ok(m) ? angle_to_motor_steps(m, HOME_ANGLE_DEG[joint_of(m)]) : 0;
}

int leg_motor_homing_dir(int m) {
    return motor_ok(m) ? HOMING_ANGLE_DIR[joint_of(m)] * MOTOR_DIR[m] : 0;
}
