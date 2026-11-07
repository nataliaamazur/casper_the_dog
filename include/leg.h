#ifndef LEG_H
#define LEG_H

#include <stdbool.h>
#include "types.h"

/* The bridge between kinematics (mm, radians) and the steppers (steps).
 *
 *   gait / test code --leg_set_foot(leg, x, y)--> IK --> joint angles --> steps --> stepper.cpp
 *
 * It also keeps track of where every motor is: after homing, the step count of a
 * motor IS its absolute joint angle (step 0 = 0 rad in the kinematics frame), so
 * angles and foot position can always be read back from the step counters.
 *
 * Everything takes a leg index (0..NUM_LEGS-1), so the same code drives 1 or 4 legs.
 * Motor index = leg * MOTORS_PER_LEG + joint (JOINT_A = theta_1, JOINT_B = theta_2). */

typedef enum {
    LEG_OK,
    LEG_ERR_BAD_INDEX,
    LEG_ERR_NO_MOTOR,      /* motor pins not configured in stepper.cpp */
    LEG_ERR_NOT_HOMED,
    LEG_ERR_UNREACHABLE,   /* IK says no */
    LEG_ERR_JOINT_LIMIT    /* IK solution is outside the safe joint range */
} LegResult;

void        leg_init(void);
const char *leg_result_str(LegResult r);

/* --- Commands (non-blocking, both motors of the leg arrive at the same time) --- */
LegResult leg_set_foot(int leg, Point2D foot_mm);
LegResult leg_set_joint_angles(int leg, float a_deg, float b_deg);
LegResult leg_set_motor_angle(int motor, float deg);      /* one motor only, for calibration */
bool      leg_is_moving(int leg);
bool      leg_is_present(int leg);                        /* both motors configured */

/* --- Position tracking (read back from the step counters) --- */
float   leg_get_motor_angle(int motor);                   /* degrees */
Point2D leg_get_foot(int leg);                            /* FK of the current angles, mm */
Point2D leg_get_target_foot(int leg);                     /* last commanded foot position */

/* --- Homing support --- */
void leg_set_motor_homed(int motor, bool homed);
bool leg_is_motor_homed(int motor);
bool leg_is_homed(int leg);
bool leg_all_present_homed(void);       /* every configured motor is homed (and at least one exists) */
long leg_motor_home_steps(int motor);   /* step count at the moment its switch triggers */
int  leg_motor_homing_dir(int motor);   /* +1 / -1: which way (in steps) to drive to find the switch */

#endif
