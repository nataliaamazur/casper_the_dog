#include <Arduino.h>
#include "state_machine.h"
#include "kinematics.h"
#include "types.h"
#include "config.h"
#include "gait.h"
#include "stepper.h"

/* The old one-motor test and the kinematics test are in Git history (commit 1e116f1).
 * The kinematics check is still available from the serial console: "k <x> <y>". */

/* 0 = normal: only the state machine runs, control the leg from the serial monitor
 *     (h = home, t 0 1 = rectangle step test, s = stop, help = all commands).
 * 1 = gait test: the gait drives motors 0 and 1 directly from power-up.
 *     WARNING: no homing, no joint limits, no MOTOR_DIR, starts moving immediately. */
#define RUN_GAIT_TEST 0

#if RUN_GAIT_TEST
leg_geometry testLeg {169.37, 101.98, 200};
#endif

void setup() {
    Serial.begin(115200);
    delay(1000);
    sm_init();

#if RUN_GAIT_TEST
    stepper_init();
    stepper_enable_all(true);
    gait_init();
#endif
}

void loop() {
    sm_update();     /* note: avoid the use of delay() anywhere below this: the steppers need constant run() calls */

#if RUN_GAIT_TEST
    Point2D teamA, teamB;

    gait_update(teamA, teamB);

    joint_angles test_angles = SOLVE_IK(testLeg, teamA);

    if (test_angles.reachable){

        long m1_steps = kin_angle_to_steps(test_angles.theta_1);
        long m2_steps = kin_angle_to_steps(test_angles.theta_2);

        stepper_move_to(0,m1_steps);
        stepper_move_to(1,m2_steps);
    }

    stepper_update();
#endif
}
