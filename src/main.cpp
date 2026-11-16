#include <Arduino.h>
#include "state_machine.h"
#include "kinematics.h"
#include "types.h"
#include "config.h"
#include "gait.h"
#include "stepper.h"

/* The old one-motor test and the kinematics test are in Git history (commit 1e116f1).
 * The kinematics check is still available from the serial console: "k <x> <y>". */

leg_geometry testLeg {169.37, 101.98, 200};

void setup() {
    Serial.begin(115200);
    delay(1000);
    sm_init();

    stepper_init();
    stepper_enable_all(true);
    gait_init();

}

void loop() {
    sm_update();     /* note: avoid the use of delay() anywhere below this: the steppers need constant run() calls */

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

}



