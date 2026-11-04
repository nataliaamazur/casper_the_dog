/* TEMPORARY TEST for one motor + A4988: one revolution forward, pause, back, pause, repeat.
 * The original main.cpp was:
 *     #include <Arduino.h>
 *     #include "state_machine.h"
 *     void setup() { Serial.begin(115200); sm_init(); }
 *     void loop()  { sm_update(); }
 * (it is also in Git history). Restore it when the state machine exists. */
#include <Arduino.h>
#include "config.h"
#include "stepper.h"
#include "kinematics.h"

/*static const long ONE_REV = (long)STEPS_PER_REV * MICROSTEPPING;

enum Phase { FORWARD, PAUSE_A, BACK, PAUSE_B };
static Phase phase = FORWARD;
static unsigned long t0 = 0;

void setup() {
    Serial.begin(115200);
    delay(1000);
    stepper_init();
    stepper_set_speed(0, 200);      // start slow: steps per second 
    stepper_set_accel(0, 400);
    stepper_enable_all(true);
    Serial.printf("Stepper test: %ld steps = 1 revolution\n", ONE_REV);
    stepper_move_to(0, ONE_REV);
}

void loop() {
    stepper_update();               // must be called very often, never use delay() here

    switch (phase) {
    case FORWARD:
        if (!stepper_is_running(0)) {
            Serial.printf("Forward done, position = %ld\n", stepper_get_position(0));
            t0 = millis(); phase = PAUSE_A;
        }
        break;
    case PAUSE_A:
        if (millis() - t0 > 1000) { stepper_move_to(0, 0); phase = BACK; }
        break;
    case BACK:
        if (!stepper_is_running(0)) {
            Serial.printf("Back done, position = %ld\n", stepper_get_position(0));
            t0 = millis(); phase = PAUSE_B;
        }
        break;
    case PAUSE_B:
        if (millis() - t0 > 1000) { stepper_move_to(0, ONE_REV); phase = FORWARD; }
        break;
    }
} */



const leg_geometry CASPER_LEG = {LEG_MOTOR_SPACING,LEG_UPPER,LEG_LOWER};

void test_kinematics(float target_x, float target_y) {
    Point2D target = { target_x, target_y };
    Serial.print("Target: X="); Serial.print(target.x);
    Serial.print(" Y="); Serial.println(target.y);

    // 1. Test Inverse Kinematics
    joint_angles angles = SOLVE_IK(CASPER_LEG, target);
    
    if (!angles.reachable) {
        Serial.println(" -> Status: UNREACHABLE (Safety Triggered!)\n");
        return;
    }

    // 2. Test Step Conversions
    long steps1 = kin_angle_to_steps(angles.theta_1);
    long steps2 = kin_angle_to_steps(angles.theta_2);
    Serial.print(" -> Steps to Command: M1="); Serial.print(steps1);
    Serial.print(" M2="); Serial.println(steps2);

    // 3. Test Forward Kinematics
    Point2D verified = SOLVE_FK(CASPER_LEG, angles);
    Serial.print(" -> FK Verified: X="); Serial.print(verified.x);
    Serial.print(" Y="); Serial.println(verified.y);
    Serial.println("-------------------------");
}

void setup() {
    Serial.begin(115200);
    delay(2000); // Wait for terminal to open
    
    // Test Case 1: Standard standing pose (straight down)
    test_kinematics(0.0f, 149.0f);
    
    // Test Case 2: Stepping forward
    test_kinematics(30.0f, 140.0f);
    
    // Test Case 3: Intentional failure (too far away)
    test_kinematics(15.0f, 125.0f);
    
    // Test Case 4: Intentional failure (dead zone / too close)
    test_kinematics(40.0f, 100.0f);
}

void loop() {
    // Empty for testing

    // yahooo
}