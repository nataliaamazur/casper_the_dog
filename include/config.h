#ifndef CONFIG_H
#define CONFIG_H

// ---------- Pins (-1 means not wired and gets skipped by the code) ----------

#define PIN_MOTOR_ENABLE         -1   // A4988 EN pin (can be shared by all drivers), lets the code switch off all motors' current in case of error
#define PIN_IMU_SDA              13    
#define PIN_IMU_SCL              14    
#define PIN_EXPANDER_SDA        9
#define PIN_EXPANDER_SCL        10
#define SWITCH_EXPANDER_ADDR     0x20   //address of the expander
#define PIN_ULTRASONIC_TRIG      1   // HC-SR04 TRIG, direct to the ESP32
#define PIN_ULTRASONIC_ECHO      2   // HC-SR04 ECHO
#define PIN_SOIL_ADC             8
#define PIN_BATTERY_ADC          -1    //planned but unused
#define PIN_PROBE_SERVO          48

/* ---------- Robot structure ---------- */
#define NUM_LEGS                 4
#define MOTORS_PER_LEG           2
#define NUM_MOTORS               (NUM_LEGS * MOTORS_PER_LEG)

/* ---------- Motors ---------- */
#define STEPS_PER_REV            200     // motor turns 1.8 deg per step
#define MICROSTEPPING            16      // A4988 MS1-3 setting 
#define CAPSTAN_RATIO            8.0f     
#define MAX_STEP_SPEED           (200.0f*MICROSTEPPING) // steps/s 
#define MAX_STEP_ACCEL           (400.0f*MICROSTEPPING) // steps/s^2 

/* ---------- Leg geometry (mm) ---------- */
#define LEG_UPPER        101.98f
#define LEG_LOWER        200.0f
#define LEG_MOTOR_SPACING     0.0f

/* ---------- Homing ---------- */
#define AUTO_HOME_ON_BOOT        0       /* 0 = wait for 'h' on the serial monitor (safer on the bench) */
#define HOMING_SPEED             (50.0f*MICROSTEPPING)  /* steps/s, slow so the switch is not hit hard */
#define HOMING_ACCEL             (600.0f*MICROSTEPPING)  /* steps/s^2 */
#define HOMING_MAX_STEPS         4000     /* give hup if the switch is not found within this travel */
#define HOMING_BACKOFF_STEPS     (10*MICROSTEPPING)      /* move off the switch after it triggers */
#define LIMIT_SWITCH_DEBOUNCE_MS 5


/* ---------- Leg motion ---------- */
#define LEG_STAND_X_MM           0.0f    // standing foot position, leg frame (y points DOWN) 
#define LEG_STAND_Y_MM           280.0f  
#define LEG_MOVE_SPEED           (300.0f*MICROSTEPPING)  // steps/s of the motor that has furthest to go 
#define LEG_MOVE_ACCEL           (1000.0f*MICROSTEPPING) // steps/s^2, same motor 

/* ---------- Gait ---------- */
#define STEP_LENGTH_MM           40.0f   /* how far one step moves the body */
#define STEP_HEIGHT_MM           20.0f   /* how high a foot lifts */
#define GAIT_TURN_DEG_PER_STEP   5.0f //gotta measure from the robot
#define STEP_TIME_MS        1200                 // time ONE leg spends in the air (600 was too fast for the motors)
#define GAIT_CYCLE_MS       (4 * STEP_TIME_MS)   // the 4 legs lift one after another
#define GAIT_STANCE_PART    0.75f                // always 3 feet down
#define BALANCE_GAIN        0.0f     // mm of correction per degree, per second (start small) 
#define BALANCE_MAX_MM      5.0f    // biggest height change per leg
#define BALANCE_DEADBAND    1.0f     // ignore tilt smaller than this (degrees)

/* ---------- Safety limits ---------- */
#define MAX_TILT_DEG             25.0f
#define OBSTACLE_NEAR_CM         30.0f   // closer than this: obstacle ahead, plan to go around
#define OBSTACLE_BLOCKED_CM      15.0f   // closer than this: stop walking forward
#define OBSTACLE_HYSTERESIS_CM   3.0f    // must move this much further away to leave NEAR/BLOCKED
#define OBSTACLE_CONFIRM_COUNT   2       // readings in a row before the status changes
// Going around an obstacle: turn away until clear, walk out sideways, turn back to the
// old heading, walk past it, and only then let the mission turn towards the point.
// The robot only turns when the obstacle is far enough from the 1 m body.
#define ROBOT_LENGTH_MM          1000.0f // whole body, front to back
#define ROBOT_WIDTH_MM           370.0f  // feet to feet, side to side
#define AVOID_SIDE_MM            500.0f  // how far to move sideways, away from the line to the obstacle
#define AVOID_SIDE_MIN_MM        350.0f  // less room than this to the side: can't get round -> ERROR
#define AVOID_PASS_MM            (ROBOT_LENGTH_MM + 500.0f)   // walk this far past it, so the back end is clear too
#define AVOID_SETTLE_MS          400     // wait after a move so the ultrasonic gets fresh readings
#define AVOID_MAX_TURN_DEG       360.0f  // turned all the way round and still blocked -> ERROR
#define OBSTACLE_AVOID_TURN_DEG  45.0f   // size of each turn while looking for a free way
// The robot goes around on the side with more room and never leaves the field. Its centre
// stays this far from the edges: half the body plus a margin, so the body stays inside too.
#define FIELD_EDGE_MARGIN_MM     50.0f
#define FIELD_KEEP_SIDE_MM       (ROBOT_WIDTH_MM / 2.0f + FIELD_EDGE_MARGIN_MM)    // walking sideways
#define FIELD_KEEP_AHEAD_MM      (ROBOT_LENGTH_MM / 2.0f + FIELD_EDGE_MARGIN_MM)   // walking forwards

/* ---------- Ultrasonic ---------- */
#define ULTRASONIC_PERIOD_MS     60      // time between measurements (datasheet: > 60 ms)
#define BATTERY_LOW_VOLTAGE      6.4f    // TODO: depends on battery 
#define WIFI_LOST_TIMEOUT_MS     5000

/* ---------- Mission ---------- */
#define MAX_FIELD_SIZE_M         4.0f
#define MIN_SAMPLE_POINTS        2
#define MAX_SAMPLE_POINTS        25
#define SAMPLE_CELL_SIZE_M       1.0f    // accuracy of 1 m^2 
#define WALK_MM_PER_CYCLE        (STEP_LENGTH_MM / GAIT_STANCE_PART)  
#define ARRIVE_DISTANCE_M        0.10f   // this close to a point counts as "there"
#define MIN_TURN_DEG             (0.6f * GAIT_TURN_DEG_PER_STEP)  // ignore smaller direction errors
#define MAX_WALK_M               0.5f    // walk at most this far before checking the direction again
#define PROBE_TIME_MS            2000    // how long the robot stands still at a point (until the real probe code exists)

// ----- Probe
#define PROBE_UP_DEG             0
#define PROBE_DOWN_DEG           180
#define PROBE_TRAVEL_MS          5000

//soil sensor
#define SOIL_RAW_DRY  3000   // sensor in air
#define SOIL_RAW_WET  1300   // sensor in water

/* ---------- WiFi ---------- */
#define WIFI_SSID                "casper-net"
#define WIFI_PASSWORD            "change-me"
#define COMMS_PORT               8080

#endif
