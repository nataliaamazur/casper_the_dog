#ifndef CONFIG_H
#define CONFIG_H

// ---------- Pins (PLACEHOLDERS: fill in once wiring is decided) ----------

#define PIN_STEP_BASE_UNUSED     -1   // per-motor pins live in the arrays below 
#define PIN_MOTOR_ENABLE         -1   // A4988 EN pin (can be shared by all drivers) 
#define PIN_IMU_SDA              13    
#define PIN_IMU_SCL              14    
#define PIN_EXPANDER_SDA        9
#define PIN_EXPANDER_SCL        10
#define SWITCH_EXPANDER_ADDR     0x27
#define PIN_ULTRASONIC_TRIG      1   // HC-SR04 TRIG, direct to the ESP32
#define PIN_ULTRASONIC_ECHO      2  // HC-SR04 ECHO, through a voltage divider (5 V -> 3.3 V)!
#define PIN_SOIL_ADC             8
#define PIN_BATTERY_ADC          -1
#define PIN_PROBE_SERVO          48
#define PIN_BUZZER               -1

/* ---------- Robot structure ---------- */
#define NUM_LEGS                 4
#define MOTORS_PER_LEG           2
#define NUM_MOTORS               (NUM_LEGS * MOTORS_PER_LEG)

/* ---------- Motors ---------- */
#define STEPS_PER_REV            200     // FIT0278 is 1.8 deg 
#define MICROSTEPPING            16      // A4988 MS1-3 setting 
#define CAPSTAN_RATIO            8.0f    // 
#define MAX_STEP_SPEED           (200.0f*MICROSTEPPING) // steps/s 
#define MAX_STEP_ACCEL           (400.0f*MICROSTEPPING) // steps/s^2 

/* ---------- Leg geometry (mm) ---------- */
#define LEG_UPPER        101.98f
#define LEG_LOWER        200.0f
#define LEG_MOTOR_SPACING     0.00f

/* ---------- Homing ---------- */
#define AUTO_HOME_ON_BOOT        0       /* 0 = wait for 'h' on the serial monitor (safer on the bench) */
#define HOMING_SPEED             (50.0f*MICROSTEPPING)  /* steps/s, slow so the switch is not hit hard */
#define HOMING_ACCEL             (600.0f*MICROSTEPPING)  /* steps/s^2 */
#define HOMING_MAX_STEPS         6000     /* give hup if the switch is not found within this travel */
#define HOMING_BACKOFF_STEPS     (10*MICROSTEPPING)      /* move off the switch after it triggers */
#define LIMIT_SWITCH_DEBOUNCE_MS 5


/* ---------- Leg motion ---------- */
#define LEG_STAND_X_MM           0.0f    // standing foot position, leg frame (y points DOWN) 
//#define LEG_STAND_Y_MM           240.0f  
#define LEG_MOVE_SPEED           (300.0f*MICROSTEPPING)  // steps/s of the motor that has furthest to go 
#define LEG_MOVE_ACCEL           (150.0f*MICROSTEPPING) // steps/s^2, same motor 

/* ---------- Gait ---------- */
/*#define STEP_LENGTH_MM           200.0f   //how far one step moves the body 
#define STEP_HEIGHT_MM           10.0f   //how high a foot lifts */
#define GAIT_TURN_DEG_PER_STEP   10.0f //gotta measure from the robot
#define LEG_STAND_Y_MM   240.0f
#define STEP_LENGTH_MM  60.0f    // was 60
#define STEP_HEIGHT_MM   40.0f
#define STEP_TIME_MS       1200 //600                  // time ONE leg spends in the air
#define GAIT_CYCLE_MS       (4 * STEP_TIME_MS)   // the 4 legs lift one after another
#define GAIT_STANCE_PART    0.50f                // always 3 feet down
#define BALANCE_GAIN        0.5f     // mm of correction per degree, per second (start small) 
#define BALANCE_MAX_MM      5.0f    // biggest height change per leg
#define BALANCE_DEADBAND    1.0f     // ignore tilt smaller than this (degrees)

/* ---------- Safety limits ---------- */
#define MAX_TILT_DEG             25.0f
#define OBSTACLE_NEAR_CM         50.0f   // closer than this: obstacle ahead, plan to go around
#define OBSTACLE_BLOCKED_CM      15.0f   // closer than this: stop walking forward
#define OBSTACLE_HYSTERESIS_CM   3.0f    // must move this much further away to leave NEAR/BLOCKED
#define OBSTACLE_CONFIRM_COUNT   2       // readings in a row before the status changes
#define OBSTACLE_AVOID_TURN_DEG  30.0f   // suggested turn to go around (+ = counter-clockwise)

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

#define MISSION_STEPS            12 //for the demo

// ----- Probe
#define PROBE_UP_DEG             0
#define PROBE_DOWN_DEG           90
#define PROBE_TRAVEL_MS          1000

//soil sensor

#define SOIL_RAW_DRY  3000   // sensor in air
#define SOIL_RAW_WET  1300   // sensor in water

/* ---------- WiFi ---------- */
#define WIFI_SSID                "casper-net"
#define WIFI_PASSWORD            "change-me"
#define COMMS_PORT               8080

#endif
