#ifndef TYPES_H
#define TYPES_H

#include <stdint.h>
#include <stdbool.h>

/* Legs and joints. Motor index = leg * MOTORS_PER_LEG + joint. */
typedef enum { FRONT_LEFT, FRONT_RIGHT, BACK_LEFT, BACK_RIGHT } Leg;
typedef enum { JOINT_A, JOINT_B } Joint;

typedef struct { float x; float y; } Point2D;    // mm or m, see each function 
typedef struct {float theta_1; float theta_2; bool reachable;} joint_angles;  //the angle each motor needs to be + check if possible              
typedef struct { float x_m; float y_m; float heading_deg; } Position; // position on the field 
typedef struct { float roll_deg; float pitch_deg; } Tilt;

typedef enum {
    STATE_INIT,
    STATE_HOMING,
    STATE_READY,
    STATE_WALK,
    STATE_AVOID,
    STATE_PROBE,
    STATE_FINISH,
    STATE_ERROR
} RobotState;

typedef enum {
    ERR_NONE,
    ERR_LOW_BATTERY,
    ERR_TILT_EXCEEDED,
    ERR_WIFI_LOST,
    ERR_IMU_FAIL,
    ERR_HOMING_FAIL,
    ERR_OBSTACLE_BLOCKED,
    ERR_SOIL_SENSOR,
    ERR_MOTION_TIMEOUT,
    ERR_LEG_COMMAND,        // a leg target was unreachable / outside joint limits 
    ERR_USER_STOP,          // emergency stop from the serial console or the PC 
    ERR_SWITCH_EXPANDER     // the MCP23017 with the limit switches does not answer
} ErrorCode;

typedef struct {
    Position     position;          /* where the sample was taken */
    float    moisture_pct;
    uint32_t timestamp_ms;
} SoilSample;

#endif
