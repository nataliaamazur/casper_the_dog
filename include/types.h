#ifndef TYPES_H
#define TYPES_H

#include <stdint.h>
#include <stdbool.h>

/* Legs and joints. Motor index = leg * MOTORS_PER_LEG + joint. */
typedef enum { LEG_FRONT_LEFT, LEG_FRONT_RIGHT, LEG_REAR_LEFT, LEG_REAR_RIGHT } Leg;
typedef enum { JOINT_A, JOINT_B } Joint;

typedef struct { float x; float y; } Point2D;                    /* mm or m, see each function */
typedef struct { float x_m; float y_m; float heading_deg; } Pose; /* position on the field */
typedef struct { float roll_deg; float pitch_deg; } Tilt;

typedef enum {
    STATE_INIT,
    STATE_HOMING,
    STATE_READY,
    STATE_WALK,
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
    ERR_MOTION_TIMEOUT
} ErrorCode;

typedef struct {
    Pose     pose;          /* where the sample was taken */
    float    moisture_pct;
    uint32_t timestamp_ms;
} SoilSample;

#endif
