#ifndef IMU_H
#define IMU_H

#include <stdbool.h>
#include "types.h"

/* 6-DOF gyro/accelerometer over I2C (SEN0142, check which chip it uses). */

bool  imu_init(void);                 /* false if sensor not found */
void  imu_calibrate(void);            /* robot must stand still; measures offsets */
void  imu_update(void);               /* read sensor + run filter, call every loop */

Tilt  imu_get_tilt(void);             /* roll/pitch in degrees */
float imu_get_heading_deg(void);      /* yaw, integrated from gyro (drifts over time) */
void  imu_reset_heading(void);        /* set current heading to 0 */

#endif
