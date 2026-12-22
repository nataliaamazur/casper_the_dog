#ifndef IMU_H
#define IMU_H

#include <stdbool.h>
#include "types.h"

bool imu_is_ok(void); //for demo

bool  imu_init(void);                 /* false if sensor not found */
void  imu_calibrate(void);            /* robot must stand still; measures offsets */
void  imu_update(void);               /* read sensor + run filter, call every loop */

Tilt  imu_get_tilt(void);             /* roll/pitch in degrees */
float imu_get_heading_deg(void);      /* yaw, integrated from gyro (drifts over time) */
void  imu_reset_heading(void);        /* set current heading to 0 */

#endif
