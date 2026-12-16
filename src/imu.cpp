#include <Arduino.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>
#include "imu.h"
#include "config.h"

static Adafruit_MPU6050 mpu;

static const float ALPHA = 0.98f;      

static float roll  = 0.0f;             //degrees
static float pitch = 0.0f;
static float yaw   = 0.0f;

static bool imu_ok = false;

static float gx_off = 0.0f, gy_off = 0.0f, gz_off = 0.0f;   //gyro offsets (rad/s)

static unsigned long last_us = 0;


bool imu_init(void)
{
    Wire.begin(PIN_IMU_SDA, PIN_IMU_SCL);
    Wire.beginTransmission(0x68);
    Wire.write(0x75);                       // WHO_AM_I register
    Wire.endTransmission(false);
    Wire.requestFrom(0x68, 1);
    Serial.printf("IMU id = 0x%02X\n", Wire.read());

    if (!mpu.begin())
    {
        imu_ok = false;
        return false;          // stop here, don't call mpu.set... below
    } 

    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

    last_us = micros();
    imu_ok = true;
    return true;

} 


void imu_calibrate(void)               //robot must stand still
{

      if (!imu_ok) return;
    const int N = 500;
    float sx = 0, sy = 0, sz = 0;

    for (int i = 0; i < N; i++)
    {
        sensors_event_t a, g, t;
        mpu.getEvent(&a, &g, &t);

        sx += g.gyro.x;
        sy += g.gyro.y;
        sz += g.gyro.z;

        delay(2);                      //only runs once at startup
    } 

    gx_off = sx / N;
    gy_off = sy / N;
    gz_off = sz / N;

    //start the angles from the accelerometer so they don't slowly settle
    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);

    roll  = atan2f(a.acceleration.y, a.acceleration.z) * RAD_TO_DEG;
    pitch = atan2f(-a.acceleration.x, sqrtf(a.acceleration.y * a.acceleration.y + a.acceleration.z * a.acceleration.z)) * RAD_TO_DEG;
    last_us = micros();

} 


void imu_update(void)                  //call every loop, no delay
{

      if (!imu_ok) return;

    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);

    unsigned long now = micros();
    float dt = (now - last_us) * 1e-6f;   //seconds
    last_us = now;

    if (dt > 0.1f) dt = 0.0f;          

    //tilt from the accelerometer
    float acc_roll  = atan2f(a.acceleration.y, a.acceleration.z) * RAD_TO_DEG;
    float acc_pitch = atan2f(-a.acceleration.x, sqrtf(a.acceleration.y * a.acceleration.y + a.acceleration.z * a.acceleration.z)) * RAD_TO_DEG;

    //gyro rates in deg/s, offsets removed 
    float rate_x = (g.gyro.x - gx_off) * RAD_TO_DEG;
    float rate_y = (g.gyro.y - gy_off) * RAD_TO_DEG;
    float rate_z = (g.gyro.z - gz_off) * RAD_TO_DEG;



    //complementary filter - gyro for fast moves, accel to stop drift
    roll  = ALPHA * (roll  + rate_x * dt) + (1.0f - ALPHA) * acc_roll;
    pitch = ALPHA * (pitch + rate_y * dt) + (1.0f - ALPHA) * acc_pitch;

    yaw += rate_z * dt;                //gyro only, drifts over time

  

}


Tilt imu_get_tilt(void)
{
    Tilt tl;
    tl.roll_deg  = roll;
    tl.pitch_deg = pitch;
    return tl;

} 


float imu_get_heading_deg(void) { return yaw; }

void  imu_reset_heading(void)   { yaw = 0.0f; }

bool imu_is_ok(void)
{
    return imu_ok;
}  
