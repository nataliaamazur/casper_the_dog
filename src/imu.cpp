#include <Arduino.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>


Adafruit_MPU6050 mpu;

void imu_init(){

Serial.begin(115200);
Wire.begin(8, 9);

if (!mpu.begin()) {
    Serial.println("Failed to find MPU");
    while (1) {
      delay(10);
    }
  }
  Serial.println("MPU6050 found!");

mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
mpu.setGyroRange(MPU6050_RANGE_500_DEG);
mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
}

void imu_update(){

sensors_event_t a, g, temp;
mpu.getEvent(&a, &g, &temp);

Serial.print("Accel X: "); Serial.print(a.acceleration.x);
Serial.print("\tY: "); Serial.print(a.acceleration.y);
Serial.print("\tZ: "); Serial.print(a.acceleration.z);

Serial.print("   |   ");

Serial.print("G X: "); Serial.print(g.gyro.x);
Serial.print("\tY: "); Serial.print(g.gyro.y);
Serial.print("\tZ: "); Serial.println(g.gyro.z);


delay(500);


}
