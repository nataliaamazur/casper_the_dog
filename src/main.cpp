#include <Arduino.h>
#include "state_machine.h"
#include "imu.h"
#include "probe_servo.h"
#include "soil_sensor.h"
#include "WIFI_OTA_comms.h"

void setup() {
    Serial.begin(115200);   //115200 baud

    comms_init();      //for the wifi 
    probe_servo_init(); //initalized seperately, because it's not integrated into the state machine
    soil_sensor_init();
    sm_init();
    imu_calibrate();

}

void loop() {
    static uint32_t last_imu = 0;
    if (millis() - last_imu >= 10) {    // reads the IMU every 10 ms, fast enough to catch the robot tipping, but doesnt slow down the motors
        last_imu = millis();
        imu_update();
    }
    comms_update();   
    sm_update();      
}