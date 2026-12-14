#include <Arduino.h>
#include "state_machine.h"
#include "imu.h"

void setup() {
    Serial.begin(115200);
    delay(1000);

    if (!imu_init()) {
        Serial.println("IMU not found!");
    }
    imu_calibrate();      

    sm_init();
}

void loop() {
    imu_update();        
    sm_update();
}