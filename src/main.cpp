#include <Arduino.h>
#include "state_machine.h"
#include "imu.h"
#include <Wire.h>
#include "limit_switch.h"

void setup() {
    Serial.begin(115200);
    delay(1000);

    if (!imu_init()) Serial.println("No IMU");
    limit_switch_init();

        Serial.println("scan IMU bus");
    for (uint8_t a = 1; a < 127; a++) {
        Wire.beginTransmission(a);
        if (Wire.endTransmission() == 0) Serial.printf("  found 0x%02X\n", a);
    }

    Serial.println("scan expander bus");
    for (uint8_t a = 1; a < 127; a++) {
        Wire1.beginTransmission(a);
        if (Wire1.endTransmission() == 0) Serial.printf("  found 0x%02X\n", a);
    }

    while (true) delay(1000);

    imu_calibrate();
    sm_init();
}



void loop() {
    imu_update();        
    sm_update();
}