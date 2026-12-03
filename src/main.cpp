#include <Arduino.h>
#include "state_machine.h"

/* The old one-motor test and the kinematics test are in Git history (commit 1e116f1).
 * The kinematics check is still available from the serial console: "k <x> <y>". */
/*
void setup() {
    Serial.begin(115200);
    delay(1000);
    sm_init();
}

void loop() {
    sm_update();     //note: avoid the use of delay() anywhere below this: the steppers need constant run() calls 
}

*/

#include <Arduino.h>

#include "soil_sensor.h"

void setup() {
    Serial.begin(115200);
    delay(1000);

    soil_sensor_init();
    Serial.println("SEN0308 raw ADC test");
}

void loop() {
    const int raw = soil_sensor_read_raw();
    const float percentage = soil_sensor_read_moisture_pct();
    Serial.printf("raw ADC: %d\n", raw);
    Serial.printf("percentage: %.1f\n", percentage);
    delay(1000);
}

