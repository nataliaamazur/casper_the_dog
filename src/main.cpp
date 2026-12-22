#include <Arduino.h>
#include "state_machine.h"
#include "imu.h"
#include <Wire.h>
#include "limit_switch.h"
#include "probe_servo.h"
#include "soil_sensor.h"
#include "config.h"
#include "WIFI_OTA_comms.h"
#include "console.h"

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MCP23X17.h>

void setup() {
    Serial.begin(115200);

    console_init();
    comms_init();      //for the wifi 
    probe_servo_init();
    sm_init();

}

void loop() {
    console_update();  
    comms_update();   
    sm_update();      

}