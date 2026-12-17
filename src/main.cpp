#include <Arduino.h>
#include "state_machine.h"
#include "imu.h"
#include <Wire.h>
#include "limit_switch.h"
#include "probe_servo.h"
#include "soil_sensor.h"
#include "config.h"

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MCP23X17.h>

void setup() {
    Serial.begin(115200);
    delay(1000);

    if (!imu_init()) Serial.println("No IMU");
    limit_switch_init();

    probe_servo_init();
    soil_sensor_init();


    imu_calibrate();      
    sm_init();
}

void loop() {
    static uint32_t last_imu = 0;
    if (millis() - last_imu >= 10) //so that the imu updates every 10ms instead of very loop
    {
        last_imu = millis();
        imu_update();
    }   

    sm_update();
}

//servo code

/*

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.printf("servo pin = %d\n", PIN_PROBE_SERVO);
    probe_servo_init();
}

void loop() {
    probe_servo_lower();  Serial.println("down");  delay(5000);
    probe_servo_raise();  Serial.println("up");    delay(5000);
}
*/




/*
#include <Arduino.h>
#include "config.h"
#include "soil_sensor.h"

void setup() {
    Serial.begin(115200);
    delay(1000);
    soil_sensor_init();
    //soil_sensor_set_calibration(SOIL_RAW_DRY, SOIL_RAW_WET);
    Serial.println("soil sensor test");
    Serial.println(PIN_SOIL_ADC);
}

void loop() {
    int   raw = soil_sensor_read_raw();
    float pct = soil_sensor_read_moisture_pct();
    Serial.printf("raw=%d  moisture=%.0f %%\n", raw, pct);
    delay(1000);
}
*/


/*void loop() {
    imu_update();        
    sm_update();
}*/

//clock test
/*void setup() {
    Serial.begin(115200);
    delay(1000);
    bool ok = ledcAttach(9, 100000, 1);
    ledcWrite(9, 1);
    Serial.println(ok ? "clock on" : "ledcAttach FAILED");
}

void loop() {}*/

//expander test

/*const uint8_t ADDR = 0x27;

uint8_t writeReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(ADDR);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission();          // 0 = OK
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    Wire.begin(9, 10);                       // SDA, SCL
    Wire.setClock(100000);                   // slow and safe
     Serial.println("scanning...");
    for (uint8_t a = 1; a < 127; a++) {
        Wire.beginTransmission(a);
        if (Wire.endTransmission() == 0) Serial.printf("  found 0x%02X\n", a);
    }

    Serial.printf("IODIRA  -> %d\n", writeReg(0x00, 0xFF));   // port A all inputs
    Serial.printf("IODIRB  -> %d\n", writeReg(0x01, 0xFF));   // port B all inputs
    Serial.printf("GPPUA   -> %d\n", writeReg(0x0C, 0xFF));   // pull-ups on
    Serial.printf("GPPUB   -> %d\n", writeReg(0x0D, 0xFF));
}

void loop() {
    static uint32_t last = 0;
    if (millis() - last < 500) return;
    last = millis();

    Wire.beginTransmission(ADDR);
    Wire.write(0x12);                        // GPIOA (then GPIOB)
    uint8_t err = Wire.endTransmission(false);
    uint8_t n = Wire.requestFrom(ADDR, (uint8_t)2);
    if (err || n != 2) { Serial.printf("read failed, err=%d got=%d\n", err, n); return; }
    uint8_t a = Wire.read(), b = Wire.read();
    Serial.printf("A=%02X B=%02X\n", a, b);  // FF FF = nothing pressed
}*/