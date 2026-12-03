//eyo, first cpp for me :D

#include <Arduino.h>


#include "config.h"
#include "soil_sensor.h"

//Remember to set the PIN_SOIL_ADC pin in config.h


namespace {
constexpr int SAMPLE_COUNT = 16; //the amount of samples it ts averiging over when making 1 sample. 

int raw_dry = 2637;
int raw_wet = 0;
bool calibration_set = true;
}

void soil_sensor_init(void) {
    if (PIN_SOIL_ADC < 0) {
        Serial.println("[soil] PIN_SOIL_ADC is not configured");
        return;
    }

    analogReadResolution(12);  // ESP32-S3 ADC readings: 0..4095
    analogSetPinAttenuation(PIN_SOIL_ADC, ADC_11db);
    pinMode(PIN_SOIL_ADC, INPUT);
}

int soil_sensor_read_raw(void) {
    if (PIN_SOIL_ADC < 0) return -1;

    uint32_t total = 0;
    for (int i = 0; i < SAMPLE_COUNT; ++i) {
        total += analogRead(PIN_SOIL_ADC);
    }

    return static_cast<int>(total / SAMPLE_COUNT);
}

float soil_sensor_read_moisture_pct(void) {
    const int raw = soil_sensor_read_raw();

    if (raw < 0 || !calibration_set || raw_dry == raw_wet) {
        return -1.0f;  // Not available until calibrated
    }

    float percent = 100.0f * (raw - raw_dry) / (raw_wet - raw_dry);
    if (percent < 0.0f) percent = 0.0f;
    if (percent > 100.0f) percent = 100.0f;
    return percent;
}

void soil_sensor_set_calibration(int dry, int wet) {
    if (dry == wet) {
        calibration_set = false;
        return;
    }

    raw_dry = dry;
    raw_wet = wet;
    calibration_set = true;
}


