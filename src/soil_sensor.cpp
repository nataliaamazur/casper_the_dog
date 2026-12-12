#include <Arduino.h>
#include "config.h"
#include "soil_sensor.h"

// Remember to set PIN_SOIL_ADC in config.h
namespace {
constexpr int SAMPLE_COUNT = 16;  // Number of ADC samples averaged per reading
int raw_dry = 2700;
int raw_wet = 0;             // Replace with your actual wet ADC reading
bool calibration_set = true;   // Set true once both dry and wet values are calibrated
}  // namespace

void soil_sensor_init(void) {
  if (PIN_SOIL_ADC < 0) {
    Serial.println("[soil] PIN_SOIL_ADC is not configured");
    return;
  }

  analogReadResolution(12);  // ESP32-S3 ADC readings: 0..4095, but in reality, max readong is around 2660
  analogSetPinAttenuation(PIN_SOIL_ADC, ADC_11db);
  pinMode(PIN_SOIL_ADC, INPUT);
}

int soil_sensor_read_raw(void) {
  if (PIN_SOIL_ADC < 0) {
    return -1;
  }

  uint32_t total = 0;
  for (int i = 0; i < SAMPLE_COUNT; ++i) {
    total += analogRead(PIN_SOIL_ADC);
  }

  return static_cast<int>(total / SAMPLE_COUNT); //averages 16 measuremetns
}

float soil_sensor_read_moisture_pct(void) {
  const int raw = soil_sensor_read_raw();
  if (raw < 0 || !calibration_set || raw_wet == raw_dry) {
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

void send_moisture_reading(void) {
  const int raw = soil_sensor_read_raw();
  if (raw < 0) {
    Serial.println("[soil] Raw ADC unavailable");
    return;
  }

  if (!calibration_set || raw_wet == raw_dry) {
    Serial.print("Raw ADC: ");
    Serial.print(raw);
    Serial.println(" | Moisture: Set RAW_DRY and RAW_WET first");
    return;
  }

  float percent = 100.0f * (raw - raw_dry) / (raw_wet - raw_dry);
  if (percent < 0.0f) percent = 0.0f;
  if (percent > 100.0f) percent = 100.0f;

  Serial.print("Raw ADC: ");
  Serial.print(raw);
  Serial.print(" | Moisture: ");
  Serial.print(percent, 1);
  Serial.println("%");
}