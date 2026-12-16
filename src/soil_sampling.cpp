#include "soil_sampling.h"

#include <Arduino.h>

#include "probe_servo.h"
#include "soil_sensor.h"

namespace {
enum class SampleState {
  IDLE,
  LOWERING,
  WAITING,
  MEASURING,
  RAISING,
  DONE,
  FAILED
};

SampleState state = SampleState::IDLE;
unsigned long wait_start_ms = 0;
constexpr unsigned long SETTLE_TIME_MS = 500;
SoilSample last_sample{};
}  // namespace

void soil_sampling_start(void) {
  last_sample = SoilSample{};
  probe_servo_lower();
  state = SampleState::LOWERING;
}

void soil_sampling_update(void) {
  switch (state) {
    case SampleState::IDLE:
    case SampleState::DONE:
    case SampleState::FAILED:
      break;

    case SampleState::LOWERING:
      if (!probe_servo_is_moving()) {
        if (probe_servo_is_down()) {
          wait_start_ms = millis();
          state = SampleState::WAITING;
        } else {
          state = SampleState::FAILED;
        }
      }
      break;

    case SampleState::WAITING:
      if (millis() - wait_start_ms >= SETTLE_TIME_MS) {
        state = SampleState::MEASURING;
      }
      break;

    case SampleState::MEASURING: {
          const int raw = soil_sensor_read_raw();
          const float pct = soil_sensor_read_moisture_pct();
          if (raw < 0 || pct < 0.0f) {
            state = SampleState::FAILED;
          } else {
            last_sample.moisture_pct = pct;
            last_sample.timestamp_ms = millis();
            probe_servo_raise();
            state = SampleState::RAISING;
          }
          break;
        }

    case SampleState::RAISING:
      if (!probe_servo_is_moving()) {
        state = SampleState::DONE;
      }
      break;
  }
}

bool soil_sampling_is_done(void) {
  return state == SampleState::DONE;
}

bool soil_sampling_has_failed(void) {
  return state == SampleState::FAILED;
}

SoilSample soil_sampling_get_result(void) {
  return last_sample;
}