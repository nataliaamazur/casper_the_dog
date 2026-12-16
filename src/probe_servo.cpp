#include "probe_servo.h"

#include <Arduino.h>
#include <ESP32Servo.h>

#include "config.h"

namespace {
Servo probe_servo;

constexpr int ANGLE_UP = 0;
constexpr int ANGLE_DOWN = 180;
constexpr unsigned long TRAVEL_TIME_MS = 800;

bool is_moving = false;
bool is_down = false;
unsigned long move_start_ms = 0;

void start_move(int target_angle, bool target_down_state) {
  probe_servo.write(target_angle);
  move_start_ms = millis();
  is_moving = true;
  is_down = target_down_state;
}

void update_move_state() {
  if (is_moving && (millis() - move_start_ms >= TRAVEL_TIME_MS)) {
    is_moving = false;
  }
}
}  // namespace

void probe_servo_init(void) {
  // Optional: ESP32Servo allocates PWM timers automatically on ESP32-S3
  probe_servo.attach(PIN_PROBE_SERVO);
  probe_servo.write(ANGLE_UP);
  is_moving = false;
  is_down = false;
}

void probe_servo_lower(void) {
  update_move_state();
  if (!is_down || is_moving) {
    start_move(ANGLE_DOWN, true);
  }
}

void probe_servo_raise(void) {
  update_move_state();
  if (is_down || is_moving) {
    start_move(ANGLE_UP, false);
  }
}

bool probe_servo_is_moving(void) {
  update_move_state();
  return is_moving;
}

bool probe_servo_is_down(void) {
  update_move_state();
  return !is_moving && is_down;
}