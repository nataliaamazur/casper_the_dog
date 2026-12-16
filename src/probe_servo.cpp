#include <Arduino.h>
#include <ESP32Servo.h>
#include "probe_servo.h"
#include "config.h"

static Servo servo;
static bool  attached   = false;
static bool  is_down    = false;
static unsigned long move_start = 0;


void probe_servo_init(void)
{
    if (PIN_PROBE_SERVO < 0)
    {
        Serial.println("[probe] PIN_PROBE_SERVO is not set in config.h");
        return;
    }   // end of pin check

    servo.setPeriodHertz(50);                  // normal hobby servo
    servo.attach(PIN_PROBE_SERVO, 500, 2400);  // pulse width range in us
    attached = true;

    servo.write(PROBE_UP_DEG);                 // start with the probe up
    is_down    = false;
    move_start = millis();
}   // end of probe_servo_init


void probe_servo_lower(void)
{
    if (!attached) return;

    servo.write(PROBE_DOWN_DEG);
    is_down    = true;
    move_start = millis();
}   // end of probe_servo_lower


void probe_servo_raise(void)
{
    if (!attached) return;

    servo.write(PROBE_UP_DEG);
    is_down    = false;
    move_start = millis();
}   // end of probe_servo_raise


bool probe_servo_is_moving(void)              // true until the servo had time to get there
{
    return attached && (millis() - move_start < PROBE_TRAVEL_MS);
}   // end of probe_servo_is_moving


bool probe_servo_is_down(void)
{
    return is_down;
}   // end of probe_servo_is_down