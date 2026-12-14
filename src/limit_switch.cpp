#include <Arduino.h>
#include "limit_switch.h"
#include "config.h"
#include <Adafruit_MCP23X17.h>

/* One microswitch per motor, same index as the motors. -1 = not wired yet.
 * Wiring assumed: switch between the pin and GND (internal pull-up), pressed = LOW.
 * TODO: fill in pins. Same pin rules as stepper.cpp. */
static const int SWITCH_PINS[NUM_MOTORS] = { 0, 1, 2, 3, 4, 5, 6, 7 };

static bool     stable[NUM_MOTORS];     /* debounced state */
static bool     last_raw[NUM_MOTORS];
static uint32_t t_change[NUM_MOTORS];
static Adafruit_MCP23X17 mcp;
static bool mcp_ok = false;

/*void limit_switch_init(void) {
    for (int i = 0; i < NUM_MOTORS; i++) {
        if (SWITCH_PINS[i] < 0) continue;
        pinMode(SWITCH_PINS[i], INPUT_PULLUP);
        bool raw = digitalRead(SWITCH_PINS[i]) == LOW;
        stable[i] = last_raw[i] = raw;
        t_change[i] = millis();
    }
}*/

void limit_switch_init(void) {
    mcp_ok = mcp.begin_I2C(MCP_SWITCH_ADDR);   //same I2C bus as the IMU
    if (!mcp_ok) { Serial.println("[switch] MCP23017 not found!"); return; }

    for (int i = 0; i < NUM_MOTORS; i++) {
        if (SWITCH_PINS[i] < 0) continue;
        mcp.pinMode(SWITCH_PINS[i], INPUT_PULLUP);
        bool raw = mcp.digitalRead(SWITCH_PINS[i]) == LOW;
        stable[i] = last_raw[i] = raw;
        t_change[i] = millis();
    }
}

/*bool limit_switch_is_present(int m) {
    return m >= 0 && m < NUM_MOTORS && SWITCH_PINS[m] >= 0;
}*/

bool limit_switch_is_present(int m) {
    return mcp_ok && m >= 0 && m < NUM_MOTORS && SWITCH_PINS[m] >= 0;
}

bool limit_switch_is_pressed(int m) {
    if (!limit_switch_is_present(m)) return false;
    bool raw = mcp.digitalRead(SWITCH_PINS[m]) == LOW;
    uint32_t now = millis();
    if (raw != last_raw[m]) {
        last_raw[m] = raw;
        t_change[m] = now;
    } else if (raw != stable[m] && now - t_change[m] >= LIMIT_SWITCH_DEBOUNCE_MS) {
        stable[m] = raw;
    }
    return stable[m];
}

