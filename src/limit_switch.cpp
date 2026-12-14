#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MCP23X17.h>
#include <Wire.h>
#include <Adafruit_MCP23X17.h>
#include "limit_switch.h"
#include "config.h"
#include <Adafruit_MCP23X17.h>

/* Expander pin of each switch on the MCP23017 (0-7 = GPA0-7, 8-15 = GPB0-7).
   Wiring: switch between the expander pin and GND, internal pull-up, pressed = LOW. */
static const int SWITCH_PINS[2][NUM_MOTORS] = {
    {  0,  1, -1, -1, -1, -1, -1, -1 },   // SWITCH_FOLD:    motor m -> GPA m
    {  8,  9, -1, -1, -1, -1, -1, -1 },   // SWITCH_STRETCH: motor m -> GPB m (pin 8 + m)
};

static const uint32_t READ_PERIOD_US = 2000;   // read the expander every 2 ms (debounce needs 5 ms)

static Adafruit_MCP23X17 mcp;
static bool     expander_ok  = false;
static uint16_t bits         = 0xFFFF;         // last reading of all 16 inputs, 1 = released
static uint32_t last_read_us = 0;

static bool     stable[2][NUM_MOTORS];      // debounced state
static bool     last_raw[2][NUM_MOTORS];    // last raw reading
static uint32_t t_change[2][NUM_MOTORS];    // when the raw reading last changed

static bool valid(int m, SwitchEnd e) {
    return m >= 0 && m < NUM_MOTORS && (e == SWITCH_FOLD || e == SWITCH_STRETCH)
           && SWITCH_PINS[e][m] >= 0;
}

// Reads from the last expander reading. No expander = pressed (fail-safe: nothing moves into it).
static bool read_raw(int m, SwitchEnd e) {
    if (!expander_ok) return true;
    return ((bits >> SWITCH_PINS[e][m]) & 1) == 0;     // LOW = pressed
}

bool limit_switch_init(void) {
    Wire.begin(PIN_IMU_SDA, PIN_IMU_SCL);              // shared with the IMU; a second begin() is harmless
    Wire.setClock(400000);                             // 400 kHz: one read takes ~0.1 ms
    expander_ok = mcp.begin_I2C(SWITCH_EXPANDER_ADDR, &Wire);
    if (!expander_ok) Serial.println("[switches] MCP23017 not found - all switches count as PRESSED");

    for (int e = 0; e < 2; e++)
        for (int m = 0; m < NUM_MOTORS; m++)
            if (expander_ok && valid(m, (SwitchEnd)e)) mcp.pinMode(SWITCH_PINS[e][m], INPUT_PULLUP);

    if (expander_ok) bits = mcp.readGPIOAB();

    for (int e = 0; e < 2; e++) {
        for (int m = 0; m < NUM_MOTORS; m++) {
            if (!valid(m, (SwitchEnd)e)) continue;
            bool raw = read_raw(m, (SwitchEnd)e);
            stable[e][m] = last_raw[e][m] = raw;
            t_change[e][m] = millis();
        }
    }
    return expander_ok;
}

// A new state only counts once it has held for LIMIT_SWITCH_DEBOUNCE_MS (contacts bounce).
void limit_switch_update(void) {
    if (expander_ok && micros() - last_read_us >= READ_PERIOD_US) {
        last_read_us = micros();
        bits = mcp.readGPIOAB();                       // all 16 switches in one I2C read
    }

    uint32_t now = millis();
    for (int e = 0; e < 2; e++) {
        for (int m = 0; m < NUM_MOTORS; m++) {
            if (!valid(m, (SwitchEnd)e)) continue;
            bool raw = read_raw(m, (SwitchEnd)e);
            if (raw != last_raw[e][m]) {
                last_raw[e][m] = raw;
                t_change[e][m] = now;
            } else if (raw != stable[e][m] && now - t_change[e][m] >= LIMIT_SWITCH_DEBOUNCE_MS) {
                stable[e][m] = raw;
            }
        }
    }
}

bool limit_switch_is_present(int m, SwitchEnd e) { return valid(m, e); }
bool limit_switch_is_pressed(int m, SwitchEnd e) { return valid(m, e) && stable[e][m]; }

const char *limit_switch_end_str(SwitchEnd e) {
    return e == SWITCH_FOLD ? "fold" : "stretch";
}
