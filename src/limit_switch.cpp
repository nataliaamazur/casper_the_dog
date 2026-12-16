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
    {  9,  42, 3, 11, -1, -1, -1, -1 },   // SWITCH_FOLD:    motor m -> GPA m      42
    {  10, 40, 38, 12, -1, -1, -1, -1 },   // SWITCH_STRETCH: motor m -> GPB m (pin 8 + m)   40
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
    return digitalRead(SWITCH_PINS[e][m]) == LOW;      // LOW = pressed
}

bool limit_switch_init(void) {

    for (int e = 0; e < 2; e++)
        for (int m = 0; m < NUM_MOTORS; m++)
            if (valid(m, (SwitchEnd)e)) pinMode(SWITCH_PINS[e][m], INPUT_PULLUP);

    for (int e = 0; e < 2; e++) {
        for (int m = 0; m < NUM_MOTORS; m++) {
            if (!valid(m, (SwitchEnd)e)) continue;
            bool raw = read_raw(m, (SwitchEnd)e);
            stable[e][m] = last_raw[e][m] = raw;
            t_change[e][m] = millis();
        }
    }
    return true;
}

// A new state only counts once it has held for LIMIT_SWITCH_DEBOUNCE_MS (contacts bounce).
void limit_switch_update(void) {
  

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
