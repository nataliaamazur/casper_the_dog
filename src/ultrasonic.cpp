#include <Arduino.h>
#include "ultrasonic.h"
#include "config.h"

/* How one measurement works (HC-SR04 datasheet):
 *   1. TRIG high for at least 10 us -> the module sends eight 40 kHz pulses.
 *   2. ECHO goes high, and stays high until the sound comes back.
 *   3. distance = (ECHO high time x speed of sound) / 2   (there and back)
 *
 * Here: step 1 happens in ultrasonic_update(), steps 2-3 are timed by an interrupt
 * on the ECHO pin, so nothing in the main loop waits. */

static const float    SOUND_CM_PER_US = 0.0343f;  // 343 m/s at about 20 degC
static const uint32_t ECHO_TIMEOUT_US = 30000;    // > 4 m and back (about 23.3 ms)
static const float    MIN_RANGE_CM    = 2.0f;     // datasheet range: 2 cm .. 400 cm
static const float    MAX_RANGE_CM    = 400.0f;

static const int MEDIAN_N = 5;                    // readings in the median filter (odd)

static volatile uint32_t echo_start_us = 0;
static volatile uint32_t echo_len_us   = 0;
static volatile bool     echo_done     = false;

static bool     waiting  = false;                 // a measurement is in flight
static uint32_t trig_us  = 0;                     // when it was triggered
static uint32_t last_ms  = 0;                     // when the last one started

static float history[MEDIAN_N];                   // last readings, -1 = no echo
static int   hist_pos = 0;
static float raw_cm   = -1.0f;
static float filt_cm  = -1.0f;
static unsigned long count = 0;                   // finished measurements

static bool present(void) {
    return PIN_ULTRASONIC_TRIG >= 0 && PIN_ULTRASONIC_ECHO >= 0;
}

// Runs on every ECHO edge. Kept tiny: it only stores timestamps.
static void IRAM_ATTR echo_isr(void) {
    uint32_t now = micros();
    if (digitalRead(PIN_ULTRASONIC_ECHO) == HIGH) {
        echo_start_us = now;
    } else {
        echo_len_us = now - echo_start_us;
        echo_done   = true;
    }
}

// Median of the history. "No echo" (-1) entries count as very far away,
// so one missed echo does not hide a real obstacle, and one stray echo does
// not invent one.
static float median_cm(void) {
    float v[MEDIAN_N];
    for (int i = 0; i < MEDIAN_N; i++) v[i] = history[i] < 0 ? 1e9f : history[i];
    for (int i = 1; i < MEDIAN_N; i++) {          // insertion sort, 5 values
        float x = v[i];
        int j = i - 1;
        while (j >= 0 && v[j] > x) { v[j + 1] = v[j]; j--; }
        v[j + 1] = x;
    }
    float m = v[MEDIAN_N / 2];
    return m > MAX_RANGE_CM ? -1.0f : m;
}

static void store(float cm) {
    raw_cm = cm;
    history[hist_pos] = cm;
    hist_pos = (hist_pos + 1) % MEDIAN_N;
    filt_cm = median_cm();
    count++;
}

void ultrasonic_init(void) {
    for (int i = 0; i < MEDIAN_N; i++) history[i] = -1.0f;
    if (!present()) {
        Serial.println("[ultrasonic] pins not set in config.h, sensor disabled");
        return;
    }
    pinMode(PIN_ULTRASONIC_TRIG, OUTPUT);
    digitalWrite(PIN_ULTRASONIC_TRIG, LOW);
    pinMode(PIN_ULTRASONIC_ECHO, INPUT);
    attachInterrupt(digitalPinToInterrupt(PIN_ULTRASONIC_ECHO), echo_isr, CHANGE);
}

void ultrasonic_update(void) {
    if (!present()) return;

    if (waiting) {
        if (echo_done) {
            waiting = false;
            float cm = echo_len_us * SOUND_CM_PER_US / 2.0f;
            store((cm >= MIN_RANGE_CM && cm <= MAX_RANGE_CM) ? cm : -1.0f);
        } else if (micros() - trig_us > ECHO_TIMEOUT_US) {
            waiting = false;                      // no echo: nothing within 4 m (or sensor unplugged)
            store(-1.0f);
        }
        return;
    }

    // Wait between measurements so old echoes die out (datasheet suggests > 60 ms).
    if (millis() - last_ms < ULTRASONIC_PERIOD_MS) return;
    last_ms = millis();

    echo_done = false;
    digitalWrite(PIN_ULTRASONIC_TRIG, HIGH);
    delayMicroseconds(10);                        // the only wait: 10 us trigger pulse
    digitalWrite(PIN_ULTRASONIC_TRIG, LOW);
    trig_us = micros();
    waiting = true;
}

bool  ultrasonic_is_present(void)      { return present(); }
float ultrasonic_get_distance_cm(void) { return filt_cm; }
float ultrasonic_get_raw_cm(void)      { return raw_cm; }
unsigned long ultrasonic_get_count(void) { return count; }
