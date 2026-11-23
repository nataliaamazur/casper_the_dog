#include <Arduino.h>
#include "obstacle.h"
#include "ultrasonic.h"
#include "config.h"

static ObstacleStatus status    = OBSTACLE_CLEAR;
static ObstacleStatus candidate = OBSTACLE_CLEAR;   // what the latest readings suggest
static int            agree     = 0;                // readings in a row that suggested it
static float          last_cm   = -1.0f;
static unsigned long  last_count = 0;               // ultrasonic measurement we classified last

// What one distance means, given the current status (hysteresis: harder to leave a state).
static ObstacleStatus classify(float cm) {
    if (cm < 0) return OBSTACLE_CLEAR;               // no echo within range = nothing there

    float near_lim    = OBSTACLE_NEAR_CM;
    float blocked_lim = OBSTACLE_BLOCKED_CM;
    if (status == OBSTACLE_NEAR)    near_lim    += OBSTACLE_HYSTERESIS_CM;
    if (status == OBSTACLE_BLOCKED) { near_lim += OBSTACLE_HYSTERESIS_CM; blocked_lim += OBSTACLE_HYSTERESIS_CM; }

    if (cm < blocked_lim) return OBSTACLE_BLOCKED;
    if (cm < near_lim)    return OBSTACLE_NEAR;
    return OBSTACLE_CLEAR;
}

void obstacle_init(void) {
    ultrasonic_init();
    status = candidate = OBSTACLE_CLEAR;
    agree = 0;
}

void obstacle_update(void) {
    ultrasonic_update();
    if (!ultrasonic_is_present()) return;

    unsigned long n = ultrasonic_get_count();
    if (n == last_count) return;                     // no new measurement since last time
    last_count = n;

    float cm = ultrasonic_get_distance_cm();
    last_cm = cm;

    ObstacleStatus s = classify(cm);
    if (s == status) { agree = 0; candidate = status; return; }
    if (s == candidate) agree++; else { candidate = s; agree = 1; }

    if (agree >= OBSTACLE_CONFIRM_COUNT) {
        status = s;
        agree = 0;
        if (cm < 0) Serial.printf("[obstacle] %s (nothing in range)\n", obstacle_status_str(status));
        else        Serial.printf("[obstacle] %s at %.1f cm\n", obstacle_status_str(status), cm);
    }
}

ObstacleStatus obstacle_get_status(void)      { return status; }
float          obstacle_get_distance_cm(void) { return last_cm; }

/* With one fixed sensor we cannot see which side is free, so this only suggests a
 * fixed turn. The mission should turn, look again, and turn further if it is still
 * blocked (that also works as a simple "scan" by rotating the body). */
float obstacle_get_avoid_turn_deg(void) {
    return status == OBSTACLE_CLEAR ? 0.0f : OBSTACLE_AVOID_TURN_DEG;
}

const char *obstacle_status_str(ObstacleStatus s) {
    switch (s) {
    case OBSTACLE_CLEAR:   return "CLEAR";
    case OBSTACLE_NEAR:    return "NEAR";
    case OBSTACLE_BLOCKED: return "BLOCKED";
    }
    return "?";
}
