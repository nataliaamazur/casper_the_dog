#include <Arduino.h>
#include <math.h>
#include "mission.h"
#include "path_planner.h"
#include "config.h"

typedef enum { PHASE_IDLE, PHASE_GO_TO_POINT, PHASE_GO_HOME, PHASE_DONE } MissionPhase;

static MissionPhase phase = PHASE_IDLE;

// The field the user asked for
static float field_w = 0, field_h = 0;    // meters
static int   field_points = 0;            // 0 = no field set yet

// Progress
static Point2D  target = {0, 0};          // where we are walking to (meters)
static Position pos    = {0, 0, 0};       // where we think we are
static int      points_done = 0;          // points that have really been probed

static const float METERS_PER_CYCLE = WALK_MM_PER_CYCLE / 1000.0f;

// Brings an angle into the range -180 .. 180, so we always turn the short way
static float deg_in_range(float a) {
    while (a >  180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

static float distance_to_target(void) {
    return hypotf(target.x - pos.x_m, target.y - pos.y_m);
}

// How many degrees we must turn to face the target
static float turn_to_target(void) {
    float direction = atan2f(target.y - pos.y_m, target.x - pos.x_m) * 180.0f / M_PI;
    return deg_in_range(direction - pos.heading_deg);
}

// Next sample point, or home when there are none left
static void choose_next_target(void) {
    if (planner_has_next_points()) {
        target = planner_next_waypoint();
        phase  = PHASE_GO_TO_POINT;
    } else {
        target = planner_home_position();
        phase  = PHASE_GO_HOME;
    }
}

void mission_init(void) {
    phase        = PHASE_IDLE;
    field_points = 0;
    points_done  = 0;
}

bool mission_set_field(float width_m, float height_m, int num_points) {
    mission_init();                                           // forget the old field
    if (!planner_generate_grid(width_m, height_m, num_points)) return false;
    field_w      = width_m;
    field_h      = height_m;
    field_points = num_points;
    return true;
}

bool mission_start(void) {
    if (field_points == 0) return false;
    planner_generate_grid(field_w, field_h, field_points);    // again, so every run starts at point 1
    pos         = {0, 0, 0};                                  // in the corner, facing along the width
    points_done = 0;
    choose_next_target();
    return true;
}