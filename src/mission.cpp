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
    planner_generate_grid(field_w, field_h, field_points);    // resets the planner, so every run starts at point 1
    pos         = {0, 0, 0};                                  // in the corner, facing along the width
    points_done = 0;
    choose_next_target();
    return true;
}

MissionAction mission_next_action(void) {
    if (phase == PHASE_IDLE) return { ACTION_NONE, 0 };
    if (phase == PHASE_DONE) return { ACTION_DONE, 0 };

    float distance = distance_to_target();

    // 1. Already there?
    if (distance <= ARRIVE_DISTANCE_M) {
        if (phase == PHASE_GO_TO_POINT) return { ACTION_PROBE, 0 };
        phase = PHASE_DONE;                                   // robot was going home
        return { ACTION_DONE, 0 };
    }

    // 2. Not facing the target? Turn. The gait can only turn in whole cycles, so round to that
    float turn = turn_to_target();
    if (fabsf(turn) > MIN_TURN_DEG) {       //fabsf gives absolute value
        return { ACTION_TURN, roundf(turn / GAIT_TURN_DEG_PER_STEP) * GAIT_TURN_DEG_PER_STEP };
    }

    // 3. Facing it: walk, but not too far at once, so the direction gets checked again
    float walk_m = fminf(distance, MAX_WALK_M);     //fminf takes smaller value
    return { ACTION_WALK, roundf(walk_m / METERS_PER_CYCLE) };
}

void mission_action_done(MissionAction done) {
    switch (done.type) {
    case ACTION_TURN:
        pos.heading_deg = deg_in_range(pos.heading_deg + done.value);
        break;

    case ACTION_WALK: {
        float meters  = done.value * METERS_PER_CYCLE;
        float heading = pos.heading_deg * M_PI / 180.0f;      // cosf and sinf need radians
        pos.x_m += meters * cosf(heading);
        pos.y_m += meters * sinf(heading);
        break;
    }

    case ACTION_PROBE:
        points_done++;
        choose_next_target();
        break;

    case ACTION_NONE:
    case ACTION_DONE:
        break;
    }
}

Position mission_get_position(void) { return pos; }

float mission_room_m(float heading_deg, float keep_m) {
    if (field_points == 0) return 1000.0f;                    // no field set: no edges to keep to

    float h  = heading_deg * M_PI / 180.0f;
    float dx = cosf(h), dy = sinf(h);
    float room = 1000.0f;

    // The allowed area is the field made smaller by keep_m on every side.
    // For each edge the robot walks towards: distance along the walk to reach it.
    if (dx >  0.001f) room = fminf(room, (field_w - keep_m - pos.x_m) / dx);
    if (dx < -0.001f) room = fminf(room, (keep_m - pos.x_m) / dx);
    if (dy >  0.001f) room = fminf(room, (field_h - keep_m - pos.y_m) / dy);
    if (dy < -0.001f) room = fminf(room, (keep_m - pos.y_m) / dy);

    return room > 0.0f ? room : 0.0f;
}

int mission_get_completion_pct(void) {
    return field_points > 0 ? 100 * points_done / field_points : 0;
}

bool mission_is_finished(void) { return phase == PHASE_DONE; }