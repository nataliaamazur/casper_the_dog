#ifndef PATH_PLANNER_H
#define PATH_PLANNER_H

#include <stdbool.h>
#include "types.h"

// Decides where to take samples (metres, field frame, start point = (0,0))

void planner_reset(void);

// How many points fit in this field (one per cell). Returns 0 if the size is invalid.
int  planner_suggest_points(float width_m, float height_m);

// Auto-generate a sweep over a width x height rectangle (max 4x4 m)
// Returns false if the size is invalid
bool planner_generate_grid(float width_m, float height_m, int num_points);

// Or take the user's points directly
bool planner_set_custom_points(const Point2D *points, int count);

bool    planner_has_next_points(void);
Point2D planner_next_waypoint(void);       // gives next point
int     planner_points_total(void);
int     planner_points_completed(void);
Point2D planner_home_position(void);            // start position, to return to at the end

#endif
