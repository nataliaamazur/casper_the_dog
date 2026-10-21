#ifndef PATH_PLANNER_H
#define PATH_PLANNER_H

#include <stdbool.h>
#include "types.h"

/* Decides WHERE to take samples (metres, field frame, start point = (0,0)). */

void planner_reset(void);

/* Auto-generate a sweep over a width x height rectangle (max 4x4 m).
 * Returns false if the size is invalid. */
bool planner_generate_grid(float width_m, float height_m, int num_points);

/* Or take the user's points directly. */
bool planner_set_custom_points(const Point2D *points, int count);

bool    planner_has_next(void);
Point2D planner_next_waypoint(void);       /* advances to the next point */
int     planner_get_total(void);
int     planner_get_completed(void);
Point2D planner_get_home(void);            /* start position, to return to at the end */

#endif
