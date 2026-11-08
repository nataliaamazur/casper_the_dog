#ifndef LOCALIZATION_H
#define LOCALIZATION_H

#include "types.h"

/* Dead reckoning: steps walked + gyro heading = position on the field (metres). */

void localization_init(void);
void localization_set_origin(void);               /* current position becomes (0,0) */
void localization_update(void);                   /* call every loop */
void localization_on_step_completed(void);        /* gait tells us one step finished */
void localization_correct_with_wall(float wall_distance_cm, float known_distance_cm);

Position  localization_get_pose(void);
float localization_distance_to(Point2D target_m);     /* metres */
float localization_heading_to(Point2D target_m);      /* degrees, field frame */

#endif
