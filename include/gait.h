#ifndef GAIT_H
#define GAIT_H

#include <stdbool.h>
#include "types.h"
#include "config.h"

Point2D foot_position (float phase, float stance_part);
/* Walking pattern generator. Commands are non-blocking: start one, then call
 * gait_update() every loop until gait_is_busy() returns false. */

void gait_init(void);
void gait_update(Point2D feet[NUM_LEGS]);

void gait_stand(void);                 /* move all feet to the standing pose */
void gait_walk_steps(int num_steps);   /* walk forward */  
void gait_turn(float angle_deg);       /* turn in place (+ = counter-clockwise) */
void gait_stop(void);                  /* finish the current step, then stand */
int gait_swing_leg(void);

bool gait_is_busy(void);
int  gait_get_steps_completed(void);   /* for localization */

/* Used by balance.c: shift a leg's height by this amount (mm). */
void gait_set_leg_height_offset(int leg, float offset_mm);

#endif
