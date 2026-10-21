#ifndef OBSTACLE_H
#define OBSTACLE_H

typedef enum { OBSTACLE_CLEAR, OBSTACLE_NEAR, OBSTACLE_BLOCKED } ObstacleStatus;

void           obstacle_update(void);              /* read ultrasonic and classify */
ObstacleStatus obstacle_get_status(void);
float          obstacle_get_avoid_turn_deg(void);  /* suggested turn to go around */

#endif
