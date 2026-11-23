#ifndef OBSTACLE_H
#define OBSTACLE_H

/* Turns the ultrasonic distance into a decision the mission can use:
 *   CLEAR    nothing closer than OBSTACLE_NEAR_CM
 *   NEAR     something closer than OBSTACLE_NEAR_CM: plan to go around it
 *   BLOCKED  something closer than OBSTACLE_BLOCKED_CM: stop walking forward
 * A status only changes after OBSTACLE_CONFIRM_COUNT readings in a row agree,
 * and leaving NEAR/BLOCKED needs OBSTACLE_HYSTERESIS_CM extra distance,
 * so the status does not flicker at the threshold. */

typedef enum { OBSTACLE_CLEAR, OBSTACLE_NEAR, OBSTACLE_BLOCKED } ObstacleStatus;

void           obstacle_init(void);
void           obstacle_update(void);              // read ultrasonic and classify, call every loop
ObstacleStatus obstacle_get_status(void);
float          obstacle_get_distance_cm(void);     // distance used for the decision, -1 = nothing in range
float          obstacle_get_avoid_turn_deg(void);  // suggested turn to go around, 0 when CLEAR
const char    *obstacle_status_str(ObstacleStatus s);

#endif
