#ifndef MISSION_H
#define MISSION_H

#include <stdbool.h>
#include "types.h"

// The top-level "script": walk to point, probe, walk to next point, ..., return home. 

typedef enum {
    ACTION_NONE,
    ACTION_TURN,     // value = degrees 
    ACTION_WALK,     // value = number of steps 
    ACTION_PROBE,
    ACTION_DONE
} ActionType;

typedef struct {
    ActionType type;
    float      value;
} MissionAction;

void          mission_init(void);
bool          mission_set_field(float width_m, float height_m, int num_points);  // false if invalid
bool          mission_start(void);                       // false if no field is set yet
MissionAction mission_next_action(void);                 // what to do now
void          mission_action_done(MissionAction done);   // report what was really done
Position      mission_get_position(void);                // where the mission thinks the robot is
int           mission_get_completion_pct(void);
bool          mission_is_finished(void);
#endif
