#ifndef MISSION_H
#define MISSION_H

#include <stdbool.h>

/* The top-level "script": walk to point, probe, walk to next point, ..., return home. */

typedef enum {
    ACTION_NONE,
    ACTION_TURN,     /* value = degrees */
    ACTION_WALK,     /* value = number of steps */
    ACTION_PROBE,
    ACTION_DONE
} ActionType;

typedef struct {
    ActionType type;
    float      value;
} MissionAction;

void          mission_init(void);
bool          mission_set_field(float width_m, float height_m);
void          mission_start(void);
MissionAction mission_next_action(void);   /* asks planner + localization what to do next */
int           mission_get_completion_pct(void);
bool          mission_is_finished(void);

#endif
