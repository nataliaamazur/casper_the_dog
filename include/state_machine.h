#ifndef STATE_MACHINE_H
#define STATE_MACHINE_H

#include "types.h"

/* INIT -> HOMING -> READY -> WALK <-> PROBE -> FINISH, with ERROR reachable from anywhere. */

void       sm_init(void);
void       sm_update(void);                  /* called from loop() in main.cpp */

RobotState sm_get_state(void);
ErrorCode  sm_get_error(void);
void       sm_raise_error(ErrorCode code);   /* any module can report a problem */
const char *sm_state_str(RobotState s);
const char *sm_error_str(ErrorCode e);

/* Requests (from the serial console now, from comms/mission later). */
void       sm_request_home(void);                    /* INIT -> HOMING */
void       sm_request_leg_test(int leg, int cycles); /* READY -> WALK, steps one leg in the air */
void       sm_request_walk(int steps);                 // READY -> WALK, all 4 legs forward
void       sm_request_turn(float angle_deg);           // READY -> WALK, turn in place (+ = counter-clockwise)
void       sm_request_mission(void);                  // READY -> runs the planned mission
void       sm_clear_error(void);                     /* ERROR -> READY (or INIT if not homed) */

#endif
