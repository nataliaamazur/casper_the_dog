#ifndef STATE_MACHINE_H
#define STATE_MACHINE_H

#include "types.h"

/* INIT -> HOMING -> READY -> WALK <-> PROBE -> FINISH, with ERROR reachable from anywhere. */

void       sm_init(void);
void       sm_update(void);                  /* called from loop() in main.cpp */

RobotState sm_get_state(void);
ErrorCode  sm_get_error(void);
void       sm_raise_error(ErrorCode code);   /* any module can report a problem */

#endif
