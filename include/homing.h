#ifndef HOMING_H
#define HOMING_H

#include <stdbool.h>

/* Startup: every motor moves to its microswitch, then that position becomes zero. */

void homing_start(void);
void homing_update(void);        /* non-blocking, call every loop */
bool homing_is_done(void);
bool homing_has_failed(void);    /* a switch was not found within the allowed travel */

#endif
