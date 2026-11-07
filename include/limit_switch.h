#ifndef LIMIT_SWITCH_H
#define LIMIT_SWITCH_H

#include <stdbool.h>

/* The 8 homing microswitches (one per motor), debounced. */

void limit_switch_init(void);
bool limit_switch_is_present(int motor);   /* false if no pin configured for this motor */
bool limit_switch_is_pressed(int motor);   /* debounced; poll it often (every loop) */

#endif
