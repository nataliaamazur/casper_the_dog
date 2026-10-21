#ifndef LIMIT_SWITCH_H
#define LIMIT_SWITCH_H

#include <stdbool.h>

/* The 8 homing microswitches (one per motor), debounced. */

void limit_switch_init(void);
bool limit_switch_is_pressed(int motor);

#endif
