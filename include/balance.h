#ifndef BALANCE_H
#define BALANCE_H

#include <stdbool.h>
#include "types.h"

void  balance_init(void);
void  balance_update(Tilt current_tilt);     /* compute per-leg corrections */
float balance_get_leg_offset(int leg);       /* mm to add to that leg's height */
bool  balance_is_unsafe(void);               /* tilt beyond MAX_TILT_DEG */

#endif
