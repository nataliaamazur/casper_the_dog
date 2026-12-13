#ifndef LIMIT_SWITCH_H
#define LIMIT_SWITCH_H

#include <stdbool.h>

/* Two microswitches per motor:
SWITCH_FOLD     pressed when the leg is fully folded. Homing drives to this one.
SWITCH_STRETCH  pressed when the leg is fully stretched. Only a safety end-stop.
Call limit_switch_update() every loop; the other functions only return its results. */

typedef enum { SWITCH_FOLD, SWITCH_STRETCH } SwitchEnd;

bool limit_switch_init(void);                              // false if the MCP23017 does not answer
void limit_switch_update(void);                            // reads + debounces all switches, call every loop
bool limit_switch_is_present(int motor, SwitchEnd end);    // false if no pin configured for it
bool limit_switch_is_pressed(int motor, SwitchEnd end);    // debounced state
const char *limit_switch_end_str(SwitchEnd end);           // "fold" / "stretch", for messages

#endif
