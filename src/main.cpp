#include <Arduino.h>
#include "state_machine.h"

void setup() {
    Serial.begin(115200);
    sm_init();      /* initialises all modules */
}

void loop() {
    sm_update();    /* everything is driven from here, keep loop() non-blocking */
}
