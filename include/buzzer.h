#ifndef BUZZER_H
#define BUZZER_H

#include <stdint.h>

void buzzer_init(void);
void buzzer_beep(uint16_t duration_ms);   /* single non-blocking beep */
void buzzer_start_alarm(void);            /* repeating recovery signal */
void buzzer_stop(void);
void buzzer_update(void);                 /* drives beep timing, call every loop */

#endif
