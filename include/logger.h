#ifndef LOGGER_H
#define LOGGER_H

#include "types.h"

void logger_init(void);
void logger_log_sample(SoilSample sample);    /* store + forward to comms */
void logger_log_event(const char *message);   /* e.g. "Homing done", "Error: low battery" */
int  logger_get_sample_count(void);

#endif
