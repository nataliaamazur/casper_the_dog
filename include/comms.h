#ifndef COMMS_H
#define COMMS_H

#include <stdbool.h>
#include "types.h"

/* WiFi link to the PC running the user interface. */

typedef enum { CMD_NONE, CMD_SET_FIELD, CMD_START, CMD_STOP } CommandType;

typedef struct {
    CommandType type;
    float       width_m;     /* for CMD_SET_FIELD */
    float       height_m;
} Command;

void  comms_init(void);
void  comms_update(void);                    /* call every loop */
bool  comms_is_connected(void);
int   comms_get_rssi(void);                  /* signal strength in dBm */

bool  comms_get_command(Command *out);       /* true if a new command arrived */

void  comms_send_telemetry(float battery_v, int rssi, int completion_pct, Position pose);
void  comms_send_sample(SoilSample sample);
void  comms_send_text(const char *message);  /* completion message, failure status report, etc. */

#endif
