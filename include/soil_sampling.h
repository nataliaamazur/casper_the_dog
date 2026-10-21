#ifndef SOIL_SAMPLING_H
#define SOIL_SAMPLING_H

#include <stdbool.h>
#include "types.h"

/* One sampling sequence: lower probe -> wait -> measure -> raise probe. */

void       soil_sampling_start(void);
void       soil_sampling_update(void);     /* non-blocking, call every loop */
bool       soil_sampling_is_done(void);
bool       soil_sampling_has_failed(void);
SoilSample soil_sampling_get_result(void); /* pose is filled in by the caller/logger */

#endif
