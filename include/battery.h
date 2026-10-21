#ifndef BATTERY_H
#define BATTERY_H

#include <stdbool.h>

void  battery_init(void);
float battery_get_voltage(void);     /* volts, through the voltage divider */
int   battery_get_percent(void);     /* rough estimate 0..100 */
bool  battery_is_low(void);          /* below BATTERY_LOW_VOLTAGE */

#endif
