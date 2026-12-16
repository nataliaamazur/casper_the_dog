#ifndef DEMO_H
#define DEMO_H

#include <stdbool.h>

//One leg mission
//walk steps with the crawl gait
//stop (foot down) while the ultrasonic says BLOCKE and walk again when clear
//IMU tilted one way = leg fully extended, other way = fully bent, hoizontal = normal
//then after 10 steps stand, lower the soil probe, wait, measure, raise the probe, done

void demo_start(const int legs[], int n_legs, int steps);   //only in READY, so leg must be homed
void demo_stop(void);                  //stop now, raise the probe, foot back to standing
void demo_update(void);                //call every loop
bool demo_is_running(void);

#endif
