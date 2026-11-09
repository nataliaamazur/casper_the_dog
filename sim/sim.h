#ifndef SIM_H
#define SIM_H

/* Simulation-only helpers (not part of the robot code). */

/* Which motors exist in the simulation. Leg 0 = motors 0 and 1. */
#define SIM_FIRST_MOTOR   0
#define SIM_LAST_MOTOR    1

/* Where the leg physically starts, in steps away from its switch
 * (opposite to the homing direction), so homing has something to do. */
#define SIM_START_OFFSET_STEPS  30

void  sim_init(void);
void  sim_advance(float dt_s);           /* move the fake motors and the clock forward */
long  sim_true_steps(int motor);         /* where the motor REALLY is (switch = its home step count) */
void  sim_feed_command(const char *line);

#endif
