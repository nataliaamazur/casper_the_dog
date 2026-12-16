#ifndef SIM_H
#define SIM_H

// Simulation-only helpers (not part of the robot code).

// Which motors exist in the one-leg simulation. Leg 0 = motors 0 and 1.
// The 3D simulation (sim3d/) turns on all 8 with sim_init_motors(0, 7).
#define SIM_FIRST_MOTOR   0
#define SIM_LAST_MOTOR    1

// Where each leg physically starts, in steps away from its switch
// (opposite to the homing direction), so homing has something to do.
#define SIM_START_OFFSET_STEPS  30

void  sim_init(void);                          // one leg: motors SIM_FIRST_MOTOR..SIM_LAST_MOTOR
void  sim_init_motors(int first, int last);    // choose which motors exist
void  sim_advance(float dt_s);                 // move the fake motors and the clock forward
long  sim_true_steps(int motor);               // where the motor REALLY is (switch = its home step count)
void  sim_feed_command(const char *line);      // type a line into the fake serial console

// Fake IMU: the simulation tells it the body's real tilt and heading (degrees),
// and the robot code reads them back through imu_get_tilt() / imu_get_heading_deg().
void  sim_set_imu(float roll_deg, float pitch_deg, float heading_deg);

// Fake ultrasonic: off by default (the one-leg simulation has no sensor).
// Once turned on, every sim_ultrasonic_reading() counts as one finished measurement.
void  sim_enable_ultrasonic(bool on);
void  sim_ultrasonic_reading(float cm);        // -1 = no echo

#endif
