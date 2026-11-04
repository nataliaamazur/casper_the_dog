#ifndef KINEMATICS_H
#define KINEMATICS_H

#include <stdbool.h>
#include "types.h"

struct leg_geometry{float motor_spacing; float upper_leg; float lower_leg;};

joint_angles SOLVE_IK (const leg_geometry &leg, Point2D foot);
Point2D SOLVE_FK (const leg_geometry &leg, joint_angles angles);


/* 5-bar linkage maths. Foot position is in mm relative to the leg's hip. */

/* Foot (x, y) -> the two joint angles in degrees. false if unreachable. */
//bool    kin_inverse(Point2D foot, float *angle_a_deg, float *angle_b_deg); 
//I ADDED THIS CHECK TO JOINT_ANGLES IN TYPES.H
//Point2D kin_forward(float angle_a_deg, float angle_b_deg);


/* Joint angle <-> motor steps (accounts for microstepping and capstan ratio). */
long    kin_angle_to_steps(float angle_deg);
float   kin_steps_to_angle(long steps);

#endif
