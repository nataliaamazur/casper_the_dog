#include "kinematics.h"
#include "types.h"
#include "config.h"
#include <math.h>

static bool solve_arm (float L1,float L2,float x,float y,float &gamma,float &alpha){

//finding the virtuel leg with pythagoras
float D = sqrtf(x*x+y*y);

if (D>(L1+L2)){  //foot too far, not reachable
    return false;
}

if (D<fabsf(L1-L2)){ //foot too close, physically impossible
    return false;
}

gamma = atan2f(y,x); //base angle

float c = (L1*L1+D*D-L2*L2)/(2.0f*L1*D); //finding offset angle using law of cosines

alpha = acosf(c);

return true;
}



joint_angles SOLVE_IK(const leg_geometry &leg, Point2D foot){

joint_angles out = {0,0, false};

float half = leg.motor_spacing/2.0f;

float gammaL, gammaR, alphaL, alphaR;

if (!solve_arm(leg.upper_leg,leg.lower_leg,foot.x-half,foot.y,gammaR,alphaR)){

    return out;
}

if (!solve_arm(leg.upper_leg,leg.lower_leg,foot.x+half,foot.y,gammaL,alphaL)){

    return out;
}

out.theta_1 = gammaL+alphaL;

out.theta_2 = gammaR-alphaR;

out.reachable = true;

return out;
}

//not needed for movement of motors, mostly just for checking the IK math

Point2D SOLVE_FK(const struct leg_geometry &leg,joint_angles angles) {

Point2D foot = {0, 0}; //same as out for IK, returns here if impossible
float half = leg.motor_spacing / 2.0f;

//coordinates of knees
float x1 = -half + leg.upper_leg * cosf(angles.theta_1);
float y1 = leg.upper_leg * sinf(angles.theta_1);

float x2 = half + leg.upper_leg * cosf(angles.theta_2);
float y2 = leg.upper_leg * sinf(angles.theta_2);

//distance between knees
float dx = x2 - x1;
float dy = y2 - y1;
float d = sqrtf(dx*dx + dy*dy); //pythagorean

//check if knees are further apart than possible
if(d > 2.0f * leg.lower_leg || d == 0) return foot; 

float mid = d / 2.0f;
float h = sqrtf((leg.lower_leg * leg.lower_leg)-(mid*mid));

float mx = x1 + (dx/2.0f); //x midpoint between knees
float my = y1 + (dy/2.0f); //y midpoint between knees

foot.x = mx - h * (dy/d); 
foot.y = my + h * (dx / d);

// Calculate the drop offset once
float ox = h * (dy / d);
float oy = h * (dx / d);
    
    // If knees cross (dx < 0), flip the signs to keep the foot pointing down
    if (dx < 0) {
        foot.x = mx + ox;
        foot.y = my - oy;
    } else {
        foot.x = mx - ox;
        foot.y = my + oy;
    }

return foot;

}

const float steps_per_radian = (STEPS_PER_REV * MICROSTEPPING * CAPSTAN_RATIO) / (2.0f * M_PI);

long kin_angle_to_steps (float angle_rad){

    return lroundf(angle_rad*steps_per_radian);
}

float kin_steps_to_angle(long steps){

    return (float)steps / steps_per_radian;
}