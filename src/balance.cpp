#include <Arduino.h>
#include <math.h>
#include "config.h"
#include "balance.h"
#include "gait.h"

static float offset[NUM_LEGS] = { 0.0f, 0.0f, 0.0f, 0.0f };   //mm, + = foot pushes down
static bool  unsafe = false;
static unsigned long last_ms = 0;

//which side / end each leg is on
static const float SIDE[NUM_LEGS]  = { -1.0f, +1.0f, -1.0f, +1.0f };   //left = -1, right = +1
static const float FRONT[NUM_LEGS] = { +1.0f, +1.0f, -1.0f, -1.0f };   //front = +1, back = -1


void balance_init(void)
{
    for (int leg = 0; leg < NUM_LEGS; leg++)
    {
        offset[leg] = 0.0f;
    } 

    unsafe  = false;
    last_ms = millis();

} 


void balance_update(Tilt tilt)
{
    unsigned long now = millis();
    float dt = (now - last_ms) / 1000.0f;   //seconds
    last_ms = now;

    if (dt > 0.1f) dt = 0.0f;               //were idle, don't jump

    //too tilted so stop trying, the state machine should stop the robot
    unsafe = (fabsf(tilt.roll_deg) > MAX_TILT_DEG || fabsf(tilt.pitch_deg) > MAX_TILT_DEG);

    if (unsafe)
    {
        return;
    } 

    //small tilts are just noise
    float roll  = (fabsf(tilt.roll_deg)  > BALANCE_DEADBAND) ? tilt.roll_deg  : 0.0f;
    float pitch = (fabsf(tilt.pitch_deg) > BALANCE_DEADBAND) ? tilt.pitch_deg : 0.0f;

    int swing = gait_swing_leg();           //leg in the air, -1 if none

    for (int leg = 0; leg < NUM_LEGS; leg++)
    {
        if (leg == swing)
        {
            continue;                       //a foot in the air can't level the body, skip it
        } 

        //roll + = right side low  -> right feet push down
        //pitch + = nose low -> front feet push down
        float error = roll * SIDE[leg] + pitch * FRONT[leg];

        offset[leg] += BALANCE_GAIN * error * dt;   //builds up very slowly until level

        //limits
        if (offset[leg] >  BALANCE_MAX_MM) offset[leg] =  BALANCE_MAX_MM;
        if (offset[leg] < -BALANCE_MAX_MM) offset[leg] = -BALANCE_MAX_MM;

    } 

} 


float balance_get_leg_offset(int leg)
{
    if (leg < 0 || leg >= NUM_LEGS)
    {
        return 0.0f;
    } 

    return offset[leg];

} 


bool balance_is_unsafe(void)
{
    return unsafe;

} 