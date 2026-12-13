#include "config.h"
#include "gait.h"
#include "types.h"
#include <math.h> 
#include <Arduino.h>

static float global_t = 0.0f;            // where we are in the cycle, 0.0 to 1.0
static unsigned long last_time = 0;      // millis() at the last update

static int steps_target = 0;             // cycles this command should do
static int steps_done   = 0;             // cycles finished in this command
static int steps_total  = 0;             // all cycles ever (for localization)

static bool walking   = false;           // a walk or turn is running
static bool stop_soon = false;           // finish this cycle, then stand

static float side_dir[NUM_LEGS]      = { 1.0f, 1.0f, 1.0f, 1.0f };  // +1 forward, -1 backward
static float height_offset[NUM_LEGS] = { 0.0f, 0.0f, 0.0f, 0.0f };  // set by balance code

const float cycle_time_ms = GAIT_CYCLE_MS;

//one leg in the air at a time, 3 feet always on the ground
//leg swings when its phase is between GAIT_STANCE_PART (0.75) and 1.0
//FR -> BL -> FL -> BR
static const float leg_offset[NUM_LEGS] = {

    0.25f,   // FRONT_LEFT  
    0.75f,   // FRONT_RIGHT
    0.50f,   // BACK_LEFT   
    0.00f    // BACK_RIGHT  

};

static void fill_stand(Point2D feet[NUM_LEGS])
{
    for (int leg = 0; leg < NUM_LEGS; leg++)
    {
        feet[leg].x = LEG_STAND_X_MM;
        feet[leg].y = LEG_STAND_Y_MM + height_offset[leg];
    } //end for each leg

} //end fill_stand

void gait_init(void){

global_t  = 0.0f;
last_time = millis();
walking   = false;
stop_soon = false;

}

//STANCE

Point2D stancePhase ( float t){

    Point2D p;

    p.x = STEP_LENGTH_MM/2.0f - STEP_LENGTH_MM *t;
    p.y = LEG_STAND_Y_MM;

    return p;

}

//SWING

Point2D swingPhase ( float t){

    Point2D p;

    p.x = -STEP_LENGTH_MM/2.0f + STEP_LENGTH_MM * (t-sinf(2.0f*M_PI*t)/(2.0f*M_PI));
    p.y = LEG_STAND_Y_MM- STEP_HEIGHT_MM*((1.0f-cosf(2.0f*M_PI*t))/2.0f);

    return p;

}

//THE CLOCK

Point2D foot_position (float phase, float stance_part){

if(phase<stance_part){
    return stancePhase(phase/stance_part);
}

return swingPhase ((phase-stance_part)/(1.0f-stance_part));

}

void gait_update(Point2D feet[NUM_LEGS])
{
    //how much time has passed?
    unsigned long current_time = millis();
    float dt = (float)(current_time - last_time);
    last_time = current_time;

    if (dt > 100.0f)
    {
        dt = 0.0f;     //were idle, don't jump ahead
    } //end if dt too big

    //not walking? all legs stand, the clock doesn't move
    if (!walking)
    {
        fill_stand(feet);
        return;
    } //end if not walking

    //move the clock forward
    global_t += dt / cycle_time_ms;

    if (global_t >= 1.0f)
    {
        global_t -= 1.0f;
        steps_done++;          //one full cycle finished
        steps_total++;

        if (steps_done >= steps_target || stop_soon)
        {
            gait_stand();      //done or asked to stop
            fill_stand(feet);
            return;
        } //end if finished

    } //end if cycle wrapped


    for (int leg = 0; leg < NUM_LEGS; leg++)
    {
        float phase = global_t + leg_offset[leg];   //each leg a quarter cycle apart

        if (phase >= 1.0f)
        {
            phase -= 1.0f;
        } //end if phase wrap

        Point2D p = foot_position(phase, GAIT_STANCE_PART);   //on the ground 75% of the time

        feet[leg].x = LEG_STAND_X_MM + side_dir[leg] * p.x;   //-1 makes the leg step backward
        feet[leg].y = p.y + height_offset[leg];

    } //end for each leg

} //end gait_update



void gait_stand(void){

    walking   = false;
    stop_soon = false;
    global_t  = 0.0f;


}                 //move all feet to the standing pose



void gait_walk_steps(int num_steps){

 if (num_steps <= 0)
    {
        return;            
    } //end if no steps

    for (int leg = 0; leg < NUM_LEGS; leg++)
    {
        side_dir[leg] = 1.0f;            //all legs forward
    } //end for each leg

    steps_target = num_steps;
    steps_done   = 0;
    stop_soon    = false;
    global_t     = 0.0f;
    last_time    = millis();
    walking      = true;


}   //walk forward  



void gait_turn(float angle_deg){

int num_steps = (int)roundf(fabsf(angle_deg) / GAIT_TURN_DEG_PER_STEP);

    if (num_steps == 0)
    {
        return;              //angle too small for one cycle
    } //end if no steps

    float dir = 1.0f;        //+ angle = counter-clockwise

    if (angle_deg < 0.0f)
    {
        dir = -1.0f;         //clockwise
    } //end if negative angle

    side_dir[FRONT_RIGHT] =  dir;   // counter-clockwise: right side steps forward
    side_dir[BACK_RIGHT]  =  dir;
    side_dir[FRONT_LEFT]  = -dir;   //                    left side steps backward
    side_dir[BACK_LEFT]   = -dir;

    steps_target = num_steps;
    steps_done   = 0;
    stop_soon    = false;
    global_t     = 0.0f;
    last_time    = millis();
    walking      = true;


}       //turn in place (+ = counter-clockwise) 



void gait_stop(void){ //finish the current step and then stop

    if (walking)
    {
        stop_soon = true;       //gait_update stands when this cycle ends
    }                           //end if walking


} 


bool gait_is_busy(void)
{
    return walking;

} 


int gait_swing_leg(void)   //which leg is in the air right now, -1 if none
{
    for (int leg = 0; leg < NUM_LEGS; leg++)
    {
        float phase = global_t + leg_offset[leg];

        if (phase >= 1.0f)
        {
            phase -= 1.0f;
        }//end if phase wrap

        if (walking && phase >= GAIT_STANCE_PART)
        {
            return leg;
        }//end if in the air

    }//end for each leg

    return -1;

} //end gait_swing_leg

int gait_get_steps_completed(void)   // for localization
{
    return steps_total;
} //end gait_get_steps_completed


void gait_set_leg_height_offset(int leg, float offset_mm)   // used by balance
{
    if (leg >= 0 && leg < NUM_LEGS)
    {
        height_offset[leg] = offset_mm;
    } //end if valid leg

} //end gait_set_leg_height_offset