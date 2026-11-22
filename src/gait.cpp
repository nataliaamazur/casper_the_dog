#include "config.h"
#include "gait.h"
#include "types.h"
#include <math.h> 
#include <Arduino.h>

static float global_t = 0;
static unsigned long last_time = 0;
const float cycle_time_ms = 2000.0f;

void gait_init(void){
global_t = 0.0f;
last_time = millis();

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

void gait_update(Point2D &teamA, Point2D &teamB){

    unsigned long current_time = millis();
    float dt = (float)(current_time-last_time);
    last_time = current_time;

    if (dt > 100.0f) dt = 0.0f; //safety feature so the clock doesn't advance too much if sitting idle

    global_t += (dt / cycle_time_ms);
    if(global_t >= 1.0f){
        global_t -= 1.0f;
    }

float phase_teamA = global_t;
float phase_teamB = global_t + 0.5f;
if (phase_teamB >= 1.0f) phase_teamB -= 1.0f;

Point2D target_teamA = foot_position(phase_teamA, 0.5f);
Point2D target_teamB = foot_position(phase_teamB, 0.5f);

teamA = target_teamA;
teamB = target_teamB;
}
