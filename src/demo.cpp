#include <Arduino.h>
#include <math.h>
#include "demo.h"
#include "config.h"
#include "gait.h"
#include "leg.h"
#include "imu.h"
#include "obstacle.h"
#include "state_machine.h"
#include "probe_servo.h"
#include "soil_sensor.h"

static const float TILT_ON  = 45.0f;    //if tiltš more than this then extend or bend in degrees
static const float TILT_OFF = 20.0f;    //back to normal below this
static const float EXTEND_MM    = 30.0f;   //fully extended= foot this much lower
static const float BEND_MM      = 40.0f;   //fully bent = foot this much higher
static const float SMOOTH       = 0.15f;   //smaller = smoother but slower

static const unsigned long PERIOD_MS = 20;      //new foot target every 20 ms
static const unsigned long PRINT_MS  = 1000;    //status print once a second

// which tilt counts as "this way", order { FL, FR, BL, BR }
// if the leg bends when it should extend, flip the sign for that leg
static const float PITCH_SIGN[NUM_LEGS] = { +1.0f, +1.0f, -1.0f, -1.0f };   //front vs back
static const float ROLL_SIGN[NUM_LEGS]  = { +1.0f, -1.0f, +1.0f, -1.0f };   //left vs right


//mission steps

typedef enum
{
    M_WALK,          //step, obstacle stop, tilt
    M_STAND,         //foot standing
    M_PROBE_DOWN,    //servo lowers the probe
    M_SOIL,          //probe in the soil
    M_PROBE_UP,      //servo raises the probe
    M_DONE
} MissionStep;

static const char *step_name(MissionStep s)
{
    switch (s)
    {
    case M_WALK:       return "WALK";
    case M_STAND:      return "STAND";
    case M_PROBE_DOWN: return "PROBE DOWN";
    case M_SOIL:       return "MEASURING";
    case M_PROBE_UP:   return "PROBE UP";
    case M_DONE:       return "DONE";
    }  

    return "?";

}   



static bool        running    = false;
static bool        paused     = false;   //true while an obstacle is BLOCKED
static bool  demo_legs[NUM_LEGS];  
static int   tilt_level[NUM_LEGS];       // -1 = bent, 0 = normal, +1 = extended
static float offset_mm[NUM_LEGS];     // current (smoothed) height change, + = foot lower
static MissionStep step       = M_WALK;
static int         steps_start = 0;     //step counter when the mission began

static unsigned long last_ms    = 0;
static unsigned long last_print = 0;
static unsigned long step_start = 0;     //millis() when the current mission step began


static void go_to(MissionStep s)
{
    Serial.printf("[mission] %s -> %s\n", step_name(step), step_name(s));
    step       = s;
    step_start = millis();

}   


// IMU tilt -1 bend, 0 normal, +1 extend
static void update_tilt_level(int leg)
{
    Tilt  t    = imu_get_tilt();
    float tilt = PITCH_SIGN[leg] * t.pitch_deg + ROLL_SIGN[leg] * t.roll_deg;

    if (tilt > TILT_ON)
    {
        tilt_level[leg] = +1;

    }
    else if (tilt < -TILT_ON)
    {
        tilt_level[leg] = -1;

    }
    else if (fabsf(tilt) < TILT_OFF)
    {
        tilt_level[leg] = 0;

    }   

}  



static LegResult set_foot_safe(int leg, Point2D p)
{
    LegResult r = leg_set_foot(leg, p);

    for (int tries = 0; tries < 80; tries++)
    {
        if (r != LEG_ERR_UNREACHABLE && r != LEG_ERR_JOINT_LIMIT)
        {
            break;                       

        }   

        if (p.y > LEG_STAND_Y_MM)
        {
            p.y -= 1.0f;                 // too stretched -> a bit higher

        }
        else
        {
            p.y += 1.0f;                 // too bent -> a bit lower

        }   

        r = leg_set_foot(leg, p);

    }   

    return r;

}  

static const float AVOID_TURN_DEG   = OBSTACLE_AVOID_TURN_DEG;
static const int   AVOID_PASS_STEPS = 3;

typedef enum { A_NONE, A_TURN_AWAY, A_PASS, A_TURN_BACK } AvoidPhase;

static AvoidPhase avoid        = A_NONE;
static int        forward_left = 0;
static int        seg_start    = 0;

static void start_segment(AvoidPhase next)
{
    avoid     = next;
    seg_start = gait_get_steps_completed();

    switch (next)
    {
    case A_TURN_AWAY: Serial.println("turning away"); gait_turn(+AVOID_TURN_DEG);        break;
    case A_PASS:      Serial.println("walking past"); gait_walk_steps(AVOID_PASS_STEPS); break;
    case A_TURN_BACK: Serial.println("turning back"); gait_turn(-AVOID_TURN_DEG);        break;
    case A_NONE:      Serial.printf("back on course, %d steps left\n", forward_left);
                      gait_walk_steps(forward_left);                                    break;
    }
}

void demo_start(const int legs[], int n_legs, int steps)
{
    if (sm_get_state() != STATE_READY)
    {
        Serial.println("needs READy -> home first)");
        return;

    }   

        for (int leg = 0; leg < NUM_LEGS; leg++)
    {
        demo_legs[leg]  = false;
        tilt_level[leg] = 0;
        offset_mm[leg]  = 0.0f;
    }  

     for (int i = 0; i < n_legs; i++)
    {
        int leg = legs[i];

        if (leg < 0 || leg >= NUM_LEGS || !leg_is_homed(leg))
        {
            Serial.printf("leg %d not homed\n", leg);
            return;
        }   

        demo_legs[leg] = true;
    }     

    if (steps <= 0)
    {
        steps = MISSION_STEPS;

    } 

    if (!imu_is_ok())
    {
        Serial.println("no IMU -> walking without tilt");

    }  


    paused     = false;
    step       = M_WALK;
    step_start = millis();

    steps_start = gait_get_steps_completed();
    gait_init();
    forward_left = steps;
    start_segment(A_NONE);
    running = true;

    Serial.printf("%d leg(s): %d steps, then soil sample. 'x' = stop, 's' = e-stop\n", n_legs, steps);
    }


void demo_stop(void)
{
    if (!running)
    {
        return;

    }   

    running = false;
    gait_stand();

    for (int leg = 0; leg < NUM_LEGS; leg++)
    {
        if (!demo_legs[leg]) continue;

        gait_set_leg_height_offset(leg, 0.0f);

        if (sm_get_state() == STATE_READY)
        {
            leg_set_foot(leg, { LEG_STAND_X_MM, LEG_STAND_Y_MM });
        }   
    }   

    if (probe_servo_is_down())
    {
        probe_servo_raise();             //not to leave probe in the ground

    }   

   

    Serial.println("mission stopped");

}   


bool demo_is_running(void)
{
    return running;

}




static void walk_tick(void)
{
    //IMU tilt -> extend / bend / normal

   for (int leg = 0; leg < NUM_LEGS; leg++)
    {
        if (!demo_legs[leg]) continue;
        update_tilt_level(leg);
        float wanted = 0.0f;
        if (tilt_level[leg] > 0)      wanted = EXTEND_MM;
        else if (tilt_level[leg] < 0) wanted = -BEND_MM;
        offset_mm[leg] += SMOOTH * (wanted - offset_mm[leg]);
        gait_set_leg_height_offset(leg, offset_mm[leg]);
    }


    //obstacle -> GO AROUND

    bool blocked = (obstacle_get_status() == OBSTACLE_BLOCKED);

    if (avoid == A_NONE && blocked)
    {
        forward_left -= gait_get_steps_completed() - seg_start;
        Serial.printf("OBSTACLE at %.1f cm -> turn away\n", obstacle_get_distance_cm());
        start_segment(A_TURN_AWAY);
    }

    paused = (avoid == A_PASS && blocked); 


    
//foot coordinates
   Point2D feet[NUM_LEGS];
    if (!paused) gait_update(feet);

    // 4. move every active leg
    for (int leg = 0; leg < NUM_LEGS; leg++)
    {
        if (!demo_legs[leg]) continue;

        Point2D target = feet[leg];
        if (paused)
        {
            target.x = LEG_STAND_X_MM;
            target.y = LEG_STAND_Y_MM + offset_mm[leg];
        }   // end of paused check

        LegResult r = set_foot_safe(leg, target);
        if (r != LEG_OK)
        {
            Serial.printf("leg %d: %s -> stopped\n", leg, leg_result_str(r));
            demo_stop();
            return;
        }  
    }  

    if (!paused && !gait_is_busy())
    {
        if (avoid == A_NONE)
        {
            for (int leg = 0; leg < NUM_LEGS; leg++)
            {
                if (!demo_legs[leg]) continue;
                gait_set_leg_height_offset(leg, 0.0f);
                leg_set_foot(leg, { LEG_STAND_X_MM, LEG_STAND_Y_MM });
            }
            go_to(M_STAND);
        }
        else if (avoid == A_TURN_AWAY)
        {
            if (obstacle_get_status() == OBSTACLE_BLOCKED) start_segment(A_TURN_AWAY);
            else                                          start_segment(A_PASS);
        }
        else if (avoid == A_PASS) start_segment(A_TURN_BACK);
        else                      start_segment(A_NONE);
    }
}   

static bool any_leg_moving(void)
{
    for (int leg = 0; leg < NUM_LEGS; leg++)
    {
        if (demo_legs[leg] && leg_is_moving(leg)) return true;
    }   
    return false;
}   

void demo_update(void)
{
    if (!running)
    {
        return;

    }  

    if (millis() - last_ms < PERIOD_MS)
    {
        return;                         

    }   

    last_ms = millis();

    unsigned long in_step = millis() - step_start;  

    switch (step)
    {
    case M_WALK:
        walk_tick();
        break;

    case M_STAND:                        
        if (!any_leg_moving())
        {
            probe_servo_lower();
            go_to(M_PROBE_DOWN);

        } 
        break;

    case M_PROBE_DOWN:                  
        if (!probe_servo_is_moving())
        {
            go_to(M_SOIL);

        }   
        break;

    case M_SOIL:                         
        if (in_step >= PROBE_TIME_MS)
        {
            int   raw = soil_sensor_read_raw();
            float pct = soil_sensor_read_moisture_pct();

            if (pct < 0.0f)
            {
                Serial.printf(" SOIL raw=%d (set SOIL_RAW_DRY/WET for %%)\n", raw);

            }
            else
            {
                Serial.printf(" SOIL raw=%d moisture=%.0f %%\n", raw, pct);

            }   

            probe_servo_raise();
            go_to(M_PROBE_UP);

        }  
        break;

    case M_PROBE_UP:
        if (!probe_servo_is_moving())
        {
            go_to(M_DONE);

        }  
        break;

    case M_DONE:
        running = false;
        Serial.println("missionfinished");
        break;

    }   

    //end of mission


    //status print while walking

    if (step == M_WALK && millis() - last_print >= PRINT_MS)
    {
        last_print = millis();
        Tilt t = imu_get_tilt();
        Serial.printf("step %d | roll=%.1f pitch=%.1f -> %s | dist=%.1f cm %s\n",
                      gait_get_steps_completed() - steps_start, t.roll_deg, t.pitch_deg,
                      tilt_level[0] > 0 ? "EXTEND" : (tilt_level[0] < 0 ? "BEND" : "normal"),
                      obstacle_get_distance_cm(), paused ? "STOPPED" : "walking");

    }   

}  
