#ifndef ROBOT_MODEL_H
#define ROBOT_MODEL_H

// 3D model of the whole robot for the laptop simulation, without physics.
//
// It does NOT simulate forces. It only answers geometric questions:
//   - where are the legs, given the real motor angles?
//   - which feet touch the ground, and how is the body tilted because of that?
//   - is the centre of mass inside the feet that are on the ground (balance check)?
//   - how far did the body move over the ground (feet on the ground don't slip)?
//
// Body frame: x = forward, y = left, z = up, origin in the middle between the 4 hips.
// Leg frame (robot code): x = forward, y = DOWN, origin halfway between the 2 motors.
//
// The legs are drawn with the knees OUT, like the CAD and the real robot: each upper
// link hangs down on its own side, and the lower links make a V down to the foot.

#include "types.h"
#include "config.h"

// ---------- Robot dimensions, from the CAD assembly (group_4D.stp) ----------
// The balance result depends a lot on them.
// Hip = the middle between the two motor shafts of a leg.
#define BODY_HIP_LENGTH_MM   545.0f   // front hips to back hips (CAD: 545.3)
#define BODY_HIP_WIDTH_MM    369.0f   // left legs to right legs, measured at the feet (CAD: 369)
#define BODY_LENGTH_MM       ROBOT_LENGTH_MM   // 1 m, the frame pipes (set in config.h)
#define BODY_FRONT_MM        516.0f   // front end of the body, ahead of the middle of the hips
#define BODY_BACK_MM         (BODY_LENGTH_MM - BODY_FRONT_MM)   // back end, behind the middle of the hips
#define BODY_WIDTH_MM        235.0f   // frame pipes, outside to outside (the legs stick out further)
#define BODY_THICKNESS_MM     60.0f   // only for the drawing

// Centre of mass, in the body frame. (0, 0) = exactly in the middle of the 4 hips.
// Still a guess: the CAD has no masses. The battery is about 2 cm behind the middle,
// the electronics box about 4 cm in front of it, the probe at the back.
// Move it with "@com x y" in the commands file to see how sensitive the balance is.
#define COM_DEFAULT_X_MM       0.0f
#define COM_DEFAULT_Y_MM       0.0f
#define COM_Z_MM              20.0f   // height above the hips

// Ultrasonic sensor: on the front of the body, looking straight ahead.
#define US_MOUNT_X_MM        BODY_FRONT_MM   // on the front end of the body (CAD: 517 mm)
#define US_CONE_HALF_DEG      15.0f   // HC-SR04 sees about +-15 deg
#define US_MAX_RANGE_CM      400.0f

// A foot counts as "on the ground" if it is closer than this to the ground.
#define CONTACT_TOLERANCE_MM   1.0f

typedef struct { float x, y, z; } Vec3;

// Everything about one leg, in the body frame (mm)
typedef struct {
    Vec3 motor_a, motor_b;     // the two motor shafts
    Vec3 knee_a, knee_b;       // end of each upper link
    Vec3 foot;
} LegPoints;

// How the body rests on the ground at one moment
typedef struct {
    float height_mm;           // body origin above the ground
    float roll_deg;            // + = right side low (same sign as the IMU)
    float pitch_deg;           // + = nose low       (same sign as the IMU)
    bool  contact[NUM_LEGS];   // foot touches the ground
    int   swing_leg;           // leg the gait has in the air, -1 = none
    float margin_mm;           // balance: distance from the centre of mass to the edge of the
                               // feet that should carry the robot. + = inside (stable),
                               // - = outside (it would tip onto the lifted foot)
    float com_ground_x, com_ground_y;   // where the centre of mass is above the ground (body frame)
    bool  off_feet;            // centre of mass outside all 4 feet: the robot falls over
} BodyRest;

void  model_init(void);                                      // call once, before sm_init()
void  model_set_com(float x_mm, float y_mm);
void  model_set_slope(float rise_x_deg, float rise_y_deg);   // ground slope along world x / y
float model_com_x(void);
float model_com_y(void);

// Where the hip of a leg is in the body frame (z = 0)
Vec3  model_hip(int leg);

// Leg points from the REAL motor positions of the fake motors (not what the code believes)
void  model_leg_points(LegPoints out[NUM_LEGS]);

// Puts the body on the ground. yaw_deg is needed only when the ground is sloped.
BodyRest model_rest(const LegPoints legs[NUM_LEGS], float yaw_deg);

// How the body moved between two moments, from the feet that stayed on the ground
// (feet on the ground don't slide, so the body must have moved the opposite way).
// prev/now: foot positions in the body frame. use[]: which feet to trust.
// dx, dy in mm (body frame), dyaw in degrees (+ = counter-clockwise).
// Returns false if fewer than 2 feet could be used.
bool  model_fit_motion(const Vec3 prev[NUM_LEGS], const Vec3 now[NUM_LEGS], const bool use[NUM_LEGS],
                       float *dx, float *dy, float *dyaw);

// Ground height (mm) at a world position (mm)
float model_ground_z(float x_mm, float y_mm);

#endif
