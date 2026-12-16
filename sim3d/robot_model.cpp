// 3D model of the robot for the laptop simulation (no physics). See robot_model.h.

#include <Arduino.h>
#include <math.h>
#include "robot_model.h"
#include "kinematics.h"
#include "stepper.h"
#include "leg.h"
#include "gait.h"
#include "../sim/sim.h"

static const float D2R = 0.01745329252f;
static const float R2D = 57.2957795131f;

static const leg_geometry GEOM = { LEG_MOTOR_SPACING, LEG_UPPER, LEG_LOWER };

static float deg_per_step[NUM_MOTORS];        // includes each motor's MOTOR_DIR from leg.cpp
static float com_x = COM_DEFAULT_X_MM, com_y = COM_DEFAULT_Y_MM;
static float slope_x = 0.0f, slope_y = 0.0f;  // ground rise per mm along world x / y

// The feet in order around the body, counter-clockwise seen from above:
// front left -> back left -> back right -> front right
static const int AROUND[NUM_LEGS] = { FRONT_LEFT, BACK_LEFT, BACK_RIGHT, FRONT_RIGHT };

// ---------------------------------------------------------------- setup

void model_init(void) {
    // Ask leg.cpp how many degrees one step is for each motor (including its direction),
    // so the simulation never needs its own copy of the calibration.
    for (int m = 0; m < NUM_MOTORS; m++) {
        if (!stepper_is_present(m)) { deg_per_step[m] = 0; continue; }
        long keep = stepper_get_position(m);
        stepper_set_position(m, 1000);
        deg_per_step[m] = leg_get_motor_angle(m) / 1000.0f;
        stepper_set_position(m, keep);
    }
}

void  model_set_com(float x_mm, float y_mm) { com_x = x_mm; com_y = y_mm; }
float model_com_x(void) { return com_x; }
float model_com_y(void) { return com_y; }

void model_set_slope(float rise_x_deg, float rise_y_deg) {
    slope_x = tanf(rise_x_deg * D2R);
    slope_y = tanf(rise_y_deg * D2R);
}

float model_ground_z(float x_mm, float y_mm) { return slope_x * x_mm + slope_y * y_mm; }

Vec3 model_hip(int leg) {
    bool front = (leg == FRONT_LEFT || leg == FRONT_RIGHT);
    bool left  = (leg == FRONT_LEFT || leg == BACK_LEFT);
    return { (front ? 1.0f : -1.0f) * BODY_HIP_LENGTH_MM / 2.0f,
             (left  ? 1.0f : -1.0f) * BODY_HIP_WIDTH_MM  / 2.0f,
             0.0f };
}

// ---------------------------------------------------------------- legs

// Leg frame (x forward, y DOWN) -> body frame (x forward, y left, z up)
static Vec3 leg_to_body(int leg, float x, float y) {
    Vec3 hip = model_hip(leg);
    return { hip.x + x, hip.y, hip.z - y };
}

// Knee of one side of the leg, with the knee bent OUTWARDS.
// motor_x: where the motor is (leg frame), side: -1 = knee goes to -x, +1 = to +x.
// The knee is LEG_UPPER from the motor and LEG_LOWER from the foot: two circles,
// and of their two crossing points we take the one further out.
static Point2D knee_out(float motor_x, Point2D foot, float side) {
    float dx = foot.x - motor_x, dy = foot.y;
    float d  = sqrtf(dx * dx + dy * dy);                         // motor to foot
    float c  = (LEG_UPPER * LEG_UPPER + d * d - LEG_LOWER * LEG_LOWER) / (2.0f * LEG_UPPER * d);
    if (c >  1.0f) c =  1.0f;                                    // foot out of reach: keep the
    if (c < -1.0f) c = -1.0f;                                    // drawing going instead of NaN
    float to_foot = atan2f(dy, dx);                              // direction motor -> foot
    float bend    = acosf(c);                                    // angle between that and the upper link
    // turning towards +x (smaller angle) or -x (bigger angle), whichever is the outer side
    float ang = (side < 0) ? to_foot + bend : to_foot - bend;
    return { motor_x + LEG_UPPER * cosf(ang), LEG_UPPER * sinf(ang) };
}

void model_leg_points(LegPoints out[NUM_LEGS]) {
    const float half = LEG_MOTOR_SPACING / 2.0f;
    for (int l = 0; l < NUM_LEGS; l++) {
        int ma = l * MOTORS_PER_LEG + JOINT_A, mb = l * MOTORS_PER_LEG + JOINT_B;

        // the REAL joint angles of the fake motors
        float a = sim_true_steps(ma) * deg_per_step[ma] * D2R;
        float b = sim_true_steps(mb) * deg_per_step[mb] * D2R;

        // Foot from the motor angles, same maths as kinematics.cpp
        Point2D foot = SOLVE_FK(GEOM, { a, b, true });

        // Knees: a 5-bar leg can reach the same foot with the knees bent IN or OUT.
        // The code's angles describe the knees-in way, but the real leg (and the CAD)
        // has the knees OUT. The foot is the same either way, so only the drawing changes:
        // put each knee where the upper link meets the lower link, on the outer side.
        Point2D knee_a = knee_out(-half, foot, -1.0f);
        Point2D knee_b = knee_out( half, foot, +1.0f);

        // This assumes LEG_X_SIGN = +1 for every leg (the value in leg.cpp right now)
        out[l].motor_a = leg_to_body(l, -half, 0);
        out[l].motor_b = leg_to_body(l,  half, 0);
        out[l].knee_a  = leg_to_body(l, knee_a.x, knee_a.y);
        out[l].knee_b  = leg_to_body(l, knee_b.x, knee_b.y);
        out[l].foot    = leg_to_body(l, foot.x, foot.y);
    }
}

// ---------------------------------------------------------------- resting on the ground

// A flat plane z = a*x + b*y + c (body frame)
typedef struct { float a, b, c; bool ok; } Plane;

static Plane plane_through(Vec3 p1, Vec3 p2, Vec3 p3) {
    Plane pl = { 0, 0, 0, false };
    // normal = (p2 - p1) x (p3 - p1)
    float ux = p2.x - p1.x, uy = p2.y - p1.y, uz = p2.z - p1.z;
    float vx = p3.x - p1.x, vy = p3.y - p1.y, vz = p3.z - p1.z;
    float nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
    if (fabsf(nz) < 1e-6f) return pl;               // the 3 feet are in a line
    pl.a = -nx / nz;
    pl.b = -ny / nz;
    pl.c = p1.z - pl.a * p1.x - pl.b * p1.y;
    pl.ok = true;
    return pl;
}

static float plane_z(const Plane &pl, float x, float y) { return pl.a * x + pl.b * y + pl.c; }

// Signed distance from point (px, py) to the edge p -> q of a counter-clockwise polygon.
// + = inside (left of the edge), - = outside.
static float edge_distance(Vec3 p, Vec3 q, float px, float py) {
    float ex = q.x - p.x, ey = q.y - p.y;
    float len = sqrtf(ex * ex + ey * ey);
    if (len < 1e-6f) return 0.0f;
    return (ex * (py - p.y) - ey * (px - p.x)) / len;
}

// Smallest edge distance = how far inside the polygon the point is (- = outside).
// pts must be in counter-clockwise order.
static float polygon_margin(const Vec3 *pts, int n, float px, float py) {
    float m = 1e9f;
    for (int i = 0; i < n; i++) {
        float d = edge_distance(pts[i], pts[(i + 1) % n], px, py);
        if (d < m) m = d;
    }
    return m;
}

// Where the centre of mass is "above" a ground plane, in body x/y.
// First straight down onto the plane, then shifted downhill if the ground is sloped
// (on a slope gravity pulls the weight towards the lower side).
static void com_on_plane(const Plane &pl, float gx_body, float gy_body, float *px, float *py) {
    float h = COM_Z_MM - plane_z(pl, com_x, com_y);     // height of the CoM above the plane
    float n = sqrtf(1.0f + pl.a * pl.a + pl.b * pl.b);
    float d = h / n;                                    // distance along the plane's normal
    // normal (pointing up) = (-a, -b, 1) / n
    *px = com_x + d * pl.a / n - h * gx_body;
    *py = com_y + d * pl.b / n - h * gy_body;
}

BodyRest model_rest(const LegPoints legs[NUM_LEGS], float yaw_deg) {
    BodyRest r = {};
    r.swing_leg = gait_swing_leg();

    // ground slope seen from the body (rise per mm along body x / y)
    float cy = cosf(yaw_deg * D2R), sy = sinf(yaw_deg * D2R);
    float gx = slope_x * cy + slope_y * sy;
    float gy = -slope_x * sy + slope_y * cy;

    // The ground touches the robot from below. Try every group of 3 feet: the ground can
    // only be the plane through them if the 4th foot is not below it. Of those planes,
    // the body rests on the one whose triangle has the centre of mass above it.
    // (4 feet at the same height: all 4 planes are the same, any of them works.)
    Plane best = { 0, 0, 0, false };
    float best_inside = -1e9f;
    bool  best_has_com = false;

    for (int skip = 0; skip < NUM_LEGS; skip++) {
        Vec3 tri[3];
        int n = 0;
        for (int k = 0; k < NUM_LEGS; k++)
            if (AROUND[k] != skip) tri[n++] = legs[AROUND[k]].foot;   // keeps counter-clockwise order

        Plane pl = plane_through(tri[0], tri[1], tri[2]);
        if (!pl.ok) continue;
        Vec3 other = legs[skip].foot;
        if (other.z < plane_z(pl, other.x, other.y) - 0.5f) continue;  // 4th foot would be under the ground

        float px, py;
        com_on_plane(pl, gx, gy, &px, &py);
        float inside = polygon_margin(tri, 3, px, py);
        bool  has_com = inside >= -0.01f;

        // prefer: triangle with the CoM in it, then the one without the lifted leg, then the "least outside"
        bool better = false;
        if (!best.ok)                                   better = true;
        else if (has_com && !best_has_com)              better = true;
        else if (has_com == best_has_com && has_com)    better = (skip == r.swing_leg);
        else if (!has_com && !best_has_com)             better = inside > best_inside;
        if (better) { best = pl; best_inside = inside; best_has_com = has_com; }
    }

    if (!best.ok) {                                     // legs not set up yet (before homing)
        best = { 0, 0, -LEG_STAND_Y_MM, true };
    }
    r.off_feet = !best_has_com;

    for (int l = 0; l < NUM_LEGS; l++) {
        Vec3 f = legs[l].foot;
        r.contact[l] = (f.z - plane_z(best, f.x, f.y)) < CONTACT_TOLERANCE_MM;
    }

    // body tilt, relative to the ground and then to gravity (adds the slope)
    float pitch_rel = atanf(best.a) * R2D;      // ground rises ahead in the body frame = nose points down
    float roll_rel  = -atanf(best.b) * R2D;     // ground rises on the left = left side low = right side high
    r.pitch_deg = pitch_rel - atanf(gx) * R2D;  // uphill ahead lifts the nose
    r.roll_deg  = roll_rel  + atanf(gy) * R2D;  // ground higher on the left lowers the right side
    r.height_mm = -best.c / sqrtf(1.0f + best.a * best.a + best.b * best.b);

    // Balance check: is the centre of mass inside the feet that SHOULD carry the robot?
    // While a leg swings that is the triangle of the other 3, otherwise all 4 feet.
    com_on_plane(best, gx, gy, &r.com_ground_x, &r.com_ground_y);
    Vec3 support[NUM_LEGS];
    int  n = 0;
    for (int k = 0; k < NUM_LEGS; k++)
        if (AROUND[k] != r.swing_leg) support[n++] = legs[AROUND[k]].foot;
    r.margin_mm = polygon_margin(support, n, r.com_ground_x, r.com_ground_y);

    return r;
}

// ---------------------------------------------------------------- odometry

bool model_fit_motion(const Vec3 prev[NUM_LEGS], const Vec3 now[NUM_LEGS], const bool use[NUM_LEGS],
                      float *dx, float *dy, float *dyaw) {
    // If the body moves by (dx, dy) and turns by w (small), a foot that stays put on the
    // ground moves the opposite way in the body frame:
    //     foot_x change = -dx + w * foot_y
    //     foot_y change = -dy - w * foot_x
    // With 2 or more feet that is more equations than unknowns, so we take the best fit
    // (least squares). If the feet "disagree" (a turn with legs that only swing forward
    // and back), the real feet would have to slide a bit; the fit spreads that evenly.
    double A[3][3] = { { 0 } }, rhs[3] = { 0 };
    int used = 0;
    for (int l = 0; l < NUM_LEGS; l++) {
        if (!use[l]) continue;
        used++;
        double ex = now[l].x - prev[l].x, ey = now[l].y - prev[l].y;
        double r1[3] = { -1, 0,  prev[l].y };    // equation for the x change
        double r2[3] = {  0, -1, -prev[l].x };   // equation for the y change
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) A[i][j] += r1[i] * r1[j] + r2[i] * r2[j];
            rhs[i] += r1[i] * ex + r2[i] * ey;
        }
    }
    if (used < 2) return false;

    // solve the 3x3 system with Cramer's rule
    auto det3 = [](double m[3][3]) {
        return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
             - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
             + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    };
    double D = det3(A);
    if (fabs(D) < 1e-9) return false;
    double sol[3];
    for (int k = 0; k < 3; k++) {
        double M[3][3];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++) M[i][j] = (j == k) ? rhs[i] : A[i][j];
        sol[k] = det3(M) / D;
    }
    *dx = (float)sol[0];
    *dy = (float)sol[1];
    *dyaw = (float)(sol[2] * R2D);
    return true;
}
