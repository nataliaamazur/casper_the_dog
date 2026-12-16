// 3D laptop simulation of the whole robot, without physics.
//
// Runs the REAL robot code (state machine, homing, legs, gait, balance, mission,
// obstacle avoidance) against fake motors, a fake IMU and a fake ultrasonic sensor.
// Around it, a simple 3D world:
//   - the body rests on the feet that touch the ground, so it tilts if the
//     centre of mass is not inside the feet that should carry it (balance check),
//   - feet on the ground don't slide, so the body moves over the ground,
//   - obstacles are cylinders that the fake ultrasonic can see.
//
// It types the commands from sim3d/commands.txt into the fake serial console and
// writes sim3d/output/*.csv for tools/animate_robot_3d.m (MATLAB).
//
// Build + run:   pio run -e sim3d -t exec      (or double-click sim3d/run_sim3d.bat)

#include <Arduino.h>
#include <string>
#include <vector>
#include <fstream>
#include <sstream>
#include <filesystem>
#include "../sim/sim.h"
#include "robot_model.h"
#include "config.h"
#include "state_machine.h"
#include "stepper.h"
#include "leg.h"
#include "gait.h"
#include "mission.h"
#include "balance.h"
#include "obstacle.h"
#include "ultrasonic.h"

static const float D2R = 0.01745329252f;
static const float R2D = 57.2957795131f;

static const float DT_S          = 0.001f;   // simulation step: 1 ms
static const float CMD_TIMEOUT_S = 1800.0f;  // give up waiting for one command after 30 min
static int         log_every_ms  = 50;       // one CSV row every 50 ms ("@log_ms" changes it)

// ---------------------------------------------------------------- the world

typedef struct { float x, y, r; } Obstacle;  // cylinder, mm (world frame)
static std::vector<Obstacle> obstacles;

// Where the robot REALLY is (world frame). Starts where the mission thinks it starts:
// in the corner (0, 0), facing along +x.
static float true_x = 0, true_y = 0, true_yaw = 0;   // mm, mm, degrees

// "ideal": turns are as big as the code assumes (GAIT_TURN_DEG_PER_STEP per cycle).
// "geometric": turns are as big as the foot movements give if all feet slide equally.
static bool  ideal_turns = true;
static float turn_scale  = 1.0f;

// ---------------------------------------------------------------- results for the summary

static float min_margin = 1e9f, min_margin_t = 0;    // worst balance moment while walking
static float walk_time = 0, tipping_time = 0;        // seconds walking / with margin < 0
static int   off_feet_count = 0;                     // times the CoM left all 4 feet
static int   collisions = 0;                         // times the robot started touching an obstacle
static float touch_time = 0;                         // seconds spent touching one
static bool  touching = false;                       // touching an obstacle right now
static float closest_mm = 1e9f;                      // closest the robot came to an obstacle
static float geo_mm_per_cycle = 0, geo_deg_per_cycle = 0;

// ---------------------------------------------------------------- small helpers

static float wrap_deg(float a) {
    while (a >  180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

// Body frame -> world frame (mm). Rotation order: heading, then pitch, then roll.
static Vec3 to_world(Vec3 p, const BodyRest &rest) {
    float cr = cosf(rest.roll_deg * D2R),  sr = sinf(rest.roll_deg * D2R);
    float cp = cosf(rest.pitch_deg * D2R), sp = sinf(rest.pitch_deg * D2R);
    float cy = cosf(true_yaw * D2R),       sy = sinf(true_yaw * D2R);

    // roll about x (+ = right side down)
    Vec3 a = { p.x, p.y * cr - p.z * sr, p.y * sr + p.z * cr };
    // pitch about y (+ = nose down)
    Vec3 b = { a.x * cp + a.z * sp, a.y, -a.x * sp + a.z * cp };
    // heading about z (+ = counter-clockwise)
    Vec3 c = { b.x * cy - b.y * sy, b.x * sy + b.y * cy, b.z };

    float base_z = model_ground_z(true_x, true_y) + rest.height_mm;
    return { true_x + c.x, true_y + c.y, base_z + c.z };
}

// What the ultrasonic would measure right now (cm, -1 = no echo).
// Casts rays across the sensor's cone and takes the closest cylinder they hit.
static float ultrasonic_distance_cm(void) {
    float yaw = true_yaw * D2R;
    float sx = true_x + US_MOUNT_X_MM * cosf(yaw);
    float sy = true_y + US_MOUNT_X_MM * sinf(yaw);
    float best = 1e9f;

    for (float a = -US_CONE_HALF_DEG; a <= US_CONE_HALF_DEG; a += 1.0f) {
        float dx = cosf(yaw + a * D2R), dy = sinf(yaw + a * D2R);
        for (const Obstacle &o : obstacles) {
            // ray (sx, sy) + t * (dx, dy) against circle (o.x, o.y, o.r)
            float fx = sx - o.x, fy = sy - o.y;
            float b = fx * dx + fy * dy;
            float c = fx * fx + fy * fy - o.r * o.r;
            if (c <= 0) { best = 20.0f; continue; }        // sensor inside it: 2 cm
            float disc = b * b - c;
            if (disc < 0) continue;                        // this ray misses
            float t = -b - sqrtf(disc);
            if (t > 0 && t < best) best = t;
        }
    }
    float cm = best / 10.0f;
    return cm > US_MAX_RANGE_CM ? -1.0f : cm;
}

// Checks if the robot touches an obstacle. Uses the body outline, the feet and the sensor.
static void check_collision(const LegPoints legs[NUM_LEGS], const BodyRest &rest) {
    std::vector<Vec3> pts;
    // Body: a box from BODY_BACK_MM behind the hips to BODY_FRONT_MM in front of them.
    // As wide as the legs (not only the pipes), because the legs stick out at the sides.
    float hy = BODY_HIP_WIDTH_MM / 2.0f;
    for (float f = 0; f <= 1.001f; f += 0.0625f) {                     // points along the outline
        float x = -BODY_BACK_MM + f * BODY_LENGTH_MM;                  // back -> front
        float y = -hy + f * 2.0f * hy;                                 // right -> left
        pts.push_back(to_world({ x,  hy, 0 }, rest));
        pts.push_back(to_world({ x, -hy, 0 }, rest));
        pts.push_back(to_world({  BODY_FRONT_MM, y, 0 }, rest));
        pts.push_back(to_world({ -BODY_BACK_MM,  y, 0 }, rest));
    }
    for (int l = 0; l < NUM_LEGS; l++) {                               // all leg joints
        pts.push_back(to_world(legs[l].foot,   rest));
        pts.push_back(to_world(legs[l].knee_a, rest));
        pts.push_back(to_world(legs[l].knee_b, rest));
    }
    pts.push_back(to_world({ US_MOUNT_X_MM, 0, 0 }, rest));

    bool now = false;
    for (const Obstacle &o : obstacles) {
        for (const Vec3 &p : pts) {
            float gap = hypotf(p.x - o.x, p.y - o.y) - o.r;
            if (gap < closest_mm) closest_mm = gap;
            if (gap < 0) now = true;
        }
    }
    if (now && !touching) {
        collisions++;
        printf("[sim] COLLISION with an obstacle at t = %.1f s\n", millis() / 1000.0);
    }
    if (now) touch_time += DT_S;
    touching = now;
}

// ---------------------------------------------------------------- gait measurement

// Runs only the gait (no motors) and measures how far one cycle really moves the body,
// with the feet that the gait has on the ground. Gives the numbers to compare with
// WALK_MM_PER_CYCLE and GAIT_TURN_DEG_PER_STEP in config.h.
static void measure_gait(void) {
    for (int turn = 0; turn <= 1; turn++) {
        const int cycles = 2;
        gait_init();
        if (turn) gait_turn(cycles * GAIT_TURN_DEG_PER_STEP);
        else      gait_walk_steps(cycles);

        Vec3 prev[NUM_LEGS];
        bool have_prev = false;
        float x = 0, y = 0, yaw = 0;                    // body pose in its starting frame

        while (gait_is_busy()) {
            sim_advance(DT_S);
            Point2D feet[NUM_LEGS];
            gait_update(feet);

            Vec3 now[NUM_LEGS];
            bool use[NUM_LEGS];
            int swing = gait_swing_leg();
            for (int l = 0; l < NUM_LEGS; l++) {
                Vec3 hip = model_hip(l);
                now[l] = { hip.x + feet[l].x, hip.y, -feet[l].y };
                use[l] = (l != swing);                  // only the feet on the ground
            }
            float dx, dy, dyaw;
            if (have_prev && model_fit_motion(prev, now, use, &dx, &dy, &dyaw)) {
                float c = cosf(yaw * D2R), s = sinf(yaw * D2R);
                x += dx * c - dy * s;
                y += dx * s + dy * c;
                yaw += dyaw;
            }
            for (int l = 0; l < NUM_LEGS; l++) prev[l] = now[l];
            have_prev = true;
        }
        if (turn) geo_deg_per_cycle = yaw / cycles;
        else      geo_mm_per_cycle  = hypotf(x, y) / cycles;
    }
    gait_stand();
}

// ---------------------------------------------------------------- commands

// Reads the commands file. Empty lines and lines starting with // or # are skipped,
// and anything after // on a line is a comment.
static std::vector<std::string> load_commands(const char *path) {
    std::vector<std::string> cmds;
    std::ifstream f(path);
    std::string line;
    while (std::getline(f, line)) {
        size_t c = line.find("//");
        if (c != std::string::npos) line = line.substr(0, c);
        while (!line.empty() && (line.back() == '\r' || line.back() == ' ' || line.back() == '\t')) line.pop_back();
        size_t start = line.find_first_not_of(" \t");
        if (start == std::string::npos) continue;
        line = line.substr(start);
        if (line[0] == '#') continue;
        cmds.push_back(line);
    }
    if (cmds.empty()) printf("[sim] %s not found or empty\n", path);
    return cmds;
}

// Lines starting with @ set up the simulated world. The robot never sees them.
static void world_command(const std::string &line) {
    std::istringstream in(line.substr(1));
    std::string what;
    in >> what;
    if (what == "obstacle") {                           // @obstacle x_m y_m radius_m
        float x, y, r;
        if (in >> x >> y >> r) {
            obstacles.push_back({ x * 1000.0f, y * 1000.0f, r * 1000.0f });
            printf("[sim] obstacle at (%.2f, %.2f) m, radius %.2f m\n", x, y, r);
        }
    } else if (what == "com") {                         // @com x_mm y_mm
        float x, y;
        if (in >> x >> y) { model_set_com(x, y); printf("[sim] centre of mass at (%.0f, %.0f) mm\n", x, y); }
    } else if (what == "slope") {                       // @slope rise_along_x_deg rise_along_y_deg
        float sx, sy;
        if (in >> sx >> sy) { model_set_slope(sx, sy); printf("[sim] ground slope %.1f / %.1f deg\n", sx, sy); }
    } else if (what == "turns") {                       // @turns ideal | geometric
        std::string m;
        in >> m;
        ideal_turns = (m != "geometric");
        printf("[sim] turns: %s\n", ideal_turns ? "ideal" : "geometric");
    } else if (what == "log_ms") {                      // @log_ms 50
        int ms;
        if (in >> ms && ms > 0) log_every_ms = ms;
    } else {
        printf("[sim] unknown world command: %s\n", line.c_str());
    }
}

// "Idle" = nothing is moving and the robot is waiting for the next command.
static bool robot_idle(void) {
    RobotState s = sm_get_state();
    return stepper_all_idle() && (s == STATE_INIT || s == STATE_READY || s == STATE_ERROR);
}

// ---------------------------------------------------------------- logging

static void write_header(FILE *f) {
    fprintf(f, "t_s,state,command,x_mm,y_mm,z_mm,yaw_deg,pitch_deg,roll_deg,"
               "swing_leg,margin_mm,off_feet,com_x_mm,com_y_mm,contact_mask,"
               "us_cm,obstacle,touching,mission_x_m,mission_y_m,mission_heading_deg");
    for (int l = 0; l < NUM_LEGS; l++) fprintf(f, ",bal%d_mm", l);
    const char *pts[5] = { "ma", "mb", "ka", "kb", "ft" };   // motor A/B, knee A/B, foot
    for (int l = 0; l < NUM_LEGS; l++)
        for (int p = 0; p < 5; p++)
            fprintf(f, ",L%d_%s_x,L%d_%s_y,L%d_%s_z", l, pts[p], l, pts[p], l, pts[p]);
    fprintf(f, "\n");
}

static void write_row(FILE *f, const std::string &cmd, const LegPoints legs[NUM_LEGS], const BodyRest &rest) {
    Vec3 body = to_world({ 0, 0, 0 }, rest);
    Vec3 com  = to_world({ rest.com_ground_x, rest.com_ground_y, 0 }, rest);
    int mask = 0;
    for (int l = 0; l < NUM_LEGS; l++) if (rest.contact[l]) mask |= 1 << l;
    Position mp = mission_get_position();

    fprintf(f, "%.3f,%s,\"%s\",%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%d,%.1f,%d,%.1f,%.1f,%d,%.1f,%s,%d,%.3f,%.3f,%.1f",
            millis() / 1000.0, sm_state_str(sm_get_state()), cmd.c_str(),
            body.x, body.y, body.z, true_yaw, rest.pitch_deg, rest.roll_deg,
            rest.swing_leg, rest.margin_mm, rest.off_feet ? 1 : 0, com.x, com.y, mask,
            ultrasonic_get_distance_cm(), obstacle_status_str(obstacle_get_status()), touching ? 1 : 0,
            mp.x_m, mp.y_m, mp.heading_deg);
    for (int l = 0; l < NUM_LEGS; l++) fprintf(f, ",%.2f", balance_get_leg_offset(l));
    for (int l = 0; l < NUM_LEGS; l++) {
        const Vec3 p[5] = { legs[l].motor_a, legs[l].motor_b, legs[l].knee_a, legs[l].knee_b, legs[l].foot };
        for (int k = 0; k < 5; k++) {
            Vec3 w = to_world(p[k], rest);
            fprintf(f, ",%.1f,%.1f,%.1f", w.x, w.y, w.z);
        }
    }
    fprintf(f, "\n");
}

// ---------------------------------------------------------------- main

int main(int argc, char **argv) {
    const char *cmd_path = argc > 1 ? argv[1] : "sim3d/commands.txt";
    std::filesystem::create_directories("sim3d/output");

    sim_init_motors(0, NUM_MOTORS - 1);        // all 8 motors
    sim_enable_ultrasonic(true);
    model_init();

    // measure the gait before the robot starts (uses only the gait, nothing moves)
    measure_gait();
    turn_scale = 1.0f;
    printf("[sim] gait, measured from the foot movements: %.1f mm per walk cycle, %.1f deg per turn cycle\n",
           geo_mm_per_cycle, geo_deg_per_cycle);

    std::vector<std::string> cmds = load_commands(cmd_path);

    // world setup lines first, so the files below are complete
    for (const std::string &c : cmds) if (c[0] == '@') world_command(c);
    if (ideal_turns && fabsf(geo_deg_per_cycle) > 0.1f)
        turn_scale = GAIT_TURN_DEG_PER_STEP / geo_deg_per_cycle;

    FILE *g = fopen("sim3d/output/geometry.csv", "w");
    fprintf(g, "motor_spacing,upper,lower,hip_length,hip_width,body_thickness,us_mount_x,us_cone_half_deg,"
               "obstacle_near_cm,obstacle_blocked_cm,body_front,body_back,body_width\n");
    fprintf(g, "%g,%g,%g,%g,%g,%g,%g,%g,%g,%g,%g,%g,%g\n", LEG_MOTOR_SPACING, LEG_UPPER, LEG_LOWER,
            BODY_HIP_LENGTH_MM, BODY_HIP_WIDTH_MM, BODY_THICKNESS_MM, US_MOUNT_X_MM, US_CONE_HALF_DEG,
            OBSTACLE_NEAR_CM, OBSTACLE_BLOCKED_CM, BODY_FRONT_MM, BODY_BACK_MM, BODY_WIDTH_MM);
    fclose(g);

    FILE *ob = fopen("sim3d/output/obstacles.csv", "w");
    fprintf(ob, "x_mm,y_mm,r_mm\n");
    for (const Obstacle &o : obstacles) fprintf(ob, "%.1f,%.1f,%.1f\n", o.x, o.y, o.r);
    fclose(ob);

    FILE *f = fopen("sim3d/output/robot_sim.csv", "w");
    write_header(f);

    Serial.begin(115200);
    sm_init();

    LegPoints legs[NUM_LEGS];
    model_leg_points(legs);
    BodyRest rest = model_rest(legs, true_yaw);
    Vec3 prev_feet[NUM_LEGS];
    bool prev_contact[NUM_LEGS];
    for (int l = 0; l < NUM_LEGS; l++) { prev_feet[l] = legs[l].foot; prev_contact[l] = rest.contact[l]; }

    unsigned long last_log_ms = 0, last_us_ms = 0;

    for (size_t i = 0; i < cmds.size(); i++) {
        if (cmds[i][0] == '@') continue;                    // world setup, already done
        sim_feed_command(cmds[i].c_str());
        float waited = 0;

        // run at least 50 ms so the command is picked up before we check for idle
        while (waited < 0.05f || !robot_idle()) {
            sm_update();                                    // the real robot code
            sim_advance(DT_S);                              // fake motors + clock
            waited += DT_S;

            // where are the legs, how does the body sit on them?
            model_leg_points(legs);
            rest = model_rest(legs, true_yaw);

            // move the body over the ground, using feet that stayed on it
            bool use[NUM_LEGS];
            Vec3 now[NUM_LEGS];
            for (int l = 0; l < NUM_LEGS; l++) {
                now[l] = legs[l].foot;
                // only feet that touch the ground AND that the gait has on the ground.
                // A swinging foot that just scrapes the ground would drag the body back.
                use[l] = rest.contact[l] && prev_contact[l] && l != rest.swing_leg;
            }
            float dx, dy, dyaw;
            if (model_fit_motion(prev_feet, now, use, &dx, &dy, &dyaw)) {
                float c = cosf(true_yaw * D2R), s = sinf(true_yaw * D2R);
                true_x += dx * c - dy * s;
                true_y += dx * s + dy * c;
                true_yaw = wrap_deg(true_yaw + dyaw * turn_scale);
            }
            for (int l = 0; l < NUM_LEGS; l++) { prev_feet[l] = now[l]; prev_contact[l] = rest.contact[l]; }

            // fake sensors
            sim_set_imu(rest.roll_deg, rest.pitch_deg, true_yaw);
            if (millis() - last_us_ms >= ULTRASONIC_PERIOD_MS) {
                last_us_ms = millis();
                sim_ultrasonic_reading(ultrasonic_distance_cm());
            }
            check_collision(legs, rest);

            // balance statistics, only while the gait runs
            if (gait_is_busy()) {
                walk_time += DT_S;
                if (rest.margin_mm < 0) tipping_time += DT_S;
                if (rest.margin_mm < min_margin) { min_margin = rest.margin_mm; min_margin_t = millis() / 1000.0f; }
                static bool was_off = false;
                if (rest.off_feet && !was_off) off_feet_count++;
                was_off = rest.off_feet;
            }

            if (millis() - last_log_ms >= (unsigned long)log_every_ms) {
                last_log_ms = millis();
                write_row(f, cmds[i], legs, rest);
            }
            if (waited > CMD_TIMEOUT_S) { printf("[sim] '%s' timed out\n", cmds[i].c_str()); break; }
        }
    }
    fclose(f);

    // ---------------- summary ----------------
    Position mp = mission_get_position();
    printf("\n========== SIMULATION SUMMARY ==========\n");
    printf("simulated %.1f s, final state %s, error: %s\n",
           millis() / 1000.0, sm_state_str(sm_get_state()), sm_error_str(sm_get_error()));
    printf("\nGAIT (from the foot movements)\n");
    printf("  walk: %.1f mm per cycle   (config WALK_MM_PER_CYCLE = %.1f)\n", geo_mm_per_cycle, (float)WALK_MM_PER_CYCLE);
    printf("  turn: %.1f deg per cycle  (config GAIT_TURN_DEG_PER_STEP = %.1f)%s\n", geo_deg_per_cycle,
           (float)GAIT_TURN_DEG_PER_STEP, ideal_turns ? "  -> simulated as the config value (@turns ideal)" : "");
    printf("\nBALANCE (centre of mass vs the feet on the ground, while walking)\n");
    if (walk_time > 0) {
        printf("  smallest margin: %.1f mm at t = %.1f s  (+ = inside, - = outside)\n", min_margin, min_margin_t);
        printf("  time with the CoM outside the support triangle: %.1f of %.1f s walking (%.0f%%)\n",
               tipping_time, walk_time, 100.0f * tipping_time / walk_time);
        printf("  -> %s\n", min_margin >= 10.0f ? "OK: always at least 1 cm inside"
                         : min_margin >= 0  ? "TIGHT: inside, but less than 1 cm from tipping"
                                            : "TIPS: the robot would fall onto the lifted foot");
        if (off_feet_count) printf("  CoM left all 4 feet %d time(s): the robot falls over\n", off_feet_count);
    } else {
        printf("  the robot did not walk\n");
    }
    printf("\nPOSITION\n");
    printf("  real:            (%.2f, %.2f) m, heading %.0f deg\n", true_x / 1000, true_y / 1000, true_yaw);
    printf("  mission thinks:  (%.2f, %.2f) m, heading %.0f deg\n", mp.x_m, mp.y_m, mp.heading_deg);
    printf("  difference:      %.2f m\n", hypotf(true_x / 1000 - mp.x_m, true_y / 1000 - mp.y_m));
    if (!obstacles.empty()) {
        printf("\nOBSTACLES\n");
        printf("  collisions: %d, touching an obstacle for %.1f s in total\n", collisions, touch_time);
        printf("  closest the robot came: %.0f mm\n", closest_mm);
    }
    printf("\n[sim] wrote sim3d/output/robot_sim.csv -> run tools/animate_robot_3d.m in MATLAB\n");

    return 0;    // always 0, so PlatformIO doesn't say FAILED: the result is in the summary above
}
