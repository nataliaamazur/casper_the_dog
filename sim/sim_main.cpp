/* Laptop simulation of one leg. Runs the REAL state machine / homing / leg / kinematics
 * code against fake motors and switches (sim.cpp), types the commands from
 * sim/commands.txt into the fake serial console, and logs everything to
 * sim/output/leg_sim.csv for tools/animate_leg.m (MATLAB).
 *
 * Build + run:   pio run -e native -t exec      (from the project folder) */

#include <Arduino.h>
#include <string>
#include <vector>
#include <fstream>
#include <filesystem>
#include "sim.h"
#include "config.h"
#include "state_machine.h"
#include "stepper.h"
#include "leg.h"

static const float DT_S          = 0.001f;   /* physics step: 1 ms */
static const int   LOG_EVERY     = 10;       /* write a CSV row every 10 ms */
static const float CMD_TIMEOUT_S = 60.0f;    /* give up waiting for one command after this */

static const char *DEFAULT_COMMANDS[] = { "h", "t 0 2", "f 0 20 105", "p" };

static std::vector<std::string> load_commands(const char *path) {
    std::vector<std::string> cmds;
    std::ifstream f(path);
    std::string line;
    while (std::getline(f, line)) {
        while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) line.pop_back();
        if (line.empty() || line[0] == '#') continue;
        cmds.push_back(line);
    }
    if (cmds.empty()) {
        printf("[sim] %s not found or empty, using built-in commands\n", path);
        for (const char *c : DEFAULT_COMMANDS) cmds.push_back(c);
    }
    return cmds;
}

/* "Idle" = nothing is moving and the robot is waiting for the next command. */
static bool robot_idle(void) {
    RobotState s = sm_get_state();
    return stepper_all_idle() && (s == STATE_INIT || s == STATE_READY || s == STATE_ERROR);
}

int main(int argc, char **argv) {
    const char *cmd_path = argc > 1 ? argv[1] : "sim/commands.txt";
    std::filesystem::create_directories("sim/output");

    sim_init();

    /* Degrees per step for each motor (incl. MOTOR_DIR), measured through leg.cpp
     * so the sim never needs its own copy of the calibration. */
    float deg_per_step[NUM_MOTORS] = { 0 };
    for (int m = SIM_FIRST_MOTOR; m <= SIM_LAST_MOTOR; m++) {
        stepper_set_position(m, 1000);
        deg_per_step[m] = leg_get_motor_angle(m) / 1000.0f;
        stepper_set_position(m, 0);
    }

    FILE *g = fopen("sim/output/geometry.csv", "w");
    fprintf(g, "motor_spacing,upper,lower,stand_x,stand_y,step_length,step_height\n");
    fprintf(g, "%g,%g,%g,%g,%g,%g,%g\n", LEG_MOTOR_SPACING, LEG_UPPER, LEG_LOWER,
            LEG_STAND_X_MM, LEG_STAND_Y_MM, STEP_LENGTH_MM, STEP_HEIGHT_MM);
    fclose(g);

    FILE *f = fopen("sim/output/leg_sim.csv", "w");
    fprintf(f, "t_s,state,command,a_true_deg,b_true_deg,a_believed_deg,b_believed_deg,"
               "foot_believed_x,foot_believed_y,target_x,target_y\n");

    std::vector<std::string> cmds = load_commands(cmd_path);
    Serial.begin(115200);
    sm_init();

    long tick = 0;
    for (size_t i = 0; i < cmds.size(); i++) {
        sim_feed_command(cmds[i].c_str());
        float waited = 0;
        /* run at least 50 ms so the command is picked up before we check for idle */
        while (waited < 0.05f || !robot_idle()) {
            sm_update();
            sim_advance(DT_S);
            waited += DT_S;
            if (tick++ % LOG_EVERY == 0) {
                Point2D fb = leg_get_foot(0), tg = leg_get_target_foot(0);
                fprintf(f, "%.3f,%s,\"%s\",%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f\n",
                        millis() / 1000.0, sm_state_str(sm_get_state()), cmds[i].c_str(),
                        sim_true_steps(0) * deg_per_step[0], sim_true_steps(1) * deg_per_step[1],
                        leg_get_motor_angle(0), leg_get_motor_angle(1), fb.x, fb.y, tg.x, tg.y);
            }
            if (waited > CMD_TIMEOUT_S) { printf("[sim] '%s' timed out\n", cmds[i].c_str()); break; }
        }
    }
    fclose(f);

    printf("[sim] done: %.1f s simulated, final state %s, error %s\n",
           millis() / 1000.0, sm_state_str(sm_get_state()), sm_error_str(sm_get_error()));
    printf("[sim] wrote sim/output/leg_sim.csv -> open tools/animate_leg.m in MATLAB\n");
    return sm_get_error() == ERR_NONE ? 0 : 1;
}
