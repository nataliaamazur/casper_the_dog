# One-leg laptop simulation

Runs the **real** robot code (`state_machine.cpp`, `homing.cpp`, `leg.cpp`,
`kinematics.cpp`, `console.cpp`) on the laptop, with fake motors, switches and
Arduino functions instead of the hardware. Then MATLAB animates the result.

## Run it

1. Build + run (pick one):
   - double-click `sim/run_sim.bat`, or
   - `pio run -e native -t exec` in the project folder.

   Needs `g++` on the PATH (MSYS2: `C:\msys64\ucrt64\bin`).
2. Open `tools/animate_leg.m` in MATLAB and press **Run**.

## Change what it does

- **Commands:** edit `sim/commands.txt`. These are the same serial commands as on
  the robot (`h`, `t 0 2`, `f 0 20 105`, `a 0 45`, `p`, ...).
- **Dimensions, speeds, step size:** `include/config.h`. The simulation uses the same values as the robot.
- **Calibration** (home angles, joint limits, motor directions): top of `src/leg.cpp`.

## Files

| File | What |
|---|---|
| `sim/Arduino.h` | fake Arduino: `Serial` prints to the terminal, `millis()` is simulated time |
| `sim/sim.cpp` | fake steppers (AccelStepper-like speed/accel) and fake limit switches |
| `sim/sim_main.cpp` | feeds `commands.txt` to the console, logs to `sim/output/leg_sim.csv` |
| `tools/animate_leg.m` | MATLAB animation + foot-path plot |

## What it can't tell you

Torque, slipping, rope stretch, balance of the whole robot. It only checks the
geometry, the step resolution and the code logic.
