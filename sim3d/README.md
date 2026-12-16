# 3D simulation of the whole robot (no physics)

Runs the **real** robot code on the laptop: state machine, homing, legs, gait,
balance, mission and obstacle avoidance. The motors, IMU and ultrasonic are fakes.
Around the robot is a simple 3D world, and MATLAB animates the result.

## Run it

1. Build and run (pick one):
   - double-click `sim3d/run_sim3d.bat`, or
   - `pio run -e sim3d -t exec` in the project folder.

   Needs `g++` on the PATH (MSYS2: `C:\msys64\ucrt64\bin`), like the one-leg simulation.
2. Read the summary it prints at the end.
3. Open `tools/animate_robot_3d.m` in MATLAB and press **Run**.

## Change what it does

Edit `sim3d/commands.txt`. Normal lines are typed into the robot's serial console,
like on the real robot (`h`, `m 2 1 2`, `g`, `w 5`, `q 90`, `p`, ...).
Lines starting with `@` set up the world instead:

| Line | What it does |
|---|---|
| `@obstacle 2.5 0.5 0.10` | cylinder at x = 2.5 m, y = 0.5 m, radius 0.10 m (field frame, start corner = 0 0) |
| `@com 20 0` | move the centre of mass 20 mm forward (mm from the middle of the 4 hips) |
| `@slope 5 0` | ground rises 5 deg along the field's x |
| `@turns ideal` | turns are exactly as big as the code assumes (default) |
| `@turns geometric` | turns are as big as the foot movements give |
| `@log_ms 50` | one CSV row every 50 ms |

The robot's settings come from `include/config.h`, so the simulation always tests
the same values as the robot. The body sizes (hip spacing, leg width, 1 m frame, sensor
position) come from the CAD assembly and are at the top of `sim3d/robot_model.h`.
The legs are drawn with the knees OUT, like the CAD and the real robot.
**The centre of mass is still a guess** (the CAD has no masses).

## What the model does

- **Legs:** drawn from the REAL positions of the fake motors, so a leg that lags
  behind its target shows up as a wrong foot position.
- **Resting on the ground:** the body sits on the feet that touch the ground. If
  the centre of mass is not inside them, the body tilts onto the lifted foot.
  The fake IMU reports that tilt, so the balance code reacts to it.
- **Balance check:** the "margin" is how far the centre of mass is inside the
  feet that should carry the robot. Negative = it would tip over.
- **Moving over the ground:** feet on the ground don't slide, so the body moves
  the opposite way. Turning makes the feet slide a bit, because the legs can only
  swing forward and back. The model spreads that evenly over the feet.
- **Ultrasonic:** rays in a +-15 deg cone from the front of the body, then the same
  median filter as `ultrasonic.cpp`.
- **Collisions:** the body outline, the feet and the sensor are checked against
  every obstacle.

## What it can't tell you

Torque, motors skipping steps, feet slipping, the robot actually falling over,
rope stretch, sensor noise. It answers "does the code do the right thing, and is
the geometry OK?", not "is the robot strong enough?".

## Files

| File | What |
|---|---|
| `sim3d/sim3d_main.cpp` | runs the robot code, the world, the fake sensors, logging and the summary |
| `sim3d/robot_model.cpp/.h` | leg positions, resting on the ground, balance margin, body movement |
| `sim/sim.cpp` | fake motors, switches, IMU, ultrasonic and Arduino (shared with the one-leg sim) |
| `tools/animate_robot_3d.m` | MATLAB 3D animation, balance/ultrasonic/tilt plots, path from above |
