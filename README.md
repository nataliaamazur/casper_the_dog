# Casper
Autonomous four-legged robot that walks a specified field and measures soil moisture.
SPRO3 project, SDU Mechatronics, 2026. Team 4D

## Which code is where
- `main`: the full system (console, state machine, mission, path planning, obstacle avoidance, simulations)
- `testwithobstacleavoid`: the code that ran on the real robot for tests, since we worked with two legs and rollers instead of four legs. The mission is in `src/demo.cpp`

## Folders
- `src/`, `include/`: robot code. All settings are in `include/config.h`
- `sim/`: one-leg simulation
- `sim3d/`: whole-robot simulation
- `tools/`: MATLAB animations of the simulations

## How to run (PlatformIO)
- Build the firmware: `pio run -e esp32-s3`
- 2D simulation (one leg): `pio run -e native -t exec`
- 3D simulation (full body): `pio run -e sim3d -t exec`

## Controlling the robot
- **USB:** movement and missions. Open the serial monitor at 115200 baud and type `help` to see all commands. Using those commands, you can test functionalities seperately, or run a full mission, with your own area dimensions and number of sample points picked out.
- **Wi-Fi:** soil data. Connect to the robot's own network, then open a TCP connection to `192.168.4.1`, port 8080. Commands: `send`, `dump`, `clear`.
  
## Limitations/future improvements
- On `main`, the robot only stands still at each sample point. Lowering the probe and measuring is done in the demo branch. Ideally, those should be integrated.
- Leg calibration and limit switch wiring on `main` differ from the final robot, due to unexpected complications with the hardware.
- Position is estimated from steps, so it drifts over time.
- Soil moisture percentages are not finally calibrated.
- Adding a body shift before lifting a foot, so the center of mass stays inside the support triangle would increase stability.
- Balance correction is switched off (`BALANCE_GAIN` is 0) because it was unstable in simulation. Tilt is only used for the safety stop.
- Do not upload `main` to the robot without first checking the leg calibration and limit switch wiring.
