@echo off
rem Builds and runs the one-leg laptop simulation with g++ (MSYS2), without PlatformIO.
rem Double-click it, or run  sim\run_sim.bat  from the project folder.
rem Same result as:  pio run -e native -t exec

cd /d "%~dp0.."
if not exist .pio\sim mkdir .pio\sim

g++ -std=gnu++17 -Wall -Wextra -O1 -Isim -Iinclude ^
    src\kinematics.cpp src\leg.cpp src\homing.cpp src\state_machine.cpp src\console.cpp src\obstacle.cpp src\gait.cpp src\mission.cpp src\path_planner.cpp src\balance.cpp ^
    sim\sim.cpp sim\sim_main.cpp -o .pio\sim\leg_sim.exe
if errorlevel 1 (
    echo.
    echo BUILD FAILED - see the errors above.
    pause
    exit /b 1
)

.pio\sim\leg_sim.exe sim\commands.txt
echo.
echo Now open tools\animate_leg.m in MATLAB and press Run.
pause
