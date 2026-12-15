@echo off
rem Builds and runs the 3D laptop simulation with g++ (MSYS2), without PlatformIO.
rem Double-click it, or run  sim3d\run_sim3d.bat  from the project folder.
rem Same result as:  pio run -e sim3d -t exec

cd /d "%~dp0.."
if not exist .pio\sim mkdir .pio\sim

g++ -std=gnu++17 -Wall -Wextra -O2 -Isim -Iinclude ^
    src\kinematics.cpp src\leg.cpp src\homing.cpp src\state_machine.cpp src\console.cpp ^
    src\obstacle.cpp src\gait.cpp src\mission.cpp src\path_planner.cpp src\balance.cpp ^
    sim\sim.cpp sim3d\robot_model.cpp sim3d\sim3d_main.cpp -o .pio\sim\robot_sim3d.exe
if errorlevel 1 (
    echo.
    echo BUILD FAILED - see the errors above.
    pause
    exit /b 1
)

.pio\sim\robot_sim3d.exe sim3d\commands.txt
echo.
echo Now open tools\animate_robot_3d.m in MATLAB and press Run.
pause
