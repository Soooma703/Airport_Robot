@echo off
REM Launch the TriOrb airport-cargo simulation in Isaac Sim (Windows).
REM ROS 2 runs in WSL2: start scripts/run_ros_wsl.sh there; it connects to 127.0.0.1:24100.
REM Options: --headless  --roof  --max-time SEC  --port N  --link dds (native rclpy, see docs)
setlocal
set ISAAC_ROOT=C:\isaacsim
set PROJ=%~dp0..
call "%ISAAC_ROOT%\python.bat" "%PROJ%\isaac\triorb_sim.py" %*
endlocal
