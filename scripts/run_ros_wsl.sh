#!/usr/bin/env bash
# Run inside WSL2 (Ubuntu 22.04, ROS 2 Humble):
#   ./run_ros_wsl.sh                 # link + TriOrb API emulator + A-method mission + RViz
#   ./run_ros_wsl.sh mission:=false  # link + API only (drive it yourself)
set -e
PROJ="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
cd "$PROJ/ros2_ws"
if [ ! -f install/triorb_sim_bridge/share/triorb_sim_bridge/package.xml ] || [ "$REBUILD" = "1" ]; then
  colcon build --symlink-install --packages-up-to triorb_sim_bridge triorb_drive_interface triorb_static_interface
fi
source install/setup.bash
# flight recorder (trajectory.csv / events.csv) under logs/ unless a log_dir:= was given
case " $* " in *" log_dir:="*) ;; *) set -- "$@" "log_dir:=$PROJ/logs/flow_$(date +%Y%m%d_%H%M%S)" ;; esac
exec ros2 launch triorb_sim_bridge a_method_demo.launch.py "$@"
