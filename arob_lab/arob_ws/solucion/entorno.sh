#!/bin/bash
# The simulation of the lab: Gazebo with the drone, and Aerostack2.
#
#   bash entorno.sh start              starts it (it needs some 20 seconds)
#   bash entorno.sh start --rviz       and opens RViz, to see the gates and what the MPPI wants to do
#   bash entorno.sh start --headless   without the window of Gazebo, for a slow computer
#   bash entorno.sh stop               stops everything
#   bash entorno.sh restart            stops it and starts it again, with the same options
#
# What each program prints is in /tmp/arob_env/

PACKAGE=$(cd "$(dirname "$0")/../src/arob_lab_drones" && pwd)      # where lab 3 has the configuration of the simulation
LOG=/tmp/arob_env
source /opt/ros/humble/setup.bash

launch() {      # launch <name of the log> <command>
  local name=$1; shift
  nohup "$@" > "$LOG/$name.log" 2>&1 &
}

running() {     # is there a simulation already? Two at the same time do not work
  pgrep -f '[a]s2_motion_controller|[a]s2_platform_gazebo|[g]z sim|[i]gn gazebo' > /dev/null
}

start() {
  local headless=false rviz=false
  for option in "$@"; do
    case "$option" in
      --headless) headless=true ;;
      --rviz) rviz=true ;;
      *) echo "Unknown option: $option"; exit 1 ;;
    esac
  done
  mkdir -p "$LOG"
  cd "$PACKAGE" || exit 1
  launch sim ros2 launch as2_gazebo_assets launch_simulation.py headless:=$headless simulation_config_file:=config/world.yaml
  sleep 5
  launch platform ros2 launch as2_platform_gazebo platform_gazebo_launch.py namespace:=drone0 \
         platform_config_file:=config/config.yaml simulation_config_file:=config/world.yaml
  sleep 2
  launch estimator ros2 launch as2_state_estimator state_estimator_launch.py namespace:=drone0 config_file:=config/config.yaml
  launch controller ros2 launch as2_motion_controller controller_launch.py namespace:=drone0 config_file:=config/config.yaml
  launch behaviors ros2 launch as2_behaviors_motion motion_behaviors_launch.py namespace:=drone0 config_file:=config/config.yaml
  if $rviz; then
    sleep 3
    launch rviz rviz2 -d config/config_file.rviz
  fi
  sleep 10
  echo "Simulation started. Logs in $LOG"
}

stop() {
  pkill -INT -f '[r]os2 launch'
  sleep 2
  pkill -9 -f '[g]azebo'
  pkill -9 -f '[g]z sim'
  pkill -9 -f '[r]os_gz_bridge'
  pkill -9 -f '[a]s2_'
  pkill -9 -f '[r]viz2'
  pkill -9 -f '^[^ ]*python3 [^ ]*drone_race'
  echo "Simulation stopped"
}

command=${1:-}
shift
case "$command" in
  start)
    if running; then
      echo "There is a simulation already. To start again: bash entorno.sh restart"
      exit 1
    fi
    start "$@" ;;
  stop) stop ;;
  restart) stop; sleep 3; start "$@" ;;
  *) echo "Use: bash entorno.sh start | stop | restart [--rviz] [--headless]"; exit 1 ;;
esac
