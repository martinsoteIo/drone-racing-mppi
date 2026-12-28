#!/bin/bash
# Simulación de la carrera de drones (la de la práctica 3) en segundo plano, sin VS Code.
# Son los mismos comandos que la tarea «Ej5 ▸ Lanzar entorno de la carrera».
#
#   ./entorno.sh start          Gazebo + plataforma + estimador + controlador + behaviors
#   ./entorno.sh start --rviz   lo mismo y RViz
#   ./entorno.sh stop           para todo (como la tarea «■ Parar todo»)
#   ./entorno.sh restart
#
# Los logs quedan en /tmp/arob_env/.
WS=${AROB_WS:-$HOME/arob_ws}      # /root/arob_ws en el docker; en Linux sin docker, ~/arob_ws
PKG=$WS/src/arob_lab_drones
LOG=/tmp/arob_env

source /opt/ros/humble/setup.bash
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"

launch() {   # launch <name> <command...>
  local name=$1; shift
  nohup "$@" > "$LOG/$name.log" 2>&1 &
}

running() {   # a simulation already launched (e.g. from an earlier terminal or VS Code task)
  pgrep -f '[a]s2_motion_controller|[a]s2_platform_gazebo|[g]z sim|[i]gn gazebo' > /dev/null
}

start() {
  mkdir -p "$LOG"
  cd "$PKG" || { echo "No existe $PKG"; exit 1; }
  launch sim ros2 launch as2_gazebo_assets launch_simulation.py simulation_config_file:=config/world.yaml
  sleep 5
  launch platform ros2 launch as2_platform_gazebo platform_gazebo_launch.py namespace:=drone0 \
         platform_config_file:=config/config.yaml simulation_config_file:=config/world.yaml
  sleep 2
  launch estimator ros2 launch as2_state_estimator state_estimator_launch.py namespace:=drone0 config_file:=config/config.yaml
  launch controller ros2 launch as2_motion_controller controller_launch.py namespace:=drone0 config_file:=config/config.yaml
  launch behaviors ros2 launch as2_behaviors_motion motion_behaviors_launch.py namespace:=drone0 config_file:=config/config.yaml
  if [ "${1:-}" = "--rviz" ]; then
    sleep 3
    launch rviz ros2 run rviz2 rviz2 -d config/config_file.rviz
  fi
  echo "Lanzado. Espera a ver el dron en Gazebo (unos 15-20 s); logs en $LOG"
}

stop() {
  pkill -INT -f '[r]os2 launch'; pkill -INT -f '[r]os2 run'; sleep 2
  pkill -9 -f '[g]azebo'; pkill -9 -f '[g]z sim'; pkill -9 -f '[r]os_gz_bridge'; pkill -9 -f '[a]s2_'
  pkill -9 -f '[r]viz2'; pkill -9 -f '[d]rone_race'
  echo "Todo parado."
}

case "${1:-}" in
  start)   if running; then
             echo "Ya hay una simulación en marcha: lanzarla otra vez duplica los nodos. Usa: bash entorno.sh restart"
             exit 1
           fi
           start "${2:-}" ;;
  stop)    stop ;;
  restart) stop; sleep 3; start "${2:-}" ;;
  *)       echo "Uso: $0 start [--rviz] | stop | restart [--rviz]"; exit 1 ;;
esac
