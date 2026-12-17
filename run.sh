#!/bin/bash
# Usage: ./run.sh demo | sim | map | test | shell | stop
set -e
cd "$(dirname "$0")"
DESKTOP="http://localhost:6080/vnc.html?autoconnect=true&resize=scale"
ENTER='source /opt/ros/jazzy/setup.bash; [ -f /ws/install/setup.bash ] && source /ws/install/setup.bash; cd /ws'
in_ros() { docker exec $TTY mobile-manipulator bash -c "$ENTER; $*"; }
TTY=$([ -t 0 ] && [ -t 1 ] && echo -it || true)

start() {   # fresh container processes and an up-to-date build
  docker compose up -d --build
  docker compose restart -t 2
  sleep 3
  in_ros "colcon build --symlink-install"
  echo "Desktop: $DESKTOP"
}

case "$1" in
  demo)  start; in_ros "ros2 launch mm_mission bringup.launch.py mission:=true ${*:2}" ;;
  sim)   start; in_ros "ros2 launch mm_mission bringup.launch.py ${*:2}" ;;
  map)   start
         in_ros "ros2 launch mm_mission bringup.launch.py slam:=true gui:=false > /tmp/bringup.log 2>&1 &
                 ros2 run mm_mission map_tour &&
                 ros2 run nav2_map_server map_saver_cli -f /ws/src/mm_navigation/maps/indoor --ros-args -p use_sim_time:=true" ;;
  test)  docker compose up -d
         in_ros "colcon build --symlink-install && python3 -m pytest -q -p no:cacheprovider src/mm_mission/test" ;;
  shell) docker exec -it mobile-manipulator bash ;;
  stop)  docker compose stop ;;
  *)     sed -n 2p "$0"; exit 1 ;;
esac
