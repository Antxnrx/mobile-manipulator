#!/bin/bash
# Start the browser desktop, then run the requested command with ROS sourced.
rm -f /tmp/.X1-lock /tmp/.X11-unix/X1
Xvnc :1 -geometry 1440x900 -depth 24 -SecurityTypes None -localhost yes >/tmp/xvnc.log 2>&1 &
for _ in $(seq 1 50); do [ -S /tmp/.X11-unix/X1 ] && break; sleep 0.1; done
fluxbox >/tmp/fluxbox.log 2>&1 &
websockify --web /usr/share/novnc 6080 localhost:5901 >/tmp/novnc.log 2>&1 &

source /opt/ros/jazzy/setup.bash
[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash
exec "$@"
