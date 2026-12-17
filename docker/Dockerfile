# ROS 2 Jazzy + Gazebo Harmonic + Nav2 + MoveIt 2, with a browser desktop.
FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive

# packages.ros.org can be extremely slow; use a mirror. Packages are still verified with
# the ROS signing key. Override with --build-arg ROS_MIRROR=http://packages.ros.org
ARG ROS_MIRROR=https://mirror.umd.edu/packages.ros.org
RUN grep -rlE 'https?://packages.ros.org' /etc/apt/sources.list.d /usr/share/ros-apt-source 2>/dev/null \
      | xargs -r sed -i -E "s#https?://packages.ros.org#${ROS_MIRROR}#g" \
 && printf 'Acquire::Retries "5";\nAcquire::http::Timeout "30";\nAcquire::https::Timeout "30";\n' \
      > /etc/apt/apt.conf.d/80-retries

# Simulation and control (ros-gz pulls in Gazebo Harmonic via the vendor packages)
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
      ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
      ros-jazzy-xacro ros-jazzy-joint-state-publisher ros-jazzy-robot-state-publisher \
    && rm -rf /var/lib/apt/lists/*

# Navigation
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-simple-commander \
      ros-jazzy-slam-toolbox ros-jazzy-robot-localization \
    && rm -rf /var/lib/apt/lists/*

# Manipulation, perception, visualisation
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-moveit ros-jazzy-rviz2 ros-jazzy-cv-bridge ros-jazzy-image-transport \
      ros-jazzy-tf2-geometry-msgs ros-jazzy-tf-transformations \
      ros-jazzy-teleop-twist-keyboard ros-jazzy-rqt-image-view \
      python3-opencv python3-numpy python3-pytest \
    && rm -rf /var/lib/apt/lists/*

# Browser desktop: TigerVNC + fluxbox + noVNC, software OpenGL (no GPU on macOS Docker)
RUN apt-get update && apt-get install -y --no-install-recommends \
      tigervnc-standalone-server novnc websockify fluxbox xterm \
      libgl1-mesa-dri mesa-utils tini procps imagemagick x11-apps \
    && rm -rf /var/lib/apt/lists/*

ENV DISPLAY=:1 \
    LIBGL_ALWAYS_SOFTWARE=1 \
    QT_X11_NO_MITSHM=1 \
    ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh \
 && echo 'source /opt/ros/jazzy/setup.bash' >> /root/.bashrc \
 && echo '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> /root/.bashrc

WORKDIR /ws
EXPOSE 6080
ENTRYPOINT ["/usr/bin/tini", "--", "/entrypoint.sh"]
CMD ["sleep", "infinity"]
