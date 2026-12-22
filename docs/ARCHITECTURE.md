# System overview

The ROS 2 workspace is split into packages by responsibility:

- `mm_description` defines the robot, sensors, joints, and ros2_control interfaces.
- `mm_gazebo` starts the indoor Gazebo world and bridges simulator sensors and controls to ROS.
- `mm_navigation` configures the state estimator, SLAM, saved-map localization, and Nav2.
- `mm_moveit_config` defines the arm and gripper planning groups, kinematics, limits, and controllers.
- `mm_mission` contains the detector, arm inverse kinematics, navigation and manipulation helpers,
  mapping tour, and mission sequence.

## Bringup and mission flow

`mm_mission/launch/bringup.launch.py` coordinates the system launch. Gazebo publishes the
simulated sensor and joint data; the bridge exposes those interfaces to ROS. Navigation uses
the map and localization stack to move the base near the work area. The mission code then uses
camera observations for object and drop-pad localization, MoveIt for arm motion, and the
gripper controller to attempt the grasp and release.

This split keeps robot geometry and hardware interfaces in the description package, while
simulation, navigation, planning, and mission behavior can be configured independently.
