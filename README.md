# Autonomous Mobile Manipulator (ROS 2 Jazzy, Gazebo Harmonic)

A four-wheel robot with a 4-joint arm. It drives to a table in another room, finds a red
object with its camera, picks it up, carries it to a green drop-off pad and returns home.

![RViz during the drop-off approach](docs/rviz.png)

## Run it

Needs only Docker Desktop, running. The first build downloads a lot and can take a long time.

| Command | What it does |
|---|---|
| `./run.sh demo` | Start everything and run the mission |
| `./run.sh demo rviz:=true` | Same, with RViz open |
| `./run.sh sim` | Start everything without the mission |
| `./run.sh map` | Rebuild the saved map with SLAM |
| `./run.sh test` | Arm kinematics unit tests |
| `./run.sh shell` | Terminal inside the container |
| `./run.sh stop` | Stop the container |

Watch at <http://localhost:6080/vnc.html?autoconnect=true&resize=scale>. Ctrl+C ends a run.

## Packages

| Package | Contents |
|---|---|
| `mm_description` | Robot model (Xacro) and `ros2_control` controllers |
| `mm_gazebo` | Two-room world, simulation launch, sensor bridge |
| `mm_navigation` | EKF, SLAM, AMCL, Nav2 and the saved map |
| `mm_moveit_config` | MoveIt 2 groups, limits and planners |
| `mm_mission` | Object detector, arm kinematics, mission sequence |

## Specification

| Required | Implemented |
|---|---|
| Differential drive, 4 wheels | Skid steering, all wheels driven |
| 3-4 revolute joints | 4: yaw, shoulder, elbow, wrist |
| 2-finger gripper | Parallel, 80 mm opening |
| 2D LiDAR, RGB-D camera, IMU | Deck front; arm column bracket; chassis centre |
| Own chassis and mountings | `mm_description/urdf/base.xacro`, `sensors.xacro` |

## Design notes

- **Heading comes from the gyro.** Skidding makes the wheels overestimate turns by about 12%.
- **The arm uses closed-form IK** with the gripper pointing down. Four joints cannot reach
  arbitrary 6-DOF poses. MoveIt plans the collision-checked motion to the solved angles.
- **Nav2 parks near a table, then the camera guides the last stretch**, because Nav2's
  8 cm tolerance is looser than the gripper's 15 mm clearance on each side.
- **The grasp is friction only**; nothing is artificially attached in Gazebo. The finger gap
  shows whether the object is held.

## Results

Five full missions in simulation, three with the object moved by up to 12 cm: all succeeded,
with the object about 1.5 cm from the pad centre. Each took 103-124 s of simulated time.

## Limitations

- The table viewing positions are fixed in `mission.py`; only the object and the pad are
  located by the camera.
- Detection is by colour, so other red or green items in view would confuse it.
- The gripper checks expect a 50 mm wide, 100 mm tall object.
