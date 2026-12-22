# Autonomous Mobile Manipulator (ROS 2 Jazzy, Gazebo Harmonic)

A four-wheel robot with a 4-joint arm. It drives to a table in another room, finds a red
object with its camera, picks it up, carries it to a green drop-off pad and returns home.

![RViz during the drop-off approach](docs/rviz.png)

## Run the project

### Requirements

- Docker Desktop (or Docker Engine with the Compose plugin), running with Linux containers enabled.
- A Bash terminal. On Windows, use Git Bash or WSL and make sure it can run Docker commands.

### Start the demo

1. Open a terminal in the project folder (the folder containing `compose.yaml` and `run.sh`).
2. Start the full simulation and its pick-and-place mission:

   ```bash
   ./run.sh demo
   ```

   The launcher builds the Docker image, builds the ROS 2 workspace, and starts the simulation.
   The first run downloads ROS and Gazebo dependencies, so it can take several minutes.
3. Open the simulation desktop in your browser:
   <http://localhost:6080/vnc.html?autoconnect=true&resize=scale>

Press Ctrl+C to stop the active launch. To stop the container as well, run `./run.sh stop`.

### Other run options

Run these commands from the same project folder and Bash terminal:

| Command | What it does |
|---|---|
| `./run.sh demo rviz:=true` | Run the mission with RViz open |
| `./run.sh sim` | Start the simulation without running the mission |
| `./run.sh map` | Run SLAM and save a new map |
| `./run.sh test` | Run the arm kinematics unit tests |
| `./run.sh shell` | Open a terminal inside the running container |
| `./run.sh stop` | Stop the container |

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
- The gripper checks expect an object about 50 mm wide and 100 mm tall.

## Troubleshooting

- If the browser desktop does not load, confirm that the container is running with
  `docker compose ps` and that port 6080 is available on the host.
- To inspect container output, run `docker compose logs -f sim` from the project folder.
- If a run is still active, press Ctrl+C in the terminal where `./run.sh` was started.
  Use `./run.sh stop` to stop the container afterward.
