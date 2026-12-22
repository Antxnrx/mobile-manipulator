# Running the project

Use a Bash terminal from the repository folder. Docker Desktop or Docker Engine with the
Compose plugin must be running, and the host port 6080 must be available.

## Start a run

| Command | Behavior |
|---|---|
| `./run.sh demo` | Builds the image and ROS workspace, starts the simulation, then launches the pick-and-place mission. |
| `./run.sh sim` | Starts the simulation and bringup without starting the mission. |
| `./run.sh map` | Starts SLAM, drives the mapping tour, and saves the map under `src/mm_navigation/maps/indoor`. |
| `./run.sh test` | Builds the ROS workspace and runs the `mm_mission` Python tests. |
| `./run.sh shell` | Opens a shell in the running container. |
| `./run.sh stop` | Stops the Compose container. |

The demo and simulation commands rebuild the image and workspace. The first run downloads
ROS and Gazebo packages and may take several minutes. The browser desktop is available at
<http://localhost:6080/vnc.html?autoconnect=true&resize=scale>.

## Stop and inspect

Press Ctrl+C in the terminal running a launch to stop that launch. Then run `./run.sh stop`
to stop the container. From the project folder, `docker compose ps` shows container status
and `docker compose logs -f sim` follows its output.

## Mapping note

The map command writes the saved map files in `src/mm_navigation/maps/`. Keep a copy of the
existing map before running it if you need to retain the current map.
