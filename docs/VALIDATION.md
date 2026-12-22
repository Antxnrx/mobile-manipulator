# Validation notes

## Automated check

Run the repository's available Python test suite with:

```bash
./run.sh test
```

The runner builds the ROS workspace and invokes pytest on `src/mm_mission/test`. The current
test directory contains arm kinematics checks; this command does not test the complete
Gazebo, navigation, perception, and grasp pipeline.

## Simulation check

To exercise the integrated system, start `./run.sh demo` and observe the mission in the
browser desktop at <http://localhost:6080/vnc.html?autoconnect=true&resize=scale>. The project
README reports five successful simulation missions, including three with the object moved by
up to 12 cm. Treat those results as the reported simulation runs; they are not a guarantee for
different object dimensions, camera conditions, or table layouts.

## Known limits

- Table viewing poses are fixed; the camera locates the object and drop pad.
- Colour based detection can confuse other red or green objects in view.
- The gripper checks are tuned for an object about 50 mm wide and 100 mm tall.
- Simulation success does not establish performance on a physical robot.
