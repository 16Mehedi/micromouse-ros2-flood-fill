# Micromouse Maze Solver (ROS 2 + Gazebo)

## Task

Solve the **micromouse competition maze** using the **flood fill** method.

In a micromouse competition, a small robot must find its own way from a corner of a 16×16 maze to the centre, without knowing where the walls are. This project solves that task in simulation: the robot detects walls with a laser sensor, updates its map in every cell, and uses flood fill to choose the next move until it reaches the centre.

**Built with:** ROS 2 Humble, Gazebo Classic 11, Python

**Maze:** competition format, with 16×16 cells of 18 cm, a start in the corner and a goal of 4 cells in the centre

**Result:** the robot reaches the goal in **100 moves**, in about 2 minutes 15 seconds of simulation time.

## How it works

The robot starts in the bottom-left corner and does not know where the walls are. In every cell it repeats four steps:

1. **Sense:** stop and use the laser to find the walls around the current cell.
2. **Plan:** the solver updates its map and recalculates the distance from every cell to the goal (flood fill).
3. **Turn:** face the neighbouring cell with the lowest distance.
4. **Drive:** move one cell and stop in its centre.

It stops when it reaches one of the four green cells in the centre.

### Nodes

| Node | Job |
|---|---|
| `mouse_controller` | Reads the laser and odometry, detects walls, drives the robot |
| `flood_fill_solver` | Keeps the maze map and chooses the next move |
| `maze_visualizer` | Shows explored cells and the goal in RViz |

`maze_generator` is a separate script that creates a random maze world.

### Topics

| Topic | From → To | Content |
|---|---|---|
| `/scan` | Gazebo → controller | Laser distances |
| `/odom` | Gazebo → controller | Robot position and heading |
| `/detected_walls` | controller → solver | Walls around the current cell |
| `/robot_cell` | controller → solver | Current row and column |
| `/planned_path` | solver → controller | Next move: N, S, E or W |
| `/cmd_vel` | controller → Gazebo | Wheel speed commands |
| `/maze_map` | solver → visualizer | Flood values and visited cells |
| `/maze_markers` | visualizer → RViz | Coloured map |

## How to run

Requirements: ROS 2 Humble, Gazebo Classic 11 with `gazebo_ros_pkgs`, RViz 2 and `xacro`.

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/16Mehedi/micromouse-ros2-flood-fill.git
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select micromouse_sim
source install/setup.bash
ros2 launch micromouse_sim micromouse.launch.py
```

One command starts everything. Wait for `GOAL REACHED` in the terminal.

## Problems and solutions

| # | Problem | Cause | Solution |
|---|---|---|---|
| 1 | The robot spun and got stuck on its first move | The right wheel axis was reversed, so "forward" turned the wheels in opposite directions | Corrected the joint axis in `micromouse.urdf.xacro` |
| 2 | The solver planned wrong routes | East and west were swapped in the flood fill step | Corrected the directions in `flood_fill_solver.py` |
| 3 | Walls were detected on the wrong side | The laser scan starts behind the robot, but the code assumed the front. The robot's heading was also ignored | Convert every laser hit to a world position, then check which side of the cell it is on |
| 4 | Walls were saved to the wrong cell | The laser was read while the robot was moving between cells | The robot now stops, sends the walls first, and only then asks for a move |
| 5 | The robot body dragged on the floor | High friction on the underside of the body | Lowered the body friction in the URDF |
| 6 | RViz showed only an empty grid | The RViz settings file was empty and was not loaded | Added the settings and loaded them in the launch file |
| 7 | The Gazebo window froze while the robot was still driving | The window received no updates on the default port 11345 on The Construct. The exact reason is unknown | The launch file now uses port 11346 |
| 8 | Many "Move timed out" messages | Two copies of the simulation were controlling the same robot | Stop the old launch with Ctrl + C before starting a new one |

## Settings

Change these at the top of `mouse_controller.py`, then rebuild:

| Setting | Value | Meaning |
|---|---|---|
| `LINEAR_SPD` | 0.5 | Maximum driving speed (m/s) |
| `ANGULAR_SPD` | 6.0 | Maximum turning speed (rad/s) |
| `YAW_TOL` | 0.05 | Allowed heading error (rad) |
| `DIST_TOL` | 0.01 | Allowed distance error (m) |

If the robot touches walls or times out, try `0.4` and `5.0` for the two speeds.

## Possible improvements

- Return to the start and do a second, faster run using the learned map
- Drive through straight corridors without stopping in every cell
- Test on more generated mazes

## Author

**Mehedi Hasan**, Software Engineering (Robotics) student, Vilnius University
