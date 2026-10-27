# angy_parking_assistant

A ROS 2 (Humble, `ament_cmake`, C++17) package that backs the Waver into
the docking bay of `angy_sim_ros2`, after

> M. B. Oetiker, G. P. Baker and L. Guzzella, "A Navigation-Field-Based
> Semi-Autonomous Nonholonomic Vehicle-Parking Assistant", IEEE Trans.
> Veh. Technol. 58(3), 2009.

The paper's assistant steers a car whose speed a human sets. Here the car
is virtual: the Waver is a skid-steer base, so the node holds it to the
car-like model Σ of the paper (curvature `k1`, its rate and acceleration
bounded by `c1`, `c2`, `c3`) and publishes a Twist with
`angular.z = v * k1`. The human driver is simulated: a slow bias speed
backing in, a stop when the lidar says so, a forward correction when the
paper's driver would change gear.

| Topic | Type | Direction | Description |
|---|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | subscribe | The LD19 on `lidar_link`, 10 Hz |
| `/sim/waver/noisy_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | subscribe | Noisy pose of the robot's root, 20 Hz, the paper's dead reckoning |
| `/goal_pose` | `geometry_msgs/msg/PoseStamped` | subscribe | The parked pose; its heading points out of the bay. Published by the simulator when the scenario loads and whenever the goal tool moves it |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | publish | `linear.x = v`, `angular.z = v * k1`, 20 Hz |
| `/parking/navigation_field` | `geometry_msgs/msg/PoseArray` | publish | The Σ-field sampled every 25 cm: the heading the vehicle should have at each point |
| `/parking/predicted_path` | `nav_msgs/msg/Path` | publish | The closed loop rolled 1.5 m ahead from the current pose |
| `/parking/bay` | `nav_msgs/msg/Path` | publish | The bay's walls as the node holds them, corrected from the scan |

## What is in it, against the paper

- **Σ-fields (V-B).** Two grids of headings at 5 cm, built when a goal
  arrives by simulating exits from a source configuration under `c1`, `c2`:
  straight, wind to a curvature, hold through a turn, unwind. Gentlest
  first, so where paths cross the straighter one is the field; cells no
  path reaches copy their nearest neighbour, so the field is total. The
  bay field starts at the goal and its exits end where the vehicle box
  would cross a bay wall; the waypoint field starts at the waypoint and
  covers the street.
- **Waypoint (V-C).** On the bay axis, `waypoint_distance` outside the
  mouth. The waypoint field rules the street, the bay field the corridor
  in front of the mouth and the bay itself. Approaching the waypoint, `k1`
  is capped by what can still be unwound over the path left (situation c).
- **Orientation control (V-D).** `k1_ref = ±(Θ(x̃) - θ) / (B̂ + |v| ΔT)`
  with `x̃` the position `B` ahead along the current circle in the
  direction of travel, then `k1 ← (1 - α) k1 + α k1_ref` clamped to `c1`
  and rate-limited by `c2` and `c3`. The sign follows the direction of
  travel: the same law aligns the vehicle backing in and pulling out.
- **Swivel limitation (situation a).** By prediction rather than the
  paper's closed form: the box is swept 40 cm along the curvature asked
  for; if the sweep meets scan points, inside the bay the curvature is
  reduced toward straight, on the street a ladder of curvatures between
  the two locks is tried, nearest first, which is what backs the vehicle
  around the pillar the field knows nothing about.
- **Obstacle behind (situation b).** A scan point in the vehicle's own
  corridor within `stop_distance` of the bumper it is moving toward stops
  it; the driver then pulls forward, aligning with the field, until there
  is room again. A vehicle inside the bay whose heading is off by more
  than `max_heading_error_in_bay` does the same, the paper's iteration.
- **Bay estimation (VI-C, Fig. 19).** While approaching, scan points in
  the bay's frame near where its side and back walls should be give the
  walls' medians; the goal slides toward the bay's centre a little at a
  time, and the fields are rebuilt when it has moved 2 cm. A goal dropped
  a few centimetres off the centre line ends up on it.
- **Parked** within `position_tolerance` and `heading_tolerance` of the
  goal, or against the back wall with the heading right.

Not in it: the paper's human interface (gear changes and stops are the
simulated driver's), parallel and tilted bays (the field builder does not
know their walls; the orientation control would), and the 16-bit lookup
table packing.

## Simulator scenario

Load **`robot-waver-docking.json`**. It publishes `/scan`,
`/sim/waver/noisy_pose` and `/goal_pose`, takes `/cmd_vel` for the robot,
and draws `/parking/navigation_field`, `/parking/predicted_path` and
`/parking/bay`. The goal is the bay's centre with heading π: nose to the
street, backed in. Drive the Waver anywhere with the keyboard, then launch
the node; it takes over from wherever the robot is.

## Build and run (inside the container)

```bash
cd ~/ros2_ws
colcon build --packages-select angy_parking_assistant
source install/setup.bash

# Node only (rosbridge already running)
ros2 launch angy_parking_assistant parking.launch.py

# rosbridge + node
ros2 launch angy_parking_assistant rosbridge_parking.launch.py
```

From the host, `repo_scripts/launch_parking.sh` runs the second form in
the container. `colcon test --packages-select angy_parking_assistant` runs
the closed loop against a synthetic lidar of the arena from four starts.

## Layout

```
angy_parking_assistant/
├── include/angy_parking_assistant/parking_assistant.hpp   types, field, assistant
├── src/navigation_field.cpp                               the Σ-field
├── src/parking_assistant.cpp                              control, lidar rules, driver
├── src/parking_node.cpp                                   rclcpp glue
├── test/test_parking_assistant.cpp                        gtest, closed loop
└── launch/{parking,rosbridge_parking}.launch.py
```
