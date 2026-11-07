# angy_localization

A ROS 2 (Humble, `ament_cmake`, C++17) package that localises the Waver in
`angy_sim_ros2` the way the robot localises itself: no pose from the
simulator, only its lidar, the speed its motor driver measures and its IMU.
AMCL (`nav2_amcl`) matches the lidar against a map drawn from the scenario's
walls and served by `nav2_map_server`; the odometry under it is the robot's
own, `waver_odometry`. The estimate comes out as the type of the simulator's
noisy pose, so `angy_parking_assistant` parks on it by changing one topic.

```
./repo_scripts/launch_parking_amcl.sh      # rosbridge + localization + parking
```

then load **robot-waver-docking-amcl** in AngySim and connect to
`ws://localhost:9090`. The particles (light blue) and the estimated path
(blue) are drawn over the arena; the robot's trail is the true one.

## The same interface as the robot

The simulator publishes what the Waver's drivers publish, and nothing a
robot could not know:

| Measurement | On the robot | In the simulator |
|---|---|---|
| Base speed (`Twist`) | `/vel_from_i2c`, from the motor driver's encoders (`i2c_motor_driver` `velocity_node`) | `/wheel_vel`, measured at the wheels (`twist: "measured"`), with Gaussian noise |
| Heading (`Imu`) | `/imu/data`, the BNO055; its orientation is the compass heading | `/imu/data`, the IMU on `imu_link` |
| Lidar (`LaserScan`) | `/scan`, the LD06/LD19 | `/scan`, the LD19 on `lidar_link`, with its noise model |

so everything from the odometry up runs unchanged on both; on the robot,
`vel_topic:=/vel_from_i2c`. In Gazebo the
diff-drive plugin publishes `/odom` from the world instead, without error;
here the odometry drifts as the robot's does and AMCL has to correct it.

```
/wheel_vel ─┐
/imu/data ──┴ waver_odometry_node ─ /odom, odom → base_footprint
/scan + /map (map_server) + odom ─ amcl ─ map → odom, /amcl_pose, /particle_cloud
map → base_footprint ─ localization_pose_node ─ /localization/pose ─ angy_parking_assistant
```

| Node | In | Out |
|---|---|---|
| `waver_odometry_node` | `/wheel_vel`, `/imu/data` | `/odom` (`nav_msgs/Odometry`), TF `odom → base_footprint`, service `reset_odometry` |
| `map_server` | `maps/robot_waver_docking.yaml` | `/map` |
| `amcl` | `/scan`, `/map`, TF | TF `map → odom`, `/amcl_pose`, `/particle_cloud` |
| `localization_pose_node` | TF `map → base_footprint`, `/amcl_pose`, `/particle_cloud`, `/sim/waver/ground_truth` | `/localization/pose` (`PoseWithCovarianceStamped`, 20 Hz), `/localization/particles` (`PoseArray`), `/localization/path` (`Path`) |
| `static_transform_publisher` ×2 | | `base_footprint → lidar_link`, `→ imu_link`, from the URDF |

**Odometry.** `waver_odometry_node` is `waver_odometry`: the forward speed
integrated along the IMU's absolute yaw
([`params/waver_odometry.yaml`](params/waver_odometry.yaml)). Two additions,
both off the robot's path: `use_imu:=false` integrates the driver's turn
rate instead, and a step longer than `max_dt` is dropped, since under
simulation time the first message can come with the clock far past the
node's start. How noisy the speed is belongs to the scenario, on its
`/wheel_vel` publisher.

**Map.** The simulator's world frame is the map frame, so the map is drawn
from the scenario rather than mapped:

```
ros2 run angy_localization scenario_to_map.py robot-waver-docking.json maps/robot_waver_docking
```

draws every `static_obstacle` (segment and centre rectangles, circles) at
2.5 cm a cell. Redraw it when the walls change.

**AMCL.** [`params/amcl.yaml`](params/amcl.yaml) starts from the robot's
`waver_amcl_params.yaml` and changes what a 6 m pen with a bay a few
centimetres wider than the robot asks for: an update every 3 cm or 0.05 rad
instead of 25 cm, and a likelihood field with `sigma_hit` 5 cm for a map
that is exact. The initial pose is the scenario's start, (-1.25, -1.25, 0);
`initial_x`, `initial_y` and `initial_yaw` move it.

**Pose.** AMCL publishes `/amcl_pose` only when it updates, and the parking
node takes a pose older than half a second as lost. `localization_pose_node`
reads `map → base_footprint` at 20 Hz instead, which AMCL's correction and
the odometry keep current, and publishes it with AMCL's last covariance.
Given `/sim/waver/ground_truth` it logs the estimate's error every 5 s.

## Launch files

| Launch | |
|---|---|
| `localization.launch.py` | odometry, map, AMCL, pose. Arguments: `map`, `amcl_params`, `initial_x`, `initial_y`, `initial_yaw`, `vel_topic`, `imu_topic`, `ground_truth_topic`, `use_sim_time` |
| `rosbridge_parking_amcl.launch.py` | rosbridge + the above + `angy_parking_assistant` with `pose_topic:=/localization/pose` |

## Tests

`test/test_odometry.cpp`: the odometry step along the heading it is given,
angle wrapping, and a square that closes on itself.

```
colcon test --packages-select angy_localization && colcon test-result --verbose
```
