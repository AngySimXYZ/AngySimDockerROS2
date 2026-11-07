# angy_localization

A ROS 2 (Humble, `ament_cmake`, C++17) package that localises the Waver in
`angy_sim_ros2` the way the robot would localise itself: no pose from the
simulator, only its lidar, its wheel encoders and its IMU. AMCL (`nav2_amcl`)
matches the lidar against a map drawn from the scenario's walls and served by
`nav2_map_server`; the odometry under it is the robot's own, from
`i2c_motor_driver` and `waver_odometry`. The estimate comes out as the type
of the simulator's noisy pose, so `angy_parking_assistant` parks on it by
changing one topic.

```
./repo_scripts/launch_parking_amcl.sh      # rosbridge + localization + parking
```

then load **robot-waver-docking-amcl** in AngySim and connect to
`ws://localhost:9090`. The particles (light blue) and the estimated path
(blue) are drawn over the arena; the robot's trail is the true one.

## The chain

```
/sim/waver/joint_states ─ waver_encoder_node ─ /vel_from_i2c ─┐
                         (encoders + driver)                  ├ waver_odometry_node ─ /odom, odom → base_footprint
/imu/data ────────────────────────────────────────────────────┘
/scan + /map (map_server) + odom ─ amcl ─ map → odom, /amcl_pose, /particle_cloud
map → base_footprint ─ localization_pose_node ─ /localization/pose ─ angy_parking_assistant
```

| Node | In | Out |
|---|---|---|
| `waver_encoder_node` | `/sim/waver/joint_states` (`sensor_msgs/JointState`) | `/vel_from_i2c` (`Twist`), `/joint_states` |
| `waver_odometry_node` | `/vel_from_i2c`, `/imu/data` (`sensor_msgs/Imu`) | `/odom` (`nav_msgs/Odometry`), TF `odom → base_footprint`, service `reset_odometry` |
| `map_server` | `maps/robot_waver_docking.yaml` | `/map` |
| `amcl` | `/scan`, `/map`, TF | TF `map → odom`, `/amcl_pose`, `/particle_cloud` |
| `localization_pose_node` | TF `map → base_footprint`, `/amcl_pose`, `/particle_cloud`, `/sim/waver/ground_truth` | `/localization/pose` (`PoseWithCovarianceStamped`, 20 Hz), `/localization/particles` (`PoseArray`), `/localization/path` (`Path`) |
| `static_transform_publisher` ×2 | | `base_footprint → lidar_link`, `→ imu_link`, from the URDF |

**Encoders and driver.** On the robot the I2C motor driver reads each side's
speed as rpm × 100 in an int16, five times a second, and
`i2c_velocity_node` turns the two readings into a twist with `wheel_radius`,
`wheel_base` and two fitted scaling factors. `waver_encoder_node` does the
same from the simulator's wheel joints: it unwraps their angles (the
simulator reports them within ±π), counts whole ticks, takes each side's
mean speed over the polling period, scales it by a per-side error, adds
noise and rounds it to what the int16 carries. Everything after that is
the driver's arithmetic with its parameter names, in
[`params/waver_odometry.yaml`](params/waver_odometry.yaml):

| Parameter | Default | |
|---|---|---|
| `ticks_per_revolution` | 1320 | counts per wheel turn, quadrature included; 0 is an ideal encoder |
| `rpm_resolution`, `max_rpm` | 0.01, 327.67 | the driver's int16 of rpm × 100 |
| `rpm_noise_stddev` | 0.5 | rpm, per reading |
| `left_scale`, `right_scale` | 1.0 | reading = true speed × scale |
| `polling_rate_hz` | 20 | the robot's driver runs at 5 |
| `wheel_radius`, `wheel_base` | 0.0406, 0.125 | the simulated Waver; `wheel_base` is half the track, as the driver uses it |
| `vx_scaling_factor`, `vw_scaling_factor` | 1.0, 1.0 | the robot runs 2.0 and 2.4 with radius 0.08 and base 0.128 |

**Odometry.** `waver_odometry_node` is `waver_odometry`: the driver's
forward speed integrated along the IMU's absolute yaw. `use_imu:=false`
integrates the driver's turn rate instead, and a step longer than `max_dt`
is dropped, since under simulation time the first message can come with the
clock far past the node's start.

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
| `localization.launch.py` | encoders, odometry, map, AMCL, pose. Arguments: `map`, `amcl_params`, `initial_x`, `initial_y`, `initial_yaw`, `joint_states_topic`, `imu_topic`, `ground_truth_topic`, `use_sim_time` |
| `rosbridge_parking_amcl.launch.py` | rosbridge + the above + `angy_parking_assistant` with `pose_topic:=/localization/pose` |

## Tests

`test/test_wheel_odometry.cpp`: the encoder unwraps across ±π in both
directions and counts whole ticks, the rpm rounding and saturation, the
driver's arithmetic against `i2c_velocity_node`'s and against the
simulator's differential drive, and the odometry step.

```
colcon test --packages-select angy_localization && colcon test-result --verbose
```
