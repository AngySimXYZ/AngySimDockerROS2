# angy_eav24

A ROS 2 (Humble, `ament_cmake`, C++17) package that drives the EAV24 race
car in AngySim through its own controls (throttle, brake, steering) and
reads back what the car did, to check the line between ROS and the
simulator and to see how the tyres' friction behaves in each physics engine.

The car's powertrain runs in the simulator, beside its physics, as a
WebAssembly controller; this node is the driver. It never sends torques.

| Topic | Type | Direction | Description |
|---|---|---|---|
| `/eav24/controller_inputs` | `sensor_msgs/msg/Joy` | publish | `axes = [throttle, brake, steering]`, throttle and brake in [0, 1], steering in [-1, 1]. One message per sample; the simulator holds the last one 0.25 s |
| `/eav24/joint_states` | `sensor_msgs/msg/JointState` | subscribe | Wheel speeds and steering angles, every tick, stamped with simulation time |
| `/eav24/pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | subscribe | The car's true pose, every tick, stamped with simulation time |
| `/clock` | `rosgraph_msgs/msg/Clock` | subscribe | Counted, to report the rate |

## What it does

1. Waits for joint states and pose, and starts once `settle_samples` pairs
   with the same stamp have come in, logging what it has heard meanwhile.
2. Runs a script of phases, answering each sample with the controls of the
   phase in force. By default: rest 2 s, 70 % throttle 3 s, full brake 4 s,
   full throttle 4 s, full brake 3 s, 40 % throttle 1 s, 40 % throttle with
   half steering 4 s, full brake 3 s (`phase_*` parameters).
3. Per phase, from the samples: speed in and out, acceleration (a straight
   line through speed, from 0.25 s into the phase; braking only above
   1 m/s), mean wheel slip per axle (`ω R / v − 1`, above 1 m/s), and the
   friction the tyres used:
   - accelerating, rear-wheel drive: the force that moved the car and spun
     up the front wheels, over the rear axle's load with load transfer;
   - braking: `−a / g`;
   - turning: the yaw rate against a kinematic bicycle at the same speed
     and steering angle, and the lateral friction `|v r| / g`.

   Phases under throttle also give the acceleration the powertrain's
   traction cap allows, so wheelspin shows as a shortfall.
4. Logs the time from the first throttle to the rear wheels' answer, the
   rate of each topic in simulation and wall time, writes `samples.csv`
   and `summary.json` into `output_dir`, and exits (and with it the launch,
   unless `exit_when_done:=false`).

## The car's numbers

Wheel radius, wheelbase, mass, centre of mass, wheel inertias and the
traction cap are parameters with no defaults in this repository: the car's
model is private. They come from a parameters file kept with the car's
AngySim package, written by its `scripts/make_ros_params.py`; the launch
files take its path as `vehicle_params`, and `repo_scripts/launch_eav24.sh`
copies it into the container.

`ground_friction` (default 0, meaning not given) is only reported beside
the friction used: the engine's own value, 0.85 in Rapier, 1.0 in MuJoCo.

## Simulator scenario

The EAV24's scenario, in its private package. It takes
`/eav24/controller_inputs` for the car's controller and publishes
`/eav24/joint_states` and `/eav24/pose` every tick (100 Hz in the app).
Load it, then connect to rosbridge at `ws://localhost:9090`.

## Build and run (inside the container)

```bash
cd ~/ros2_ws
colcon build --packages-select angy_eav24
source install/setup.bash

# Node only (rosbridge already running)
ros2 launch angy_eav24 eav24.launch.py vehicle_params:=/tmp/eav24_vehicle.params.yaml

# rosbridge + node
ros2 launch angy_eav24 rosbridge_eav24.launch.py vehicle_params:=/tmp/eav24_vehicle.params.yaml \
    ground_friction:=0.85 output_dir:=/tmp/angy_eav24
```

From the host, `repo_scripts/launch_eav24.sh` copies the parameters file in
and runs the second form, with results in `ros2_ws/log/angy_eav24`.
`colcon test --packages-select angy_eav24` runs the metrics' unit tests and
the linters.

## Layout

```
angy_eav24/
├── include/angy_eav24/friction_metrics.hpp   phases, samples, slip, friction used
├── src/friction_metrics.cpp                   the per-phase summary
├── src/maneuver_node.cpp                      rclcpp glue: script, topics, output files
├── test/test_friction_metrics.cpp             gtest
└── launch/{eav24,rosbridge_eav24}.launch.py
```
