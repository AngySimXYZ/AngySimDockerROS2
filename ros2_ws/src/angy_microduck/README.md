# angy_microduck

Walks the Microduck in the simulator with Pollen Robotics' trained policy,
`velstand.onnx`. All the control is here; the page is the robot's body. It
publishes the trunk IMU on `/imu` (`sensor_msgs/msg/Imu`), the joints it
measures on `/joint_states` and its keyboard's twist on `/cmd_vel`; this node
asks the network, fifty times a second, where the fourteen joints should go, and
publishes that on `/microduck/joint_commands`, which the robot's servos follow
under Rapier.

```bash
./repo_scripts/launch_microduck.sh      # rosbridge on :9090 + the policy node
```

Then load **Robot: Microduck walked by its policy over ROS 2**
(`robot-microduck-ros`) in the simulator, connect to `ws://localhost:9090`, and
drive with ArrowUp/I, ArrowDown/K, ArrowLeft/J, ArrowRight/L.

It is the network `microduck` runs in the page, with the same
observation (see `angy_microduck/policy.py`), on the other side of rosbridge.
Nothing in the page holds the robot up: the servos alone are too soft to stand
it. Without the node it collapses, and if the node stops, or the IMU or the
joints stop arriving, the servos let go and it falls. Start the node whenever
you like: it takes the robot from wherever it is, legs straight or lying on the
floor.

## onnxruntime

Humble has no package for it, so the image installs it with pip (`Dockerfile`).
In a container built before that, once:

```bash
docker exec -u root ros2_ui_container bash -c \
  "apt update && apt install -y python3-pip && pip3 install --no-deps onnxruntime==1.23.2"
```

`--no-deps`, on purpose: its dependencies would put a newer numpy over the
system's 1.21, and `tf_transformations` (through transforms3d) stops importing
on numpy 1.24 or later. Running a network needs none of them. Then build the
package (`bros2`). Without onnxruntime the node says so and the launch stops,
rosbridge with it, so the page shows the connection gone rather than one that
drives nothing.

| Argument | Default | |
|---|---|---|
| `action_scale` | `1.0` | target = home + scale x output, as trained; Pollen's robot runs `0.9` |
| `rate_hz` | `50.0` | the rate it was trained at |
| `cmd_timeout_sec` | `0.5` | stand still after this long without `/cmd_vel` |
| `sensor_timeout_sec` | `0.2` | stop commanding after this long without the IMU or the joints |
| `use_sim_time` | `true` | step on the simulator's `/clock`; paused, it pauses |
| `policy_path` | the simulator's `velstand.onnx` | the network |

The twist is held to what it was trained on: 0.4 m/s forward and back,
0.3 sideways, 1 rad/s of turn. It walks at about two fifths of what it is asked.

Tests, without ROS: `python3 -m pytest test` (the check on the network itself
runs when onnxruntime is installed).
