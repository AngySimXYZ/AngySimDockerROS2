# angy_docking

Minimal ROS 2 (Humble, `ament_cmake`, C++17) package that receives the
noisy pose published by the `angy_sim_ros2` simulator and lays the
groundwork for a docking controller.

This is **Stage 1** — pose reception only. Docking logic (state machine,
controller, goal tracking) is added in a later stage.

| Topic | Type | Direction | Description |
|---|---|---|---|
| `/sim/ego/noisy_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | **subscribe** | Noisy ego pose published by the simulator at 20 Hz |

The node logs `x`, `y`, and `yaw` on every received message. No publishers
are added until the docking controller stage.

## Layout

```
angy_docking/
├── CMakeLists.txt
├── package.xml
├── README.md
├── resource/
│   └── angy_docking           # ament index marker
├── include/
│   └── angy_docking/
│       └── noisy_pose_listener.hpp
├── src/
│   ├── noisy_pose_listener.cpp
│   └── noisy_pose_node.cpp
└── launch/
    ├── docking.launch.py          # node only
    └── rosbridge_docking.launch.py  # rosbridge + node
```

## Simulator scenario

Load **`docking-example.json`** in `angy_sim_ros2`. It publishes:

- `/sim/ego/noisy_pose` — `PoseWithCovarianceStamped` at 20 Hz with
  gaussian2d noise (`σ_x = σ_y = 0.02 m`, `σ_yaw = 0.01 rad`)
- The docking bay is on the east wall; the goal pose marks the bay
  entrance at `(4.5, 0, yaw=π/2)`.

## Build & run (inside the container)

Open a container shell with `./docker_scripts/bash.sh` from the host, then:

```bash
cd ~/ros2_ws
colcon build --packages-select angy_docking
source install/setup.bash

# Node only (rosbridge must already be running separately)
ros2 launch angy_docking docking.launch.py

# rosbridge + node in one command
ros2 launch angy_docking rosbridge_docking.launch.py
```

Override the pose topic or WebSocket port when needed:

```bash
ros2 launch angy_docking rosbridge_docking.launch.py \
    pose_topic:=/sim/ego/noisy_pose \
    port:=9090
```

## Verify

In another shell inside the container:

```bash
source ~/ros2_ws/install/setup.bash

# Node is running
ros2 node list
#   /angy_docking
#   /rosbridge_websocket   # when using rosbridge_docking.launch.py
#   /rosapi

# Topic is active
ros2 topic info /sim/ego/noisy_pose
# Type: geometry_msgs/msg/PoseWithCovarianceStamped
# Publisher count: 1   ← simulator
# Subscription count: 1  ← this node

# Stream raw messages
ros2 topic echo /sim/ego/noisy_pose
```

Expected log from the node while the simulator is running:

```
[INFO] [angy_docking]: subscribing to '/sim/ego/noisy_pose'
[INFO] [angy_docking]: noisy_pose  x=-2.5031  y=-2.4987  yaw=0.0023 rad
[INFO] [angy_docking]: noisy_pose  x=-2.5018  y=-2.5009  yaw=-0.0011 rad
...
```

## Run from the host

The project ships `./repo_scripts/launch_docking.sh` — run it from the
workspace root without needing an interactive container shell:

```bash
./repo_scripts/launch_docking.sh
```

This is equivalent to running `rosbridge_docking.launch.py` inside the
container.

## Dependencies

| Package | Role |
|---|---|
| `rclcpp` | Node lifecycle, subscriptions, logging |
| `geometry_msgs` | `PoseWithCovarianceStamped` message type |
| `rosbridge_server` | WebSocket bridge (runtime, `rosbridge_docking.launch.py`) |
| `rosapi` | ROS API service node started by rosbridge |
