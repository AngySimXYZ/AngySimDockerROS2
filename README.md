# AngySim ROS 2

The ROS 2 side of [AngySim](https://github.com/AngySimXYZ/AngySim), a robot
simulator that runs in the browser: the C++ and Python nodes that treat the
simulator as if it were a robot, and the Docker image that runs them.

The simulator publishes what a robot would publish; these nodes subscribe,
decide, and publish back; the simulator obeys. The bridge is
[rosbridge](https://github.com/RobotWebTools/rosbridge_suite) on `:9090`, a
WebSocket the browser can speak. The simulator itself lives in the AngySim
repository and runs on its own; this one needs only Docker.

## Running it

ROS 2 Humble comes from the container, with the workspace in `ros2_ws/`
mounted into it.

```bash
git clone --recurse-submodules git@github.com:AngySimXYZ/AngySimClientROS2.git
cd AngySimClientROS2

./docker_scripts/build.sh      # build ros2_ui_image
./docker_scripts/run.sh        # run ros2_ui_container (Linux, host network)
# or ./docker_scripts/macos_run.sh on macOS: no host network there, so it
# publishes rosbridge's 9090 explicitly

# inside the container, the first time and after each change to ros2_ws/src
bros2                          # colcon build, then source the workspace

# from the host, a node plus rosbridge on :9090
./repo_scripts/launch_dwa.sh
```

Then start the simulator (see AngySim's README), load the matching scenario,
and connect to rosbridge at `ws://localhost:9090`.

| Script | What it launches | Scenario in AngySim |
|---|---|---|
| `./repo_scripts/launch_dwa.sh` | `angy_dwa_controller` + rosbridge | `dwa-lidar-controller` |
| `./repo_scripts/launch_docking.sh` | `angy_docking` + rosbridge | `docking-example` |
| `./repo_scripts/launch_parking.sh` | `angy_parking_assistant` + rosbridge: parks the Waver | `robot-waver-docking` |
| `./repo_scripts/launch_parking_amcl.sh` | `angy_localization` + `angy_parking_assistant` + rosbridge: parks the Waver on its own AMCL estimate | `robot-waver-docking-amcl` |
| `./repo_scripts/launch_anymal.sh` | `angy_anymal` + rosbridge: walks ANYmal C from the page's keyboard | `robot-anymal-ros` |
| `./repo_scripts/launch_microduck.sh` | `angy_microduck` + rosbridge: walks the Microduck with its trained policy | `robot-microduck-ros` |
| `./repo_scripts/launch_eav24.sh` | `angy_eav24` + rosbridge: drives the EAV24 through its throttle, brake and steering and measures slip and friction; the car's numbers come from its private package | the EAV24's, in its private package |
| `./repo_scripts/teleop.sh` | `teleop_twist_keyboard` on `/cmd_vel` | any |
| `./docker_scripts/bash.sh` | a shell in the running container | |
| `./docker_scripts/bash.sh "<cmd>"` | one command in the running container | |

The nodes run on the simulator's clock (`use_sim_time`): it publishes `/clock`,
so when the simulation pauses, they wait for it.

## Layout

```
├── ros2_ws/src/
│   ├── angy_sim_topics         rosbridge launch + demo publishers
│   ├── angy_dwa_controller     DWA controller driving the sim over rosbridge (C++)
│   ├── angy_docking            docking, consumes /sim/ego/noisy_pose (C++)
│   ├── angy_parking_assistant  navigation-field parking assistant, Oetiker et al. 2009 (C++)
│   ├── angy_localization       the Waver on AMCL: odometry from wheel speed + IMU, map, nav2_amcl (C++)
│   ├── angy_anymal             ANYmal C trot: /cmd_vel in, joint positions out (Python)
│   ├── angy_microduck          the Microduck's trained policy through onnxruntime (Python)
│   ├── angy_eav24              drives the EAV24 by its controls, measures slip and friction (C++)
│   ├── dwa_planner*            planner, standalone (submodule)
│   ├── rviz2_visuals           (submodule)
│   └── car_sim_*               earlier 2D simulators, superseded by AngySim
├── docker_scripts/        build and run the container
├── repo_scripts/          launch things inside the running container
├── config_docker.sh       the image and container names the scripts share
└── Dockerfile             ROS 2 Humble, rosbridge, nav2, onnxruntime
```

`angy_anymal` and `angy_microduck` carry copies of what they share with the
simulator: the ANYmal C URDF (`angy_anymal/urdf/`) and the Microduck's policy
(`angy_microduck/policies/`). Each folder says where its file came from; when
the simulator's copy changes, copy it again.

## Nvidia Container Toolkit (optional)

The container runs on software GL by default, which is enough for the nodes.
For GPU acceleration in the desktop ROS tooling, install the
[Nvidia Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
and use `./docker_scripts/nvidia_run.sh` instead of `./docker_scripts/run.sh`.

![](.media/nvidia_toolkit.png)

## Origin

These packages and the Docker scaffolding grew inside the AngySim repository,
which began as [ROS2_Docker_UI](https://github.com/aldajo92/ROS2_Docker_UI), a
container that made ROS 2 Humble and Gazebo Classic easy to start. They were
moved here when the simulator and its ROS 2 side were split into two
repositories; their history before the move is in AngySim.

## Author

[Alejandro Daniel José Gómez Flórez](https://linkedin.com/in/aldajo92)

## License

Custom license. See [LICENCE](./LICENCE). The vendored files under
`angy_anymal/urdf/` and `angy_microduck/policies/` keep their own licences,
beside them.
