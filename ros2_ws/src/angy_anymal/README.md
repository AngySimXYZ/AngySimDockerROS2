# angy_anymal

Walks ANYmal C in the simulator. All the control is here; the page is the
robot's body. It publishes the twist its keyboard commands on `/cmd_vel` and
the joints it measures on `/joint_states`; this node stands the robot up, trots
to the twist, and publishes all twelve joint positions on
`/anymal/joint_commands` (`sensor_msgs/msg/JointState`), which the robot's
servos follow under Rapier.

```bash
./repo_scripts/launch_anymal.sh      # rosbridge on :9090 + the gait node
```

Then load **Robot: ANYmal C walked by ROS 2** (`robot-anymal-ros`) in the
simulator, connect to `ws://localhost:9090`, and drive with ArrowUp/I,
ArrowDown/K, ArrowLeft/J, ArrowRight/L.

Nothing in the page holds the robot up: its servos hold only while this node
keeps sending commands. Without the node it lies down, and if the node stops,
there is no torque and it falls under its own weight. Start the node
whenever you like, before pressing Start or with the robot already on the
floor: it reads where the legs are from `/joint_states`, folds them under the
body, pushes it up to the stance, and then walks. Restarting the scenario while
it runs makes it stand the robot up again.

The gait is the simulator's own `legged` drive ported line for line: legs read
from the URDF, a trot with diagonal pairs, each foot solved to joint angles by
damped least squares. Open loop, so it drifts a little in heading.

| Argument | Default | |
|---|---|---|
| `period` | `0.4` | seconds per stride |
| `duty_factor` | `0.6` | fraction of the stride a foot is down |
| `step_height` | `0.1` | how high a swinging foot rises, m |
| `max_linear_velocity` | `0.6` | m/s |
| `max_angular_velocity` | `1.0` | rad/s |
| `cmd_timeout_sec` | `0.5` | stand still after this long without `/cmd_vel` |
| `gather_time` | `1.5` | seconds to fold the legs under the body |
| `rise_time` | `1.5` | seconds to push the body up to the stance |
| `tuck_height` | `-0.15` | foot height below the base while folded, m |
| `joint_states_timeout_sec` | `2.0` | stand up without the measured joints if none arrive |
| `use_sim_time` | `true` | step on the simulator's `/clock`; paused, it pauses |
| `urdf_path` | the simulator's `anymal.urdf` | where the legs are read from |

Tests, without ROS: `python3 -m pytest test`.
