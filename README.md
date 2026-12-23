# grasp_synergy_adapter

A ROS 2 adapter for controlling multi-finger hands through predefined grasp
synergies. Each grasp exposes a `JointTrajectoryController`-compatible topic
and action interface with a single normalized coordinate:

- `0.0`: preparation posture
- `1.0`: final grasp posture

## What it does

Grasp profiles define piecewise-linear paths through joint space. The adapter
converts normalized commands into joint trajectories, preserves intermediate
knots during opening and closing, and projects measured joint feedback onto
the selected grasp path.

```text
Grasp command: profile + normalized coordinate
                      │
                      ▼
           grasp_synergy_adapter
                      │
                      ▼
      ros2_control JointTrajectoryController
                      │
                      ▼
                 Robot hand
```

The adapter runs as a regular ROS 2 node, not a `ros2_control` controller or
hardware interface. Run one instance per physical hand or downstream controller.

## Installation

Supported platform: **ROS 2 Jazzy on Ubuntu 24.04**.

Binary packages are not yet published. Build from source:

```bash
mkdir -p ~/ros2_ws/src
git clone https://github.com/shkwon98/grasp_synergy_adapter.git \
  ~/ros2_ws/src/grasp_synergy_adapter

cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select grasp_synergy_adapter
source install/setup.bash
```

## Quick start

### 1. Define a grasp profile

Save the following as `grasp_profiles.yaml`, replacing the joint names and
positions with values appropriate for your hand:

```yaml
/**/grasp_synergy_adapter:
  ros__parameters:
    synergy_joint: synergy
    joints: [finger_a_joint, finger_b_joint]
    state_timeout_sec: 0.5

    grasps:
      pinch:
        knots:
          pre_grasp:
            coordinate: 0.0
            positions: [0.0, 0.0]
          intermediate:
            coordinate: 0.5
            positions: [0.8, 0.4]
          grasp:
            coordinate: 1.0
            positions: [1.0, 1.0]
```

Each `positions` array follows the order of `joints`. Use radians for revolute
joints and metres for prismatic joints. Adjacent knots must describe different
physical poses.

To configure additional grasps, add named blocks under `grasps`. All profiles
are discovered at startup, each with its own topic and action endpoints. Knots
are sorted by `coordinate`, independently of their names or YAML order.

See [config/example.yaml](config/example.yaml) for the annotated schema.

### 2. Start the adapter

With your hand's `JointTrajectoryController` running, start the adapter and
remap all three downstream endpoints. This example uses `/hand_controller`:

```bash
ros2 run grasp_synergy_adapter grasp_synergy_adapter \
  --ros-args \
  --params-file /absolute/path/to/grasp_profiles.yaml \
  -r target/joint_trajectory:=/hand_controller/joint_trajectory \
  -r target/follow_joint_trajectory:=/hand_controller/follow_joint_trajectory \
  -r target/controller_state:=/hand_controller/controller_state
```

The controller must publish fresh state for every configured joint before
the adapter accepts commands.

### 3. Send a grasp command

Move to the final posture of the `pinch` profile over one second:

```bash
ros2 topic pub --once \
  /pinch_controller/joint_trajectory \
  trajectory_msgs/msg/JointTrajectory \
  "{joint_names: [synergy], points: [{positions: [1.0], time_from_start: {sec: 1}}]}"
```

Command `0.0` to move toward the preparation posture, or an intermediate value
to move partway along the grasp path.

For action feedback, cancellation, and results, use `FollowJointTrajectory`:

```bash
ros2 action send_goal \
  /pinch_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [synergy], points: [{positions: [1.0], time_from_start: {sec: 1}}]}}" \
  --feedback
```

### Switching profiles

Each endpoint selects a grasp path. The same coordinate can represent
different joint positions on different paths. Wait for any active action
to finish before sending another command.

1. Return to a posture shared by both profiles using the **current endpoint**.
   If both paths start at the same open posture, send `0.0` to the current
   endpoint.
2. Wait for the hand to settle. Verify the shared posture using
   `feedback.positions` from `target/controller_state`. The projected
   coordinate alone cannot confirm that the hand is there.
3. Only then send a command to the next endpoint. For actions, check that
   the adapter accepted the new goal.

If the paths share no posture, use a separately validated transition.
The adapter does not plan transitions between profiles or check for collisions.

## Interfaces

Each profile under `grasps` creates two relative client endpoints:

| Endpoint | Type | Direction |
| --- | --- | --- |
| `<grasp>_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | Client → adapter |
| `<grasp>_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | Client → adapter |

Input trajectories must contain exactly one joint, named by `synergy_joint`,
with a unitless position in `[0, 1]`.

The adapter connects to the downstream controller through three relative
endpoints:

| Endpoint | Type | Direction |
| --- | --- | --- |
| `target/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | Adapter → controller |
| `target/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | Adapter → controller |
| `target/controller_state` | `control_msgs/msg/JointTrajectoryControllerState` | Controller → adapter |

Trajectory and state topics use reliable QoS with depth 1. Remap all three
`target/*` endpoints together.

## Parameters

| Parameter | Type | Requirement |
| --- | --- | --- |
| `synergy_joint` | string | Required, nonempty; must not duplicate a physical joint name |
| `joints` | string array | Required, nonempty, unique physical joint names |
| `state_timeout_sec` | double | Required, finite, greater than zero; seconds |
| `start_state_source` | string | Optional, `feedback` (default) or `output`. Read-only after startup. |
| `coordinate` (per knot) | double | Finite, unique within the profile; minimum `0.0`, maximum `1.0` |
| `positions` (per knot) | double array | One finite value per physical joint; radians or metres |

At least one grasp profile is required, with at least two knots per profile.
Grasp and knot names must be valid ROS name tokens.

## Command behavior

For both topics and actions, the adapter projects the selected field of
the latest `target/controller_state` onto the grasp path to start the first
segment. Subsequent segments start at the preceding input point. It inserts
each knot strictly between the segment endpoints with a proportional
timestamp, in either direction.

### Choosing the start position

- Keep `feedback` for a controller that interpolates from measured positions.
  This preserves the behavior of existing configurations.
- Set `start_state_source: output` under `ros__parameters` when the controller
  starts from its last position command and publishes it in `output.positions`.
  For example, check the downstream Jazzy Joint Trajectory Controller's
  [interpolation settings](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/parameters.html)
  and its state message before using this mode. The adapter does not change
  the controller settings.

On reversal toward 0.20, a measurement of 0.36 skips a knot at 0.40.
An output of 0.45 includes it. The controller's current reference can differ
from its output. Neither the previous goal nor `reference` is a source option.
Action feedback still projects the controller's desired and actual positions
separately.

Topic commands use last-writer-wins behavior while no action is active.
Only one action may run across all grasp endpoints. During an active action,
the adapter rejects other action goals and ignores topic commands.
After success, failure, or confirmed cancellation, you can send the next
goal as soon as you receive the result. A cancel acknowledgement alone
does not establish completion.

If the downstream controller fails to confirm a terminal state within two
seconds of the cancel request, the adapter reports an error and keeps all
action and topic commands blocked, even if the action status is `CANCELED`.
Check the result's `error_string` and verify that the controller has stopped
before restarting the adapter.

The adapter checks the latest `target/controller_state` before forwarding a
topic command or accepting an action goal. The warning identifies the first
failed check. Time checks report `age` in milliseconds, computed as the
adapter's ROS time minus the state header timestamp.

| Warning | What to check |
|---|---|
| `has not been received` | Check the controller publisher and topic remapping. |
| `is future-dated (age=-2.000000 ms)` | The state is 2 ms ahead of the adapter. Check clock synchronization and, in simulation, `use_sim_time` and `/clock` delivery. |
| `is stale (age=502.000000 ms, timeout=500.000000 ms)` | Check the state publication rate, delivery delays and `state_timeout_sec`. |
| `has invalid joint_names or output.positions` | Check that the selected array (`feedback.positions` or `output.positions`) matches `joint_names` and supplies a finite value for every configured joint. |

The time check accepts both zero age and the exact timeout. Increasing the
timeout cannot resolve a negative age. The adapter never falls back to the
other position field. Invalid trajectory warnings on the topic share a
two-second throttle, so the log may omit individual rejections.

Ignoring a command does not stop an ongoing trajectory. Even a fresh sample
can lag the controller by the time a new trajectory takes effect, especially
near a knot.

## Launch integration

<details>
<summary>Example: run under /control/hand and connect to /hand_controller</summary>

Add this node to your launch description:

```python
from launch_ros.actions import Node

adapter = Node(
    package="grasp_synergy_adapter",
    executable="grasp_synergy_adapter",
    name="grasp_synergy_adapter",
    namespace="/control/hand",
    parameters=["/absolute/path/to/grasp_profiles.yaml"],
    remappings=[
        ("target/joint_trajectory", "/hand_controller/joint_trajectory"),
        (
            "target/follow_joint_trajectory",
            "/hand_controller/follow_joint_trajectory",
        ),
        ("target/controller_state", "/hand_controller/controller_state"),
    ],
)
```

Client endpoints inherit the node namespace. In this example, the `pinch`
topic is `/control/hand/pinch_controller/joint_trajectory` and its action is
`/control/hand/pinch_controller/follow_joint_trajectory`.

</details>

## Limitations and safety

- Input trajectories are position-only. Velocity, acceleration, and effort
  fields are rejected.
- Action goals forward `goal_time_tolerance`. Path tolerances, goal tolerances,
  component tolerances, and multi-DOF trajectories are not supported.
- The adapter cannot prevent other nodes from commanding the downstream
  controller. Give it exclusive command ownership.
- The downstream controller and hardware limits remain the final safety
  boundary.

Validate every grasp profile without connected hardware before commanding
a robot.

## Compatibility

This package follows [Semantic Versioning](https://semver.org/).
During the pre-stable `0.x` series, incompatible changes use a minor version
bump and include migration notes. Patch releases preserve the public contract.

The public contract covers the executable name, documented ROS interfaces
and QoS, parameters, grasp-profile YAML schema, and command behavior.
Headers under `src/` are internal and are not installed as a public C++ API.

See [CHANGELOG.rst](CHANGELOG.rst) for release changes.

## Contributing

Bug reports and focused pull requests are welcome.
See [CONTRIBUTING.md](CONTRIBUTING.md) for build, test, and contribution
instructions, or open an [issue](https://github.com/shkwon98/grasp_synergy_adapter/issues)
for reproducible problems and proposed changes.

Report security vulnerabilities through the process in
[SECURITY.md](SECURITY.md), rather than a public issue.

## Citation

If you use this package in your research, please cite:

```bibtex
@software{kwon2026grasp_synergy_adapter,
  author = {Kwon, Sunghyun},
  title  = {{Grasp Synergy Adapter}: A {ROS 2} Interface for Synergy-Based Hand Control},
  url    = {https://github.com/shkwon98/grasp_synergy_adapter},
  year   = {2026}
}
```

## License

Copyright 2026 Sunghyun Kwon.
Licensed under the [Apache License 2.0](LICENSE).
