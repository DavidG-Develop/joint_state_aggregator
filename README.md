# joint_state_aggregator

Merge multiple ROS 2 `sensor_msgs/msg/JointState` streams into one `joint_states`
topic. The node discovers joints from measurements and can optionally use a URDF
to compute mimic joints. It runs as a standalone executable or an `rclcpp` component.

For example, an arm controller and a gripper driver can publish independently.
The first available measurement starts the output. If the gripper stops reporting,
its joints expire while the arm continues updating.

![Example of asynchronous joint updates and per-joint expiry](docs/aggregation.svg)

## Distribution support

| Distribution | CI on main |
| --- | --- |
| Humble | [![Humble](https://github.com/DavidG-Develop/joint_state_aggregator/actions/workflows/ros2-status-humble.yaml/badge.svg?branch=main)](https://github.com/DavidG-Develop/joint_state_aggregator/actions/workflows/ros2-ci.yaml) |
| Jazzy | [![Jazzy](https://github.com/DavidG-Develop/joint_state_aggregator/actions/workflows/ros2-status-jazzy.yaml/badge.svg?branch=main)](https://github.com/DavidG-Develop/joint_state_aggregator/actions/workflows/ros2-ci.yaml) |
| Lyrical | [![Lyrical](https://github.com/DavidG-Develop/joint_state_aggregator/actions/workflows/ros2-status-lyrical.yaml/badge.svg?branch=main)](https://github.com/DavidG-Develop/joint_state_aggregator/actions/workflows/ros2-ci.yaml) |
| Rolling | [![Rolling](https://github.com/DavidG-Develop/joint_state_aggregator/actions/workflows/ros2-status-rolling.yaml/badge.svg?branch=main)](https://github.com/DavidG-Develop/joint_state_aggregator/actions/workflows/ros2-ci.yaml) |

Rolling is allowed to fail independently. Each badge reports its own matrix job.

## Build and test

Tested with ROS 2 Jazzy and C++17. Place this package under the workspace's
`src` directory and run these commands from the workspace root.

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select joint_state_aggregator
source install/setup.bash
colcon test --packages-select joint_state_aggregator --return-code-on-test-failure
colcon test-result --verbose --test-result-base build/joint_state_aggregator
```

## Run

Supply at least one input topic. Relative names resolve in the node's namespace.

```bash
ros2 run joint_state_aggregator joint_state_aggregator --ros-args \
  -p "source_list:=[arm/joint_states, gripper/joint_states]"
```

Alternatively, use the installed [example configuration](config/example.yaml).
This example also remaps the output to `combined/joint_states`.

```bash
ros2 run joint_state_aggregator joint_state_aggregator --ros-args \
  --params-file "$(ros2 pkg prefix --share joint_state_aggregator)/config/example.yaml" \
  -r joint_states:=combined/joint_states
```

To load the component into a running container named `/container`, run the
following command in a sourced terminal.

```bash
ros2 component load /container joint_state_aggregator joint_state_aggregator::Aggregator \
  -p "source_list:=[arm/joint_states, gripper/joint_states]"
```

## Startup parameters

| Parameter | Default | Behavior |
| --- | --- | --- |
| `source_list` | Required string array | Input topics. Duplicate resolved names and inputs matching the output are rejected. |
| `publish_rate` | `50.0` | Maximum output frequency in Hz on the ROS clock. |
| `source_timeout` | `0.5` | Maximum measurement age in seconds, evaluated per joint. |
| `retain_stale` | `false` | Keep expired values in the output. Another source can still take ownership after the timeout. |
| `publish_unchanged` | `false` | Publish nonempty snapshots every timer tick, even without updates. |
| `stamp_with_now` | `false` | Use publication time instead of the newest included measurement time. |
| `compute_mimic_joints` | `false` | Derive missing mimic joints from a robot description. |
| `description_topic` | `robot_description` | Topic for the URDF XML as `std_msgs/msg/String`. |
| `use_sim_time` | `false` | Use the ROS simulation clock. |

## How measurements are combined

Inputs use sensor data QoS. The output uses reliable delivery with a queue depth
of 10. The node accepts partial updates. The first topic reporting a valid position
owns that joint until its measurement expires. Conflicting updates produce a
throttled warning. Other joint names in the same message remain eligible.
Publishers on the same input topic share ownership.

Each snapshot contains one entry per available joint, sorted by name. Match
joints by name because indices can change when sources appear or expire.
The node never generates default positions or publishes empty snapshots.

- Positions must match the name count. Nonfinite positions are skipped.
- Empty names, duplicate names and inconsistent array sizes invalidate a message.
- Velocity and effort are optional. A new position clears any previous optional
  values missing from that update. An entirely unavailable field is empty.
  A partially available field uses NaN for missing entries.

## Timing

By default, the timer publishes after updates and drops expired joints from
subsequent snapshots. Set the timeout above the slowest reporting interval plus
transport jitter. A backward clock jump clears the cache on the next callback.

A snapshot combines asynchronous measurements. Its single header stamp cannot
represent every joint's age. Use the original streams for time synchronization
or freshness checks. Enabling `retain_stale`, `publish_unchanged` and
`stamp_with_now` together can make old measurements appear current indefinitely.

Use the same clock for all sources. Zero stamps use receipt time. Small future
offsets are clamped to receipt time. Offsets at or above the timeout, stale
incoming measurements and per-joint timestamp regressions are rejected.

## Optional mimic joints

Set `compute_mimic_joints:=true` to subscribe to the description with
transient-local durability. Measurements flow while the node waits for a model.
On each description update, `urdfdom` parses the XML and the node orders mimic
rules by dependency. A failed parse, cycle or missing parent leaves the prior
rules in place. The model never filters incoming joint names.

A cached measurement takes precedence over a derived value. Otherwise a mimic
uses `multiplier * parent_position + offset` for position and
`multiplier * parent_velocity` for velocity. Effort stays unknown. Derived
joints follow their parent's lifetime and timestamp.

## License

Licensed under the [Apache License, Version 2.0](LICENSE).
