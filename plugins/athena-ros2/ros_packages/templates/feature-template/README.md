# Feature package template

A small `ament_python` package to copy when starting an Athena feature. It shows
the layout the ROS 2 development skill expects. Replace the pose logic with the
feature's own behavior, and keep the structure.

| Path | Holds |
| --- | --- |
| `athena_feature_template/pose_logic.py` | Pure logic: frames, units, and freshness rules, without ROS |
| `athena_feature_template/pose_node.py` | The ROS node: parameters, subscriptions, timers, and publishing only |
| `config/pose_node.yaml` | Default parameters |
| `launch/feature.launch.py` | The launch file used in Gazebo and on the Pi, with a `use_sim_time` argument that defaults to `false` |
| `test/test_pose_logic.py` | Unit tests for the logic |
| `test/test_pose_node.py` | Node tests with real message types: first publish, stale telemetry, and simulation time without `/clock` |

## Copy and rename

Set `package_path` to the path returned by the ROS 2 development skill's feature
command. The example below uses `new_feature` as the package name.

```bash
package_path="<package_path>"
mkdir -p "$package_path"
cp -R "<plugin>/ros_packages/templates/feature-template/." "$package_path/"
cd "$package_path"
mv athena_feature_template new_feature
mv resource/athena_feature_template resource/new_feature
grep -rl --exclude-dir=.git athena_feature_template . | xargs sed -i 's/athena_feature_template/new_feature/g'
```

Then update the description, maintainer, and license in `package.xml`, and
rename the node, parameters, and topics to match the feature.

## Build and test

```bash
colcon build --packages-up-to new_feature
colcon test --packages-select new_feature
colcon test-result --verbose
```

The pytest files under `test/` run through `colcon test`. Use the `build_packages` and
`dev_exec` tools for these commands in Athena.

## Run in Gazebo and on the Pi

Pass the launch file as `application_launch` with `use_sim_time:=true` in Gazebo.
For AAA deployment, list `use_sim_time` in `environment_launch_arguments` and
pass `use_sim_time:=false` in `pi_launch_arguments`. Preflight refuses a Pi launch
with `use_sim_time:=true`.

## Node `feature_pose`

Republishes PX4's local position as an ENU pose. It publishes nothing while
PX4 telemetry is missing, invalid, or stale.

- **Subscribes:** `/fmu/out/vehicle_local_position` (`px4_msgs/msg/VehicleLocalPosition`, or its highest published `_vN` version), using PX4's best-effort, transient-local QoS.
- **Publishes:** `/feature_pose/pose_enu` (`geometry_msgs/msg/PoseStamped`), with x east, y north, z up, and ENU yaw from PX4's heading.

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `publish_rate_hz` | double | 10.0 | Publish rate on the node's ROS clock |
| `stale_timeout_s` | double | 0.5 | Maximum age of the last PX4 sample, measured on the monotonic clock |
| `frame_id` | string | `px4_local_enu` | `header.frame_id` of the published pose |

For the bench check, pass `minimum_rates_hz={"/feature_pose/pose_enu": 8}`
with `observe_seconds` of at least 2. A node whose timers never fire still has a
publisher, so only a rate check catches it.
