---
name: ros2-development
description: Develop or review ROS 2 nodes, packages, interfaces, launches, configuration, and tests, and hand off planned Athena flight validation.
---

# ROS 2 development

Continue the [workflow evaluation](../athena-planning/references/workflow.md#record-the-evaluation). Start `ros_coding` before implementation and finish it after package validation. Give each repair a new interval. If starting here, begin an evaluation and mark planning skipped. For coding-only tasks, mark simulation and AAA skipped and close the evaluation.

Inspect relevant source, metadata, launches, and ROS setup. Preserve agreed interfaces and package conventions. Check timestamps, frames, units, and QoS at changed connections. Keep `package.xml`, build files, and install rules aligned. [ROS 2 design guidance](references/henki-best-practices.md)

Where that guidance differs, follow this skill. Python launch files are fine. Pass environment settings, such as `use_sim_time`, as launch arguments. Test each node's startup and first publish with real message types as well as its logic.

For a new feature package, run `uv run --directory "<plugin>" --locked python -m athena_ros2.repositories feature --workspace "<host-workspace>" --package <ros_package_name>`. Omit `--workspace` to use `ATHENA_WORKSPACE`. In a mixed workspace, agree on the package repository with the user. Creating a private repository requires `GITHUB_TOKEN` for the selected account. `--owner` takes precedence over `ATHENA_GITHUB_OWNER`, which overrides `github_owner` in the workspace's `athena.toml`.

Copy the [feature template](../../ros_packages/templates/feature-template/README.md) into the `package_path` returned by the feature command. It separates pure logic from the node and keeps defaults in YAML. Its launch file has a `use_sim_time` argument that defaults to `false`, and its tests run through `colcon test`. Rename it and replace the example logic.

## Implement the flight scenario

Implement the agreed plan. Keep pilot actions, checkpoints, and assertions with the feature source. For AAA, use one installed application launch for Gazebo and the Pi. Select variants and environment settings through launch arguments or ROS parameters. Declare `use_sim_time` with a `false` default and pass `use_sim_time:=true` only in Gazebo. Nothing publishes `/clock` on the Pi, so ROS-time timers would never fire there.

- **Keep the application independent.** Publish directly to PX4 ROS input topics, including `/fmu/in/vehicle_command`. Keep Athena helpers in tests and scenarios, with package test dependencies declared as `test_depend`. [Application hand-off rules](../ros2-gazebo-testing/references/flight-session.md#application-owned-flight-feature-phases)
- **Make control ownership explicit.** For pilot-triggered Offboard, prime with `OffboardControlMode` alone. Begin setpoints when fresh PX4 status confirms Offboard and stop when PX4 leaves it. During tests, confine setpoints to the application-owned phase and verify the scripted pilot actions and PX4 mode changes. [PX4/DDS guidance](../ros2-gazebo-testing/references/px4-dds.md) · [Offboard example](../ros2-gazebo-testing/assets/offboard-heartbeat/README.md)
- **Share the AAA scenario.** Use the same Atlas pilot actions and assertions in the replay and physical test. [Atlas scenario files](../ros2-aaa-testing/SKILL.md#atlas-scenario-files)

## Validate changes

Use `build_packages` for targeted builds and pinned `px4_msgs`. Use `dev_exec` for package checks with the ROS and workspace environments sourced. Add a regression test when existing coverage misses the change, register it with the package's runner, and declare its dependencies.

For a changed PX4 node, test startup and the first publish with real message types, including `Clock.clock` when using ROS simulation time. Exercise state transitions the feature relies on, such as stale telemetry, local-frame resets, and pilot mode changes. For pilot-triggered Offboard, check that the heartbeat can precede Offboard and that setpoints stop when the mode ends.

After final changes, run relevant tests and confirm they executed. Use the project's runner or `colcon test --packages-select <package>` followed by `colcon test-result --verbose`. If a test is blocked, resolve missing dependencies or workspace setup within scope, then rerun. Report any remaining blocker and unverified checks.

## Hand off to testing

Add code and assertion references to the checklist. When simulation is in scope, hand off the variant, installed launch and arguments, test command or scenario path, and agreed inputs to Gazebo testing. For physical AAA, commit the feature and scenario before replay, publish the commit that passed, and require that pass before deployment. If a planned stage is unavailable, record the blocker and finish available package checks. [Gazebo run selection](../ros2-gazebo-testing/SKILL.md#choose-the-run) · [AAA replay procedure](../ros2-aaa-testing/references/validation.md#replay)
