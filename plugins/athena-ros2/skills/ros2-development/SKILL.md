---
name: ros2-development
description: Develop or review ROS 2 nodes, packages, interfaces, launches, configuration, and tests, and hand off planned Athena flight validation.
---

# ROS 2 development

Carry forward the task's `evaluation_id`. Mark `phase_started` for `ros_coding` before the first implementation action and `phase_finished` after coding and package validation, using the same interval ID. Give each repair a new coding interval. If starting directly with development, begin an evaluation and mark planning skipped. For coding-only tasks, mark simulation and AAA skipped, then close the evaluation with the observed outcome.

Pass the host folder Codex launched in as `project_dir` to Athena tools. The workspace mounts at `/home/ws`.

Inspect relevant source, metadata, launches, and ROS setup. Preserve agreed interfaces and package conventions. Check timestamps, frames, units, and QoS at changed connections. Keep `package.xml`, build files, and install rules aligned. [ROS 2 design guidance](references/henki-best-practices.md)

For a new feature package, use `uv run --directory "<plugin>" --locked python -m athena_ros2.repositories feature --workspace "<host-workspace>" --package <ros_package_name>`. Omit `--workspace` to use `ATHENA_WORKSPACE`. The helper follows the workspace's Git layout. For a mixed layout, agree with the user on the package's repository. A new private repository needs `GITHUB_TOKEN` for the selected GitHub login. Set `github_owner` in the workspace's `athena.toml`. The `ATHENA_GITHUB_OWNER` environment variable and the `--owner` flag take precedence, with the flag checked first.

## Implement the flight scenario

Use the [agreed plan](../athena-planning/SKILL.md). Keep pilot actions, checkpoints, and assertions with the feature source. For AAA, use one installed application launch for Gazebo and the Pi. Select variants and environment settings through launch arguments or ROS parameters.

- **Keep the application independent.** Publish commands directly to `/fmu/in/vehicle_command` and other inputs to their PX4 ROS topics. Atlas observes those inputs during testing. Keep Athena helpers in tests and scenario code, with package test dependencies declared as `test_depend`. The optional `/atlas/feature/request` topic can signal hand-back. AAA preflight checks committed application files and runtime dependencies for Athena-only or MAVLink references. The AAA graph check flags clients of PX4's `/fmu/vehicle_command` service. [Application hand-off rules](../../docs/flight-workflow.md#hand-flight-control-to-the-application)
- **Make control ownership explicit.** For pilot-triggered Offboard, prime with `OffboardControlMode` alone. Publish trajectory setpoints when fresh PX4 status confirms Offboard, then stop when PX4 leaves it. Keep setpoints within the application-owned feature phase during tests. For an AAA phase, declare the application's selected modes and return of control. Set a smaller region when needed. Script Atlas's pilot actions and verify the PX4 mode changes. [PX4/DDS guidance](../ros2-gazebo-testing/references/px4-dds.md) · [Offboard example](../ros2-gazebo-testing/assets/offboard-heartbeat/README.md)
- **Use the scenario for both AAA stages.** Put the manifest under `athena/aaa/<scenario_id>/`. Use portable maneuvers or a Python scenario with shared assertions. A Python scenario using the verified launch origin and saved fence sets `"monitor_flight_health": true`. [Atlas scenario files](../ros2-aaa-testing/SKILL.md#atlas-scenario-files)

## Validate changes

Use `build_packages` for targeted builds and pinned `px4_msgs`. Use `dev_exec` for package checks with the ROS and workspace environments sourced. Add a regression test when existing coverage misses the change, register it with the package's runner, and declare its dependencies.

For a changed PX4 node, test startup and the first publish with real message types, including `Clock.clock` when using ROS simulation time. Exercise state transitions the feature relies on, such as stale telemetry, local-frame resets, and pilot mode changes. For pilot-triggered Offboard, check that the heartbeat can precede Offboard and that setpoints stop when the mode ends.

After final changes, run relevant tests and confirm they executed. Use the project's runner or `colcon test --packages-select <package>` followed by `colcon test-result --verbose`. If a test is blocked, resolve missing dependencies or workspace setup within scope, then rerun. Report any remaining blocker and unverified checks.

## Hand off to testing

Add code and assertion references to the acceptance checklist. Pass the selected variant, installed launch and arguments, test command or scenario path, and agreed simulation inputs to [Gazebo testing](../ros2-gazebo-testing/SKILL.md#steps) when simulation is in scope. If a planned stage is unavailable, record the blocker and finish the available package checks.

- **Gazebo only.** Validate the delivered code with the selected test and SDFs. A passing simulation closes the flight criteria.
- **Physical AAA.** Commit and publish the scenario and feature together on the feature repository's main branch before its Dev-drone replay. Pass `aaa_scenario_id`, the clean Git root as `source_repository_path`, and the planned fence profile alongside the shared launch. Continue to [AAA deployment and testing](../ros2-aaa-testing/SKILL.md#order-of-work) only after the matching replay passes. Rerun when changes invalidate that evidence. [Track and resume](../ros2-aaa-testing/SKILL.md#track-and-resume)
