---
name: ros2-development
description: Develop or review nodes, packages, interfaces, launches, configuration, and tests in projects using ROS 2.
---

# ROS 2 development

Pass the host folder Codex launched in as `project_dir` to every Athena tool; it is mounted at `/home/ws`.

Inspect relevant source, metadata, and ROS setup in one pass. Preserve specified interfaces, parameters, executables, language, and package layout. Check timestamps, clocks, frames, units, and QoS at changed connections. Align `package.xml`, build files, and install rules with actual dependencies. For new package or API design, use the [Henki ROS 2 guidance](references/henki-best-practices.md) within the task requirements and project conventions.

Use `build_packages` for targeted builds. It provisions `px4_msgs` when needed before tools such as `ros2 interface show` can see them in `dev_exec`. Finish package metadata, tests, and docs before simulation.

## Validate changes

- Add or extend a regression test in the affected package when existing tests miss the changed behavior. Register it with the package's test runner and declare its dependencies. For a new `ament_python` package that uses pytest, declare `<test_depend>python3-pytest</test_depend>` and `tests_require=["pytest"]`.
- If the environment blocks a test, diagnose and fix the blocker in the development environment, then rerun the test. Use the project's setup instructions or `rosdep` to resolve missing dependencies, source the required ROS underlay and workspace overlay, and rebuild with testing enabled as needed.
- Run the relevant tests after the final changes and verify that they executed and passed before marking the work complete. Use the project's test runner through `dev_exec` if available, or from a shell with the ROS and workspace setup sourced. Run `colcon test --packages-select <package>` followed by `colcon test-result --verbose`, or use `python3 -m pytest -q src/<package>/test` for pytest packages. If the blocker is outside your control, report the specific blocker and which tests remain unverified.

Hand off to [Gazebo testing](../ros2-gazebo-testing/SKILL.md#steps) only when the task calls for Gazebo validation, the skill is enabled, and the current session exposes the required tools. Otherwise, exercise the changed behavior with relevant package tests and ROS integration checks in the development environment. 

## Implement the flight scenario

Use the [agreed scenario](../athena-planning/SKILL.md). Keep ordered checkpoints, targets, criteria, route and layout variants, steering, and shared assertions in the feature's source repository. For a new feature package, run `python3 <plugin>/repositories.py feature --workspace <host-workspace> --package <ros_package_name>` with the host workspace path. It uses the workspace's Git layout to pick an existing repository for a monorepo, or creates a private repository named for the package when most first-party packages have their own checkout (this needs `GITHUB_TOKEN`; `ATHENA_GITHUB_OWNER` selects the owner). If the layout is mixed, it asks for an explicit choice, so ask the user.

For Gazebo and AAA, use one installed application launch. Configure variants and environment inputs (layout, topics, frames, clock) through launch arguments or ROS parameters. Keep the application's flight behavior and its normal pilot interface independent of the test runner. The application must run without Athena after testing: publish to PX4's `/fmu/in/*` topics as ordinary PX4 code, add no `/atlas/feature/*` remaps, and use `sim_bringup` or `atlas_bringup` only under `test/` (as `test_depend` in `package.xml`). Athena routes the application's PX4 inputs to the test's flight session from outside, in Gazebo and on the Pi, and AAA deployment refuses a package that breaks these rules. At AAA, script the pilot actions in the Atlas scenario, including Position-mode travel and mode switches that trigger the application. The operator confirms the scenario and pulls SH when prompted. Script the matching pilot sequence in SITL. Use one steering source per phase.

Before writing a PX4 node, read the [PX4/DDS reference](../ros2-gazebo-testing/references/px4-dds.md) and start from the [Offboard heartbeat example](../ros2-gazebo-testing/assets/offboard-heartbeat/README.md) for discovery, QoS, timestamps, and flags. Before flight, construct the node under `rclpy.init()` to catch startup errors and test its state machine with real `px4_msgs` and `rosgraph_msgs/Clock` messages (`Clock` has a nested `clock` field). Cover local-frame resets on takeoff, delayed or backward clock samples, stale telemetry, and pilot mode changes in each phase. For Offboard startup, feed disarmed → armed in Position → climbing → hovering and assert the application starts its stream.

Add implementing code and assertion references to the agreed acceptance checklist before validation. For a Gazebo handoff, pass the checklist and the selected variant to [Gazebo testing](../ros2-gazebo-testing/SKILL.md). Revalidate changes after a pass. Continue to [AAA testing](../ros2-aaa-testing/SKILL.md) if planned, and [track and resume](../ros2-aaa-testing/SKILL.md#track-and-resume) validation there.
