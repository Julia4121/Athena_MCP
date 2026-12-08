---
name: ros2-development
description: Develop or review nodes, packages, interfaces, launches, configuration, and tests in projects using ROS 2.
---

# ROS 2 development

Pass the absolute host folder Codex launched in as `project_dir` to every Athena tool. The container mounts the selected workspace at `/home/ws`. `ATHENA_WORKSPACE` can override the launch folder.

Inspect relevant source, metadata, and ROS setup in one pass. Preserve specified interfaces, parameters, executables, language, and package layout. Check timestamps, clocks, frames, units, and QoS at changed connections. Align `package.xml`, build files, and install rules with actual dependencies. For new package or API design, use the [Henki ROS 2 guidance](references/henki-best-practices.md) within the task requirements and project conventions.

Use `build_packages` for targeted builds. It provisions `px4_msgs` when needed before tools such as `ros2 interface show` can see them in `dev_exec`. Use `rosdep` or install packages only to resolve missing dependencies. Run focused checks in `dev_exec` with `source install/setup.bash && python3 -m pytest -q src/<package>/test`. For a new `ament_python` package, declare `<test_depend>python3-pytest</test_depend>` and `tests_require=["pytest"]`. Finish package metadata, tests, and docs before simulation.

## Implement the flight scenario

Use the [agreed scenario](../athena-planning/SKILL.md). Keep ordered checkpoints, targets, criteria, route and layout variants, steering, and shared assertions in the feature repository chosen by the [flight workflow](../../docs/flight-workflow.md).

For Gazebo and AAA, use one installed application launch. Configure variants and environment inputs (layout, topics, frames, clock) through launch arguments or ROS parameters. Keep steering and shared checks independent of the runner. The SITL harness handles arming and mode setup. At AAA the application waits for the operator. Use one steering source per phase.

Before writing a PX4 node, read the [PX4/DDS reference](../ros2-gazebo-testing/references/px4-dds.md) and start from the [Offboard heartbeat example](../ros2-gazebo-testing/assets/offboard-heartbeat/README.md) for discovery, QoS, timestamps, and flags. Before flight, construct the node under `rclpy.init()` to catch startup errors and test its state machine with real `px4_msgs` and `rosgraph_msgs/Clock` messages (`Clock` has a nested `clock` field). Cover local-frame resets on takeoff, delayed or backward clock samples, stale telemetry, and pilot mode changes in each phase. For Offboard startup, feed disarmed → armed in Position → climbing → hovering and assert the application starts its stream.

Trace the agreed requirements to code and assertions before the first full run using [Gazebo testing](../ros2-gazebo-testing/SKILL.md#steps). When execution is authorized, carry the installed launch and selected variant through the agreed checks. Revalidate changes after a pass. Continue to [AAA testing](../ros2-aaa-testing/SKILL.md) if planned, and use the [runbook](../../docs/flight-workflow.md#track-validation-through-completion) to track and resume validation.
