---
name: ros2-development
description: Develop or review ROS 2 nodes, packages, interfaces, launch files, configuration, and tests. Use for ROS 2 work, not ROS 1-only projects.
---

# ROS 2 development

Pass the absolute host folder Codex launched in as `project_dir` on every Athena tool call. The container sees the selected workspace at `/home/ws`. An explicit `ATHENA_WORKSPACE` overrides the launch folder.

Follow the task's ROS interface and workspace conventions. Preserve specified topics, services, actions, messages, parameters, nodes, executables, language, and package layout unless the task requires otherwise.

Inspect relevant source, metadata, and ROS setup in one focused pass; avoid repeating scans of unchanged files. At modified connections, check timestamps, clocks, frames, units, and QoS compatibility. Keep `package.xml`, build files, and install rules aligned with dependencies actually used.

Make the smallest coherent change. Use `build_packages` for a targeted build so Athena can provision `px4_msgs` when needed. `px4_msgs` is available in `dev_exec`, for example to `ros2 interface show` its messages, only after the first such build. Run focused checks for changed behavior; add tests or documentation where they clarify or verify that behavior. For a PX4 node with a state machine, unit-test its transitions before the first simulation run, including the PX4 edge cases that otherwise surface one Gazebo run at a time: local-frame resets during takeoff, delayed or slightly backward `/clock` samples, stale telemetry, and the pilot changing modes during each phase. Build test inputs from the real message types (`px4_msgs`, `rosgraph_msgs/Clock`, whose time is in its nested `clock` field) rather than stand-in objects, so field mistakes fail in the unit test instead of in Gazebo. Run unit tests in the development container with `dev_exec`: `source install/setup.bash && python3 -m pytest -q src/<package>/test`. For an `ament_python` package, declare `<test_depend>python3-pytest</test_depend>` and `tests_require=["pytest"]` when you create it, and finish package metadata, tests, and docs before the first simulation. Use `rosdep` or package installation only when a required dependency is missing or unresolved, not as a routine pre-build step.

For new package or API design decisions, consult the [Henki ROS 2 best practices](references/henki-best-practices.md). Treat its preferences as guidance beneath explicit task requirements and existing project conventions.

## Implement the flight scenario

Use the scenario agreed with the user through [Athena planning](../athena-planning/SKILL.md). Keep its ordered checkpoints, targets, pass criteria, task-specific steering, and shared assertions in the feature's source repository. Define route and layout variations there. Keep a new feature package in the repository selected by the [flight workflow](../../docs/flight-workflow.md).

For a scenario that will run in Gazebo and at AAA, expose the steering through one installed ROS application launch. Use launch arguments or ROS parameters for the scenario variant and environment inputs such as layout, topics, frames, and clock. Keep the steering logic and shared criteria independent of the test runner. Use the simulator harness for SITL arming and mode setup. At AAA the node waits for the operator's arming and mode actions. Each phase has a single source of steering commands.

Before writing a node that talks to PX4, read the [PX4/DDS reference](../ros2-gazebo-testing/references/px4-dds.md), including its node pitfalls, and start from the [Offboard heartbeat example](../ros2-gazebo-testing/assets/offboard-heartbeat/README.md) for topic discovery, QoS, timestamps, and control flags. Check the implementation against every requirement in the agreed plan before the first full simulation, using the requirement trace in the [Gazebo testing workflow](../ros2-gazebo-testing/SKILL.md); a change after a passing run needs another run. Unit-test the node's state machine from startup: feed it the message sequence of a real pilot flow (disarmed, armed in Position, climbing, hovering) and assert that it starts its Offboard stream. A node that never leaves its waiting state shows up in simulation only as PX4 refusing Offboard. Also construct the real node class once in a unit test under `rclpy.init()`, so wrong callback signatures, parameter declarations, and QoS arguments fail there instead of at launch in Gazebo.

Once execution is authorized, carry the application launch and selected variant through the agreed validation. When simulation is in scope, continue from the build into [Gazebo testing](../ros2-gazebo-testing/SKILL.md) and verify the delivered ROS behavior with a passing run. Continue through [supervised AAA testing](../ros2-aaa-testing/SKILL.md) when the plan includes it. Use the [flight workflow](../../docs/flight-workflow.md#track-validation-through-completion) to track and resume long-running work.
