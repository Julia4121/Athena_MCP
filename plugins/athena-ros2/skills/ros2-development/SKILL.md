---
name: ros2-development
description: Develop or review ROS 2 nodes, packages, interfaces, launch files, configuration, and tests. Use for ROS 2 work, not ROS 1-only projects.
---

Pass the absolute host folder Codex launched in as `project_dir` on every Athena tool call. The container sees the selected workspace at `/home/ws`. An explicit `ATHENA_WORKSPACE` overrides the launch folder.

# ROS 2 development

Follow the task's ROS interface and workspace conventions. Preserve specified topics, services, actions, messages, parameters, nodes, executables, language, and package layout unless the task requires otherwise.

Inspect relevant source, metadata, and ROS setup in one focused pass; avoid repeating scans of unchanged files. At modified connections, check timestamps, clocks, frames, units, and QoS compatibility. Keep `package.xml`, build files, and install rules aligned with dependencies actually used.

Make the smallest coherent change. Use `build_packages` for a targeted build so Athena can provision `px4_msgs` when needed. Run focused checks for changed behavior; add tests or documentation where they clarify or verify that behavior. Use `rosdep` or package installation only when a required dependency is missing or unresolved, not as a routine pre-build step.

For new package or API design decisions, consult the [Henki ROS 2 best practices](references/henki-best-practices.md). Treat its preferences as guidance beneath explicit task requirements and existing project conventions.

## Implement the flight scenario

Use the scenario agreed with the user through [Athena planning](../athena-planning/SKILL.md). Keep its ordered checkpoints, targets, pass criteria, task-specific steering, and shared assertions in the feature's source repository. Define route and layout variations there. Keep a new feature package in the repository selected by the [flight workflow](../../docs/flight-workflow.md).

For a scenario that will run in Gazebo and at AAA, expose the steering through one installed ROS application launch. Use launch arguments or ROS parameters for the scenario variant and environment inputs such as layout, topics, frames, and clock. Keep the steering logic and shared criteria independent of the test runner. Use the simulator harness for SITL arming and mode setup. At AAA the node waits for the operator's arming and mode actions. Each phase has a single source of steering commands.

Pass the application launch and selected variant to [Gazebo testing](../ros2-gazebo-testing/SKILL.md) or [AAA testing](../ros2-aaa-testing/SKILL.md) as planned. Test harnesses provide environment setup, lifecycle supervision, and evidence collection and reuse the common assertions where the observed signals match.
