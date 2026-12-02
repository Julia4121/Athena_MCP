---
name: athena-planning
description: Clarify an Athena ROS 2 task with the user before implementation. Agree on the scenario, measurable success criteria, sensor requirements, and which checks need Gazebo/PX4 or supervised AAA flight.
---

# Plan an Athena task

Keep planning read-only. Inspect the relevant ROS packages, launch files, and available test configurations before asking the user for details. Discuss the intended behavior, operating conditions, and constraints. Ask focused questions about unresolved requirements and tradeoffs that change the implementation or what must be verified.

Identify which sensors the feature needs and check their availability in each proposed test environment. Use the model SDF and ROS bridge configuration for simulation. For hardware, inspect `ATHENA_PLATFORM_ROOT` (default `~/drone_platform`), starting with `docs/platform-reference.md` and the active configuration under `config/platforms/`. Confirm the relevant topics, frames, update rates, and calibration. Discuss any difference between simulated and physical inputs that affects the result.

## Agree on the scenario and validation

Define the scenario once with the user. For flight tasks, record takeoff, each move endpoint, holds, mode handoffs, and landing as ordered checkpoints. Agree on frames and units, time budgets, measurable pass thresholds, and evidence such as a test assertion, ROS bag, PX4 telemetry, or Atlas result. Preserve the requested coordinate conventions and tie each criterion to the behavior it verifies.

- Use focused unit or integration checks when they can establish the requested behavior. Consider simulation for flight dynamics, PX4 integration, sensor behavior, or interactions with the world. Discuss what evidence from the physical drone would add before including an AAA flight.
- Check that a supported drone model, its sensors, and a suitable world can represent the scenario in Gazebo. Add variants for larger routes, extra obstacles, or faults when they help verify the feature. Record any behavior the simulator cannot verify. Use the [Gazebo testing skill](../ros2-gazebo-testing/SKILL.md) for simulation details.
- For AeroAquaArena (AAA), agree on a variant of the shared scenario using the current `drone_platform` hardware and the pillars or fixtures available for the session. Read `docs/vicon-room-geofence.md` and inspect the profile used by the `prepare_aaa` launcher. Check the whole flight, including takeoff and landing, against the fixed horizontal boundary and altitude ceiling, allowing for tracking error and obstacle clearance. If the hardware, layout, or fence limits cannot be verified, ask for the missing information and keep the affected checks conditional. Record which criteria can be verified at AAA and which require simulation coverage.
- When an AAA flight is planned, include its variant in the simulation coverage. Deployment requires a feature-specific pass on the exact source revision. Use the [AAA testing skill](../ros2-aaa-testing/SKILL.md) for the propellers-off check and supervised flight with fresh operator approval.

## Agree on the plan

Summarize the agreed behavior, scenario and selected variants, sensor configuration, test sequence, and unresolved prerequisites. Hand off the shared scenario and steering implementation to the [ROS development skill](../ros2-development/SKILL.md) and execution to the selected testing skills once the plan is agreed and the active mode permits execution.
