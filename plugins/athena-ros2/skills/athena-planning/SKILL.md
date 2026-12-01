---
name: athena-planning
description: Plan an Athena ROS 2 task with the user before implementation. Use to discuss feasibility, sensor configuration, measurable success criteria, and whether Gazebo/PX4 simulation or supervised AAA testing is needed.
---

# Plan an Athena task

Keep planning read-only. Inspect the relevant ROS packages, launch files, and available test configurations before asking the user for details. Discuss the intended behavior, operating conditions, and constraints. Ask focused questions about unresolved requirements and tradeoffs that change the implementation or what must be verified.

Identify which sensors the feature needs and check their availability in each proposed test environment. Use the model SDF and ROS bridge configuration for simulation. For hardware, inspect `ATHENA_PLATFORM_ROOT` (default `~/drone_platform`), starting with `docs/platform-reference.md` and the active configuration under `config/platforms/`. Confirm the relevant topics, frames, update rates, and calibration. Discuss any difference between simulated and physical inputs that affects the result.

## Choose the validation

- Use focused unit or integration checks when they can establish the requested behavior. Consider simulation for flight dynamics, PX4 integration, sensor behavior, or interactions with the world. Discuss what evidence from the physical drone would add before including an AAA flight.
- Athena simulates drones only. Check that a supported drone model, its sensors, and a suitable world can represent the requested scenario. Record any behavior the simulator cannot verify. Use the [Gazebo testing skill](../ros2-gazebo-testing/SKILL.md) for simulation details.
- Physical flight tests use the current `drone_platform` hardware at AeroAquaArena (AAA). Read `docs/vicon-room-geofence.md` and inspect which profile the launcher invoked by `prepare_aaa` uses. Check that the full planned flight, including takeoff and landing, fits within the horizontal boundary and altitude ceiling with room for tracking error. Treat the geofence as fixed. If the relevant hardware configuration or fence limits cannot be verified, ask for the missing information and keep the affected checks conditional. A scenario that requires an absent sensor is unsupported on the physical drone.
- A 100 m straight flight exceeds the AAA geofence. Plan the full test in simulation if a suitable world is available. If physical evidence would help, agree with the user on an in-bounds test and specify which behavior it can verify and which criteria still depend on simulation.
- When an AAA flight is needed and feasible, require the feature-specific simulation to pass on the matching source revision before deployment. Use the [AAA testing skill](../ros2-aaa-testing/SKILL.md) for deployment, bench checks, and the supervised flight with fresh operator approval.

## Agree on the plan

For each test, agree on the scenario, measurable pass threshold with units where applicable, and evidence source such as a test assertion, ROS bag, PX4 telemetry, or Atlas result. Tie each criterion to the behavior the user wants to verify.

Summarize the agreed behavior, implementation changes, sensor configuration, and test sequence. State what each test will establish and which prerequisites or criteria remain unresolved. Hand off implementation to the [ROS development skill](../ros2-development/SKILL.md) and test execution to the relevant testing skills once the plan is agreed and the active mode permits execution.
