---
name: athena-planning
description: Clarify an Athena ROS 2 task with the user before implementation. Agree on the scenario, measurable success criteria, sensor requirements, and which checks need Gazebo/PX4 or supervised AAA flight.
---

# Plan an Athena task

If invoked outside Codex Plan mode, ask the user to switch to Plan mode so they can answer blocking question cards. Wait for them to continue.

Keep planning read-only. Inspect the relevant ROS packages and launch files. Establish which environments are in scope before inspecting environment-specific configurations. When the validation scope is unclear, ask the user whether to include Gazebo or supervised AAA testing. Use focused unit or integration checks when they can establish the requested behavior.

## Agree on the scenario and validation

Define the scenario once with the user. Agree on the requested behavior, frames and units, measurable pass thresholds, and evidence such as a test assertion, ROS bag, PX4 telemetry, or Atlas result. Preserve the requested coordinate conventions and tie each criterion to the behavior it verifies.

For features intended for real flight, propose both a matching Gazebo/PX4 simulation and supervised AAA verification. Confirm the physical scope with the user. Set the execution objective to verified passes for every agreed stage. Include the evidence needed to finish and any operator actions that can pause execution across turns.

Derive checkpoints and time budgets yourself; do not ask the user about them or present them for confirmation. For flight tasks, record takeoff, each move endpoint, holds, mode handoffs, and landing as ordered checkpoints, and choose realistic per-checkpoint time budgets from the route length, speeds, and mode. Include them in the plan summary and handoff. Ask only when the user's request makes timing part of the behavior itself, such as a required hold duration or completion deadline.

End ordinary flights with a landing checkpoint and PX4 confirmation of touchdown and disarm after takeoff. For an intentional failsafe test, agree on the trigger, expected PX4 response, and observation window. For AAA, plan supervised recovery through touchdown and disarm after that window and include the recovery in the matching Dev drone simulation.

### Gazebo

When Gazebo is in scope, use blocking question cards for each SDF choice the user has neither supplied nor explicitly delegated. A discovered fixture or workspace default still needs the user's selection. Offer complete, compatible configurations with the recommended option first.

- For the simulation of an AAA scenario, offer the Dev drone and **Configure my drone** for a compatible Dev SDF. For simulation-only scenarios, offer the Dev drone and X500 when compatible, plus **Configure my drone**. Describe the sensors included in each preset and identify those needed for the task.
- **World:** Offer up to two suitable world fixtures or room presets, plus **Configure my environment**. Name the room and the recommended objects in each option, with counts and placement when they matter to the test. Explicitly label an empty room.
- **Watch the run?** Ask in the same card set whether the user wants to watch the simulation runs. Offer **Watch in Gazebo** (a Gazebo window opens on their desktop for each run, including retries) and **Run headless** (no window). Ask even when the SDF choices are already settled, and record the answer in the Gazebo handoff.

Check the preset descriptions against the candidate SDFs. If a preset needs to be generated, prepare its configurator manifest and preview it read-only. Selecting a preset selects the described sensors or room layout. Carry that configuration into the Gazebo handoff so execution can reuse the matching fixture or generate the selected SDF without a second configuration step.

If the user chooses either configurator, follow the [web configurator handoff](../ros2-gazebo-testing/references/sdf-inputs.md#let-the-user-configure-an-input). Give the user the direct link and wait for the generated SDF before finalizing the plan.

Use the [Gazebo input workflow](../ros2-gazebo-testing/references/sdf-inputs.md) to inspect the chosen SDFs. For scenarios that need a position estimate, honor the user's localization choice. If they have left it open, ask **How should PX4 localize the drone in Gazebo?** in a blocking question card. Use the selected drone's sensor inventory to decide which options to offer.

- Offer **GPS** only if the selected `drone_sdf` contains a GPS (NavSat) sensor, including through a resolved SDF include.
- Offer **visual-inertial odometry (VIO)** only if the selected `drone_sdf` has a suitable camera and IMU.
- Offer **external vision (Vicon)** using a pose feed outside `drone_sdf`, such as a Gazebo pose feed simulating Vicon.

A missing NavSat is only a sensor gap when GPS or the test itself requires it. If the chosen method needs an input the SDF or workspace lacks, agree on how to supply that input before finalizing the plan.

Check the drone's sensor inventory against the ROS bridge configuration to confirm which inputs the feature can use. If the chosen world lacks a required element, plan the addition in a workspace copy and continue. Record the selected model and world, exact input or planned output paths, spawn pose, scenario variant, and any behavior the simulator cannot verify.

Set a passing run of the complete agreed scenario on the delivered ROS code as the Gazebo handoff's completion criterion. Identify the application's normal entry point, what simulated input or event exercises it, and what observable ROS, PX4, or Gazebo result proves each agreed behavior. For ROS work scoped to simulation, this is the final validation stage. Carry the agreed inputs and pass criteria into each repair and rerun.

### AeroAquaArena (AAA)

Inspect AAA only after the user has included a supervised physical flight in the validation scope. For a simulation or unit-only plan, skip the prototype and onboard configuration, physical Vicon setup, the AAA geofence, and Atlas preparation. Base sensor and interface reasoning on the selected test environments.

For an agreed AAA flight, inspect `ATHENA_PLATFORM_ROOT` (default `~/drone_platform`), starting with `docs/platform-reference.md`, the active configuration under `config/platforms/`, `docs/vicon-room-geofence.md`, and the profile used by `prepare_aaa`. Confirm the required topics, frames, update rates, and calibration. Agree on an AAA variant using the available hardware and fixtures. Check the whole flight, including takeoff and landing, against the horizontal boundary and altitude ceiling with room for tracking error and obstacle clearance. If the hardware, layout, or fence limits cannot be verified, ask for the missing information and keep the affected checks conditional.

Plan two stages for the same AAA scenario. First, run the complete scenario with the Dev drone in a Gazebo/PX4 model of the AAA room with the agreed fixtures, flight limits, start pose, checkpoints, mode handoffs, and measurable criteria. Then use the [AAA testing skill](../ros2-aaa-testing/SKILL.md) for hardware checks and supervised flight after the matching Dev drone simulation passes on the exact feature revision to be deployed. Define how the physical test will exercise the deployed ROS feature and which observations and pass thresholds will verify its behavior. Identify any criteria covered only in simulation. A changed AAA scenario needs a new matching simulation pass before hardware testing.

## Agree on the plan

Summarize the agreed behavior, scenario and selected variants, sensor configuration, test sequence, and unresolved prerequisites. Include an explicit skill handoff naming [ROS development](../ros2-development/SKILL.md) for implementation and each selected testing skill: [Gazebo testing](../ros2-gazebo-testing/SKILL.md) whenever Gazebo/PX4 simulation is planned, and [AAA testing](../ros2-aaa-testing/SKILL.md) whenever an AAA flight is planned. For Gazebo, include the selected SDF inputs, spawn pose, localization method, its input and PX4 fusion settings, and whether the user will watch the runs. Say which skills are selected for the next phase; do not imply a skill has run during planning. Hand off once the plan is agreed and the active mode permits execution.
