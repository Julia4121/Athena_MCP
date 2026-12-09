---
name: athena-planning
description: Plan an Athena ROS 2 task with the user. Agree on the scenario, measurable success criteria, sensor needs, and whether to validate in Gazebo/PX4 or at supervised AAA.
---

# Plan an Athena task

Use Codex Plan mode for blocking question cards. If invoked outside it, ask the user to switch and wait. Keep planning read-only. Inspect relevant ROS packages and launches, and agree on the validation scope before inspecting environment-specific configuration. Prefer focused unit or integration checks when they can verify the behavior. Ask whether to include Gazebo or AAA if the scope is unclear.

## Agree on the scenario and validation

Agree once on the behavior, frames, units, and measurable pass criteria. Keep one acceptance checklist in the task notes or existing scenario plan. Give each criterion a stable ID and record its threshold, stage, and expected evidence. ROS development adds code and assertion references, and testing adds observed values and result links to those entries. For real-flight features, propose matching Gazebo/PX4 and supervised AAA stages and confirm the physical scope. Require verified passes for every agreed stage, and identify operator actions that may pause execution.

Derive the ordered takeoff, move endpoints, holds, mode handoffs, and landing checkpoints and realistic per-step budgets from distance, speed, and mode. Include them in the summary and handoff. Ask about timing only when it defines the requested behavior, such as a hold duration or deadline.

End ordinary flights with landing and PX4 confirmation of touchdown and disarm after takeoff. For intentional failsafes, agree on the trigger, expected response, and observation window. Include supervised recovery through touchdown and disarm in both the AAA plan and its matching Dev drone simulation.

### Gazebo

Use blocking cards for each SDF choice the user has neither supplied nor delegated, including workspace defaults. Offer complete, compatible choices with the recommended option first.

- **Drone** — For AAA simulation, offer the Dev drone and **Configure my drone** for a compatible Dev SDF. For simulation-only work, also offer X500 when compatible. Describe each preset's sensors and which the scenario needs.
- **World** — Offer up to two suitable fixtures or room presets plus **Configure my environment**. Name the room and objects, with counts and placement where relevant. Label empty rooms explicitly.
- **Watch the run?** — Use the supplied watch preference. If it is open, ask in the same card set when applicable. Offer **Watch in Gazebo** for a desktop window on every run and retry, or **Run headless**. Record the choice.

Verify preset descriptions against their SDFs. For a preset that needs generation, prepare its manifest and preview the SDF read-only. The selected preset fixes the described configuration for execution. If the user chooses a configurator, send the direct link from the [configurator handoff](../ros2-gazebo-testing/references/sdf-inputs.md#let-the-user-configure-an-input) and wait for the generated SDF before finalizing.

Use the [Gazebo input workflow](../ros2-gazebo-testing/references/sdf-inputs.md) to inspect the chosen SDFs, resolve includes, and check sensor inputs against the ROS bridge. If position estimation is required and the user has left localization open, ask **How should PX4 localize the drone in Gazebo?** in a blocking card. Offer GPS only with a NavSat sensor, VIO only with a suitable camera and IMU, and external vision (Vicon) using a separate pose feed such as Gazebo pose. A missing NavSat matters only when GPS or the test requires it. Agree on how to supply missing inputs before finalizing. Plan required world additions in a workspace copy.

Record the model, world, exact input or planned output paths, spawn pose, variant, and simulator limits. For each behavior, specify the application's normal entry point, the simulated input or event, and the observable ROS, PX4, or Gazebo result. Require a passing run of the complete scenario on the delivered code, using the agreed inputs and criteria for every retry. This is the final validation stage for simulation-only work.

### AeroAquaArena (AAA)

Inspect the prototype, onboard configuration, physical Vicon, AAA fence, and Atlas setup only when supervised flight is agreed. Start at `ATHENA_PLATFORM_ROOT` (default `~/drone_platform`) with `docs/platform-reference.md`, the active `config/platforms/` entry, `docs/vicon-room-geofence.md`, and the `prepare_aaa` fence profile. Confirm topics, frames, rates, and calibration. Agree on a variant for the available hardware and fixtures. Check the full path, including takeoff and landing, against horizontal and altitude limits with tracking and obstacle clearance. Ask for missing hardware, layout, or fence details and keep affected checks conditional.

Plan Atlas as the pilot for the complete AAA scenario. Once the setup is ready, the operator confirms the scenario in the dashboard and pulls SH when Atlas requests arming. Assign takeoff, positioning and hover, pilot inputs, mode changes, and landing to Atlas. If the feature takes control for a phase, specify the handoff trigger, how Atlas verifies that PX4 accepted the new mode, what the feature must demonstrate, and when Atlas resumes control.

Plan a complete Dev drone run in a Gazebo model of the AAA room with matching fixtures, limits, start pose, checkpoints, mode handoffs, and measurable criteria. Exercise the same scripted pilot actions and completion checks. Require a matching pass on the exact feature revision before [AAA testing](../ros2-aaa-testing/SKILL.md), including after a scenario change. Specify what observations and thresholds prove the deployed feature works and which criteria are simulation-only.

## Agree on the plan

Summarize the behavior, variants, sensors, test sequence, and pending prerequisites. Name [ROS development](../ros2-development/SKILL.md) for implementation, [Gazebo testing](../ros2-gazebo-testing/SKILL.md) when simulation is planned, and [AAA testing](../ros2-aaa-testing/SKILL.md) when supervised flight is planned. Include the Gazebo SDF inputs, spawn pose, localization method, estimator input and PX4 fusion settings, and watch preference. Hand off once the user agrees and the active mode permits execution.
