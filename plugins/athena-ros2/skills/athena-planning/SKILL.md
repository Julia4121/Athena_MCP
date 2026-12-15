---
name: athena-planning
description: Plan an Athena ROS 2 task with the user and agree on measurable checks, Gazebo inputs, and the scope of any supervised AAA flight.
---

# Plan an Athena task

## Record the evaluation

At the beginning of a task, call `log_workflow_event(event="begin")` with the workspace's `project_dir` and keep the returned `evaluation_id` for the handoffs. Mark `phase_started` for `planning` before inspecting inputs and `phase_finished` after agreement. Bracket each blocking choice or approval with `wait_started` just before showing it and `wait_finished` as soon as it is answered. Use a distinct interval ID for every phase and prompt, and reuse that ID on the paired event. Set the finish outcome to match the result. Close the evaluation with `event="finish"` when the task ends. If the tool reports a recording error, carry on with the work and report the missing measurement.

Use Codex Plan mode for blocking question cards. If invoked outside it, ask the user to switch and wait. Keep planning read-only. Inspect relevant packages and launches, then agree on scope before inspecting environment-specific settings. Use focused ROS checks when sufficient. Ask whether to include Gazebo or physical AAA if the scope is unclear.

## Confirm feature behavior

After inspecting the relevant packages, ask focused Plan mode questions about material behavior the user has yet to specify or delegate. Ask about the feature even when validation scope and simulator inputs are already settled. Offer recommended choices with the practical effect of each, and group closely related decisions into a short round. Carry forward answers the user already gave.

- **Parameters.** For new or changed parameters that affect observable behavior, propose concrete defaults with units and ask the user to confirm or change them. Agree on what each value means and any limits that affect the planned flight. If the scenario needs specific parameter values, state which package defaults it will override.
- **Normal flight.** For an application-owned maneuver, confirm the start trigger and prerequisites, path reference, heading behavior, what counts as completion, and what the aircraft does after completion. Ask about the choices that matter for the requested maneuver.
- **Interruption and re-entry.** For Offboard features, confirm when the application stops commanding motion on pilot exit and what conditions allow it to take over again. Offer applicable choices such as restarting, resuming, or waiting for a reset. Clarify what happens to progress and whether re-entry uses the current pose or the original reference. Ask about unexpected Offboard loss separately when it changes recovery or restart behavior.

## Agree on the scenario and validation

Use one acceptance checklist in the task notes or existing scenario plan. Give each check a stable ID, threshold, validation stage, and expected evidence. For each feature behavior, specify the normal application entry point, triggering input, and observable result.

When interruption or re-entry is part of the feature, include a check at an agreed validation stage that exits mid-run, verifies hand-back, and observes the agreed re-entry behavior. Add a separate recovery check when an unexpected loss is in the agreed scenario.

For a flight, record the ordered takeoff, moves, holds, mode hand-offs, and landing with frames, units, and realistic step budgets. Native takeoff returns once PX4's climb has stopped within 0.15 m of the target, and a following Position switch holds that height. Give height checks after takeoff at least that ±0.15 m. Do not plan a Position-mode `goto` to correct a smaller gap: Atlas leaves height errors under about 0.2 m to PX4's height hold there, so a tighter `height_tolerance_m` waits until its timeout. An ordinary flight ends with PX4-confirmed touchdown and disarm after takeoff. For a planned failsafe, agree on the trigger, expected PX4 response, observation window, and recovery. An AAA plan and its replay both include supervised recovery through touchdown and disarm.

### Gazebo

Use blocking cards for SDF choices the user has neither supplied nor delegated, including workspace defaults. Show compatible options with the recommended choice first.

- **Drone.** For every AAA replay drone card, show these options in this order and mark **Bundled Dev** as recommended.
  1. **Bundled Dev** — Use the basic Dev model with an IMU, magnetometer, and contact sensors. Athena provides simulated Vicon pose.
  2. **Configure my drone** — Choose your own Dev configuration.

  Gazebo-only plans may also use an appropriate X500. Check compatibility and any additional sensors the scenario needs during SDF setup.
- **World.** Offer up to two suitable presets plus **Configure my environment**. Describe fixtures, counts, and placement. Label an empty room explicitly.
- **Viewing.** Honor the supplied preference. Otherwise offer **Watch in Gazebo** for every run and retry, or **Run headless**, in the same card set when applicable.

Verify presets against the SDFs, including referenced models and bridge inputs. Preview generated presets read-only. For configured inputs, create a request link for each selected configurator. When the user says **done**, resolve the corresponding exports and use the validated SDF paths in the plan. Plan any needed world changes in a workspace copy. [Gazebo input workflow](../ros2-gazebo-testing/references/sdf-inputs.md) · [Configurator handoff](../ros2-gazebo-testing/references/sdf-inputs.md#let-the-user-configure-an-input)

For Gazebo-only runs that need position estimation, ask about localization if it is undecided. Offer GPS with NavSat, VIO with a suitable camera and IMU, or external vision with a separate pose feed. Agree on missing inputs and the PX4 fusion settings. For AAA replay, Athena supplies simulated Vicon through the pinned bridge and uses the AAA estimator.

### AeroAquaArena (AAA)

Once physical flight is in scope, inspect the prototype, onboard setup, Vicon, and selected fence profile under `ATHENA_PLATFORM_ROOT` (default `~/drone_platform`). Use `docs/platform-reference.md`, `docs/vicon-room-geofence.md`, and the active `config/platforms/` entry. Check topics, frames, rates, calibration, and clearance over the whole route. Keep checks pending when required hardware or layout details are missing.

Plan Atlas as the pilot. For each application-owned phase, record the hand-off trigger, expected PX4 mode, application check, and return of control. Match the Dev-drone replay to the room, fixtures, fence profile, takeoff pose and heading, route, hand-offs, and shared criteria. Assign physical-only checks and operator actions to their stages, including ground confirmation, placement, dashboard approval, and SH arming. [Safeguards by stage](../../docs/flight-workflow.md#gazebo-only-and-aaa-safety-comparison)

## Agree on the plan

Resolve material open behavior choices with the user before marking planning complete. Record the agreed parameter defaults and behavior, including choices the user delegated, in the plan and acceptance checklist where they affect the expected results.

Summarize the behavior and checklist, pending prerequisites, selected variant, and stage order. For simulation, include the drone and world SDF paths, spawn pose, localization and PX4 settings, limits, and watch preference. For AAA, include the scenario ID, fence profile, and shared launch or planned environment-specific arguments.

Hand off the agreed checklist to [ROS 2 development](../ros2-development/SKILL.md) when execution is permitted. A [Gazebo-only test](../ros2-gazebo-testing/SKILL.md#choose-the-run) is the final flight validation for simulation-only work. For [physical AAA](../ros2-aaa-testing/SKILL.md#order-of-work), the matching replay must pass on the exact clean, published feature commit and scenario before deployment, grounded bench check, and supervised flight.
