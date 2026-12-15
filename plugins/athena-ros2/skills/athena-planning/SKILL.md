---
name: athena-planning
description: Plan an Athena ROS 2 task with the user and agree on measurable checks, Gazebo inputs, and the scope of any supervised AAA flight.
---

# Plan an Athena task

## Record the evaluation

Begin the [workflow evaluation](references/workflow.md#record-the-evaluation). Start the `planning` phase before inspecting inputs, record blocking choices as waits, and finish the phase after agreement.

Keep planning read-only. Use Codex Plan mode for blocking question cards and wait for the user to switch if needed. Inspect relevant packages and launches with focused ROS checks. Resolve whether Gazebo or physical AAA is in scope before inspecting environment settings.

## Confirm feature behavior

Ask about material behavior the user has yet to specify or delegate. Group related choices and explain the practical effect of each recommendation.

- **Parameters.** Agree on observable behavior, concrete defaults with units, flight limits, and scenario overrides.
- **Normal flight.** For an application-owned maneuver, agree on the trigger, prerequisites, path reference, heading, completion, and what happens next.
- **Interruption and re-entry.** For Offboard, agree on when commands stop on pilot exit and how control resumes, including progress and pose reference. Ask about unexpected loss separately when recovery or restart differs.

## Agree on the scenario and validation

Keep one acceptance checklist in the task notes or scenario plan with stable IDs, thresholds, validation stages, and expected evidence. Record the application entry point, trigger, observable result, and agreed parameters. For agreed interruption or re-entry, test a mid-run exit, hand-back, and the expected re-entry. Add a separate unexpected-loss recovery check when in scope.

Record ordered flight steps with frames, units, and realistic budgets. Allow at least ±0.15 m for height checks after native takeoff. In Position, Atlas leaves height errors under about 0.2 m to PX4's hold, so a `goto` with a tighter tolerance can time out. End an ordinary flight with PX4-confirmed touchdown and disarm. For a planned failsafe, agree on the trigger, expected response, observation window, and recovery. In AAA and its replay, plan supervised recovery through touchdown and disarm. [FlightSession behavior](../ros2-gazebo-testing/references/flight-session.md#test-owned-flight-control)

### Gazebo

Use blocking cards for SDF choices the user has neither supplied nor delegated, including workspace defaults. Show compatible options with the recommended choice first.

- **Drone.** For every AAA replay drone card, show these options in this order and mark **Bundled Dev** as recommended.
  1. **Bundled Dev** — Use the basic Dev model with an IMU, magnetometer, and contact sensors. Athena provides simulated Vicon pose.
  2. **Configure my drone** — Choose your own Dev configuration.

  Gazebo-only plans may also use an appropriate X500. Check compatibility and any additional sensors the scenario needs during SDF setup.
- **World.** Offer up to two suitable presets plus **Configure my environment**. Describe fixtures, counts, and placement. Label an empty room explicitly.
- **Viewing.** Honor the supplied preference. Otherwise offer **Watch in Gazebo** for every run and retry, or **Run headless**, in the same card set when applicable.

Verify preset SDFs, included models, and bridge inputs. Preview generated presets read-only and plan world changes in a workspace copy. For configured inputs, follow the request-link and export workflow and record the validated SDF paths. [Gazebo input workflow](../ros2-gazebo-testing/references/sdf-inputs.md)

For Gazebo-only runs that need position estimation, ask about localization if it is undecided. Offer GPS with NavSat, VIO with a suitable camera and IMU, or external vision with a separate pose feed. Agree on missing inputs and the PX4 fusion settings. For AAA replay, Athena supplies simulated Vicon through the pinned bridge and uses the AAA estimator.

### AeroAquaArena (AAA)

Inspect the prototype, onboard setup, Vicon, and selected fence in the [platform checkout](references/workflow.md#workspace). Use its `docs/platform-reference.md`, `docs/vicon-room-geofence.md`, and active `config/platforms/` entry. Check topics, frames, rates, calibration, and route clearance. Keep checks pending while required hardware or layout details are missing.

Plan Atlas as the pilot and record each application hand-off's trigger, expected mode, check, and return of control. Match the replay to the physical layout and plan. Assign physical-only checks and operator actions to the relevant stages. [Replay inputs](../ros2-aaa-testing/references/validation.md#replay) · [Physical procedure](../ros2-aaa-testing/SKILL.md#order-of-work)

## Agree on the plan

Resolve material choices, then summarize the checklist, pending prerequisites, selected variant, and stage order. Include the simulation SDFs, spawn pose, localization, PX4 settings, limits, and watch preference when in scope. For AAA, include the scenario ID, fence profile, shared launch, and any environment-specific arguments.

Hand off the plan to [ROS 2 development](../ros2-development/SKILL.md) when execution is permitted. A passing [Gazebo-only test](../ros2-gazebo-testing/SKILL.md#choose-the-run) closes simulation-only flight validation. Physical AAA requires a [matching replay pass before deployment](../ros2-aaa-testing/SKILL.md#order-of-work).
