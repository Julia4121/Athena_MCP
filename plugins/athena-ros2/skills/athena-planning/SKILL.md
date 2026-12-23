---
name: athena-planning
description: Plan an Athena ROS 2 task with the user and agree on measurable checks, Gazebo inputs, and the scope of any supervised AAA flight.
---

# Plan an Athena task

## Start planning

Begin the [workflow evaluation](references/workflow.md#record-the-evaluation) and start the `planning` phase before inspecting inputs. Keep planning read-only. Inspect relevant packages and launches, and agree whether package checks, Gazebo, or supervised AeroAquaArena (AAA) are in scope before inspecting environment settings.

Use the blocking `message_user__request_user_input` tool in Codex Plan mode for every planning card. Call it as `tools.message_user__request_user_input` in `functions.exec`. If the cell yields, use `functions.wait` on that cell until the tool returns or the request ends. Log each wait and resolve the choice from the returned answer. If the tool is unavailable or the card closes without an answer, report the open choice and keep dependent work pending.

Ask only about material decisions the user has left open and needs to make. Group related choices, explain their practical effects, and continue independent read-only checks while waiting for a decision or mode switch.

When flight validation is relevant and the user has left the scope open, include all three choices on the validation question card.

- **Package checks only**
- **Package checks + Gazebo**
- **Package checks + Gazebo + supervised AAA** (matching replay followed by physical flight with operator approval)

Put the recommended choice first. Include physical AAA only when the user explicitly chooses or requests it. Carry forward any validation scope the user has already specified.

## Agree on behavior and evidence

Record the application entry point, trigger, and expected behavior. For application-owned maneuvers, agree on prerequisites, path reference, heading, completion, and what follows.

### Confirm flight parameters

Show the proposed shipped defaults and the effective values for each flight scenario, with units where applicable. Include maneuver geometry, speeds, takeoff and entry targets, flight limits, and other parameters that affect the route, behavior, or acceptance checks. Identify scenario overrides and explain their effect on the flight. For AAA, show the values shared by the qualifying replay and the physical scenario.

Group open parameter choices in a question card that lets the user accept the proposed values or supply changes. Treat values the user already specified as confirmed. Confirm proposed changes to agreed parameters before the affected stage runs, including changes made to fit a flight envelope.

### Agree on acceptance checks

For Offboard, agree when commands stop on pilot exit and how control resumes, including progress and pose reference. Test a mid-run exit, hand-back, and re-entry as applicable. Agree on and test unexpected-loss recovery separately when it is in scope.

Use the [standard flight tolerances](references/flight-planning.md#choose-flight-tolerances) in the checklist. Include any proposed tighter tolerance and its rationale in the regular plan review.

Keep one acceptance checklist in the task notes or scenario plan. Give each check a stable ID, pass threshold, validation stage, and expected evidence. Pick the earliest safe stage that can answer each question. Reuse applicable logs, bags, or configuration. Use a ground-only Gazebo diagnostic for topics or fusion, simulation for maneuver behavior, and a supervised bench check for hardware signals. When flight data is needed, choose the smallest maneuver that can answer the question within the agreed limits. Record which checks still need the full scenario.

## Plan the selected setup

- **Any flight.** Verify that the setup provides the required measurements. Record missing inputs as prerequisites and tell the user which accuracy targets are infeasible or still unverified. Plan the ordered flight steps and how to verify touchdown and disarm. [Flight planning checks](references/flight-planning.md)
- **Gazebo.** Use supplied inputs or compatible workspace defaults. For material choices that need the user's decision, offer compatible options with the recommendation first. Record the drone and world SDFs, spawn pose, localization, PX4 settings, limits, and viewing preference. [Gazebo choices and input checks](references/gazebo-inputs.md)
- **Physical AAA.** Inspect the prototype, onboard setup, Vicon, and selected fence. Check topics, frames, rates, calibration, and route clearance. Keep checks that depend on missing hardware or layout details pending and recommend independent Gazebo diagnostics where useful. Use the active `config/platforms/` entry and `docs/platform-reference.md` and `docs/vicon-room-geofence.md` in the [platform checkout](references/workflow.md#workspace).

For AAA, name Atlas as pilot and record each application hand-off's trigger, expected mode, check, and return of control. Record the scenario ID, fence profile, shared launch, and environment-specific launch arguments. Match the replay to the physical layout and plan. Assign physical-only checks and operator actions to their stages. [Replay inputs](../ros2-aaa-testing/references/validation.md#replay) · [Physical procedure](../ros2-aaa-testing/SKILL.md#order-of-work)

## Confirm and hand off

Summarize the checklist, pending prerequisites, selected setup, and stage order. Resolve each stage's material choices before it runs. Finish the `planning` phase after agreement and hand off agreed stages to [ROS 2 development](../ros2-development/SKILL.md) when execution is permitted. Independent stages can proceed while later choices are pending.

Close [Gazebo-only validation](../ros2-gazebo-testing/SKILL.md#choose-the-run) when the agreed simulation criteria pass. Physical AAA requires a [matching replay pass before deployment](../ros2-aaa-testing/SKILL.md#order-of-work).
