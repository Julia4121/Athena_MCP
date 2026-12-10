# Plan: one FlightSession for Gazebo tests and AAA

Status: implemented and merged into `main`, not yet flown at AAA. All decisions are agreed and listed in [Decisions](#decisions); [Implementation notes](#implementation-notes) records where the code differs from the original text and what is still to verify.

## Context

Athena has two PX4 flight sessions that do the same job, acting as the pilot over ROS 2, in different ways:

| | [`sim_bringup.flight`](../scaffold/sim_bringup/sim_bringup/flight.py) | [`atlas_bringup.flight`](../scaffold/atlas_bringup/atlas_bringup/flight.py) |
|---|---|---|
| Used by | Gazebo tests written for features | AAA scenario child on the Pi, and the AAA replay in Gazebo ([`simulate_scenario`](../scaffold/atlas_bringup/atlas_bringup/simulate_scenario.py)) |
| Strength | Covered extensively by Gazebo tests | Safety envelope informed by supervised AAA flights |
| Arming | Arms itself, in any mode | The safety pilot arms; Atlas flies after `start()` |
| Limits | None beyond ±0.5 stick | 1 m/s, 1.8 m above Home, saved fence polygon, abort flag, joystick-selection check |
| App Offboard | App publishes straight to `/fmu/in/*` | App remapped to `/atlas/feature/*`; Atlas checks and forwards setpoints, drops every command |

They share most of their vocabulary (`Pose`, `takeoff`, `goto`, `follow_path`, `turn_to`, `set_mode`, `land`), and some code is copied word for word: message builders, the mode table, and the Altitude/Stabilized control law. In several places they solve the same PX4 problem two different ways, such as the 0.1 vertical stick deadzone, retrying commands, and confirming modes. A fix in one session does not reach the other, and a Gazebo pass does not show that the same behavior holds at AAA.

## Goals

- One implementation of every flight behavior, used in Gazebo tests, the AAA replay and AAA itself.
- AAA safety is never weakened. Where the two sessions disagree on something that affects safety, Atlas's behavior wins.
- Simulation-only tests are not restricted by the AAA geofence or limits.
- A Gazebo pass means the same thing at AAA whenever the AAA policy was used.
- Features can use PX4 the way they would without Atlas (modes, takeoff, landing, precision landing, payload), with Atlas refusing only what would be harmful. Whole-room missions of any length within the step budget are possible.

## Non-goals

- Low-level control by features (attitude, body rate, thrust, torque, actuator setpoints). Refused for now (D14).
- Changing PX4 parameters other than those listed under [Battery](#battery) and [Return to launch](#mode-and-navigation-commands). Those are set by the platform's AAA launcher.

## Decisions

| # | Topic | Decision |
|---|---|---|
| D1 | How implementations are chosen | One per problem. For safety-relevant behavior, Atlas's version wins. For control quality, the existing Gazebo test suite decides. |
| D2 | Safety rules | A policy object, not two classes: `AAA` and `Open` (see [Safety policy](#safety-policy)). |
| D3 | How it runs | Background executor + 20 Hz steady-clock timer (Atlas). |
| D4 | Takeoff | Both methods: native `NAV_TAKEOFF` and stick ramp + `goto`, allowed under both policies. |
| D5 | `follow_path` | Continuous tracking (sim), also at AAA. |
| D6 | Feature guard | Features keep publishing to PX4 through Atlas's remap. Atlas **forwards everything unless it judges the result harmful**, using a rule per topic and per command. Unknown command IDs are refused and fail loudly until they have a rule. See [Feature guard](#feature-guard). |
| D7 | Feature phases | A scenario says who flies each step: Atlas or the feature. In a feature phase, the feature may switch modes, take off, land and reposition itself. While Atlas flies, the feature's flight-state commands are refused, because they would fight Atlas. |
| D8 | Battery | No takeoff below 35 %, Land at 15 % in flight. **PX4 enforces both** through its parameters; Atlas has no battery checks of its own (see [Battery](#battery)). |
| D9 | Names | `atlas_bringup.flight` stays the public module. New modules: `flight_px4`, `flight_policy`, `feature_guard` (see [Where the code lives](#where-the-code-lives)). |
| D10 | Atlas and PX4 | Atlas does not repeat checks PX4 already does. See [What PX4 enforces and what Atlas checks](#what-px4-enforces-and-what-atlas-checks). |
| D11 | Speed and feature stream loss | Atlas keeps its speed limits and its 0.5 s stream-loss takeover; neither moves to PX4. |
| D12 | Fence | PX4's fence is used exactly as saved. Atlas plans targets and regions with one 0.3 m tolerance from it, replacing today's 0.5 m margin plus 0.3 m tracking margin. Horizontal only: the ceiling stays 1.8 m, 0.2 m below the 2 m vertical fence (see [Fence planning tolerance](#fence-planning-tolerance)). |
| D13 | Floor | The floor is not a fence. Features may fly down to the ground and land; Atlas limits touchdown speed instead of a minimum height. |
| D14 | Low-level control | Refused for now, in both policies. |
| D15 | Re-arming | Every arm after the first needs fresh operator confirmation at AAA, like the first one. |

## Design

### Safety policy

The session takes a policy at construction. The policy is the only place where AAA and simulation-only tests differ.

| Rule | `AAA` | `Open` |
|---|---|---|
| Used for | AAA flights **and** the AAA replay in Gazebo | Simulation-only Gazebo tests |
| Horizontal limit | Targets, regions and feature setpoints at least 0.3 m inside the saved fence polygon | None, unless the test passes one |
| Height ceiling | 1.8 m above Home, minus launch height above Home | None |
| Speed limit | 1 m/s commanded | None beyond the ±0.5 stick limit |
| Tolerance limits | ≤ 0.5 m | None |
| Session may arm | In the replay (`simulation=True`); on hardware only a re-arm after the first flight, with operator confirmation | Yes, in any mode |
| Re-arm confirmation | Operator, every time (the replay confirms automatically) | Not needed |
| Abort flag, motion-ready flag | Yes | No |
| Joystick-selection check | Yes | Yes |
| Feature guard | Yes | Yes, with the geometric and speed limits of the policy |
| Estimator inputs from features | Refused (the Vicon bridge owns them) | Forwarded |
| Failsafe tools (`stop_offboard_stream`) | No | Yes |

**Fail closed.** `AAA` is the default. `Open` can only be built when [`isolated_simulation_directory()`](../scaffold/atlas_bringup/atlas_bringup/config.py) confirms the code is running in Athena's isolated simulation; otherwise construction raises. A misconfigured deployment ends up with more restrictions, never fewer.

### How it runs (D3)

The session owns a background executor for the node it is given, and a 20 Hz steady-clock timer that always sends the joystick stream (and Atlas's own Offboard stream when Atlas is flying in Offboard). Flight actions block and poll. A slow test or scenario callback therefore cannot starve the pilot stream. Today's sim session warns that a pause over about 0.5 s can trigger PX4's manual-control-loss failsafe; under this design that can't happen.

Effect on Gazebo tests: tests stop calling `rclpy.spin_once`. Their own subscriptions on the same node get callbacks from the session's executor. A new `session.wait_for(predicate, timeout_seconds)` replaces the hand-written spin loops.

### Which version is kept, per behavior

| Behavior | Kept | Notes |
|---|---|---|
| Mode confirmation | Atlas (`VehicleControlMode` flags) | Keep sim's `_mode_loss_cause` messages. |
| Command send/retry | Atlas (re-send every 0.75 s) | Keep the fallback that watches PX4 state when an ack is lost. |
| PX4 topic names | Atlas (`px4_topic_for_message`, from the installed message version) | Fixed and Pi-safe. Replaces sim's runtime topic discovery. |
| Diagnostics | Sim (`_state()` in every error) | |
| Arming | Sim's arm-in-mode, including the minimum-throttle arm for Stabilized | Restricted by the policy. |
| Takeoff | Native (Atlas) and stick ramp + `goto` (sim) | `takeoff(up_m, method="native" \| "stick")`. Native keeps the Home/Vicon cross-check. |
| `goto` and height control | **Atlas first**, then decided by the sim suite | If Atlas's controller fails the Gazebo suite (e.g. 3 m climbs at 0.7 m/s), bring over sim's expo inversion and recheck it with the AAA replays. |
| `follow_path` | Sim's continuous tracking, driving Atlas's moving target | Every path point is checked against the policy before moving. |
| Hold | One `hold(duration, tolerance=None)` that counts PX4 time | `tolerance=None` only reports drift. With a tolerance, the drone must stay inside it continuously (Atlas). |
| Stabilized | Atlas (calibrated hover thrust, guarded entry, Land if entry fails) | In Gazebo, read `MPC_THR_HOVER` for the calibration. |
| Landing | Atlas's Land retry loop, preceded by sim's descent to 1 m | |
| Stick pulses, `set_offboard_target` | Atlas | Available under both policies. |

### Feature guard

During a test, **every** `/fmu/in/*` topic the feature publishes is remapped to `/atlas/feature/*`. Atlas is the only node publishing to PX4's inputs, apart from the Vicon bridge's odometry. Atlas looks at each message and forwards it unless the result would be harmful. Athena applies the remaps from outside the feature, in Gazebo and on the Pi, so app authors write ordinary PX4 code that runs without Athena after testing (see [Implementation notes](#implementation-notes)).

Three general rules decide every message:

1. **Judge the consequence, not the type.** A takeoff to 1.2 m is forwarded, a takeoff to 5 m is not. A normal disarm is forwarded, because PX4 refuses it in the air (D10). A forced disarm never is.
2. **Respect who is flying (D7).** While Atlas flies, flight-state commands from the feature are refused, because they would fight Atlas's own control. Payload and sensor traffic is forwarded at any time.
3. **Unknown means refused.** A command ID or topic without a rule is refused, and the step fails with the ID, the publishing node and "no guard rule". This is the only default refusal. Every command PX4 handles gets a rule in phase 6, so in practice it only catches new or unusual commands.

   "Unknown" covers four cases. `VehicleCommand.command` is a `uint32`, and PX4 names about 115 IDs in `VehicleCommand.msg` (the firedrone fork and upstream match):
   - IDs outside those: other MAVLink commands, vendor IDs, typos. PX4's commander answers "unsupported" for IDs it doesn't handle, but other modules handle commands too.
   - IDs added by a later PX4 or `px4_msgs` update. A unit test requires a rule for every ID in the installed message, so a new ID fails the build, not a flight.
   - A known ID with parameters no rule covers, such as `DO_SET_MODE` with an unclassified custom mode, or an arm command with an unrecognized magic value.
   - Unexpected addressing. PX4 forwards a `VehicleCommand` over MAVLink when it isn't addressed to the autopilot and `from_external` is false (`COMMAND_LONG.hpp`), so a feature could command other MAVLink devices through PX4. The guard therefore addresses every forwarded command to the autopilot with `from_external = true`. Commands for a MAVLink camera or gimbal component need their own explicit rule.

#### What counts as harmful

Atlas doesn't work out harm at runtime. Each command and topic has a fixed rule, written and reviewed in phase 6. A rule judges harm against six properties:

1. **Inside the room:** at least 0.3 m inside the fence, below the 1.8 m ceiling.
2. **Within the speed limits.**
3. **Controllable:** no disarm in the air, no flight termination, reboot or motor test, no bypassing PX4's position controller, no mode that flies on the pilot sticks Atlas is holding neutral.
4. **Atlas and the safety pilot can always take back control:** no deferred failsafes, nothing Atlas can't inspect (missions), no moving Home, no fighting whoever is flying.
5. **A human authorizes every arm.**
6. **Gentle touchdowns.**

A rule is a function in `feature_guard.py`. It gets the message and the current state, and returns *forward*, *refuse with a reason*, or *wait for the operator*. It may combine fixed answers (termination: refuse; land: forward), parameter checks (takeoff altitude, speed, forced-disarm value), current state (feature phase, landed/armed, Offboard stream primed), PX4 configuration read before flight (return-to-launch altitudes, actuator output assignment) and operator confirmation (re-arm). Global positions, as in `DO_REPOSITION`, are converted to launch-relative metres with the fence's own conversion, and empty (NaN) parameters are filled in from the current state, as PX4 does.

Rules decide *before* a message reaches PX4. The measured checks (region, speed, touchdown speed, braking projection) catch what slips through *afterwards*, and PX4's failsafes are the backstop. Adding or changing a rule is a safety change: it needs its own test, and because `feature_guard.py` is in `maneuver_digest`, it invalidates existing scenario passes.

Every refusal fails the step loudly: Atlas takes over (holds in Offboard on its own stream, or keeps flying its own step), and the error names the message, the node and the rule. The silent `dropped_vehicle_commands` counter is replaced.

#### Setpoints

Applies to `OffboardControlMode`, `TrajectorySetpoint` and `GotoSetpoint`.

- **Forwarded only while PX4 is in Offboard and a feature phase is running.** `/fmu/in/trajectory_setpoint` feeds the same internal PX4 topic that PX4's own Position and Altitude modes publish to, and the position controller reads it in every mode (checked in the PX4 source: `FlightModeManager.cpp`, `MulticopterPositionControl.cpp`). Outside Offboard, a feature's setpoints would mix into PX4's own control.
- **Position or velocity control only** (D14). `OffboardControlMode` with attitude, body rate, thrust/torque or direct actuator is refused, and so are the attitude, rate, thrust, torque and actuator setpoint topics.
- **Region:** setpoints at least 0.3 m inside the saved fence polygon, or inside a smaller polygon the scenario sets. Under the ceiling.
- **Floor (D13):** no minimum height. Setpoints may go down to 0 m. Within 0.5 m of the ground, commanded descent must not exceed 0.3 m/s, and measured descent 0.5 m/s, so touchdowns stay gentle. Values are proposals, to be confirmed in Gazebo.
- **Speed (D11):** commanded ≤ 1 m/s horizontal, ≤ 0.5 m/s vertical; measured ≤ 1.5 m/s and ≤ 0.8 m/s.
- **Braking projection:** Atlas takes over if the drone's position 0.5 s ahead would cross the saved fence or the ceiling. The old check against dropping below 0.15 m is replaced by the touchdown-speed check.
- **Stream loss (D11):** Atlas takes over 0.5 s after the stream stops, unless the feature has landed.

#### Mode and navigation commands

Forwarded only during a feature phase (rule 2).

| Command | Rule |
|---|---|
| `DO_SET_MODE` → Position, Hold, Land, Precision Land | Forwarded. |
| `DO_SET_MODE` → Offboard | Forwarded once the feature's Offboard stream is primed (≥ 1.5 s, as today). Atlas can also switch to Offboard for the feature, as today, for apps that wait for the pilot. |
| `DO_SET_MODE` → Altitude, Stabilized, Acro, Manual | Refused. These modes fly on the pilot's sticks, which are Atlas's neutral sticks during a feature phase. The drone would drift. |
| `DO_SET_MODE` → Return, `NAV_RETURN_TO_LAUNCH` | Forwarded only if PX4's return-to-launch settings keep it under the ceiling. The AAA launcher sets `RTL_RETURN_ALT` and `RTL_DESCEND_ALT` below 1.8 m above Home, and Atlas reads them back before flight (D10: PX4 enforces the altitude, Atlas checks the configuration). Otherwise refused. |
| `DO_SET_MODE` → Mission, `MISSION_START` | Refused. Missions are uploaded over MAVLink, not ROS, so Atlas cannot check their waypoints. |
| `NAV_TAKEOFF` | Forwarded if the drone is landed and armed and the target altitude is under the ceiling. |
| `NAV_LAND`, `NAV_PRECLAND` | **Always forwarded, in any step.** Landing always moves toward safety. If Atlas was flying its own step, that step ends. |
| `DO_REPOSITION`, `DO_ORBIT` | Forwarded if the target, or the whole orbit circle, is at least 0.3 m inside the fence and under the ceiling, and the requested speed is within the limit. |
| `DO_CHANGE_SPEED` | Forwarded up to the speed limit. |
| External modes (PX4 ROS 2 Interface Library): `register_ext_component_request`, `vehicle_command_mode_executor`, `arming_check_reply`, `mode_completed` | Forwarded. Their setpoints pass through the setpoint rules. `config_overrides_request` is forwarded unless it defers failsafes. |

#### Arming and disarming

| Command | Rule |
|---|---|
| First arm | The safety pilot, as today. |
| Re-arm (`ARM_DISARM`, param1 = 1) during a feature phase | **Fresh operator confirmation at AAA (D15)**, through the same confirmation flow as the first arm; the replay confirms automatically. Atlas holds the command until confirmation and forwards it only then; PX4's own pre-arm checks still apply (battery 35 %, D8). Under `Open`, forwarded. |
| Normal disarm | Forwarded. PX4 refuses it in the air. |
| Forced disarm (param2 = 21196) | Refused. |

Touch-and-go without disarming needs no re-arm: the feature lands with setpoints and takes off again before PX4's auto-disarm (`COM_DISARM_LAND`) disarms it.

#### Payload, sensors and estimator inputs

| Traffic | Rule |
|---|---|
| `DO_SET_ACTUATOR` | Forwarded at any time: PX4 drives only outputs assigned to "Actuator Set" with it, never motors, so no output read-back is needed. (The `actuator_servos` topic counts as low-level control and is refused, D14.) |
| Camera and gimbal commands | Forwarded at any time. |
| `distance_sensor`, `obstacle_distance`, `sensor_optical_flow` | Forwarded. PX4 uses them only if its parameters enable them. |
| `vehicle_visual_odometry`, `vehicle_mocap_odometry`, `aux_global_position` | Refused under `AAA`, where the Vicon bridge feeds the estimator. Forwarded under `Open`. |

#### Always refused

Forced disarm, flight termination and parachute, reboot or shutdown, motor and actuator tests, calibrations, `DO_SET_HOME` (Atlas's height limits depend on Home), deferring PX4 failsafes, missions, and any command or topic without a rule.

#### Timing

The guard adds one DDS hop on the same machine plus the rule check. Measured with Atlas's existing check functions (laptop, Python 3.12): mode check 0.2 µs, setpoint check 1 µs, 12-corner fence clearance 4 µs, measured-position check 4 µs. Even 10× slower on the Pi, that is under 0.1 ms per message. Setpoints arrive every 20–50 ms, the stream timeouts are 0.5 s (Atlas) and 1 s (PX4), and features only send references to PX4's position controller, so this doesn't affect flight. Low-level control, where latency would matter, is excluded (D14). Atlas re-stamps forwarded messages with PX4 time, so a short delay never makes them look stale.

Requirements, so it stays that way:

- **Rules never wait.** Everything a rule needs is read in advance: PX4 parameters before flight, telemetry from cache. A re-arm waiting for the operator is set aside without blocking anything else.
- **The guard runs on its own thread or callback group**, not on the executor that sends the 20 Hz joystick stream.
- **Commands use best-effort QoS with depth 20**, so they match every publisher and a burst doesn't drop one. Setpoints stay best-effort, newest wins.
- **Measured on the Pi** in phase 6: forwarding latency under full load (every topic streaming, telemetry, joystick). Proposed acceptance: p99 below 5 ms, maximum below 20 ms, and no change to the joystick stream rate.

#### Acks

Atlas and the feature now send some of the same command IDs (`DO_SET_MODE`, `NAV_LAND`). Forwarded commands keep a distinct `source_component`, and Atlas matches acks by their target component, so neither side mistakes the other's ack for its own. PX4 delivers the acks to the feature directly on `/fmu/out/vehicle_command_ack`.

### Feature phases

A scenario step is either an Atlas step (`takeoff`, `goto`, `hold`, …) or a `feature_phase`. `feature_phase` replaces today's `feature_flight`.

- **Region:** a polygon plus an optional height band. By default the whole room: everything at least 0.3 m inside the saved fence, from the floor to the ceiling. The cylinder type is removed; a circle can still be passed as a polygon. Under `Open` without a fence, the region is whatever the test passes, or none.
- **Duration:** `FEATURE_MAX_DURATION_SECONDS` (90 s) is removed. The step's `time_budget_seconds` and the scenario deadline are the only upper limits; the runner's watchdog enforces both.
- **Starting:** the feature switches to Offboard itself, or Atlas does it once the stream is primed, for apps that wait for the pilot.
- **Ending successfully:**
  - `done` on `/atlas/feature/request`: Atlas takes back control in `return_mode`.
  - `land_request`: Atlas takes back control, holds and lands.
  - The feature lands and PX4 disarms: the phase ends landed. The next step must start with a confirmed re-arm, or be the end of the scenario.
  - The optional `duration_seconds` passes, for apps that don't use the request topic.
- **Ending with a failure:** a refused message, the region, speed or touchdown limit, a stream loss, PX4 failsafe, or the step budget. Atlas takes over and the runner lands.
- **Result:** `ended_by` (`done`, `land_request`, `landed`, `duration` or `until`), plus timing, limit values, and counts of forwarded and refused messages.
- **Scenario rules at AAA:** today AAA requires exactly one takeoff first and one landing last ([`maneuver_diagnostics`](../scaffold/atlas_bringup/atlas_bringup/portable_maneuvers.py)). New rule: the scenario starts on the ground and ends landed and disarmed. Takeoffs and landings in between may be Atlas's or the feature's. A portable `feature_phase` that ends on the ground says so with `"ends_landed": true`, so the scenario check knows the drone is landed afterwards. Every re-arm needs operator confirmation (D15).

Scenarios this makes possible: the feature taking off by itself; precision landing on a marker or platform; touch-and-go, perching, and landing and taking off again; using PX4's Position, Hold, Orbit, Reposition and (with safe settings) Return; changing speed in flight; payloads on flight-controller outputs; PX4 external modes. Still refused: low-level control (D14), missions, and everything listed under [Always refused](#always-refused).

### What PX4 enforces and what Atlas checks

Rule (D10): if PX4 can enforce a limit itself, PX4 enforces it. Atlas then has three jobs:

1. **Configure PX4.** The AAA launcher sets the parameters, and the AAA replay applies the same values in Gazebo, the way it already copies the AAA estimator settings ([`aaa_vision.py`](../simulation/aaa_vision.py)). Atlas reads the safety-relevant ones back before flight.
2. **Check only what PX4 cannot know.** PX4 has no idea about features, the approved region, which joystick source is Atlas's, or the Vicon floor height.
3. **Never fight PX4.** When PX4 takes over (battery, geofence, Offboard loss), Atlas stops forwarding the feature's setpoints, centres the sticks, sends no competing command, and reports PX4's reason as the cause of the failure.

| Check | Who | Why |
|---|---|---|
| Battery minimum for arming | **PX4** (`COM_ARM_BAT_MIN`) | Replaces Atlas's `BATTERY_MIN_PERCENT` |
| Battery action in flight | **PX4** (`BAT_CRIT_THR`, `COM_LOW_BAT_ACT`) | |
| Pre-arm health | PX4 | Atlas already only reads `pre_flight_checks_pass` |
| Normal disarm in the air | PX4 | It refuses; Atlas forwards normal disarms |
| Return-to-launch altitude | **PX4** (`RTL_RETURN_ALT`, `RTL_DESCEND_ALT`) | Atlas reads them back, then forwards Return |
| Mode, armed state, failsafe | PX4 | Atlas only reads them, to know when to stop |
| Feature messages (guard rules), region, request topic | Atlas | PX4 doesn't know about features |
| Joystick source check | Atlas | PX4 doesn't check which `MAVLINK_0` sender it is listening to |
| Home vs. Vicon floor height before takeoff | Atlas | PX4 doesn't have the Vicon floor height |
| Fence and ceiling: rejecting targets before moving | Atlas | Not a repeat: PX4's geofence responds *after* a breach, while Atlas refuses a target before flying toward it. PX4's geofence stays the backstop, unchanged. |
| Speed limits | Atlas (D11) | Kept by decision |
| Touchdown speed | Atlas (D13) | PX4 doesn't limit descent near the ground in Offboard |
| Feature stream loss (0.5 s) | Atlas (D11) | Kept by decision; PX4's Offboard-loss failsafe stays the backstop |

### Fence planning tolerance

PX4's geofence is never shrunk: PX4 gets the saved AAA polygon exactly as it is. The tolerance exists only for planning, so normal tracking error doesn't trigger PX4's geofence failsafe for no reason.

- **One tolerance: 0.3 m, horizontal only.** Every planned target (`goto`, path points, stick-pulse limits, reposition and orbit targets) and every feature setpoint must be at least 0.3 m inside the saved polygon. The measured drone may come closer through tracking error; that is what the 0.3 m is for.
- **Replaces two margins that add up today:** `FENCE_MARGIN_M` (0.5 m, [`fence.py`](../scaffold/atlas_bringup/atlas_bringup/fence.py)) and `FEATURE_TRACKING_MARGIN_M` (0.3 m, stacked on top for feature regions). A feature region currently has to stay 0.8 m inside the fence; afterwards it's 0.3 m.
- **Ceiling unchanged:** `MAX_UP_M` stays 1.8 m, 0.2 m below the 2 m vertical fence, minus the launch height above Home.
- **Floor:** not a fence (D13); see [Setpoints](#setpoints).
- **The launch-placement tolerance stays.** AAA preparation checks the plan against the fence around the planned Home. It adds `ORIGIN_HORIZONTAL_TOLERANCE_M` (0.15 m) and the heading drift of forward/right waypoints ([`aaa_workflow.py`](../aaa_workflow.py)), because the drone may be placed slightly off Home. That accounts for placement, not tracking, so it stays on top of the 0.3 m during preparation only. In flight, Atlas measures from the actual launch point, so only the 0.3 m applies.
- **Documentation:** the [flight workflow](flight-workflow.md) and the [AAA testing skill](../skills/ros2-aaa-testing/SKILL.md) say "0.5 m inside the saved polygon" and need updating.

### Battery

PX4 enforces both battery rules. These parameters were checked in PX4's source (the `PX4-Autopilot-firedrone-ai` checkout, `batteryCheck.cpp` and `commander_params.c`):

| Parameter | Value | Effect | PX4 default |
|---|---|---|---|
| `COM_ARM_BAT_MIN` | 0.35 | PX4 refuses to arm below 35 %, also for re-arms | −1 (uses `BAT_CRIT_THR`) |
| `BAT_LOW_THR` | 0.25 | Warning only. Must be above `BAT_CRIT_THR`; 0.25 is a suggestion. | 0.15 |
| `BAT_CRIT_THR` | 0.15 | Critical level: triggers the battery action | 0.07 |
| `BAT_EMERGEN_THR` | 0.05 | Must be below `BAT_CRIT_THR` | 0.05 |
| `COM_LOW_BAT_ACT` | 2 (Land) | Land at the critical level. Never 3 (Return at critical) unless the return-to-launch altitudes are safe. | 0 (warning only) |
| `COM_FLTT_LOW_ACT` | 0 or 1 | Remaining-flight-time failsafe. **Its default is 3 (Return)**, so it must be changed at AAA too. | 3 |

Changes this causes:
- The values go in the platform's AAA launcher parameters (`aaa_launching/prepare_px4_vicon_room.py`, `PREFLIGHT_PARAMS`), and the AAA replay copies them into Gazebo.
- Atlas's `BATTERY_MIN_PERCENT` no longer decides anything. The preflight check, the runner's pre-arm check and the battery-change request in [`aaa_workflow.py`](../aaa_workflow.py) start from PX4 refusing to arm because of the battery. The battery percentage is still shown to the operator.
- No battery checks in `FlightSession`. When PX4 lands because of the battery, the step fails with the reason "PX4 battery failsafe", and the runner waits for touchdown and disarm as usual.
- Under the `Open` policy, Gazebo tests keep PX4's own defaults unless a test sets the parameters itself, as the [fault-testing guidance](../skills/ros2-gazebo-testing/references/fault-testing.md) already does.

### Where the code lives

Everything goes in `atlas_bringup`, the package deployed to the Pi; AAA code must never import a sim package.

| Module | Contents |
|---|---|
| `atlas_bringup/flight.py` | `FlightSession` (the merged session); re-exports `Pose` |
| `atlas_bringup/flight_px4.py` | PX4 building blocks with no session state: `Pose`, frame conversions, message builders, the mode table, sending commands and checking acks, the control laws |
| `atlas_bringup/flight_policy.py` | `FlightPolicy`, with `FlightPolicy.AAA` and `FlightPolicy.OPEN`, and the fail-closed check |
| `atlas_bringup/feature_guard.py` | The remaps, the per-topic and per-command guard rules, `FeatureRegion`, the request topic |

- `flight.py` keeps its name and public class. Existing AAA scenarios and the AAA skill already use `from atlas_bringup.flight import Pose`, so they don't change.
- The `flight_` prefix keeps the session's modules together. `feature_guard` names what it is: the only path from a feature to PX4, and a guard rather than a closed gate.
- `sim_bringup` gets `<exec_depend>atlas_bringup</exec_depend>`. `sim_bringup.flight` re-exports `FlightSession` and `Pose` during migration and is removed in phase 9.
- **The scenario digest must cover the new modules.** [`maneuver_digest`](../scaffold/atlas_bringup/atlas_bringup/portable_maneuvers.py) hashes `portable_maneuvers.py`, `flight.py` and `fence.py`. Add `flight_px4.py`, `flight_policy.py` and `feature_guard.py`. Otherwise a change to shared code would not invalidate existing scenario passes.

## Migration

Each phase is one reviewable change with its own checks. Any phase that touches the hashed flight code invalidates existing AAA scenario passes, so the AAA example scenarios are replayed at the end of that phase.

| Phase | Change | Checks before merging |
|---|---|---|
| 0 | Review this plan | Team review done |
| 1 | Move shared code into one module; both sessions import it. No behavior change. Extend `maneuver_digest`. | `tests/`, `atlas_bringup/test/` |
| 2 | Add the safety policy object to Atlas's session, with the fail-closed check for `Open`. Change the fence planning tolerance to 0.3 m and update the docs that state 0.5 m. | Unit tests for policy selection, limits and fence tolerance; AAA example replays; **supervised AAA flight** close to the fence |
| 3 | Bring sim-only abilities into the merged session under `Open`: arm in mode, stick takeoff, `stop_offboard_stream`, `wait_for`, `_state()` diagnostics. `sim_bringup.flight` becomes the re-export. | Gazebo suite on the merged session |
| 4 | Move Gazebo tests and the [gazebo-testing skill](../skills/ros2-gazebo-testing/SKILL.md) to the new way of running (no `spin_once`). Decide `goto` with the sim suite. | Gazebo suite; AAA example replays |
| 5 | Continuous `follow_path` and the PX4-time `hold`. | Gazebo suite; AAA replays; **supervised AAA flight** |
| 6 | Feature guard: remap every `/fmu/in/*` topic, the "only Atlas and the Vicon bridge publish to PX4" rule for all of `/fmu/in/*`, setpoint rules with the floor and touchdown speed, the classified command rules, loud refusals, ack separation. | Unit test for every rule and every refusal path, and one that every command ID PX4 handles has a rule; forwarding latency on the Pi under full load (see [Timing](#timing)); Gazebo feature tests; AAA replays; **supervised AAA flight** |
| 7 | Feature phases: `feature_phase` with region, request topic and `ended_by`; feature-initiated takeoff, landing and mode changes; re-arm with operator confirmation in the runner; the new AAA scenario rule (start on the ground, end landed). Update the [AAA testing skill](../skills/ros2-aaa-testing/SKILL.md). | Gazebo: precision landing, touch-and-go, re-arm, Return with safe settings; AAA replays; **supervised AAA flight per new scenario type** the first time it is flown |
| 8 | Battery and return-to-launch through PX4 parameters: set them in the AAA launcher and the replay, read them back before flight, drive the battery-change prompt from PX4's arming refusal. Can land before the merge. | Gazebo: arming refused below 35 %, Land at 15 % with a draining simulated battery; bench check that PX4 refuses to arm below 35 %; **supervised AAA flight** |
| 9 | Remove the `sim_bringup.flight` re-export and the duplicated code | Full suite |

## Implementation notes

Where the implementation differs from or adds to the text above:

- **Athena applies the remaps; features stay standalone.** Feature launch files contain no remaps. Athena starts every feature through `sim_bringup/launch/feature_application.launch.py`, which imports only ROS 2's launch packages and remaps the `/fmu/in/*` topics named in its `feature_topics` argument (`feature_guard.feature_topics_argument()`). Simulation-only runs pass the control, command and external-mode topics, plus the refused pilot-input topics (`SIMULATION_FEATURE_TOPICS`). Sensor and estimator inputs go straight to PX4: `Open` forwards them anyway, and remapping them would make simulated sensors depend on an open `FlightSession`. The AAA replay and the Pi pass every `/fmu/in/*` topic. On the Pi, `_start_pi_launch` writes the wrapper into `~/drone-platform/test-runs/<run_id>/` and launches it by path, so neither `sim_bringup` nor `atlas_bringup` is installed there. Consequence for Gazebo tests: the app reaches PX4 only while the test holds a session open, and flies only inside `feature_phase()`.
- **Deployment refuses test-only dependencies.** Deployment preflight scans the feature package's committed files at the deployed commit, skipping `test/`, `tests/` and Markdown or reStructuredText docs. It refuses `sim_bringup` or `atlas_bringup` in any file and as a non-test dependency in `package.xml`, and any `/atlas/feature` name except `/atlas/feature/request`.
- **`/atlas/feature/request` is optional and test-only.** A feature may end its phase with `done` or `land_request` there. Without Atlas nobody listens, so the feature behaves the same; it can also end the phase by landing, or the scenario can use `duration_seconds` or `until`.
- **Feature phases on the ground under `Open`.** A Gazebo app that arms and takes off by itself starts its phase disarmed on the ground. At AAA the phase starts armed, after the pilot's arm.
- **Atlas's re-arm on hardware.** `arm()` on hardware is allowed only after `start()` and with operator confirmation; it emits the same `rearm_confirmed` event as a feature's re-arm. Whether PX4 also needs the pilot's SH arm switch for that re-arm is not verified.
- **The guard runs for the whole session**, not only during phases, so external-mode registration and arming-check replies work. Outside a phase, setpoints are dropped and flight-state commands refused; NAV_LAND and NAV_PRECLAND are forwarded and fail Atlas's current step.
- **Atlas's commands use source component 191** and Atlas accepts only acks addressed to it; PX4 addresses each ack to the command's source component, so the feature's acks stay apart.
- **Battery change.** `PX4_ARM_BATTERY_MIN_PERCENT` (35, PX4's `COM_ARM_BAT_MIN`) only explains PX4's refusal: the runner raises the battery-change request when PX4 reports failed pre-arm checks and the battery is below it.
- **Runner re-arm check.** After a confirmed touchdown, a PX4 re-arm without a `rearm_confirmed` event in `steps.jsonl` fails the run; a confirmed one starts a new flight for the watchdog.
- **The sim session is removed** (phase 9); its white-box tests are replaced by `atlas_bringup/test/test_flight_session.py`, which flies the merged session against a fake PX4, and `test_feature_guard.py`.

Still to verify (see [Migration](#migration)): a supervised AAA flight through the Pi wrapper launch and the new deployment check; the Gazebo suite on the merged session, which also decides the `goto` controller (Atlas's is used now); AAA example replays; Pi forwarding latency under load; supervised AAA flights. The AAA launcher now sets `RTL_RETURN_ALT` to 1.5 m and `RTL_DESCEND_ALT` to 1.0 m (previously 2.5 m, above the ceiling), so a feature's Return is forwarded; fly Return once supervised before relying on it.

## Risks

| Risk | Mitigation |
|---|---|
| The `Open` policy is used on hardware | Fail closed: `Open` can only be built inside Athena's isolated simulation. |
| A guard rule judges a harmful message harmless | One rule per command with its own tests; unknown commands refused; Gazebo tests and a supervised AAA flight per new scenario type. |
| A feature publishes to PX4 without going through the guard | The publisher rule covers all of `/fmu/in/*` (phase 6), checked before arming and before every step. |
| A servo or actuator command reaches a motor output | PX4 applies `DO_SET_ACTUATOR` only to outputs assigned to "Actuator Set"; the `actuator_servos` topic is refused. |
| Return to launch climbs into the ceiling | Forwarded only when the read-back return altitudes are under the ceiling. |
| A feature lands hard | Touchdown-speed limit (D13); PX4's landing speeds stay the backstop. |
| Re-arming without a human decision | Operator confirmation for every re-arm at AAA (D15); PX4's pre-arm checks still apply. |
| Phase 4 breaks many Gazebo tests at once | The re-export stays during migration; tests move one at a time. |
| Continuous `follow_path` behaves differently on hardware | Supervised AAA flight before it becomes the default (phase 5). |
| Long flights run the battery down | PX4 lands at 15 % (phase 8); the AAA launcher sets the parameters, so they don't depend on the drone's stored configuration. |
| Shared-code changes don't invalidate scenario passes | `maneuver_digest` includes every flight module (phase 1). |
