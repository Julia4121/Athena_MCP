# Fault-testing evidence

Use `test_kind="failsafe"` for a planned PX4 response. The fault injection and parameter examples below are for Gazebo-only runs. Set simulation fault parameters in `px4_parameters` before startup and verify the applied values in the PX4 log. For a planned fault in an AAA replay, preserve the matched estimator, battery, Return, and hover thrust settings. Exercise the agreed response and supervised recovery in the committed scenario. [AAA replay](../../ros2-aaa-testing/SKILL.md#simulate-the-scenario)

## Battery

For an externally stepped battery, pass `SIM_BAT_ENABLE=0` in `px4_parameters` so PX4 disables its native battery simulator before startup. Add `/fmu/out/battery_status` to `record_topics`. Start `sim_bringup.test_support.BatteryFeed(node, 35)` before arming, use `set_percent()` after each measured hold, and confirm each new reading with `wait_for_percent()`. After the run, check the **first recorded** `BatteryStatus.remaining` in `flight_report.json` as well as the subsequent values and warnings; a later 35% reading does not establish a 35% start.

PX4 1.16 uses one `COM_LOW_BAT_ACT` for critical and emergency battery actions. To warn at low and critical levels but land at emergency, start with `COM_LOW_BAT_ACT=0`. After PX4 reports the emergency battery warning, call `feed.set_low_battery_action(3)`; the feed sends the MAVLink INT32 parameter update and waits for PX4's acknowledgement. Value `3` selects Return at critical and Land at emergency. Verify PX4's active failsafe and Auto Land state rather than commanding Land separately.

## RC or manual-control loss

Arm and confirm a healthy manual-control stream before opening the fault observer; PX4 can report a loss flag while disarmed during startup. Time the requested gap from `ControlStream.pause()` to `resume()` using a monotonic clock. Observe and record the fresh PX4 loss flag during the gap, then resume promptly when the requested five seconds have elapsed. Do not add five seconds after the flag: PX4's RC-loss timeout is already part of the requested gap. Measure the last input before the pause and the first input after resuming. Keep neutral manual input active during recovery.

## GCS loss

For a ROS GCS stream interruption, use `ControlStream.pause()` for a monotonic timed interval. Genuine MAVLink GCS loss requires a MAVLink heartbeat sender; inspect PX4's recorded link state and the ULog telemetry when available.

Keep heartbeats paused for at least the requested outage, then wait for the recorded PX4 loss flag and Hold state before starting the response timer. PX4 can report loss after heartbeat expiry plus `COM_DL_LOSS_T`, so allow more than one second beyond a six-second pause. Observe the configured response for a full five seconds after the flag before reconnecting.

## Offboard loss

Keep the setpoint stream paused while observing PX4's configured response. Resume only when the task requests recovery or after the safe outcome is recorded; resuming setpoints can return PX4 to Offboard.

## Geofence

For a geofence Return, send outbound movement only until the recorded boundary crossing. Keep the Position-mode manual stream active with neutral inputs after PX4 takes over, until disarm; do not send another movement, Land, or mode command. Observe PX4's geofence flag, Return navigation state, route home, and landing. Keep the `FlightSession` context open through the response so its neutral stream is recorded. Latch the first observed geofence breach and its timestamp for the final assertion; PX4 can clear the current breach flag after returning inside the fence.

For a vertical 5 m Land geofence, set `GF_MAX_VER_DIST=5` and `GF_ACTION=5`.

## Recovery and landing

- When PX4 itself lands the vehicle (battery, geofence, or another native response), set `MPC_LAND_SPEED=0.3` and `MPC_LAND_CRWL=0.1`. Check first contact speed in every recorded flight; a later bounded landing does not undo an earlier hard contact in the same capture.
- When a recoverable fault is followed by a requested return leg, check the aircraft's measured position after PX4 clears failsafe. Its safe action may have moved it away from the pre-fault waypoint. In Position mode, return to that waypoint and record its arrival before flying the requested return leg; then measure the return hover and landing. Keep movement input neutral until failsafe clears.
- To land on a recoverable branch, return above spawn at flight altitude and call `FlightSession.land()` for the descent; a Position-mode `goto` to 0 m can stall near the floor.
- `FlightSession.goto()` uses a three-dimensional `tolerance_m` radius; check the task's horizontal and vertical waypoint limits separately against recorded positions.

## Recording the fault

Record the observed fault and navigation state with `write_step_completed(step, failsafe_flags, flag_name, vehicle_status)`. The helper writes `scenario_events.jsonl` in the run directory with a wall timestamp, the actual boolean flag, and integer `nav_state`. Write one event when a fresh PX4 fault flag first becomes true, with the current nav state. If the configured action starts later, write a second event when that nav state appears. Inspect the returned `flight_report` path, summary, and any generation error before claiming success. Report the measured fault timing and resulting PX4 state.
