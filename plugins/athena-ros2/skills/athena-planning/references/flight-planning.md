# Flight planning checks

## Verify the measurements

List what the maneuver and its checks need to measure, such as horizontal position, height, or yaw. Trace each required input from the sensor or pose publisher to the application or PX4. Verify topics and frames across bridges. Check that the planned PX4 fusion settings match the available sources and required measurements.

Require fixes for missing inputs and incompatible fusion settings before the affected flight. Recommend the simplest feasible fix that preserves the test goal and explain what it supplies and any tradeoffs. For example, a calibrated Vicon pose feed can supply horizontal position for a drone with only an IMU and barometer. If the configuration looks compatible and only live confirmation remains, name the startup, bench, or preflight check to run before takeoff.

## Assess accuracy

Check whether the sensors, localization, control mode, and operating conditions can meet the target and whether the planned measurement can verify it. Use known limits and comparable runs. Tell the user before flight which targets are infeasible or unverified.

- **Confirmed limit.** Defer the affected test when a mandatory requirement is impossible with the selected setup. Explain the limit and propose a feasible setup or agree on a revised target. For example, Atlas Position mode's 5 cm deadband on each horizontal axis rules out a requirement to actively correct every error above 2 cm.
- **Unverified target.** Record the evidence needed and measure it in the planned test once the flight can proceed safely and its prerequisites are met. For example, to assess whether a hover stays within 2 cm, record the control limit and measure horizontal error over the agreed duration.

## Write the flight steps

Record the steps in order with frames, units, and realistic time budgets. Start with ±0.15 m for height checks after native takeoff. For tighter checks, measure the settled height and flag that a tight `goto` can time out when Position leaves small height errors to PX4.

End ordinary flights with PX4-confirmed touchdown and disarm. For planned failsafes, agree on the trigger, expected response, observation window, and recovery. For AAA and its replay, plan supervised recovery through touchdown and disarm. [FlightSession behavior](../../ros2-gazebo-testing/references/flight-session.md#test-owned-flight-control)
