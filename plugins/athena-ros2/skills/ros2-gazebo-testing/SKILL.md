---
name: ros2-gazebo-testing
description: Design and run Gazebo/PX4 integration tests for ROS 2 drone features using supplied X500-compatible drone and world SDFs. Use when a feature needs simulation evidence, not for ordinary unit tests.
---

# ROS 2 Gazebo testing

Use with `ros2-development` for simulated flights. `run_simulation_test` starts Gazebo, PX4, ROS bridges, recording, and contact monitoring. Write the ROS controller and measurable assertions in the test.

1. Inspect the request, workspace, and SDFs. Check frames, route, modes, time budget, and pass limits before flying. PX4 local coordinates are NED; Gazebo world coordinates are ENU. `FlightSession.forward_right_pose()` uses the measured launch heading. For a route fixed to world yaw, use `pose_from_forward_right()` with NED heading `π/2 − world_yaw`. Use `estimate_path_budget()` to check route length and time.
2. Build the ROS workspace with `colcon`. Call `run_simulation_test` with the supplied SDFs, spawn pose, and test command. Supply `application_launch` only for a separate application, using its installed filename without a `launch/` prefix; omit it when the test owns control. For nonvisual tests, `disable_rendering_sensors=True` removes camera and lidar rendering from SDF copies while preserving collisions and PX4 flight sensors. Add PX4 parameters and `record_topics` as needed.
3. After static checks, run the complete scenario. Use a separate short baseline flight only when readiness evidence suggests startup trouble. Inspect phase timings, process exits, diagnostics, and `flight_report.json` before diagnosing failure. Rerun only the affected flight while repairing; run the complete required set once after all repairs.

For a test-owned vehicle, use `sim_bringup.flight.FlightSession` with a test-owned ROS node; its blocking calls spin that node. `wait_ready()` captures launch origin and heading. `Pose` is launch-relative North/East/Up with absolute PX4 yaw. Use `takeoff`, `set_mode`, `goto`, `follow_path`, `hover`, and `land` in a context manager. Select each requested mode before moving and assert recorded PX4 nav state throughout. Budget realistic time: path speed is a target, not guaranteed ground speed. `goto` uses one 3D settle radius; measure separate horizontal and height limits in the test. For a figure-eight, place lobe centers on opposite sides of the crossing with separation equal to the sum of their radii; measure radii, directions, and the near-tangent join. For a neutral Stabilized hold, arrive with low speed, center controls, and verify the full hold in the bag; `hover()` actively controls. Settle over the landing target at flight altitude, then call `land()` to perform the descent and confirm landed/disarmed state. Custom ROS code and controls remain available.

Use `sim_bringup.test_support.write_step_event()` for timed checkpoints and `write_step_completed()` for observed faults. Inspect the automatic flight report before claiming success; the test makes pass/fail decisions. Read [flight report usage](references/flight-report.md), [fault testing](references/fault-testing.md), and the [PX4/DDS reference](references/px4-dds.md) for details.
