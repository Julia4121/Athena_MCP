# Offboard heartbeat reference

Copy this small ROS package into the workspace's src directory and build it
with colcon. Pass package athena_offboard_heartbeat and file
heartbeat.launch.py as application_launch to run_simulation_test.

The node waits for PX4 telemetry and publishes an Offboard heartbeat
(OffboardControlMode) at 20 Hz, which is all PX4 needs before the pilot, or
Atlas, may select Offboard. Only while PX4 is in Offboard does it also publish
a TrajectorySetpoint, holding the position where Offboard began. It
deliberately does not arm, change flight mode, or fly a mission. Adapt the
control stream and write separate test assertions for the requested feature.

Keep the rule when you adapt it: send setpoints only while PX4 is in Offboard
and stop them on the first status that shows PX4 has left it. PX4's position
controller takes the latest trajectory_setpoint in every mode, so setpoints
sent in Position mix into whoever is flying. During a test, Atlas kills a
feature that publishes setpoints outside its feature phase while the drone is
armed (after a 0.5 s grace period at the end of a phase).

The node is ordinary PX4 ROS 2 code that depends only on rclpy and px4_msgs,
so it runs unchanged on the vehicle after testing. It finds PX4's published
topic versions, matches PX4's telemetry QoS, and stamps every message with
PX4's boot time, estimated from fresh VehicleStatus telemetry. It stops
publishing when that telemetry goes stale. It publishes to /fmu/in/* directly, during
tests too: Athena starts it under a supervisor that kills it if the test's
FlightSession takes over. Stamp a VehicleCommand the
same way, with Px4Clock.now_us().

Only test/ may use sim_bringup or atlas_bringup. Neither package is installed
on the vehicle, and deployment refuses a feature whose other files use them.

The test/heartbeat_test.py script is a small baseline test_argv. It verifies
that the application publishes a heartbeat with a timestamp close to live
PX4 telemetry.
