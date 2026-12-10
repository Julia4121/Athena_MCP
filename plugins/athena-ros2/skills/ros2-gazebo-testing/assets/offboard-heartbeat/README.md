# Offboard heartbeat reference

Copy this small ROS package into the workspace's src directory and build it
with colcon. Pass package athena_offboard_heartbeat and file
heartbeat.launch.py as application_launch to run_simulation_test.

The node waits for PX4 telemetry, holds the current local position as its
setpoint, and publishes an Offboard heartbeat at 20 Hz. It deliberately does
not arm, change flight mode, or fly a mission. Adapt the control stream and
write separate test assertions for the requested feature.

The node is ordinary PX4 ROS 2 code that depends only on rclpy and px4_msgs,
so it runs unchanged on the vehicle after testing. It finds PX4's published
topic versions, matches PX4's telemetry QoS, and stamps every message with
PX4's boot time, estimated from fresh VehicleStatus telemetry. It stops
publishing when that telemetry goes stale. It publishes to /fmu/in/* and does
not remap anything: during a test, Athena launches it through a wrapper that
routes those topics to the test's FlightSession. Stamp a VehicleCommand the
same way, with Px4Clock.now_us().

Only test/ may use sim_bringup or atlas_bringup. Neither package is installed
on the vehicle, and deployment refuses a feature whose other files use them.

The test/heartbeat_test.py script is a small baseline test_argv. It verifies
that the application publishes a heartbeat with a timestamp close to live
PX4 telemetry.
