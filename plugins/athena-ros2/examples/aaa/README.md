# AAA scenario examples

Reference scenarios for supervised Atlas flights. Each folder uses the layout a
feature repository commits under `athena/aaa/<scenario_id>/`. See
`skills/ros2-aaa-testing/SKILL.md` for the manifest fields and the
`ScenarioContext` and flight session APIs.

- `aaa_vicon_origin_hover_land_v1` is a portable scenario: `manifest.json` only,
  with a typed maneuver in every step (takeoff to 0.75 m, 3 s hover, land).
- `aaa-vicon-heading-line-1m-hover-v1` is a Python scenario. It sets
  `monitor_flight_health`, flies a ±2 m line on the takeoff heading with
  `context.flight`, and adds its own Vicon check at every hold. Its
  `feature_package` is a placeholder for the deployed package. With the
  `alternative` fence the line follows Vicon +Y.

Both replay unchanged in Athena's Gazebo simulation with
`atlas_bringup.simulate_scenario`. These files are not installed with
`atlas_bringup`; the AAA workflow stages them from the deployed feature commit.
