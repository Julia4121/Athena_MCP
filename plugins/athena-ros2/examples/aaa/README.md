# AAA scenario examples

Reference scenarios for supervised Atlas flights. Each folder uses the layout a
feature repository commits under `athena/aaa/<scenario_id>/`:

- `manifest.json` — the scenario plan (see `skills/ros2-aaa-testing/SKILL.md`).
- `scenario.py` — the module whose `run(context, scenario)` the Atlas child runs.

`aaa-vicon-heading-line-1m-hover-v1` has both files. Its `feature_package` is a
placeholder for the deployed package. It checks both the Vicon and PX4 route
against the fence selected by AAA preparation. With `alternative`, the route
starts at that fence's Home and follows the Vicon +Y axis.
`aaa-vicon-origin-hover-land-v1` is a module-only example of a vertical hover
at the Vicon origin, using the `original` profile and explicit health probes.

These files are not installed with `atlas_bringup`. The AAA workflow stages the
manifest and module from the deployed feature commit.
