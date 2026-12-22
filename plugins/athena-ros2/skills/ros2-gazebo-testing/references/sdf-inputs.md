# Gazebo SDF inputs

Preserve supplied SDFs and manifests. Validate and use any supplied SDF path. Confirm the airframe of a configured drone so the runner applies the correct PX4 setup.

On the laptop, set `sdf_tool` to the absolute path of [configure_sdf.py](../../../scripts/configure_sdf.py) in the installed plugin. Set `workspace` to the host ROS workspace path.

## Let the user configure an input

Create a fresh link for each requested input. Athena starts or reuses the local configurator for this workspace. Check that the page is reachable and share the full URL with its `request_id` in the conversation.

```bash
python3 "$sdf_tool" request-sdf drone --workspace "$workspace"
python3 "$sdf_tool" request-sdf environment --workspace "$workspace"
```

Ask the user to choose the airframe and sensors or the room and objects, click **Generate SDF** or **Generate environment.sdf**, then say **done** in the same conversation. Resolve each input using the `request_id` from its link.

```bash
python3 "$sdf_tool" resolve-sdf drone "$drone_request_id" --workspace "$workspace"
python3 "$sdf_tool" resolve-sdf environment "$environment_request_id" --workspace "$workspace"
```

The resolver checks the XML and expected model or world, then prints the latest successful export's absolute path under `agent/athena/fixtures/` in the workspace. Use those exact paths in the plan. If an export is pending, keep the resolved paths and ask the user to generate the missing input from its original link.

## Generate from manifests and inspect

Use the configurator's JSON format. Pass the selected drone SDF as `--model-sdf` so the generator includes the Gazebo systems its sensors need.

```bash
python3 "$sdf_tool" drone --output "$drone_sdf" < drone.json
python3 "$sdf_tool" environment --model-sdf "$drone_sdf" --output "$world_sdf" < environment.json
python3 "$sdf_tool" inspect-drone "$drone_sdf"
```

An explicit `ATHENA_CONFIGURATOR_ROOT` points to a legacy Mission Chat checkout. For browser exports in that mode, run its frontend and resolve exports from the same checkout. For manifest generation, use that checkout's Python environment.

For an empty room, use this manifest with `"environment"` set to `"tripleA"` (34 × 15.5 × 10.8 m) or `"basement"` (30 × 2.5 × 3.5 m). Keep the pillar shape and dimensions even when the count is zero.

```json
{"environment": "tripleA", "pillars": {"shape": "circular", "radius_m": 0.2, "length_m": 0.4, "width_m": 0.4, "count": 0, "placement": "manual", "positions": []}, "objects": []}
```

Drone manifest entries specify each sensor's ID, position, and rotation in configurator coordinates. The bundled Dev SDF includes NavSat. Add `rgb-camera` in the drone configurator for visible-camera VIO. It defaults to the deployed OV9281's calibrated 640 × 400 monochrome stream at 20 Hz on `/rgb_camera/image` and `/rgb_camera/camera_info`. Add `thermal-camera` for a Lepton 3.5 preset at 160 × 120, 57° horizontal, and 8.7 Hz. The thermal bridge publishes the Gazebo image on `/thermal_camera/image` and the prototype's 32FC1 Celsius format on `/thermal/temperature` with the default L16 preset.

For `drone_model="dev_drone"`, the ROS IMU relay resamples the unmodified Gazebo/PX4 IMU feed on a 9, 9, 12 ms cadence. It applies a 95.907 ms sample interval at the observed PX4 arming transition. These values approximate the sensor timestamps of three prototype VIO bags, which averaged about 100 Hz with 63–237 ms gaps around arming. The simulated gap uses the latest recording's duration. Its onset is aligned to the simulator's observed armed status. ROS consumers can use `/imu/data` or the existing simulated IMU topic.

The runner requires an IMU, a magnetometer, and an air-pressure sensor. AAA replay can omit the air-pressure sensor when `EKF2_BARO_CTRL=0`. Simulated Vicon supplies position, height, and yaw through the bridge, and Athena sets `SYS_HAS_BARO=0` in PX4 SITL for a model without a barometer. A world with a simulated magnetometer needs `<spherical_coordinates>` even without NavSat.

For a `flight` test, use at least one contact sensor with an absolute topic such as `/drone/contact`. The world needs the Gazebo Contact system. A flight passes the collision check only after Athena completes the contact recording.

For read-only planning, omit `--output` to print the SDF preview. Pass `-` to `inspect-drone` to inspect a preview on stdin. The inventory lists declared sensor types, links, topics, frames, poses, and rates. Inspect included models before concluding a sensor is absent. Check required ROS topics against the bridge configuration and identify values supplied at runtime by Gazebo or the bridge.

## Complete and validate the simulation world

Generate missing files and stage SDFs from outside the mount under `agent/athena/fixtures/<scenario-id>/` in the host ROS workspace mounted at `/home/ws`. Use container paths for simulation and make referenced assets resolvable there. If a supplied world needs Gazebo systems, collision geometry, or scene objects, make the smallest change in a fixture copy. Preserve existing geometry and plugins. Add the Gazebo Sensors system once if the drone needs rendering sensors.

Athena adds its generated fixture and runtime paths to the checkout's local Git exclusions, including fixture directories created before the first run.

When `build_world` copies a scene to another directory, it writes explicit paths for resources resolved beside the source SDF. Keep those resources in place when running the generated scene.

Use `build_world.objects` for preset furniture and pillars in an empty configurator room. Use `build_world.model_includes` to add custom models, including to populated worlds. For a workspace model, place its `model.config`, `model.sdf`, and assets under `/home/ws/models/<name>/` and use `model://<name>`. Custom model placements use explicit ENU positions in metres and roll, pitch, and yaw in radians. The preset room footprint checks apply to `objects`.

This `model_includes` entry places the bundled AprilTag 36h11 ID 0 at one metre height. The black-edged marker is 0.24 m across on a 0.30 m white square. The visible face points along local +Z, so the pitch here faces it along world +X.

```json
{
  "uri": "model://apriltag_36h11_0",
  "name": "wall_tag",
  "x_m": 0,
  "y_m": 0,
  "z_m": 1,
  "pitch_rad": 1.57079632679
}
```

Check the additions, spawn pose, and flight clearance. Validate the SDFs with `gz sdf -k` in the development container. `dev_exec` already puts bundled models and `/home/ws/models` on `SDF_PATH` and `GZ_SIM_RESOURCE_PATH`. For manual validation, set `scenario_id` to the fixture directory name and add any directories containing staged assets to `SDF_PATH` so `gz sdf` can resolve `model://` URIs.

```bash
fixture="/home/ws/agent/athena/fixtures/$scenario_id"
export SDF_PATH="$fixture:$(dirname "$fixture")${SDF_PATH:+:$SDF_PATH}"
gz sdf -k "$fixture/environment.sdf"
gz sdf -k "$fixture/drone.sdf"
```

Fix validation failures before running Gazebo, including unresolved `model://` URIs and duplicate sibling names.

Proceed with these fixture additions as part of Gazebo setup. Keep the simulation criteria and any physical test scope agreed in the plan. Report the additions and pass the completed copy's path to `run_simulation_test`.
