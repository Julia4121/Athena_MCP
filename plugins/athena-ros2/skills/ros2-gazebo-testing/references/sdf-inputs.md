# Gazebo SDF inputs

Users can open the Drone or Environment Configurator from the Mission Chat task form in the configurator checkout and provide the resulting SDF paths. They can also provide either configurator's JSON manifest for Athena to generate the file. Preserve supplied files and use their contents as the starting point for simulation setup.

## Let the user configure an input

The Mission Chat frontend in `~/Projects/agentic.worktrees/sim_gap_reduction` serves both configurators. Use `ATHENA_CONFIGURATOR_ROOT` if the checkout is elsewhere. Check that the applicable page is reachable and link it in the conversation.

- [Drone Configurator](http://127.0.0.1:5173/drone_configurator/drone.html). Choose the airframe and sensors, then click **Generate SDF**.
- [Environment Configurator](http://127.0.0.1:5173/env_configurator/environment.html). Choose the room and objects, then click **Generate environment.sdf**.

Reuse the running Mission Chat frontend. If it is down, start `npm run dev` from the checkout's `mission-chat` directory when a persistent local process is available. If the user needs to start it, give them that command and the directory. The configurators use the Vite server and its local Python generators.

Ask the user to return to the same conversation with the saved SDF path for each selected configurator. Resolve paths shown as relative to the configurator checkout. Wait for their reply, then verify the requested files are readable SDFs and continue with the selected inputs. The configurators reuse their output paths, so an existing file by itself cannot confirm that the user generated the new configuration. For a configured drone, confirm which airframe the generated file uses so the runner applies the correct PX4 setup.

## Generate and inspect

Run [configure_sdf.py](../../../scripts/configure_sdf.py) on the laptop with the Python environment of the configurator checkout. The checkout defaults to `~/Projects/agentic.worktrees/sim_gap_reduction`; `ATHENA_CONFIGURATOR_ROOT` overrides it. Set `sdf_tool` to the linked script's absolute path.

```bash
configurator_root="${ATHENA_CONFIGURATOR_ROOT:-$HOME/Projects/agentic.worktrees/sim_gap_reduction}"
"$configurator_root/.venv/bin/python" "$sdf_tool" drone --output "$drone_sdf" < drone.json
"$configurator_root/.venv/bin/python" "$sdf_tool" environment --model-sdf "$drone_sdf" --output "$world_sdf" < environment.json
python3 "$sdf_tool" inspect-drone "$drone_sdf"
```

For an empty configurator room, such as a plan's "empty TripleA room", pass this manifest as `environment.json` with `"environment"` set to `"tripleA"` (34 × 15.5 × 10.8 m) or `"basement"` (30 × 2.5 × 3.5 m), and write the output under `agent/athena/fixtures/<scenario-id>/`. The generator adds the Gazebo systems that the selected drone's sensors need.

```json
{"environment": "tripleA", "pillars": {"shape": "circular", "radius_m": 0.2, "length_m": 0.4, "width_m": 0.4, "count": 0, "placement": "manual", "positions": []}, "objects": []}
```

Use the configurators' manifest format. Drone sensor entries include the sensor ID and its position and rotation in the configurator's coordinate system. The runner requires IMU, magnetometer, and air-pressure sensors. Add the sensors needed for the agreed localization method and scenario. GPS uses NavSat, VIO uses a suitable camera and IMU, and external vision supplies pose from outside the drone SDF. The bundled Dev SDF includes both an RGB camera and NavSat.

Environment manifests include the room preset, pillar shape and dimensions even for a zero pillar count, and any objects. Use the selected model's SDF as `--model-sdf` so the environment generator can include the systems needed by its declared sensors. A world with a simulated magnetometer still needs `<spherical_coordinates>` when the drone has no NavSat.

For read-only planning, omit `--output` to print the SDF preview. Pass `-` to `inspect-drone` to read a preview from stdin. The inventory reports declared types, links, topics, frames, poses, and rates. Resolve any reported SDF includes and inspect the included models before concluding that a sensor is absent. Confirm required ROS topics against the bridge configuration and identify any values that Gazebo or the bridge supplies at runtime.

## Complete the simulation world

Generate missing files during execution under `agent/athena/fixtures/<scenario-id>/` in the host ROS workspace mounted at `/home/ws`. Stage any selected SDF from outside the mount in that directory and make its referenced assets resolvable in the container. Use the corresponding container paths for simulation. If a supplied world lacks required Gazebo systems, collision geometry, or scene objects, add the smallest change that satisfies the scenario in a copy in that same fixture directory. Preserve existing geometry and plugins, and add the Gazebo Sensors system once when the selected drone needs rendering sensors. Check the additions, spawn pose, and flight clearance, then validate the completed copy with `gz sdf -k` in the development container.

Use `build_world.objects` for preset furniture and pillars in an empty configurator room. Use `build_world.model_includes` to add custom models, including to populated worlds. For a workspace model, place its `model.config`, `model.sdf`, and assets under `/home/ws/models/<name>/` and use `model://<name>`. Save the world copy beside its base when it references relative assets. Custom model placements use explicit ENU positions in metres and roll, pitch, and yaw in radians. The preset room footprint checks apply to `objects`.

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

`gz sdf` uses `SDF_PATH` to resolve `model://` URIs. `dev_exec` already puts the bundled models and `/home/ws/models` on `SDF_PATH` and `GZ_SIM_RESOURCE_PATH`. For manual validation, add the directories that contain the staged world and drone assets. For example:

```bash
fixture=/home/ws/agent/athena/fixtures/<scenario-id>
export SDF_PATH="$fixture:$(dirname "$fixture"):$SDF_PATH"
gz sdf -k "$fixture/environment.sdf"
gz sdf -k "$fixture/drone.sdf"
```

`gz sdf -k` exits non-zero on any error, including `Unable to find uri[model://...]` and non-unique sibling names. Treat either one as a failed check: fix the path or the model rather than relying on the full Gazebo run to load it.

Proceed with these fixture additions as part of Gazebo setup. Keep the simulation criteria and any physical test scope agreed in the plan. Report the additions and pass the completed copy's path to `run_simulation_test`.
