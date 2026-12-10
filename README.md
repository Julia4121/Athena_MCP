# Athena ROS 2 for Codex

This repository packages ROS 2 development guidance, PX4/Gazebo simulation tools, and a host-side path to supervised AAA/Vicon testing as a Codex plugin. The [flight workflow](plugins/athena-ros2/docs/flight-workflow.md) is the operator and Codex runbook.

## Install

Codex and this plugin run on your laptop. Install [Codex](https://developers.openai.com/codex), Python 3.11+, `uv`, Docker, and Git. The `drone_platform` checkout provides the ROS development image and the maintained AAA launcher. The Atlas checkout supplies the dashboard used by the physical AAA workflow.

### Checkouts and paths

The plugin uses three directories on the laptop:

| Path setting | What it points to | Default |
| --- | --- | --- |
| `ATHENA_PLATFORM_ROOT` | The `drone_platform` Git checkout. It contains the shared ROS development container scripts and the AAA launcher. | `~/drone_platform` |
| `ATHENA_ATLAS_ROOT` | The Atlas code checkout. The plugin starts its dashboard with `scripts/startup_atlas_dashboard.py` from this directory. That script currently lives in the [`agentic_ai_thesis` repository](https://github.com/Julia4121/agentic_ai_thesis). | `~/Projects/agentic.worktrees/atlas` |
| `ATHENA_WORKSPACE` | Your host ROS 2 workspace. The container mounts it at `/home/ws`, and Athena stores build outputs and job evidence here. | The folder Codex was launched in |

If you do not already have the checkouts, clone them to the default locations:

```bash
git clone git@github.com:Julia4121/drone_platform.git "$HOME/drone_platform"
mkdir -p "$HOME/Projects/agentic.worktrees"
git clone git@github.com:Julia4121/agentic_ai_thesis.git "$HOME/Projects/agentic.worktrees/atlas"
```

The Atlas directory name is `atlas` to match the default path; the Git repository is named `agentic_ai_thesis`. You need access to these GitHub repositories. The plugin uses `agentic_ai_thesis` for the dashboard and ships the ROS bringup packages. For simulation-only use, you can skip the Atlas checkout.

Build the shared ROS development image once, and again when its Dockerfile changes:

```bash
"$HOME/drone_platform/containers/development/build_image.sh"
```

Set any path overrides before launching Codex so its MCP processes inherit them:

```bash
export ATHENA_PLATFORM_ROOT="$HOME/path/to/drone_platform"
export ATHENA_ATLAS_ROOT="$HOME/path/to/atlas-checkout"
export ATHENA_WORKSPACE="$HOME/path/to/ros-workspace"
```

### Install from Git

```bash
codex plugin marketplace add ssh://git@github.com/Julia4121/Athena_MCP.git
codex plugin add athena-ros2@athena-mcp
```

### Test a local checkout

From the root of this checkout, register it as the local marketplace source if needed:

```bash
codex plugin marketplace add "$PWD"
```

After changing the plugin or switching branches, rerun `codex plugin add` to refresh and enable the installed copy, even if the plugin version stays the same:

```bash
codex plugin add athena-ros2@athena-mcp --json
codex plugin list --marketplace athena-mcp --json
codex mcp list --json
```

Check that the plugin is enabled and its marketplace source points to this checkout. The MCP list should show `athena-ros2` and `athena-aaa` as enabled.

To verify the installed files, set `installed_dir` to the `installedPath` printed by `codex plugin add`. The dry-run checksum comparison prints any differences. Empty output means the files match.

```bash
installed_dir='/path/from/installedPath'
rsync -rlcni --delete --exclude='__pycache__/' --exclude='.venv/' --exclude='.pytest_cache/' \
  plugins/athena-ros2/ "$installed_dir/"
```

### MCP servers

Restart Codex after installing or refreshing the plugin. The plugin has two MCP entries:

- `athena-ros2` runs on the laptop host and starts a development container on the session's first tool call. `build_packages` builds named ROS packages, and `dev_exec` runs debugging commands there. `build_world` prepares worlds there, and `run_simulation_test` runs Gazebo, PX4 SITL, and ROS and stores evidence under `/home/ws/agent/athena/simulation/`.
- `athena-aaa` runs on the laptop host. `preflight_onboard` validates a proposed deployment and checks Pi connectivity. `deploy_onboard`, `check_onboard`, `prepare_aaa`, and `run_aaa_test` start background jobs. `aaa_status` reads their progress and artifacts and can wait for a phase change, operator action, or completion. The physical flight path uses the maintained `drone_platform` launcher and Atlas runner/dashboard.

Pass the host folder Codex was launched in as `project_dir` on Athena tool calls. An explicit `ATHENA_WORKSPACE` overrides it. Athena uses that folder directly. Its `src` directory holds imported repositories, and feature packages can live at the workspace root or under `src`. Sessions using the same folder share their source, build outputs, and logs, with build writes serialized.

Each development session gets its own container, removed at session close or after five minutes without an active Athena tool call; the host workspace keeps source, builds, and evidence. Physical AAA jobs run one at a time across sessions. The [flight workflow](plugins/athena-ros2/docs/flight-workflow.md) describes sessions, ROS domains, and the AAA job order.

Use the [Athena planning skill](plugins/athena-ros2/skills/athena-planning/SKILL.md) to clarify the task, agree on one scenario and its measurable criteria, and choose which tests it needs. The [ROS development skill](plugins/athena-ros2/skills/ros2-development/SKILL.md) implements the scenario and steering in the feature's source repository.

The Gazebo workflow verifies the ROS application and can add larger layouts, more obstacles, and fault cases. AAA uses the same ROS launch and exact commit that passed the agreed in-bounds scenario with the Dev drone in simulation. The operator confirms the scenario and pulls SH when prompted. Atlas handles the scripted pilot actions and records the physical run. [Gazebo skill](plugins/athena-ros2/skills/ros2-gazebo-testing/SKILL.md) · [AAA skill](plugins/athena-ros2/skills/ros2-aaa-testing/SKILL.md)

Athena ships the `sim_bringup` and `atlas_bringup` ROS packages and stages them for each run. The feature repository owns its AAA scenario module and manifest; see [examples](plugins/athena-ros2/examples/aaa/README.md).

## Simulation

Use the [Gazebo input workflow](plugins/athena-ros2/skills/ros2-gazebo-testing/references/sdf-inputs.md) to generate drone and environment SDFs, inspect the drone's sensor configuration, or complete a world for a scenario. `build_world` adds preset obstacles to a supported empty room and places custom Gazebo models in an existing world with `model_includes`.

Use `run_simulation_test` to start PX4 SITL and Gazebo and run a test command. To run a ROS application, pass its installed launch filename as `application_launch` (for example, `heartbeat.launch.py`). Pass an X500-compatible `drone_sdf`, or select `drone_model="dev_drone"` with an optional configured Dev SDF.

Scenario code can use the bundled flight helpers to arm, take off, move, hover, and land. Check the observed vehicle state and motion in tests; a command acknowledgement alone does not confirm the vehicle moved.

Each run stores its MCAP, logs, and flight report under `/home/ws/agent/athena/simulation/`. The report summarizes hover measurements and collision pairs. See [model attribution](plugins/athena-ros2/THIRD_PARTY_MODELS.md) for bundled Gazebo assets.

## Local checks

The tests need ROS 2, `px4_msgs`, and the plugin's locked Python dependencies, so they run inside the development image. Run every plugin and `atlas_bringup` test with:

```bash
plugins/athena-ros2/scripts/run_tests.sh
```

The script mounts the plugin read-only and uses the `px4_msgs` build that Athena caches for the current image; the first `build_packages` or `run_simulation_test` call that needs `px4_msgs` creates it. Arguments go to pytest, for example `plugins/athena-ros2/scripts/run_tests.sh tests/test_flight.py -k land`.

The plugin source is under `plugins/athena-ros2`.
