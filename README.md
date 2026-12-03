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
| `ATHENA_WORKSPACE` | Your host ROS 2 workspace. Its `src` directory holds the ROS repositories; the development container mounts this workspace at `/home/ws`, and AAA job logs and results are also stored here. | `~/drone_platform/.workspaces/development` |

If you do not already have the checkouts, clone them to the default locations:

```bash
git clone git@github.com:Julia4121/drone_platform.git "$HOME/drone_platform"
mkdir -p "$HOME/Projects/agentic.worktrees"
git clone git@github.com:Julia4121/agentic_ai_thesis.git "$HOME/Projects/agentic.worktrees/atlas"
```

The Atlas directory name is `atlas` to match the default path; the Git repository is named `agentic_ai_thesis`. You need access to these GitHub repositories. This `agentic_ai_thesis` checkout is the Atlas checkout the plugin needs; no additional Atlas package is required. For simulation-only use, you can skip the Atlas checkout.

Build the shared ROS development image once, and again when its Dockerfile changes:

```bash
"$HOME/drone_platform/containers/development/build_image.sh"
```

The defaults above work without setting environment variables. If your checkouts or workspace are elsewhere, export the matching paths before launching Codex, then restart Codex so its MCP processes inherit them:

```bash
export ATHENA_PLATFORM_ROOT="$HOME/path/to/drone_platform"
export ATHENA_ATLAS_ROOT="$HOME/path/to/atlas-checkout"
export ATHENA_WORKSPACE="$HOME/path/to/ros-workspace"
```

```bash
codex plugin marketplace add ssh://git@github.com/Julia4121/Athena_MCP.git
codex plugin add athena-ros2@athena-mcp
```

Restart Codex after installation. The plugin has two MCP entries:

- `athena-ros2` runs on the laptop host and starts a development container on the session's first tool call. `dev_exec` runs ROS build and debugging commands there. `build_world` prepares worlds there, and `run_simulation_test` runs Gazebo, PX4 SITL, and ROS and stores evidence under `/home/ws/agent/athena/simulation/`.
- `athena-aaa` runs on the laptop host. `deploy_onboard`, `check_onboard`, `prepare_aaa`, and `run_aaa_test` start inspectable jobs; `aaa_status` reads their progress and artifacts. The physical flight path uses the maintained `drone_platform` launcher and Atlas runner/dashboard.

For separate tasks, create a Git worktree for each task and open its Codex session there. You manage the worktrees and select each task's ROS workspace with `ATHENA_WORKSPACE` before launching Codex. Use separate ROS workspaces for concurrent builds or simulations so each has its own `build`, `install`, and `log` directories. Opening a worktree by itself leaves the ROS workspace selection at its configured value.

Each active development session has its own container and network namespace. The container is removed at session close or after five minutes with no active Athena tool calls. A build, command, or simulation keeps it active until the call finishes. The selected host workspace retains source files, builds, and run evidence. Run any process you need to keep alive as a foreground tool call. Physical AAA jobs use the separate supervised stack and run one at a time across sessions.

Use the [Athena planning skill](plugins/athena-ros2/skills/athena-planning/SKILL.md) to clarify the task, agree on one scenario and its measurable criteria, and choose which tests it needs. The [ROS development skill](plugins/athena-ros2/skills/ros2-development/SKILL.md) implements the scenario and steering in the feature's source repository.

The [Gazebo skill](plugins/athena-ros2/skills/ros2-gazebo-testing/SKILL.md) verifies the ROS application when simulation is needed. It can add larger layouts, more obstacles, and fault cases. The [AAA skill](plugins/athena-ros2/skills/ros2-aaa-testing/SKILL.md) uses the same ROS launch and exact commit that passed the agreed in-bounds scenario with the Dev drone in simulation. Atlas supervises the physical run and records its results.

Physical test scenarios live in the ROS package `atlas_bringup` inside `athena_NN`; each scenario adds a module and manifest entry there. In the standard workspace, `drone_platform`'s development manifest checks out `athena_01`, which already contains this package. The repository helper seeds `sim_bringup` but does not scaffold `atlas_bringup` in a newly created `athena_NN`, so AAA needs that package to be added or restored first. This ROS package is separate from the dashboard checkout set by `ATHENA_ATLAS_ROOT`.

## Simulation

Use the [Gazebo input workflow](plugins/athena-ros2/skills/ros2-gazebo-testing/references/sdf-inputs.md) to generate drone and environment SDFs, inspect the drone's sensor configuration, or complete a world for a scenario. Use `build_world` to add obstacles to a supported empty-room layout.

Use `run_simulation_test` to start PX4 SITL and Gazebo and run a test command. To run a ROS application, pass its installed launch filename as `application_launch` (for example, `heartbeat.launch.py`). Pass an X500-compatible `drone_sdf`, or select `drone_model="dev_drone"` with an optional configured Dev SDF.

Scenario code can use the bundled flight helpers to arm, take off, move, hover, and land. Check the observed vehicle state and motion in tests; a command acknowledgement alone does not confirm the vehicle moved.

Each run stores its MCAP, logs, and flight report under `/home/ws/agent/athena/simulation/`. The report summarizes hover measurements and collision pairs. See [model attribution](plugins/athena-ros2/THIRD_PARTY_MODELS.md) for bundled Gazebo assets.

## Local checks

```bash
cd plugins/athena-ros2
uv sync --locked
uv run --locked python -m unittest tests.test_repositories tests.test_aaa_workflow -v
```

The plugin source is under `plugins/athena-ros2`.
