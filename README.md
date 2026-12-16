# Athena ROS 2 for Codex

Athena is a Codex plugin for developing ROS 2 features, testing them in PX4/Gazebo, and verifying them in supervised AeroAquaArena (AAA) flights. [Flight runbook for human readers](plugins/athena-ros2/docs/flight-workflow.md)

## Install

Install Codex, Python 3.11+, `uv`, Docker, and Git on your laptop. [Codex installation](https://developers.openai.com/codex)

### Checkouts and paths

The clone commands require access to the GitHub repositories. Clone `drone_platform` and build the shared ROS development image. Rebuild the image when its Dockerfile changes.

```bash
git clone git@github.com:Julia4121/drone_platform.git "$HOME/drone_platform"
"$HOME/drone_platform/containers/development/build_image.sh"
```

For supervised AAA flights, also clone the Atlas dashboard.

```bash
mkdir -p "$HOME/Projects/agentic.worktrees"
git clone git@github.com:Julia4121/agentic_ai_thesis.git "$HOME/Projects/agentic.worktrees/atlas"
```

### Install from Git

```bash
codex plugin marketplace add ssh://git@github.com/Julia4121/Athena_MCP.git
codex plugin add athena-ros2@athena-mcp
```

Restart Codex after installing the plugin.

## Complete `athena.toml` example

Open Codex from your ROS workspace or set `ATHENA_WORKSPACE` before launching it. Save `athena.toml` at the workspace root. Every setting is optional. Adjust the checkout paths to match your machine.

```toml
github_owner = "octocat"

[paths]
platform_root = "~/drone_platform"
atlas_root = "~/Projects/agentic.worktrees/atlas"

[simulation]
drone_model = "dev_drone"
headed = false
background = true
timeout_seconds = 600
```

Athena applies explicit tool or CLI arguments first, then environment variables, then `athena.toml`, then its built-in defaults. [Built-in defaults](plugins/athena-ros2/athena_ros2/defaults.py)

| TOML key | Environment override | What it controls |
| --- | --- | --- |
| `github_owner` | `ATHENA_GITHUB_OWNER` | GitHub username for new private feature repositories. Pass `--owner` to override it when creating a repository. |
| `paths.platform_root` | `ATHENA_PLATFORM_ROOT` | `drone_platform` checkout. |
| `paths.atlas_root` | `ATHENA_ATLAS_ROOT` | Atlas dashboard checkout. |
| `simulation.drone_model` | `ATHENA_SIMULATION_DRONE_MODEL` | Use `x500` with a compatible `drone_sdf`, or `dev_drone` with the bundled or a custom SDF. |
| `simulation.headed` | `ATHENA_SIMULATION_HEADED` | Open the Gazebo viewer when `true`. |
| `simulation.background` | `ATHENA_SIMULATION_BACKGROUND` | Return a job ID for `simulation_status` when `true`. Wait for the result when `false`. |
| `simulation.timeout_seconds` | `ATHENA_SIMULATION_TIMEOUT_SECONDS` | Time limit for the test command, from 1 to 1800 seconds. |

Checkout paths accept `~` and resolve relative paths from the workspace root. Restart Codex after changing checkout paths so its containers use the new mounts. GitHub and simulation settings apply on the next call. For boolean environment overrides, use `true` or `false`, or `1` or `0`.

Replace `octocat` with your GitHub username and set `GITHUB_TOKEN` in the environment to a token for that account. Git pushes use the repository's configured remote and Git credentials. The `athena_ros2.repositories` helper selects the workspace with `--workspace` or, if omitted, `ATHENA_WORKSPACE`.

## Use Athena

Ask Codex to plan your ROS 2 task with Athena. Agree on the behavior, what counts as a pass, and whether you need package checks, Gazebo, or a supervised AAA flight. [Athena planning](plugins/athena-ros2/skills/athena-planning/SKILL.md) · [ROS 2 development](plugins/athena-ros2/skills/ros2-development/SKILL.md)

### Simulation

Supply a world SDF or use the input guide to configure one. [Gazebo testing](plugins/athena-ros2/skills/ros2-gazebo-testing/SKILL.md) · [Gazebo input setup](plugins/athena-ros2/skills/ros2-gazebo-testing/references/sdf-inputs.md) · [Model attribution](plugins/athena-ros2/THIRD_PARTY_MODELS.md)

### Supervised AAA flight

Start with a matching Dev-drone replay in Gazebo on the feature revision you plan to fly. Athena asks for ground confirmation before deployment to the Pi and again before the bench check. For flight, the operator confirms in Atlas that the physical layout matches the Gazebo replay, approves the scenario, and pulls SH when prompted. Atlas flies the scripted scenario and records the result. [AAA testing](plugins/athena-ros2/skills/ros2-aaa-testing/SKILL.md)

To keep working toward the agreed flight checks across turns, use `/goal` and specify Gazebo only or supervised AAA. After a code-related AAA failure, Athena's workflow fixes the defect, replays the revised code in Gazebo, and repeats the deployment and bench check before Atlas asks the operator to approve another flight. [Fix and retry a failed flight](plugins/athena-ros2/skills/ros2-aaa-testing/SKILL.md#fix-and-retry-a-failed-flight)

## Run artifacts

Find simulation recordings, logs, and flight reports under `agent/athena/simulation/` in your workspace. Run and job folder names include the local start time and what was tested. `agent/athena/INDEX.md` lists results newest first and shows which earlier runs each entry used.

When the task is done, ask Codex to finalize the workspace. Athena keeps the passing AAA flight and the runs it used, the newest passing simulation, and the current AAA preparation. It archives the other runs under `agent/athena/archive/`.

`agent/athena/cache/` holds the Python environment and shared `sim_bringup` and Atlas builds. Athena rebuilds deleted cache entries when it needs them. Repeat any current AAA preparation after clearing the cache.

Workflow measurements are in `agent/evaluation/<evaluation-id>/events.jsonl`. Athena's skills carry the ID through planning, development, simulation, and AAA. Standalone simulation tool calls also produce a log. The final event contains wall time, measured phase totals, and time spent waiting for operator responses. Artifact links are relative to the workspace. If Athena archives a linked result, an event gives its archive and member path.
