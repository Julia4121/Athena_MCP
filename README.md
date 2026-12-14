# Athena ROS 2 for Codex

Athena is a Codex plugin for developing ROS 2 features, testing them in PX4/Gazebo, and verifying them in supervised AeroAquaArena (AAA) flights. The [flight workflow](plugins/athena-ros2/docs/flight-workflow.md) has the full operator and developer runbook.

## Install

Codex and this plugin run on your laptop. Install [Codex](https://developers.openai.com/codex), Python 3.11+, `uv`, Docker, and Git. The `drone_platform` checkout provides the ROS development image and the maintained AAA launcher. The Atlas checkout supplies the dashboard used by the physical AAA workflow.

### Checkouts and paths

The plugin uses three directories on the laptop:

| Path setting | What it points to | Default |
| --- | --- | --- |
| `ATHENA_PLATFORM_ROOT` | The `drone_platform` Git checkout. It contains the shared ROS development container scripts and the AAA launcher. | `~/drone_platform` |
| `ATHENA_ATLAS_ROOT` | The dashboard checkout for physical AAA. | `~/Projects/agentic.worktrees/atlas` |
| `ATHENA_WORKSPACE` | Your ROS 2 workspace, where Athena saves builds and test evidence. | The folder Codex was launched in |

If you do not already have the checkouts, clone them to the default locations:

```bash
git clone git@github.com:Julia4121/drone_platform.git "$HOME/drone_platform"
mkdir -p "$HOME/Projects/agentic.worktrees"
git clone git@github.com:Julia4121/agentic_ai_thesis.git "$HOME/Projects/agentic.worktrees/atlas"
```

You need access to the GitHub repositories you clone. For simulation-only use, clone just `drone_platform`. The `agentic_ai_thesis` checkout is only needed for the physical AAA dashboard.

Build the shared ROS development image once, and again when its Dockerfile changes:

```bash
"$HOME/drone_platform/containers/development/build_image.sh"
```

Set any path overrides before launching Codex:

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

Restart Codex after installing the plugin. Open Codex from your ROS workspace, or set `ATHENA_WORKSPACE` to the workspace you want to use.

## Use Athena

Ask Codex to plan your ROS 2 task with Athena. Agree on the behavior, what counts as a pass, and whether you need package checks, Gazebo, or a supervised AAA flight. [Athena planning](plugins/athena-ros2/skills/athena-planning/SKILL.md) · [ROS 2 development](plugins/athena-ros2/skills/ros2-development/SKILL.md)

## Simulation

Choose a compatible X500 SDF, the bundled Dev drone, or a configured Dev SDF. Supply a world SDF or use the input guide to configure one. Tell Codex whether you want to watch the simulation or run headless. [Gazebo testing](plugins/athena-ros2/skills/ros2-gazebo-testing/SKILL.md) · [Gazebo input setup](plugins/athena-ros2/skills/ros2-gazebo-testing/references/sdf-inputs.md)

Find each run's recording, logs, and flight report under `agent/athena/simulation/` in your workspace. Run and job folders start with their local start time and name what they tested, and `agent/athena/INDEX.md` lists them all, newest first, with their results and the runs each builds on. When a task is done, ask Codex to finalize the workspace: Athena keeps the proof (the passing AAA flight with the runs it used, and the newest passing simulation) and the current AAA preparation, and packs everything else into one archive under `agent/athena/archive/`. Athena keeps its Python environment and its shared `sim_bringup` and Atlas builds in `agent/athena/cache/`; it rebuilds anything deleted from there when it next needs it. An AAA job prepared before the deletion has to be prepared again. [Model attribution](plugins/athena-ros2/THIRD_PARTY_MODELS.md)

Workflow measurements are in `agent/evaluation/<evaluation-id>/events.jsonl`. Athena's skills carry the ID through planning, development, simulation, and AAA. Standalone simulation tool calls also produce a log. The final event contains wall time, measured phase totals, and time spent waiting for operator responses. Artifact links are relative to the workspace. If Athena archives a linked result, an event gives its archive and member path.

## Supervised AAA flight

Start with a matching Dev-drone replay in Gazebo on the feature revision you plan to fly. Athena asks for ground confirmation before deployment to the Pi and again before the bench check. For flight, the operator approves the scenario in Atlas and pulls SH when prompted. Atlas flies the scripted scenario and records the result. [AAA testing](plugins/athena-ros2/skills/ros2-aaa-testing/SKILL.md)
