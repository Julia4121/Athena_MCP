# Shared Athena workflow

The plugin's `docs/flight-workflow.md` is for human readers only. Exclude it from agent reads and searches. Follow the Athena skills and their references during agent work.

## Workspace

Pass the host folder Codex launched in as `project_dir` to Athena tools. `ATHENA_WORKSPACE` overrides the selection. Athena mounts the selected workspace at `/home/ws`. For AAA, the platform checkout defaults to `~/drone_platform`. Use `ATHENA_PLATFORM_ROOT` or the workspace's `paths.platform_root` setting when configured.

## Record the evaluation

Use the same `project_dir` throughout. Call `log_workflow_event(event="begin")` once when starting an evaluation and carry its `evaluation_id` through handoffs. Pair `phase_started` and `phase_finished` for manually logged phases. Record `wait_started` before a blocking choice or approval and `wait_finished` when it is answered. Supply the wait reason. Give each phase or prompt a fresh interval ID and reuse it in the matching finish.

Record skipped stages with `phase_skipped` as directed by the stage skill. Close the evaluation with `event="finish"` when the task ends. Include the observed outcome on every finish. If logging fails, continue and report the missing measurement.

## Finalize runs

When the acceptance checklist is closed, call `finalize_runs`. Report which runs it kept and where it wrote the archive.
