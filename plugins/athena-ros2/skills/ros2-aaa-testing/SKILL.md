---
name: ros2-aaa-testing
description: Deploy the simulation-verified ROS 2 application to the Athena Pi, check it with propellers off, and verify the agreed scenario at AAA under Atlas supervision.
---

# Supervised AAA verification

Read the [flight workflow](../../docs/flight-workflow.md) for commands, paths, and tool inputs. Use the agreed [AAA variant](../athena-planning/SKILL.md) and the application launch verified by [Gazebo testing](../ros2-gazebo-testing/SKILL.md).

- In `atlas_bringup`, add the required scenario module and manifest entry with `feature_package` set to the deployed package name. Use the shared scenario's checkpoints and criteria for the dashboard. The module handles operator prompts, records step progress, and checks the feature against live Vicon or ROS evidence. The installed ROS application executes the route.
- Check that the planned variant, fixtures, and active geofence match the setup at AAA. Before deployment, verify that the passing Gazebo result covers that variant with the same installed launch and the exact clean feature commit being deployed. Follow the runbook for published commits and manifest pins. Obtain a fresh operator confirmation that PX4 is disarmed and the propellers are removed before passing `props_removed_confirmed=true` to `deploy_onboard`.
- After deployment, call `check_onboard` with fresh propeller-removal confirmation, the Pi launch arguments for the agreed variant, and feature-specific expected topics. The job verifies the Pi commit, runs the launch while disarmed, records its log, and stops it after confirmed disarm. Then call `prepare_aaa`. The operator handles placement, Vicon, QGroundControl, RC, and fresh dashboard flight approval. `run_aaa_test` uses the successful Pi check and starts the same launch with the same arguments under Atlas supervision. The controller waits for the operator's arm and mode actions.
- Report a real-drone pass only with a matching simulation commit, verified Pi commit, feature-specific Atlas result `passed`, `flight_started=true`, and confirmed landing and disarm. Report which criteria were observed at AAA and which were covered in Gazebo. If disarm is uncertain, leave the live stack and Pi launch available to the operator and report it immediately.
