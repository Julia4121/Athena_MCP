# Gazebo planning inputs

## Present choices when needed

For every AAA replay drone card, show these two options in order and recommend **Bundled Dev**.

1. **Bundled Dev**. Use the basic Dev model with an IMU, magnetometer, and contact sensors. Athena supplies simulated Vicon pose.
2. **Configure my drone**. Choose a custom Dev configuration.

Gazebo-only plans can also use a compatible X500. For a world card, offer up to two suitable presets plus **Configure my environment**. Describe fixtures, counts, and placement, and label empty rooms explicitly.

Use the supplied viewing preference or the workspace default. If asking, offer **Watch in Gazebo** for every run and retry, or **Run headless**.

## Check localization and SDFs

For Gazebo-only runs that need position estimation, ask about localization if it is undecided. Offer GPS with NavSat, VIO with a suitable camera and IMU, or external vision with a separate pose feed. AAA replay uses simulated Vicon through the pinned bridge and the AAA estimator.

Use `inspect-drone` to inventory declared sensors and inspect any included models. Check that the world systems and bridge supply the required inputs. Preview generated presets read-only and plan world changes in a workspace copy. For configured inputs, follow the request-link and export steps and record the validated SDF paths. [SDF input workflow](../../ros2-gazebo-testing/references/sdf-inputs.md)
