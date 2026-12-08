# hangar_sim

A MoveIt Pro MuJoCo simulation for PickNik's Universal Robots (UR) arms.

For detailed documentation see: [MoveIt Pro Documentation](https://docs.picknik.ai/)

## Build Map

Keep `hardware.robot_description.urdf_params`'s `slam` option in `config/config.yaml` set to `false` and localization enabled (the default). **Build Map** temporarily switches from localization to SLAM; it is unavailable with localization disabled or SLAM already running. It requires the paired MoveIt Pro Build Map changes (PR #22585), including the `WaitForUserMapApproval` Behavior and `SwitchLifecycleManagers`'s `reset_source` support.

To build a map:

1. Run **Build Map** and select **Start** to pause navigation and start mapping using the front lidar.
2. Switch the **Mode** menu to **Teleoperation** and drive with **Forward**, **Reverse**, **Turn left**, and **Turn right** under **Pose**. The Desktop App opens a **Map Preview** pane with the SLAM map and the robot on it.
3. Stop the robot, then select **Save Map** to save `hangar_map.pgm` and `hangar_map.yaml` in the Runtime user workspace. **Discard** ends mapping without saving.

Localization is reset during mapping so the shipped map cannot compete with SLAM's `/map` when saving. After mapping ends, the workflow restores localization against the shipped map and refines the robot's pose; navigation resumes only if localization restoration and refinement succeed. Saving does not replace the shipped map or select the new map for navigation. A successful save alone does not establish successful recovery, and the existing scan-fit rejection remains in place.

## Optional visual odometry

[`config/visual_odometry.yaml`](config/visual_odometry.yaml) selects disabled (default), observational,
optional or required VO. The shared launch adapter preserves the existing 3D Fuse baseline and
isolates inference in its own bounded process. Enable stereo rendering separately with `enable_vo`.
See the [shared managed VO setup](../lunar_sim/docs/visual_odometry.md) for characterized profiles,
resource bounds, source/session feedback, readiness and CPU-versus-target qualification limits.
No model bundle or production uncertainty profile is included.

## Base teleoperation

Open the MoveIt Pro Desktop App's Teleoperation workspace and select **Base** to drive forward, reverse, or turn. `config/moveit/base_jog.yaml` sets the speed caps; the Teleoperation Speed control scales them. BaseJog does not perform collision checking or support sideways strafing.

The Base tab drives its own controller, `platform_velocity_controller_base_jog`, which ramps commands with its acceleration limits. It claims the same wheels as the navigation and whole-body base controllers, so opening the Base tab deactivates them and only one source drives the base at a time.

Navigation uses nav2's MPPI controller with `open_loop: true` (see `params/nav2_params.yaml`), which needs `nav2_mppi_controller` 1.3.13 or newer. The workspace `Dockerfile` installs that build; older builds ignore the parameter without error and drive the base well below `vx_max`.
