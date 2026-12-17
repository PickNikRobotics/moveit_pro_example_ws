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

## SAM3 navigation obstacles

Run **Mark SAM3 Navigation Obstacles** with the robot and wrist camera stationary and an object in view. Set `text_prompt` and `confidence_threshold` on the Objective. It requires the separately installed `moveit_pro_sam3` model bundle; CPU inference is supported but can be slow.

To inspect the result in the app:

1. Aim the wrist camera at the boxes and stop the arm and base. Set `text_prompt` to `orange rectangular box` and `confidence_threshold` to `0.1` for the low orange box; these settings worked in simulation, but detections depend on the view. The default prompt is `a small orange box` with threshold `0.25`.
2. In the 3D pane's **View** menu, enable **Local Costmap** and **Global Costmap**. Enable **Global Plan** and **Local Plan** if you also want to watch navigation.
3. Run **Mark SAM3 Navigation Obstacles** and wait for inference to finish. Inspect the newly marked cells in the costmaps, then run an existing navigation Objective separately.

The mask image is a separate ROS image topic, `/sam3/detected_masks`. It stays available after the Objective ends, so an image pane opened later still shows the latest scan, and it shows its capture date and time in UTC, so an image from an earlier scan is recognizable. The detected points also appear in the 3D View under **Point Cloud Snapshot**. Each scan first removes the previous scan's points and mask image, and keeps the octomap the arm plans around. Detection numbers label masks, not tracked objects.

The Objective captures synchronized camera data, segments the prompted objects, publishes numbered mask overlays on `/sam3/detected_masks`, and publishes the masked cloud on `/sam3/obstacle_points`. Both Nav2 costmaps consume this cloud through a separate stock `ObstacleLayer`, so lidar clearing cannot erase camera-only obstacles. Navigate with the existing navigation Objectives after perception finishes; this Objective does not move the robot or continuously update detections during navigation.

After an object is removed, run the Objective again from a stationary camera pose that sees its former location. Fresh depth observations on `/sam3/clearing_points`, downsampled to a 5 cm voxel grid, raytrace free space. This reduces retained raytracing work without changing SAM3 segmentation; the merged cloud uses latest TF, so keep the robot stationary through publication. Downsampling can leave stale cells at the edge of the ray-covered region; inspect both costmaps and rescan from a view covering those cells if needed. An empty marking cloud alone does not clear existing cells, but this Objective also publishes depth clearing rays. Nav2 raytraces in 2D, so a missed low object can be cleared by projected rays even if it is still present. Objects outside camera coverage can remain marked; there is no time-based decay, tracking, or per-class cost. Detection indices in the mask image are not persistent track IDs.

### Low-obstacle demo

The existing boxes and their reset poses are unchanged. A separate orange block, 25 cm square and 10 cm high, is parked outside the hangar by default. Restart the Runtime after installing this scene change.

- **Set Up SAM3 Navigation Demo** places only this block at `obstacle_position` (default `-8.75;6.15;0.05` in MuJoCo world coordinates). Stop the robot first and choose a location clear of it and other geometry. Aim the wrist camera at this location before running perception.
- **SAM3 Navigation Demo** parks the block, refines localization, and plans navigation to the viewing area near `(-7.5, 5.5)` with heading `-2.7` radians in MuJoCo world coordinates. Approve that path, then approve the collision-checked arm trajectory that aims the wrist camera. It saves the reached scan pose, places the block, and asks you to confirm it is visible before scanning. Choose a goal beyond the block and approve the outbound path. After arrival, approve the return path to the saved scan pose. The demo then removes the block, asks you to confirm the former floor location is visible with the robot stopped, and runs a second scan to supply depth clearing rays. It keeps that wrist configuration unchanged during the outbound and return legs. Navigation's goal tolerance can change camera coverage on return; reject the clearing prompt if the former location is not visible. It also attempts to park the block on failure or cancellation when cleanup can run.
- **Remove SAM3 Demo Obstacle** parks the block outside the hangar without clearing its costmap mark. From a stationary camera pose looking at its former location, run **Mark SAM3 Navigation Obstacles** again to supply clearing rays.

For a route crossing the default block location, start near `(-7.5, 5.5)` and choose a goal near `(-10.0, 6.8)`; these are MuJoCo world coordinates, so account for localization when selecting a map goal. The combined demo defaults to `orange rectangular box` with confidence threshold `0.1`. Detection still depends on camera view. Run the separate setup and marking Objectives if you want to inspect each stage before navigation.

Navigation normally expects tucked arms, with the configured 2D footprint containing their ground-plane projection. This demo keeps the camera-view arm pose during outbound and return navigation; the configured base footprint does not cover the extended arm. Before approving each demo path, confirm clearance for the whole robot, especially near walls and tall objects.

Clouds are published once per scan, clearing before marking, to keep the previous scan's rays from erasing marks a rescan's depth does not cover; delivery order across the two topics is not guaranteed. Publication does not confirm Nav2 received them, and a failed depth capture publishes neither, so rerun the Objective before navigating. Inspect both costmaps before relying on marking or clearing. Use separate ROS domains for multiple simulations.

A Runtime shutdown can interrupt cleanup; run removal after restarting if necessary. No fake detection points are published: the block has real simulated visual/collision geometry and SAM3 must detect its camera image. Costs aid navigation and are not a safety system.

## Base teleoperation

Open the MoveIt Pro Desktop App's Teleoperation workspace and select **Base** to drive forward, reverse, or turn. `config/moveit/base_jog.yaml` sets the speed caps; the Teleoperation Speed control scales them. BaseJog does not perform collision checking or support sideways strafing.

The Base tab drives its own controller, `platform_velocity_controller_base_jog`, which ramps commands with its acceleration limits. It claims the same wheels as the navigation and whole-body base controllers, so opening the Base tab deactivates them and only one source drives the base at a time.

Navigation uses nav2's MPPI controller with `open_loop: true` (see `params/nav2_params.yaml`), which needs `nav2_mppi_controller` 1.3.13 or newer. The workspace `Dockerfile` installs that build; older builds ignore the parameter without error and drive the base well below `vx_max`.
