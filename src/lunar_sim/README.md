# lunar_sim

A MoveIt Pro configuration for a Clearpath Husky A300 running under MuJoCo physics on a
procedurally cratered lunar regolith heightfield. A world-fixed `scene_camera` on a visible mast
overlooks the demo route, front and rear image-based lidars ride on the rover, and the sensor arch
carries an OAK-D Pro whose `oakd_color` streams the robot's own forward view plus, on the arch's
rear mount, an RGB camera looking back and down at the terrain the rover has just crossed. The OAK-D's stereo
pair is modelled too but gated behind `enable_vo` - see [Cameras](#cameras). A Phidgets IMU and wheel odometry feed a robot_localization EKF, and Nav2 drives the base to goals (see [Navigation](#navigation)); the `Dead Reckon Square` objective drives a square by dead reckoning on that fused odometry, and the Desktop App's Base tab drives the base directly (see [Teleoperation](#teleoperation)).

The base spawns at `husky_scene.xml`'s `default` keyframe rather than the world origin
(`config.yaml`'s `mujoco_keyframe`); that keyframe's own comment records the pose and why it was
picked. `Dead Reckon Square` never resets itself, so after a run - or any drift -
the stock `Reset MuJoCo Sim` objective (from `moveit_pro_objectives`' `objectives/mujoco` library,
loaded in `config.yaml`; it deactivates the controllers around the keyframe reset so
`platform_velocity_controller` never sees the wheels teleport) puts the base back on that start
pose.

The robot description composes the real A300 platform body from
[`clearpath_platform_description`](../external_dependencies/clearpath_common/clearpath_platform_description)
(vendored from [`clearpathrobotics/clearpath_common@jazzy`](https://github.com/clearpathrobotics/clearpath_common),
BSD-licensed) with a `picknik_mujoco_ros/MujocoSystem` ros2_control block
(`description/husky_a300_mujoco.xacro`, physics model in `description/husky_scene.xml` /
`husky_a300.xml`) and a stock
[`diff_drive_controller`](https://control.ros.org/jazzy/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html)
named `platform_velocity_controller`, matching the real robot's controller naming
(`wheel_separation: 0.562`, `wheels_per_side: 2`) but with `wheel_radius` and
`wheel_separation_multiplier` calibrated against MuJoCo rather than carried over from the real
robot. `/cmd_vel` (`geometry_msgs/TwistStamped`) and `/odom` (`nav_msgs/Odometry`) are remapped to
those plain top-level topic names from `platform_velocity_controller`'s own namespaced topics,
unchanged from the earlier mock-hardware setup. `open_loop` is now `false`: MuJoCo reports real
per-wheel position/velocity state from physics, so `/odom` reflects that feedback instead of
integrating the commanded velocity.

MoveIt's planning frame is `odom`. The SRDF's planar `base_planar_joint` connects it to
the URDF root `footprint`; the state monitor updates that joint from the EKF's
`odom -> footprint` TF. World collision objects created in the Planning Scene Editor
therefore stay in `odom` as the rover moves. The `base` planning group still contains
only the four wheel joints, and direct `/cmd_vel` teleoperation does not check those
objects for collisions.

**Skid-steer calibration:** the real robot's `wheel_separation_multiplier: 1.75` compensates for
pavement scrub friction during a skid-steer turn; it does not carry over to MuJoCo's
regolith-plane contact model, which has different (measured: higher) turning resistance. Using
1.75 unchanged under real closed-loop feedback (`open_loop: false`) makes commanded and true
motion diverge - `/odom` reports the *commanded* twist, not the chassis's *true* motion, since
both are computed from the same wheel encoders via the same (wrong) parameters and round-trip by
construction; only the MuJoCo chassis pose itself (freejoint `xpos`/`xquat` read from MuJoCo
directly - not `/odom`, and not TF either: the EKF's `odom -> footprint` TF is built from the same
wheel odometry, see the xacro's TF-ownership comment)
exposes the error. Measured directly: a 3 s,
0.5235988 rad/s (30 deg/s) commanded turn achieved only ~59-61 deg of true chassis rotation with
`wheel_separation_multiplier: 1.75`. Recalibrated against that ground truth (see
`husky_a300.ros2_control.yaml`'s comment for the method):
`wheel_radius: 0.1645` (was 0.1625, straight-line rolling resistance) and
`wheel_separation_multiplier: 2.57` (was 1.75, in-place-turn scrub resistance) bring a single
corner to ~90 deg (measured 89.9 deg) and hold across a full 4-corner open-loop square (each
corner within ~2-5 deg of 90 deg; the turn is intrinsically stick-slip-sensitive to the
multiplier at the ~0.1% level, so a few degrees of residual error per corner is the practical
floor of this contact model, not an unconverged fit).

**Calibration recheck on the cratered heightfield (layer 2):** the values above were calibrated on
the flat plane; re-running the same open-loop square (RECORDED STATE - chassis freejoint
`xpos`/`xquat`, not `/odom`, for the reason above) on the cratered terrain with `wheel_radius`/
`wheel_separation_multiplier` left unchanged shows a real, measurable regression: per-corner turns
of 83.4, 111.5, 86.4, 115.4 deg (flat-ground baseline: each within ~2-5 deg of 90) and a 1.071 m
closure error over the full square (flat-ground baseline: near-zero). This is expected - the
terrain now has real slope and rim geometry under the wheels, unlike the flat plane's uniform
contact - and is shipped as-is rather than retuned: retuning against one seed's specific crater
layout would overfit that layout rather than the contact model. See `validate_and_render.py` to
reproduce.

The four `outdoor` wheel joints (`front_left_wheel_joint` etc., named to match
`clearpath_platform_description/urdf/a300/drivetrain/wheels/outdoor.urdf.xacro`) each carry a
MuJoCo velocity actuator (`kv=500`) on a hinge with `armature=1.0`; wheel collision is a primitive
cylinder (matching upstream's own URDF collision choice), with the vendored `outdoor_{left,right}.stl`
as a non-colliding visual mesh. The chassis is a free-floating body (MuJoCo `freejoint`) resting on
those four wheels under gravity - there is no virtual planar rail like hangar_sim's mecanum base,
since a plain 4-wheel skid-steer base doesn't need one. `description/assets/{chassis_collision,
outdoor_left,outdoor_right}.stl` are byte-identical copies of the vendored meshes (MuJoCo mesh
paths don't survive a colcon install split across package share directories, so they're copied
into this package rather than referenced cross-package - see hangar_sim's own `description/assets`
for the same pattern).

The ground plane's color map (`description/assets/lunar_regolith_untiled.png`, built by
`description/generate_ground_colormap.py`) covers the whole 20x20 m plane once
(`texrepeat="0.1 0.1"` - with `texuniform="true"`, MuJoCo repeats every `2 / texrepeat` metres,
so 0.1 draws the image once across 20 m) at real lunar photo detail with no repeating tile anywhere on it (the [drivable band](#drivable-band)'s strips use the same material at the same pitch, so the map repeats there) - built
from nine real lunar surface photographs rather than a terrestrial stand-in or a single repeating tile:
**NASA Apollo 15/17 Hasselblad frames**, including AS15-86-11671 (Apollo 15, Station 7, Spur
Crater, EVA-2 - the "Genesis Rock" in-situ documentation photo). Public domain, NASA/JSC;
archive.org collection `johnsonspacecentermediaarchive`. All nine cropped source frames and their
full exclusion/rejection notes (near-duplicate content, boulder-dominated frames, hardware/people
in frame) are committed under `description/assets/ground_colormap_sources/` and
`description/assets/ground_colormap_provenance.txt`.

Earlier attempts used terrestrial CC0 photo scans (ambientCG/Poly Haven gravel, sand, and
desiccated-mudflat sets) at the right tile-scale detail but didn't read as lunar on inspection -
they're photographs of Earth ground, not the Moon. A single repeating Apollo tile (this ground's
first iteration, `texrepeat="0.3 0.3"`) fixed the "reads as lunar" problem but showed an obvious
~6.7 m repeat grid; nine distinct frames, randomly placed/rotated/mirrored across the whole plane,
fixes that without needing more than nine real photographs.

`generate_ground_colormap.py` is a reproducible, seeded, committed build step (unlike the earlier
single-frame version, since none of its choices are by-eye): it crops-and-cleans each committed
source frame once (removing Hasselblad reseau-plate fiducial lines, flat-fielding, desaturating to
a neutral ~0.49 grey albedo, then equalizing every frame's contrast to one reference frame's own -
process_tile alone matches every frame's mean but not its dynamic range, and the nine source photos
vary a lot there, which read as a light/dark patchwork at the frame pitch once placed), then
randomly places/rotates/mirrors those frames across a grid covering the whole plane - each
placement also jittered off its nominal grid position so there's no regular spacing for the eye to
lock onto - with feathered (blended) edges between placements, and finally bakes in sparse 10-45cm
soft craterlets and 3-12cm rocks shaded consistent with `husky_scene.xml`'s sun direction (~74
degree elevation - verified against the chassis's own cast shadow in a rendered frame). Re-run it
with `--plane-m`/`--px-per-m` to regenerate at a different plane size or resolution (default: 20m
plane, ~2.4mm/px, matching the ground plane's current size). That is finer than the fixed
`scene_camera` can show (roughly 9 mm per rendered pixel at its range); the detail is there for the
rover's own arch cameras (the [OAK-D Pro](#cameras) and the
[rear camera](#rover-rear-camera)), which look at the ground from the sensor arch for
visual-odometry evaluation against the simulation's ground truth - if the clone weight of
the 81 MB asset matters more than that, re-run the generator with a lower `--px-per-m` and replace
the asset.
`verify_ground_colormap.py` checks the output has no periodic repeat (FFT autocorrelation +
template matching, adapted from the same check used on `generate_terrain.py`'s heightfield); a
downsample-to-256px std, printed by the generator itself, checks there's no residual low-frequency
patchwork from mismatched per-frame exposure either.

## Ground terrain

The ground is a procedurally generated heightfield (`description/assets/lunar_hfield.png`, 1000x1000
px over the 20x20 m plane, ~2 cm cells) plus a scattered rock library, both built by
`description/generate_terrain.py` - an offline, seeded script (numpy/scipy/PIL only) whose output
is committed as ordinary assets; nothing is generated at sim load time. Re-run it (`--seed`
controls the layout) to regenerate; see the script's own docstring for the follow-up steps
(prettier on the two `*_generated.xml` includes, and copying its printed `<hfield>`/ground `<geom>`
size/pos values into `husky_scene.xml` if `elevation_z`/`z_min` change).

Craters are sampled from a truncated power-law size-frequency distribution (600 craters, diameters
0.05-2 m) stamped as a paraboloid bowl plus a raised, cosine-falloff rim, each referenced to its
own local pre-existing terrain height so later craters correctly cut across earlier rims instead of
summing unboundedly. Each crater's rim-to-floor relief is capped at 0.15 m, so the climb out of a crater (its bowl plus the one-cell lip at its rim) stays under the A300's 0.165 m wheel radius and the rover can drive out of one about its own size instead of rocking in it. A few octaves of Gaussian-blurred noise add gentle low-frequency undulation.
200 rocks (a 6-shape procedural mesh library, 8 discrete size buckets so many instances share a
handful of loaded meshes rather than each getting a unique one), each seated at most 0.10 m above the ground around it so the A300 rolls over it, are scattered across the plane,
excluded from a keep-out box around the Dead Reckon Square's footprint (`x` -1..3 m, `y` -1..3 m)
so the calibration recheck below isolates the heightfield's own effect rather than a wheel snagging
a rock.

VRAM: not directly measured on the target RTX 4060 8 GB (this repo's dev hardware differs and the
measurement tooling available couldn't attribute per-container GPU memory here) - accepted on an
analytical estimate instead. Two items dominate: the existing `shadowsize="8192"` shadow map
(~268 MB), and the 8241x8241 RGB ground colour map (~204 MB as held in `mjModel`, ~200-270 MB of
VRAM once uploaded, the upper end if the driver builds a full mipmap chain). The heightfield mesh
(~1M vertices) and the 48 small rock meshes add well under 100 MB combined. That puts the total
around 550-640 MB - still inside the 1 GB budget, but the colour map has spent most of the headroom
the earlier flat-plane scene had, so a second asset of this size would need the budget revisited.

## Camera mast and lidar sensors

The fixed `scene_camera` keeps its original position `-1 -5 5`, orientation and field of view.
A 4.9 m post, ground base, bracket and camera housing now make its support visible.
The post sits behind the optical center, clear of the overview image.

MujocoSystem publishes these topics at the xacro's `render_publish_rate`, now 30 Hz:

| Sensor | Topics | Frame |
| --- | --- | --- |
| Scene camera | `/scene_camera/color`, `/scene_camera/depth`, `/scene_camera/points`, `/scene_camera/camera_info` | `scene_camera_optical_frame` |
| Front lidar | `/lidar_front/points` | `lidar_front_optical_frame` |
| Front lidar scan | `/scan_front` (filtered: `/scan_front_filtered`) | `lidar_front_ROS` |
| Rear lidar | `/lidar_rear/points` | `lidar_rear_optical_frame` |
| Rear lidar scan | `/scan_rear` (filtered: `/scan_rear_filtered`) | `lidar_rear_ROS` |
| Rear arch camera | `/sensor_arch_rear_camera_mount/color`, `/sensor_arch_rear_camera_mount/camera_info` | `sensor_arch_rear_camera_mount_optical_frame` |

MujocoSystem renders every fixed camera on one shared cycle, so the achieved rate is
loop-wide rather than per-sensor. Re-measured live on the shared development host with the rear
arch camera in that loop, every image stream holds its configured 30 Hz - 30.00 Hz
`/sensor_arch_rear_camera_mount/color`, 29.97 Hz its `camera_info`,
30.03 Hz `/oakd_color/color`, 29.97 Hz `/scene_camera/color` - and both lidar clouds hold
`point_cloud_publish_rate`'s 10 Hz (10.00 Hz each). The comparable pre-split figures were about 7.2 Hz front
lidar, 6.0 Hz rear lidar and 5.6 Hz scene images against a configured 10 Hz; the
[ground rendering split](#ground-rendering-split) took a camera frame from 134 ms to 5.3 ms, which
is what makes the higher rate reachable. The configured rate is still a ceiling rather than a
guarantee. Both lidar clouds contain finite returns within the configured range.
At the starting pose, the rear scanner sees mostly open sky, so its cloud is sparse.

The lidar positions follow the vendored Clearpath A300 accessory mounts:

- Front: `enclosure_front_lidar_mount` in
  [`amp_enclosure.urdf.xacro`](../external_dependencies/clearpath_common/clearpath_platform_description/urdf/a300/attachments/amp_enclosure.urdf.xacro),
  at chassis coordinates `0.4 0 0.2708593`. A bracket offsets the scan center 50 mm forward
  and 50 mm up to `0.45 0 0.3208593`, looking along rover +X.
- Rear: `sensor_arch_lidar_mount` in
  [`amp_sensor_arch.urdf.xacro`](../external_dependencies/clearpath_common/clearpath_platform_description/urdf/a300/attachments/amp_sensor_arch.urdf.xacro).
  The arch attaches to `enclosure_antenna_mount`. The composed mount position is
  `-0.2728 0 0.7100193`; the scan center hangs 60 mm below it at
  `-0.2728 0 0.6500193`, looking along rover -X.

Each scanner uses a MuJoCo depth camera with `user="2 270 0.05 25"`, a 270-degree sweep
and range limits of 0.05 to 25 m. The renderer's near clip (`znear` times the model
extent, about 0.28 m) is the effective minimum range: anything closer, including the
housing caps, is not rendered. That figure holds only because `husky_scene.xml` pins
`<statistic extent="28.29">`. MuJoCo otherwise derives extent from the model's bounding volume, and
the 600 m far-field horizon inflates it to 849 m - which would push this minimum range from 0.28 m
to **8.49 m**, past most of the demo route and far beyond anything a 1.8 m square drives through.
Keep the pin whenever distant scenery is added. `fovy="70"` tiles the sweep into three renders within
the scene's 1280x720 offscreen buffer. `resolution="811 3"` selects 811 horizontal beams
and three vertical rows, but the upstream projection places the outer rows at plus and
minus 35 degrees, on the render image boundary, and drops them. Each cloud is therefore
effectively one horizontal scan line at the mount height. The camera's optical site flips
local Y and Z into ROS optical coordinates. The chassis and arch cause real
self-occlusion beyond the near clip. The housings have no collision or added mass,
preserving the existing lumped chassis dynamics.

This requires image-based lidar support in `picknik_mujoco_ros`, introduced by MoveIt Pro
PR 22320. The main runtime image's installed 10.2.0 package provides `THREE_D_LIDAR = 2`.
See the [MuJoCo configuration guide](https://docs.picknik.ai/how_to/configuration_tutorials/create_robot_sim_config/migrate_to_mujoco_config/)
for the camera user fields and `point_cloud_publish_rate`.

## Rover rear camera

One fixed RGB camera rides on the A300's rear sensor-arch camera mount. The arch's
front mount already carries the [OAK-D Pro](#cameras), so the rear mount was the one
remaining camera position the vendored platform actually declares; nothing here is at
a chosen vantage point.

The vendored arch xacro defines a mounting frame, not a sensor model or depth
capability. This simulation puts an ideal RealSense D435-like camera there, a
[Clearpath-supported option](https://docs.clearpathrobotics.com/docs/ros/config/yaml/sensors/cameras/#intel-realsense).
It uses 1280x720 pixels and a 42.5-degree vertical field of view, approximately 69
degrees horizontally, matching the D435's 720p color mode and its 69x42-degree color
FOV. The resolution is not independently tunable: `cameras.cpp`'s `extract_cameras()`
throws `Camera resolution mismatch` at hardware init for any non-lidar camera whose
resolution differs from `husky_scene.xml`'s `<global offwidth="1280" offheight="720">`,
which the scene camera already sets. Depth is off by default, as for the OAK-D stereo pair: nothing consumes it, and
rendering and publishing a depth image and point cloud nobody reads costs every tick.
To turn it on, delete `user="1"` from the camera in `husky_a300.xml`; the camera then
also publishes `/sensor_arch_rear_camera_mount/depth` and `/points`.

The mount chain comes from
[`amp_enclosure.urdf.xacro`, lines 59-64](../external_dependencies/clearpath_common/clearpath_platform_description/urdf/a300/attachments/amp_enclosure.urdf.xacro#L59-L64)
and [`amp_sensor_arch.urdf.xacro`, lines 105-110](../external_dependencies/clearpath_common/clearpath_platform_description/urdf/a300/attachments/amp_sensor_arch.urdf.xacro#L105-L110).
`husky_a300_mujoco.xacro` attaches the enclosure to `base_link` and the arch to
`enclosure_antenna_mount`, both with identity transforms. Composing the arch's
`-0.4028 0 0.4074593` translation with the rear camera mount's
`-0.09053483924399536 0 0.39093965966919125` gives:

| URDF mount / MJCF body and camera | Position relative to `chassis_link`, m | URDF roll, pitch, yaw, rad |
| --- | --- | --- |
| `sensor_arch_rear_camera_mount` | `-0.49333483924399535 0 0.7983989596691913` | `0 0.6021385919380436 3.14159` |

The camera looks backward and down by about 34.5 degrees, so it frames the near-field
terrain the rover has just driven over rather than the horizon. There is no additional
mount offset. The optical site is named `<mount>_optical_frame`, with ROS optical axes
+X right, +Y down, +Z forward. Robot state publisher owns the existing URDF mount frame
(`husky_a300_mujoco.xacro` already instantiates the arch macro, so
`sensor_arch_rear_camera_mount` exists as a link); MujocoSystem publishes the optical
site.

The camera declares `user="1"` (images only) and publishes two topics at
`render_publish_rate` (no `<sensor>` block is needed in `husky_a300_mujoco.xacro`;
`extract_cameras()` enumerates every fixed-mode MJCF camera).

| RGB image | CameraInfo |
| --- | --- |
| `/sensor_arch_rear_camera_mount/color` | `/sensor_arch_rear_camera_mount/camera_info` |

`description/validate_and_render.py` checks camera/optical-site alignment and adds the
rear view to its labelled sensor sheet at its published aspect ratio. The camera body
has no geometry, mass or joints, so the existing chassis dynamics and keyframe DOF count
are preserved.

## Landmark rocks

Lunar rocks are impact ejecta: angular, flat-faced blocks, mostly small, partly buried. `description/generate_landmarks.py` builds seven such meshes (convex hulls of fractured point clouds, two of them weathered to sub-rounded) and scatters 40 of them at random over the cratered centre, with power-law sizes and a short blocky rim around a fresh 1.2 m crater south-east of the start. It also places a large fractured block in the south of the band, standing in for a small mesa, and seven blocks around the band: a differently shaped pair in each of the north-west and south-west corners, single blocks in the north-east and on the east side, and a wide slab in the north band. Everything is committed, like the terrain; nothing is generated at runtime.

The rocks double as lidar landmarks, and each is one of two kinds. Rocks up to 0.10 m above the ground under them are low enough for the A300 to roll over (its belly is 0.136 m up); the lidars do not see them, as with most real rocks. Every taller rock reaches the front lidar plane (0.457 m) by at least 0.1 m and keeps its top at least 0.1 m from the rear one (0.786 m), so pitch does not make it flicker in and out of a scan, and nothing stands where the rover would stall on it unseen: 18 of the scattered rocks are of this kind. The generator scales each mesh so the height it chooses is what stands above the ground under its centre, checks that height from every side of the rock so a slope does not tip it into a scan plane's margin, and seats the base below the ground all round so no edge floats. The hand-placed blocks stay inside the edge berm, reaching at most its foot. `test_husky_mujoco_geometry.py` checks every committed rock against both rules and for a buried base. Rocks too tall to roll over stay at least 1.2 m from each other and from the base, so the field stays drivable, and the Dead Reckon Square, the spawn and the integration test's Nav2 goal are kept clear. See `description/landmarks_assets_generated.xml`, `description/landmarks_geoms_generated.xml` and [`landmarks_provenance.txt`](description/assets/landmarks_provenance.txt) for scales, placements and how the assets were made.

`description/validate_and_render.py` checks the compiled camera/site transforms, the
lidar tiling derived from the compiled camera parameters, and the front central render's
axial depth. Radial ranges are checked separately in live point clouds. It also records chassis
positions and turns during the demo square and rejects any landmark rock contact. The recorded square result is
1.3842 m closure error and turns of 114.26, 106.65, 94.33 and 104.56 degrees on the current
terrain. These are an open-loop baseline, not a claim of accurate square tracking. The open-loop route is sensitive to any change in the rover's mass model: the 1 g IMU body alone moves the closure error from 0.63 m to 1.28 m, and requantising the 8-bit heightmap (under 1 mm per sample) moves it by 0.1 m.

`validate_and_render.py` replays the square open-loop, with fixed wheel commands and durations, as a physics regression. The `Dead Reckon Square` objective instead dead reckons: the `DriveDistance` and `TurnInPlace` Behaviors (`lunar_sim_behaviors`) drive each 1.8 m side and turn each 90 deg corner until the EKF's odometry (wheel odometry and the IMU, with no external reference) has measured it. In three live runs on an idle host, odometry closed the square to within 0.02-0.03 m and 0.8-1.2 deg, and MuJoCo ground truth to 0.62-0.67 m and 0.9-1.3 deg; the difference is the dead-reckoning drift. The open-loop replay closes to 1.38 m.

![Labelled views of the camera mast, lidar mounts, landmark rocks and the rover's rear camera view](description/assets/sensor_sheet.png)

## Drivable band

The cratered centre is 20x20 m. Around it, a 5 m band takes the drivable area to 30x30 m while the centre keeps its layout, so the keyframe spawn point and the rock keep-out box stay where they were. `description/generate_band_terrain.py` builds the band with `generate_terrain.py`'s own recipe (its noise octaves, crater profile and size-frequency distribution, at the same density) and commits it as four 2 cm collision strips (`assets/lunar_band_<side>.png`, group 3) and eight visual strips (`assets/lunar_band_<side>_visual.png`) drawn at the centre visual twin's 5.7 cm pitch, plus a pair for the access road below.

- **At 10 m** the band's edge rows are resampled from the centre's and it hands over to its own terrain over 0.6 m, with the rim low-passed first so a crater cut by the edge is not extruded outward. The eight centre craters the edge cuts are finished on the band side: the script replays `generate_terrain.py`'s seed through that script's own crater stamping, and refuses to run if the replay no longer reproduces `lunar_hfield.png` exactly. The visual strips share the centre visual mesh's vertices and heights along the edge and are built from the same low-passed data. Across each edge, 2 cm steps measure a median 0.05-0.06 cm drawn and driven, and `test_husky_mujoco_geometry.py` checks each strip's edge row against the centre's rim.
- **At 15 m** the band rises into a regolith berm over its last 2 m and falls back to the far horizon's height at the edge. Its crest stands 0.62 m above the ground at its foot, the rocks' rule applied to the edge: the front lidar plane sees it with 0.1 m to spare and the rear one clears it by 0.1 m, so the costmaps see where the drivable ground ends and the rover cannot climb over it. Its inner face climbs to the crest within 0.4 m, so the front lidar sees it 0.28 m past its foot: a gentler face leaves a strip beside blocks near the edge that the costmaps call free, and the rover wedges in it. Where nothing stands within a lane of it, the foot wanders up to 0.6 m outward over 3-8 m wavelengths, so each 30 m side gives scan matching distinct segments to lock onto rather than one straight wall; beside blocks and buildings near the edge it stays put, so their narrow gaps stay closed. `generate_band_terrain.py` derives that height from the lidar mounts in `husky_a300.xml` and refuses to write a berm outside it. `generate_far_terrain.py` keeps the far horizon hidden under the band and has it meet the berm's foot.
- **A way out.** A man-made berm would not be a closed ring, so it has a 3 m opening on the north edge at world x = -4.5, by the habitat. Through it an access road runs out to 19 m between side walls built to the berm's rule (`assets/lunar_band_road.png` and its visual strip). At 19 m each wall ends in a face as steep as the berm's inner face, so the front lidar sees the end, and over its last metre the road meets the far horizon's ground, which collides, so the rover can drive on out. Nothing in the scene stops the rover past the road's end; the far horizon runs to ±300 m. `ROAD_X_M`, `ROAD_HALF_M` and `ROAD_END_M` in `generate_far_terrain.py` set the road, because the far horizon has to hide under it too.

The heightmaps are 8-bit, which is what MuJoCo 3.6 keeps per sample whatever the PNG's depth.

Regenerate in this order, since each step reads the one before: `generate_terrain.py`, `generate_visual_terrain.py`, `generate_far_terrain.py`, `generate_band_terrain.py`, the band bodies' datums in `moon_base_geoms.xml` (by hand; `validate_moon_base.py` checks them), then `generate_landmarks.py`. Run `pre-commit run prettier` on the XML they write. `generate_band_terrain.py` rewrites the `BAND HFIELDS` block in `husky_scene.xml` itself, because MuJoCo resolves an `<hfield>` file inside an `<include>` against the include's directory and then prefixes `meshdir`, which breaks loading the scene by a relative path.

On an idle host (GTX 1080 Ti, mean of three runs), the band and the new landmarks took the front camera from 2.35 to 3.02 ms per frame and the scene camera from 3.06 to 3.69 ms, physics from 95 to 99 us per step, and added 28 MiB of GPU memory.

## Ground rendering split

MuJoCo renders and collides the *same* `<hfield>` mesh, and the driven terrain's 1000x1000 grid is
2.0M triangles rasterized twice per camera pass (image, then shadow map). That measured 134 ms per
camera frame on a GTX 1080 Ti, holding the Desktop App's camera panes near 2.5 fps over three
cameras - too choppy to record.

The driven field is not the thing to reduce: its resolution is what the Dead Reckon Square's
closure error is calibrated against, and rendering a 350x350 collision surface moved that error
from 0.6331 m to **1.8232 m**. So it keeps full resolution and sits in **geom group 3**, which
MuJoCo's default visualization options exclude from rendering, while `ground_visual` draws a
downsampled twin from `description/generate_visual_terrain.py`. Same split the chassis already uses
for `chassis_collision` vs `chassis_visual`.

| | settled spawn height | closure error | render/frame |
| --- | --- | --- | --- |
| before | 0.14612 | 0.6331 m | 134 ms |
| after | 0.14612 | 0.6331 m | **5.3 ms** |

Physics is bit-identical; the rendered images differ by a mean of 1.32/255.

### What this affects: anything that senses by rendering

The visible ground is no longer exactly the collided ground. Height error between the two is mean
0.49 mm and p99 4.5 mm, rising to 26.9 mm at the sharpest crater rims inside the demo route (53.8 mm
anywhere on the field). So any sensor that measures the *rendered* surface reads the twin, not the
surface the wheels contact:

| Sensor path | Surface it measures | Affected |
| --- | --- | --- |
| RGB and depth cameras, point clouds | group 2 twin (`mjv_defaultOption` enables groups 0-2) | Yes, within the error above |
| `lidar_front` / `lidar_rear`, and any image-based lidar (`user="2 ..."`) | Same render path, so the twin | Yes, same error |
| Native `<rangefinder>` sensors | **Both** surfaces - MuJoCo's sensor code raycasts with `geomgroup=NULL`, so group 3 is included and the nearer surface wins | Yes, and inconsistently |

Collision masks do not exclude a geom from raycasts, only from contact generation, which is why the
rangefinder row differs from the rest. This config's own lidars are depth cameras, not
`<rangefinder>` sensors, so they land in the second row and stay consistent with every other camera;
the mixed-surface case does not arise as things stand.

For image-based visual odometry none of this matters: both stereo cameras see the same surface, so
the pair stays self-consistent, and VO estimates camera ego-motion rather than terrain shape. It
would matter if something compares sensed geometry against contact physics - "the depth image puts
the ground here, the wheel contacted there" - where the disagreement can reach ~27 mm on a rim.

Three ways out if it ever does, in increasing cost: route the sensor through the depth-camera path
so it at least agrees with the cameras; raise the twin's resolution (500x500 measured 33 ms/frame,
still ~15 fps across two cameras, and roughly quarters the error); or drop the split entirely, which
is deleting one `<hfield>`, one `<geom>` and moving the driven geom back to a rendered group.

## Sky and far horizon

The skybox is a star field (`description/assets/lunar_starfield.png`), built offline by
`description/generate_starfield.py` and committed like the ground assets. It replaces the earlier
`builtin="gradient"` skybox, which rendered as featureless near-black - MuJoCo's builtin skyboxes
cannot draw stars. Stars are sampled uniformly on the sphere, given power-law magnitudes and a
blackbody-ish colour ramp, then projected onto the six faces of a cube-map atlas; sampling on the
sphere and projecting afterwards is what keeps density even and stars continuous across the cube
seams instead of six unrelated fields that repeat visibly as the camera pans. `gridsize`/`gridlayout`
in `husky_scene.xml` must match the script's `ATLAS_ROWS`/`ATLAS_COLS`/`GRID_LAYOUT`, which it
prints on every run.

Brightness is deliberately not photometric. A camera exposed for sunlit regolith would show no
stars at all - the reason Apollo surface photographs have none - so a visible field is an artistic
choice from the outset, and the magnitude range stops well short of the naked-eye limit because
sub-pixel stars are the first thing video compression discards.

Beyond the driven terrain, `description/assets/lunar_far_hfield.png` (from `description/generate_far_terrain.py`) supplies the horizon: rolling relief and a modulated ridge band out to 300 m. It collides, so the rover can drive out onto it by the access road, and it stays under the drivable surface everywhere else. That separation is the point: the keyframe spawn elevation, the rock keep-out box, the Dead Reckon Square calibration and the shadow frustum margin are all derived from the driven terrain's 10 m half-extents, so growing *that* field to reach a horizon would invalidate all four.

Two constraints shape it:

- **It has to meet the drivable terrain's edge, not merely sit beyond it.** From the OAK-D's mount height the [drivable band](#drivable-band)'s 15 m edge berm already is the visible horizon, a few degrees below eye level. Distant ridges with void between them and that edge render as a black band of sky *below* the horizon line. So the field is held under the drivable surface inside the footprint, ramped up to meet the berm's outer foot, and only then allowed to roll.
- **The join follows a square, not a circle.** The drivable terrain is a 30x30 m square whose corners reach 21.2 m out, plus the north access road, so the profile is keyed on depth into that footprint: Chebyshev distance `max(|x|, |y|)` for the square, stretched over the road. A radial profile lifts the far field at 15 m in every direction, including straight up through those corners.

Ridge height is set by how much sky it may take, not by how dramatic it can be: the camera's
half-FOV is ~25 deg, and at 42 m the skyline reached 12 deg above eye level and closed off the sky
the stars sit in. 18 m puts it near 5 deg. The generator prints that angle on every run - it, not
the metre figure, is the number being tuned.

`husky_scene.xml` pins `<statistic extent="28.29" />` because of this field. MuJoCo otherwise
derives `stat.extent` from the model's bounding volume and scales the camera near plane, far plane
and shadow frustum by it; a 600 m-wide asset would drive it from 28.3 m to several hundred, pushing
the near plane past the robot's own camera mount and stretching the shadow frustum by the same
factor at unchanged `shadowsize`. Pinning it keeps every extent-derived quantity at the figure the
rest of the scene was tuned against. Re-measure it if the robot, driven terrain or moon base
changes size - not if the far field does.

## Lighting and shadows

A single directional light at ~28 deg elevation in the `default` keyframe, casting the long hard
shadows an airless scene is recognised by. Other keyframes pose the same light for the
[lighting setups](#lighting-setups). An earlier revision held the sun near 74 deg because a lower angle was found to
speckle: MuJoCo's shadow mapping has no slope-scaled bias, and the self-shadowing bias broke down
at grazing viewing angles. That does not reproduce on the current scene - re-measured at 28 deg
from both `chase_camera` and `oakd_color`, at the spawn pose and at the square's far corner, the
ground is clean. The earlier finding was against that revision's flat ground plane; the cratered
heightfield that replaced it does not present the same uniformly grazing surface.

`shadowclip` is `0.6`, down from `5.0`. The frustum is `stat.extent * shadowclip` with
`shadowsize="8192"` texels spread across it, so this value sets texel pitch directly. A directional light's shadow map is centred on the light's `pos`, which sits back along `dir` at (-14.73, -6.38, 8.35) so that the map covers the whole 30x30 m drivable area. The values below were measured on the 20x20 m centre:

| `shadowclip` | frustum | texel | shadow-boundary roughness | |
| --- | --- | --- | --- | --- |
| 5.0 | 141.4 m | 34.5 mm | 32.20 | visibly sawtoothed edges |
| 1.5 | 42.4 m | 10.4 mm | 29.72 | |
| 0.6 | 17.0 m | 4.1 mm | **28.94** | smoothest, full coverage |
| 0.3 | 8.5 m | 2.1 mm | 32.29 | frustum no longer covers the centre; shadows clip |

Tightening also *recovers* shadow rather than losing it: 0.6 resolves ~3% more shadowed pixels than
5.0 from `scene_camera` and `chase_camera`, and ~16% more from `oakd_color`. The coarse frustum was
dropping shadow detail.

> **If you re-measure this:** `mujoco.Renderer` bakes visual settings into its context when it is
> constructed. Assigning `model.vis.map.shadowclip` on an already-built `Renderer` changes nothing
> and produces pixel-identical renders - which reads convincingly as "shadowclip has no effect".
> Edit the XML and reload the model, or build a fresh `Renderer` per value.

### Shadows and visual odometry

The shadows are not only cosmetic. On a low-texture regolith surface they are a main source of
trackable features, and two properties make them usable as such - both load-bearing rather than
incidental:

- **The light is directional and fixed**, so its shadows are static world features rather than a
  function of where the robot is. Animating the sun for a nicer video would break this.
- **The robot's own shadow stays out of the OAK-D's frame.** A self-shadow moves rigidly with the
  camera, so it injects features that appear stationary in image space - a classic VO confound. At
  this mount height and `fovy` the ground only enters frame about 2 m ahead, past where the
  self-shadow falls. This holds for the `default` sun only: the `persistent_shadow` setup's 12 deg
  sun behind the base throws the self-shadow into the lower part of the frame.

Measured across the square's four headings by differencing renders with `castshadow` on and off,
shadowed pixels in `oakd_color` run from 0.3% of frame (heading 0) to 5.3% (heading 90), all cast
by the moon base structures and scattered rocks, with no self-shadow contribution. Note the 17x
swing: shadow-derived feature availability is strongly heading-dependent around the square, which
is worth controlling for when comparing VO runs leg to leg.

One caveat not yet resolved: `<headlight diffuse="0.4 0.4 0.4">` is camera-attached, so surface
brightness shifts as the camera moves. That violates the brightness-constancy assumption direct and
semi-direct VO methods rely on, and has no counterpart on a real rover without lamps. Lowering it
is physically more honest for an airless body - the only real fill is regolith interreflection - but
it would leave shadowed regions near-black and featureless. Left as-is pending a decision on which
matters more to VO evaluation.

### Lighting setups

The sun is the `sun` mocap body, so a keyframe chooses where it is. Six keyframes in
`description/husky_scene.xml` set up lighting conditions for the lighting-hazard input; `default`
keeps the original sun and renders identically to the fixed light it replaced. Every setup
spawns the base exactly where `default` does, because the launch anchors the `map` frame at the
spawn pose of the keyframe `mujoco_keyframe` names, and the saved map and filter masks are drawn
in that frame. Each drive turns in place to its heading first.

| Keyframe | Sun | Drive from the spawn | What the drive shows |
| --- | --- | --- | --- |
| `up_sun` | 8 deg up, ahead of the drive | Turn to 60 deg, then 6.0 m | The sun disk stays in `oakd_color`'s view and clips (about 570 px at 1280x720). |
| `shadow_boundary` | 12 deg up, north-west | Turn to 30 deg, then 7.5 m | About 3 m of lit ground, then the moon base habitat's long shadow. |
| `persistent_shadow` | 12 deg up, behind the drive | Turn to 313 deg, then 3.0 m | The fresh crater's floor stays in shadow, at intensity 40 or less of 255 in `oakd_color`. |
| `high_sun` | 70 deg up | Turn to 30 deg, then 7.5 m | Short shadows: at least 95% of the ground and of the drive is lit. |
| `grazing_sun` | 6 deg up, north-west | Turn to 30 deg, then 7.5 m | Long shadows: at most half of the ground is lit, about a third in practice. |
| `no_sun` | Below the horizon | Turn to 30 deg, then 7.5 m | No sunlit ground; only the camera headlight, standing in for a rover lamp, lights it, at 80 or less of 255 in `oakd_color`. |

`description/lighting_setups.yaml` holds the drive headings and lengths and each setup's threshold, and
`test/test_lighting_setups.py` checks every row above by posing the base along the drive and
rendering offscreen.

The Runtime renders camera images without shadows unless `camera_shadows` is `true` in
`config/config.yaml`'s `urdf_params`, and `shadow_boundary` and `persistent_shadow` show nothing
without them. It is off by default because it slows every rendered sensor, and the lidars are
rendered too. Measured on an Intel UHD 770, a render tick takes about 0.34 s instead of 0.033 s:
`oakd_color` drops from about 13 Hz to 3-5 Hz and both lidars to about 2.4 Hz. At that scan
rate `beluga_amcl`'s `map` -> `odom` transform lags, and Nav2 aborts goals with `Unable to
transform goal pose into costmap frame`, so drive the shadow setups without Nav2 on such a GPU.
`up_sun` does not need it. Restart the Runtime after changing it. The offscreen checks below
always render shadows.

To use a setup, set `mujoco_keyframe` in `config/config.yaml` to its name before launch, or reset
a running simulation to it:

```bash
ros2 service call /mujoco_system/reset_keyframe moveit_pro_internal_msgs/srv/ResetMujocoKeyframe "{keyframe_name: up_sun}"
```

The `ResetMujocoKeyframe` Behavior does the same from an Objective. Unlike the stock
`Reset MuJoCo Sim` Objective, neither deactivates the controllers around the reset, so stop any
drive or navigation first. Like any reset, it does not reset the EKF; see [Navigation](#navigation)
before navigating afterwards. The Desktop App's **Reset Simulation** control runs `Reset MuJoCo
Sim`, which always returns to `default`.

`description/lighting_ground_truth.py` writes a setup's ground-truth lit and shadow cells by
ray-casting the sun direction from the drawn ground with `mj_ray`, ignoring the rover. Cells under
a rock or a structure are not ground, though those geoms still cast shadows. On the ground cells
the result agrees with the rendered shadows on 98.5% to 99.4% in every setup.

```bash
python3 description/lighting_ground_truth.py shadow_boundary --output /tmp/shadow_boundary
python3 description/lighting_ground_truth.py up_sun --camera oakd_color --output /tmp/up_sun
```

The first writes `/tmp/shadow_boundary.png` (255 lit, 0 shadow, 128 no ground, such as under a
rock; image row 0 at maximum y) and `/tmp/shadow_boundary.json` with the grid geometry and sun pose. `--camera` also
writes that camera's image-space mask of the sun disk at the setup's spawn.

Limits of these setups:

- **No saturated ground.** MuJoCo shades with a diffuse `n.l` term and has no exposure, glare or
  forward-scattering model. Driving toward a low sun darkens the ground the camera sees, so no sun
  pose clips it. The up-sun setup's clipped pixels come from the `sun_disk` body, an emissive
  2 deg disk 400 m out along the sun direction, about four times the real sun's size so the
  camera resolves enough clipped pixels. Its saturated region is the disk's image-space mask, not
  ground cells. White moon base modules also clip in every setup, `default` included.
- **No polar sun.** A south-polar sun sits within about 2 deg of the horizon. Below about 5 deg,
  the berm and the far horizon shadow the whole drivable area, but they lie outside the shadow
  map's 17 m frustum (see `shadowclip` above), so the cameras would show lit ground that the
  ground truth calls shadow. `grazing_sun`, at 6 deg, is the lowest sun this scene renders faithfully.
- **No sun is a light pointed up.** A keyframe cannot switch the light off, so `no_sun` aims it
  straight up. It then lights only downward-facing surfaces, such as the underside of an
  overhang, which the rover's cameras rarely see.
- **Not photometric.** The camera-attached headlight lights shadowed ground too, so shadow is not
  black, and results do not transfer directly to real lunar lighting.
- **The OpenGL renderer only.** `nyx_camera_node` mirrors the simulation from
  `/mujoco/qpos_stamped`, which carries no mocap poses, so it draws every setup with the default
  sun.

## Cameras

| Camera | Mode | Streamed | Purpose |
| --- | --- | --- | --- |
| `oakd_color` | fixed | yes | Robot's forward view from the sensor arch - the operator-facing shot |
| `oakd_left` / `oakd_right` | fixed | only with `enable_vo: true` in `config/config.yaml` | Mono stereo pair for visual odometry; images only (`user="1"`), no depth or points |
| `sensor_arch_rear_camera_mount` | fixed | yes | Rear view from the arch, pitched down at the terrain just crossed - see [Rover rear camera](#rover-rear-camera) |
| `scene_camera` | fixed | yes | World-fixed overview of the Dead Reckon Square |
| `lidar_front` / `lidar_rear` | fixed | yes | Image-based lidars (`user="2 ..."`), published as point clouds |
| `chase_camera` | targetbody | no | Render-only chase shot used by `validate_and_render.py` |

`chase_camera` cannot be streamed, and no fixed camera can replace it: `MujocoSystem` publishes
only `mjCAMLIGHT_FIXED` cameras (`cameras.cpp`, `extract_cameras`), so a `targetbody` camera is
never advertised however the render rate is set, and a fixed camera cannot follow the robot. A
third-person stream therefore has to be a fixed pose framed on the route, which is worth adding
only when something actually consumes it - each streamed camera costs a render pass per tick.

The OAK-D Pro sits on the real A300 Observer arch's own front camera mount rather than at a chosen
vantage point: `clearpath_platform_description`'s `amp_sensor_arch.urdf.xacro` declares
`${name}_front_camera_mount` ("front-facing camera suspended under sensor arch") at
`(0.0775, 0, 0.40896)` from the arch link, and the arch sits at `(-0.4028, 0, 0.4074593)` from
`chassis_link`. Composing the two puts the optical plane at `x=-0.3253, z=0.8164193` - behind the
deck, looking forward across it, with a horizontal optical axis because the upstream mount is
`rpy=0`. `test_husky_mujoco_geometry.py` cross-checks that composition against the vendored xacro,
so if Clearpath moves the mount the test fails rather than leaving the config quietly describing a
camera the real robot does not have there.

`fovy` and the 0.075 m stereo baseline are the OAK-D Pro profile hangar_sim's forward stereo pair
also uses, reused verbatim so captures from the two configs stay comparable for visual-odometry
work. The housing is primitive geoms rather than upstream's `oakd_pro.dae`: it is
visual only, and every geom stays at or behind the optical plane because group 2 is what MuJoCo's
offscreen pass renders, so anything in front of the optical centres would occlude all three camera
images. A regression test pins that margin.

The stereo pair is gated behind `enable_vo` (default off), matching hangar_sim, because leaving it on puts image topics nobody can use in the operator's camera picker. `oakd_color` is never gated.

With `enable_vo` on, `picknik_mujoco_ros` publishes the pair as rectified stereo for visual odometry: mono8 `/oakd/{left,right}/image_rect` and `/oakd/{left,right}/camera_info`, sharing one stamp per frame pair, with the baseline in the right `camera_info`'s `P[3]`. The `oakd_stereo` `<sensor>` block in `description/husky_a300_mujoco.xacro` declares the pair.

### Native stereo visual odometry observer

#### Hardware and GPU setup

A GPU-enabled MoveIt Pro Runtime is a container with the CUDA inference libraries, access to the host NVIDIA GPU through NVIDIA Container Toolkit, and VO explicitly configured to use `device=cuda`. Installing a GPU or running a CUDA-labelled image alone does not select GPU inference: native VO defaults to `device=cpu`. Verify the selected provider for both ALIKED and LightGlue; a requested CUDA run that cannot use CUDA must fail rather than silently fall back to CPU.

**CUDA compatibility is not the same as live VO performance.** This version's Ubuntu 24.04 / ROS 2 Jazzy GPU images use CUDA 13.2. NVIDIA removed Maxwell, Pascal, and Volta compilation/library support starting with [CUDA 13.0](https://docs.nvidia.com/cuda/archive/13.0.0/cuda-toolkit-release-notes/index.html#deprecated-architectures), so Turing (compute capability 7.5) or newer is a necessary architecture floor for this CUDA 13 stack, not a sufficient performance guarantee. NVIDIA lists the [GTX 1080 Ti as compute capability 6.1](https://developer.nvidia.com/cuda/gpus/legacy), below that floor, and the [RTX 3050 as 8.6](https://developer.nvidia.com/cuda/gpus), above it. The GTX 1080 Ti is therefore outside this stack's supported architecture range. No 1080 Ti benchmark was run for this Objective. A different CUDA 12 stack would need separate compatibility and runtime qualification; it is not provided by this example.

**Minimum performant GPU and VRAM for this Objective: not established.** A Thor run completed the
full Objective with CUDA ALIKED/LightGlue at about 4.5 Hz and met the trajectory, coverage, gap,
lifecycle, and cancellation gates. That result qualifies the tested configuration; it does not set
a product throughput minimum or qualify an RTX 3050. Follow-up: evaluate the previously benchmarked
TensorRT FP32/TF32 ALIKED path in the native runtime, rechecking accuracy and lifecycle.

VO models are **not included or downloaded by this public workspace**. Obtain an authorized
1024x576 ALIKED/LightGlue bundle separately and mount the whole bundle into the Runtime; its
manifest and model files must remain together. Public model downloads are not yet available.
Do not add the private model repository as a workspace submodule.

Set `enable_vo: true`, choose `vo_device: "cpu"` or `vo_device: "cuda"`, and set
`vo_bundle_manifest` to the manifest's absolute path **inside the Runtime** in
`config/config.yaml`. Rebuild `lunar_sim`, then restart the Runtime. An explicit
`LUNAR_SIM_VO_BUNDLE_MANIFEST` Runtime-environment value overrides that manifest path.
Enabling VO without a valid manifest path fails with setup instructions instead of downloading
models or starting an incomplete observer. The default remains `enable_vo: false` with `vo_device: "cpu"`, so ordinary lunar startup
has no VO inference cost and CPU remains available when explicitly enabled. A CUDA request is passed
to the native launch as `device=cuda`; the native runtime faults if either graph is served by a
different provider rather than falling back to CPU.

Optional Runtime-environment overrides are `LUNAR_SIM_ENABLE_VO=1`, `LUNAR_SIM_VO_DEVICE=cpu` or `cuda`, and `LUNAR_SIM_VO_BUNDLE_MANIFEST=/absolute/container/path/to/manifest.yaml`. They override the corresponding configuration values when the Runtime starts; exporting them only in the measurement terminal does not reconfigure a running Runtime.
The persistent-driver launch includes MoveIt Pro's installed `stereo_visual_odometry.launch.py` in
its own component container with the 1024x576 ALIKED/LightGlue bundle, the
`/oakd/{left,right}` rectified streams, physical frame `oakd_left_optical_frame`, and
`autostart=false`. Confirm the runtime log identifies CUDA for both ALIKED and LightGlue before
accepting a GPU result.

The runnable `VO Estimation Run` Objective stops any stale session, resets the VO
origin, starts and waits for tracking, and reuses `Dead Reckon Square`. It rejects a runtime that is
not running, tracking loss, or a reinitialization. Its `Finally` branch requests STOP after normal
completion or while the tree is being halted. STOP cleanup is best-effort within the 70-second
halt bound; its 65-second response timeout does not guarantee completion behind an arbitrarily
slow or stuck START callback. Timing out or halting the START client does not cancel the
server-side model load. The reused `DriveDistance` and `TurnInPlace` Behaviors continue to control
the rover from wheel/IMU odometry. VO is an independent observer and publishes no TF.

The Objective estimates and publishes camera motion while monitoring tracking; it does not visualize or save the VO trajectory, calculate drift, or use VO to control the rover. Its success result indicates that the route and tracking checks passed, not that the estimate met an accuracy threshold. Separate optional scripts under [`test/vo_measurement/`](test/vo_measurement/README.md) measure the published VO result against same-run MuJoCo ground truth. Run `measure_vo_square.py` in the existing Runtime's ROS environment, run the Objective in the Desktop App, then press Enter in the measurement terminal after completion. The recorder uses a source-stamped camera-mounting transform and prints metrics without starting or controlling the Runtime; pytest is not required. Ground truth is labelled `mj_world -> chassis_link`; its twist is not scored.

Both camera trajectories are anchored at that same first VO timestamp. The scorer interpolates
truth by source stamp with at most 0.05 s nearest-sample separation and performs no scale, rotation,
or translation fit beyond the common initial-pose anchor. It rejects non-finite, duplicate, or
backward stamps, pose discontinuities/resets, and missing truth brackets instead of sorting,
dropping, or joining segments.

The functional example qualification criteria are:

- at least 40 VO poses, 5.5 m of physical-camera path, and 4.5 rad of accumulated rotation;
- ATE RMSE at most 0.35 m, position-error p95 at most 0.60 m, final drift at most 0.45 m, and
  orientation RMSE at most 15 degrees;
- maximum output, leading, and trailing gaps of 0.50 s, with no consecutive VO step above 0.75 m
  or 1.0 rad.

The scorer always reports output rate, but rate is not a functional acceptance threshold: this
observer does not control the rover, and no product minimum has been specified. The other limits
require most of the 7.2 m chassis route and all four turns while rejecting truncated, geometrically
wrong, discontinuous, or stale trajectories. They are declared in
`test/vo_measurement/trajectory_metrics.py`. Synthetic tests verify the scoring logic, not live VO performance. Redirect the recorder's JSON output to a file to retain metrics.

Record host load and simulator real-time factor beside a qualification result: CPU replay accuracy
is not evidence of live throughput. Keep `use_sim_time` false for live runs because this simulator
publishes no `/clock`.

This flow is map-independent. `map -> odom` and the existing EKF/Nav2 chain are unchanged; VO is
not fed into the EKF, does not own a TF edge, and does not require a SLAM map or AMCL.

## Roadmap

This is layer 2 (procedural crater heightfield + scattered rocks) of a lunar-environment stack,
built on layer 1's MuJoCo migration, with [moon base structures](#moon-base) and [landmark rocks](#landmark-rocks) for lidar localization, on a [30x30 m drivable area](#drivable-band).
For the shipped saved map and opt-in map-based localization, see [Navigation](#navigation).

## Moon base

Ten static bodies are spread over the field rather than set in a line. North of the Dead Reckon Square's far corner are a cylindrical habitat with a side airlock and radiator, its door turned toward the start area; a small lander on a landing pad; a vertical solar mast; and a stack of cargo containers. The habitat is centred at world x = -2, y = 6.6 m, with the mast and cargo west of it and the lander east. Out in the [drivable band](#drivable-band) are a tilted solar array (north-west), an antenna mast with an equipment shelter (east), a fission surface power unit with two radiator wings (west), a logistics module on skids (south), and a pressurized-rover shelter (south-east). Each structure has solid geometry at both lidar scan heights. The base's collision
geometry is also its visible geometry, all in rendered group 1, for future lidar
and camera localization landmarks and navigation obstacles.

The structures rest on the committed terrain, with buried supports, and leave at least 2 m of clearance around the route's far corner.

The two include fragments are `description/moon_base_assets.xml` and
`description/moon_base_geoms.xml`. All new geometry uses simple MuJoCo shapes and
untextured materials with approximate albedo. See
[moon base provenance and placement](description/moon_base_provenance.md) for
coordinates, ground-height sampling, and the material limitations.

[Validation results and labelled renders](docs/moon_base_validation.md) record the
unchanged square closure and turn measurements, clearance checks, and sensor rays.
`description/validate_moon_base.py` reproduces those checks and the render sheet
after running the existing `validate_and_render.py`.

## Frames

The ground-contact frame is **`footprint`**, not `base_footprint`. The EKF publishes `odom` -> `footprint` (`platform_velocity_controller` reports its odometry in the same frames but leaves the TF to the EKF), and anything consuming a REP-105 ground frame - TF consumers, Nav2, the controller's own `base_frame_id` - must use `footprint`.

The vendored description also publishes a `base_footprint` link, but upstream's
`base_footprint_joint` places it 0.30 m above the ground plane rather than on it, so it is unused
here. The correction lives in `description/husky_a300_mujoco.xacro`, which adds `footprint` as
`base_link`'s parent at the FK-measured offset (0.13597 m below `base_link`) while keeping the
vendored package byte-identical to upstream. The correction can't reuse the name `base_footprint`
- URDF requires unique link names, and `check_urdf` rejects the duplicate - hence the
otherwise-unconventional `footprint` name.

The 3D Visualizer's fixed frame is `map`, set by `config/frontend_settings.yaml`'s `referenceFrame` to override the frontend's `world` default, which this tree does not have. The chain above the base is `mj_world` -> `map` -> `odom` -> `footprint`: `launch/sim/robot_drivers_to_persist_sim.launch.py` publishes `mj_world` -> `map` at the `default` keyframe's spawn pose (read from `husky_scene.xml`, so map poses match MuJoCo ground truth). `slam_toolbox` publishes `map` -> `odom` while mapping, `beluga_amcl` publishes it during map-based localization, and the launch file publishes a static identity when both are off. The world-fixed `scene_camera_optical_frame` resolves through `mj_world`. MujocoSystem's `publish_mj_world_tf` is off so it does not give `odom` a second parent.

## Navigation

`launch/sim/robot_drivers_to_persist_sim.launch.py` runs with the persistent drivers (`config.yaml`'s `additional_driver_launch_file`): laser filters on both scans, the robot_localization EKF, and Nav2 (MPPI controller, NavFn planner) in one component container. The `Navigate to Clicked Point` objective plans to a position and heading set with the planar pose picker, waits for path approval, and follows the path; `Navigate to Clicked Point with Replanning` hands the goal to Nav2's replanning-and-recovery tree instead, which replans as the costmaps change. `Navigate Queued Waypoints` collects several goals with the same picker, then plans, approves, and follows each leg in order through the Core `Navigate Planar Waypoints` Subtree. The picker places goals where the cursor ray meets the `map` z=0 plane, not the terrain surface. On raised or sunken ground the goal lands short of or past the point under the cursor, by about the terrain height divided by the tangent of the camera's elevation angle; a top-down view keeps this small. Both costmaps remain 20 x 20 m rolling windows combining lidar with the separate keep-out mask described below; the saved map is used only for localization. Reset Simulation moves the rover back to the keyframe but does not reset the EKF, so restart MoveIt Pro before navigating after a reset.

The `slam` and `localization` values in `config/config.yaml` select the `map` -> `odom` source after rebuilding and restarting the Runtime. By default, `slam: false` and `localization: true` run Beluga against the shipped `maps/lunar_map.yaml` and PNG, with the EKF supplying odometry. The default also launches `slam_toolbox` inactive for the [Build Map Objective](#building-a-map), which switches to it and back at runtime. `slam: true` instead starts `slam_toolbox` at launch with no localization or Build Map switching; it takes precedence if both switches are true. With both false, a static identity leaves odometry drift uncorrected. A missing replacement map fails at startup with an actionable error.

The saved map was built from measured lidar and filtered odometry; only experimental navigation used ground truth. Product navigation uses the estimate. Localization corrections and sparse displaced costmap marks were observed, so this is not a jump-free or full-field safety guarantee.

`maps/lunar_keepout_mask.yaml` is a separate semantic map of known fixed hazards, not a localization occupancy map. Both costmaps apply it through Nav2's `KeepoutFilter`: it marks every fixed moon-base structure, the scene-camera mast, and a safety strip inside the generated berm and access-road walls. The garage's three walls are marked while its interior stays open, as do the access lane and road end. `description/generate_keepout_mask.py` derives the mask from committed MJCF geometry and the default keyframe, with a cell-sized raster margin. A StaticLayer supplies the same mask to each rolling costmap before lidar layers and a single inflation layer, reserving inscribed clearance and graded costs while controllers and recoveries check the padded footprint. Regenerate the mask after changing the base, mast, terrain boundary, or keyframe. Until SLAM or AMCL supplies drift correction, the mask remains fixed in `map` while the estimated robot pose can drift away from the physical scene; use it for short/reset runs, not as durable long-range safety.

`maps/lunar_speed_mask.yaml` marks a slow zone within 1.5 m of the same fixed structures, where the global costmap's `SpeedFilter` limits the base to 50 % of the controller's maximum speed. The mask is read in raw mode, so each pixel is the limit in percent (0 means no limit); `speed_costmap_filter_info_server` declares it a percentage filter with base 0 and multiplier 1. The global costmap updates at 1 Hz, so the limit can lag the base by up to a second at a zone boundary. `generate_keepout_mask.py` writes both masks; regenerate them together. The Desktop App shows both masks as **Keepout Filter Zones** and **Speed Filter Zones** in the View menu's Navigation section.

The IMU is a Phidgets Spatial at the mount [NASA-JSC-Robotics/togo_ws](https://github.com/NASA-JSC-Robotics/togo_ws) uses on its A300 (`base_link` + `0.059 0 0.161275`), modelled with MuJoCo `framequat`, `gyro`, and `accelerometer` sensors on `imu_site` and published by `imu_sensor_broadcaster` on `/imu_sensor_broadcaster/imu` in `imu_link`. robot_localization's EKF (`config/robot_localization/ekf.yaml`, in `two_d_mode`) takes forward and lateral velocity from wheel odometry and yaw rate and forward acceleration from the IMU, the IMU inputs togo's own estimator uses. It does not fuse the IMU's absolute orientation, which is exact in MuJoCo where a real IMU's heading drifts; it reads it only to remove gravity from the acceleration.

Wheel yaw is left out because skid-steer scrub makes it unreliable on this terrain. Measured in standalone MuJoCo from straight and turning drives at 23-47 spots and headings across the field (chassis freejoint pose as truth, wheel odometry integrated with this controller's parameters):

| Command | Wheel odometry vs truth |
| --- | --- |
| Straight, 0.3 m/s | distance +1.4% (median), so `wheel_radius` is left as calibrated |
| Arc, 0.3 m/s at 0.15 rad/s | distance +4.8% |
| Arc, 0.3 m/s at 0.3 rad/s | distance +12.6%, yaw -6 deg over 6 s |
| Arc, 0.2 m/s at 0.5 rad/s | 14 of 23 runs stalled; yaw +20 deg |
| In place, 0.5 rad/s | yaw +14.5 deg over 6 s; some turns barely happen |

The EKF weights the gyro's yaw rate (variance 0.0001) a hundred times above the wheels' (0.01), so even with wheel yaw rate fused it closed the `Dead Reckon Square` heading to within 0.2-0.7 deg of truth in two runs; leaving wheel yaw out keeps heading on the gyro whatever the wheel covariance. A four-goal Nav2 loop on an idle host, (6, 3), (-3, 4), (-3, -4) and back to (0, 0) in `map` (about 29 m of straight-line legs), kept the estimate within 0.11-0.36 m and 0.5-6.4 deg of truth at every goal in two runs. Because the wheels scrub and stall in tight turns (the table above), Nav2 keeps turns gentle: MPPI's `wz_max`, the velocity smoother, and the recovery behaviors all cap yaw rate at 0.3 rad/s.

`platform_velocity_controller`'s acceleration limits sit above Nav2's velocity smoother, so they never delay a Nav2 command: MPPI does not model that delay, and on hangar_sim it showed up as overshoot and zig-zag. Teleop and `Dead Reckon Square` bypass the smoother and are ramped by the controller. MPPI also sets `open_loop: true` for the Jazzy MPPI speed regression (moveit_pro issue #21202); the parameter needs `nav2_mppi_controller` 1.3.13, which the workspace `Dockerfile` installs, and is ignored on the stock 1.3.12.

Scans are geometrically exact against ray casts from the true pose (6 mm median range difference). They see the landmark rocks, the moon base and the band's edge berm; the small rocks and craters sit below the scan planes. Each scan is a single plane, 0.46 m (front) and 0.79 m (rear) above `footprint`, and each feeds its own costmap obstacle layer, so a rear ray passing over a rock only the front plane reaches does not clear it. The EKF is 2D, so TF carries no chassis pitch or roll: craters and rocks below the front scan plane never reach the costmaps, and on slopes the plane can strike the ground and mark phantom obstacles.

## Building a map

Requires a Runtime containing `CallSaveMapService`, `WaitForServiceAvailable`, `GetOccupancyGrid`, and `WaitForUserMapApproval` (MoveIt Pro PR #22585), plus `SwitchLifecycleManagers`, `ScanMatchResidual`, `SetInitialPose`, and `TransformPoseWithPose`. The map approval opens the Desktop App's **Map Preview** using `/map` and the rover's `footprint` frame.

1. Keep the defaults (`slam: false`, `localization: true`). Build Map needs the idle `slam_toolbox` and `lifecycle_manager_mapping` that mode launches. No Runtime restart is needed.
2. Run `Build Map` in the Desktop App. The Objective checks the mapping manager, then asks before pausing anything. Localization checks use the example defaults below unless overridden.
3. Select **Start**. Navigation pauses, beluga_amcl and the map server reset, and `slam_toolbox` starts as the only `map` -> `odom` and `/map` publisher. The Desktop App opens **Teleoperation** with a live occupancy-map preview. Use the base controls: **Forward**, **Reverse**, **Turn left**, and **Turn right**. The mapper uses `/scan_front_filtered`, not both lidars. Base teleoperation does not check for collisions: watch the cameras and avoid terrain and structures.
4. Stop the robot. Before **Save Map**, wait for the next map update (published every five seconds) and check the preview; this does not guarantee every recent scan has been processed. Select **Save Map** or **Discard** in the map approval prompt. **Cancel** at the first prompt skips mapping. Save or Discard ends teleoperation, resets `slam_toolbox`, and restores localization against the shipped `maps/lunar_map.yaml`. **Discard** skips saving and reports failure after localization recovery; **Stop Objective** skips the remaining verification and leaves navigation paused.
5. The recovery pose is the pre-mapping `map` -> `odom` applied to the current `odom` -> `footprint`, so it uses EKF odometry rather than a ground-truth frame. It seeds beluga_amcl, which refines it with `/request_nomotion_update`, and the front scan must fit the restored map: at least `min_inlier_fraction` of beams within `inlier_distance` (scan range limited to amcl's `laser_max_range`). Only then does navigation resume. If restoring or verifying fails, navigation stays paused and the Objective fails; restart the Runtime to restore the default state. A saved map is never installed automatically, and EKF drift during a long run is not corrected before verification.

The Objective defaults to `inlier_distance: 0.15` m and `min_inlier_fraction: 0.5`, the example starting values used in `hangar_sim`. These are not qualified lunar thresholds. Validate and tune them at known-good and deliberately displaced poses before treating the check as a safeguard.

The `map_name` input is a filename prefix without an extension, defaulting to `lunar_map`. Relative prefixes write PGM/YAML files in **slam_toolbox's working directory inside the Runtime**, not on the Desktop App's computer or automatically into this package. Use an absolute prefix in an existing writable mounted directory to keep files across container removal. Existing files with the same prefix may be overwritten. A failed save fails the Objective.

Saving does not activate the new map. If you choose to use it for localization, copy its image into `src/lunar_sim/maps/` and replace `maps/lunar_map.yaml` with the complete generated YAML. Change only its `image` field if you rename the image; preserve the generated origin, resolution, and occupancy settings. Before installation, overlay the saved map with both keepout and speed masks using their YAML origins, orientations, and resolutions. Check several known structures and hazard boundaries against the scene; matching frame names alone does not prove alignment. Do not use the existing masks unless they align with the new map. Rebuild and restart the Runtime after verification. Map creation does not qualify localization accuracy or coverage.

## Teleoperation

`config/moveit/base_jog.yaml` (`moveit_params.base_jog`) makes the Husky base the Desktop App's
teleoperation target, so the Teleoperation workspace shows a single Base tab. Its pad and a gamepad's
left stick publish jog commands on `/base_jog/base`, and this config's `Request Teleoperation`
override activates `platform_velocity_controller` and runs MoveIt Pro's `BaseJog` Behavior, which
forwards them as a `TwistStamped` on `/cmd_vel`, clamped to the `base_jog.yaml` limits. See
[Mobile Base Teleop Mode](https://docs.picknik.ai/how_to/custom_view_panes/ui_teleoperation/#mobile-base-teleop-mode)
for the controls. Base teleoperation does not check the scene for collisions, and the Quest
headset, which publishes Pose jog commands, does not drive the base.

A Base tab check through `Request Teleoperation` checked only the `/cmd_vel` output: it
published 10%, 50% and 100% of the `base_jog.yaml` limits for each pad button, and a zero twist
on each release and when the Objective stopped.

For detailed documentation see: [MoveIt Pro Documentation](https://docs.picknik.ai/)
