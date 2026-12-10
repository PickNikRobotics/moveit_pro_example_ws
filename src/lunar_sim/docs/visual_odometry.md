# Managed visual odometry with Fuse

The shared [`picknik_accessories.visual_odometry`](../../picknik_accessories/picknik_accessories/visual_odometry.py)
adapter is used by both persistent-driver launches. It preserves lunar's `Unicycle2D`, hangar's
`Omnidirectional3D`, all wheel/IMU inputs, TF ownership and the 0.5-second lag. It adds only Core's
conditional incremental sensor. Read the [Core stereo VO guide](https://docs.picknik.ai/how_to/mobile_navigation/stereo_visual_odometry/)
for model ABI, covariance assumptions, services and admission policy. No models are shipped or downloaded.

## Select a mode

Each package installs `config/visual_odometry.yaml`. The default is `disabled`. Fusion requires a
Core release/image that includes the managed `VisualOdometry` plugin and `VisualOdometryAdmission`
interface; older images fall back to baseline-only estimation. Rendering alone never selects inference.

| Mode | Inference and estimation |
| --- | --- |
| `disabled` | No VO process/model loading. Existing wheel/IMU estimation only. |
| `observational` | Manually controlled camera-pose output; no VO Fuse sensor. |
| `optional` | Automatically starts a bounded Core qualification trial when prerequisites are supplied; baseline continues on failure. |
| `required` | Same bounded trial, but Core STATUS must confirm timely graph admission before claiming VO readiness. Baseline startup is not required-VO readiness. |

Set `enable_vo: true` in the robot's `config.yaml` to render stereo; that switch alone does not start
inference. Configure the model manifest, `device`, camera topics, process limits and mode in the
VO settings file. Rebuild changed packages and restart only your own deployment. Runtime-environment
`LUNAR_SIM_VO_SETTINGS`/`HANGAR_SIM_VO_SETTINGS` can select an absolute settings-file path;
`LUNAR_SIM_VO_PROFILE`/`HANGAR_SIM_VO_PROFILE` select an operator-supplied characterization file.
These are read at launch, not from a measurement terminal after launch. Lunar's `LUNAR_SIM_ENABLE_VO`
still controls rendering only. Non-disabled mode without rendered stereo has no camera measurements.
Hangar launches optional/required inference only with `use_fuse=true`; observational mode is independent
of that switch. A missing profile file disables VO setup, while an unset profile permits camera-only
observation without a Fuse sensor.

Malformed settings, an absent characterization file, unsupported provider or unverified resources
leave the baseline unchanged and log why VO is unavailable. An unknown profile adds no Fuse sensor;
managed Core may still run camera-only observation when its models and resource budget permit it.
Unknown or invalid uncertainty never produces a fusable increment. This is a safety result,
**not complete positive lunar integration**. Missing models are not downloaded and a CUDA request
never silently selects CPU.

## Resource isolation and bounds

Select explicit Linux CPU IDs in `isolation.cpu_affinity` as a quoted comma-separated string
(e.g. `"2,3"`, no ranges). They must
be available and leave at least one CPU for the estimator. The adapter pins the estimator to the
complement and applies the VO process's affinity and `RLIMIT_AS` before invoking Core launch.
The limit is inherited by model loading and the multithreaded component container. Set a positive
integer `maximum_process_rss_mb` below `address_space_limit_mb`; Core monitors RSS in addition to
the hard address-space bound. These are different quantities: GPU/runtime address reservations
may greatly exceed RSS. Measure limits for the actual provider rather than copying a CPU fixture.

`resource_budget_verified` is an operator assertion that total CPU/memory allocation leaves the
robot-control baseline protected. The helper pins only Fuse, not controllers, Nav2 or MuJoCo, and does not allocate memory or GPU
capacity. Account for those other processes and simulator real-time factor when characterizing a budget. CUDA also
requires `gpu_budget_verified`; establish GPU isolation externally before asserting it. The
settings ship with empty/zero/unverified budgets so no unqualified load begins. Model loading
cannot be interrupted cooperatively; process isolation remains necessary after a deadline expires.

Startup is bounded to 5000 ms, continuous qualification to 1000 ms, capture interval/steady-clock
silence/source age/inference to 200 ms each, and recovery to 500 ms. Capture cadence and completion
silence are separate bounds. These are initial bounds, not throughput claims. Both capture endpoints
must fit the **unchanged** baseline lag and device-specific history. The startup trial includes model
loading and camera/Fuse availability; a cold start that exceeds it fails closed and latches off.
Ensure stereo and baseline history are ready within the configured budget. There is no unbounded
readiness wait or silent automatic retry after that latch.

No manual START/STOP is needed to exclude failed qualification from Fuse. Producer execution,
measurement eligibility, graph-confirmed admission and required readiness are separate states.
Invalid uncertainty, attitude, calibration, provider or source/history never creates a substitute
constraint. Brief recovery may continue observation while invalid measurements are excluded;
sustained timing/resource inadequacy latches expensive inference off. Fix the cause and explicitly
send START to clear that latch; RESET clears tracking history but does not re-enable inference.

```bash
ros2 service call /stereo_visual_odometry/control \
  moveit_pro_nav_msgs/srv/ControlStereoVisualOdometry '{command: 4}'
```

STATUS reports required readiness only after graph-confirmed timely admission. START is command 1,
RESET 2, STOP 3. A missing control service is unavailable, never ready. No caller should interpret a
successful baseline launch, observational tracking or optional fallback as required readiness.

## Camera, timestamps and measurement profiles

| Robot | Physical left optical frame | Base represented by Fuse | Rectified topics |
| --- | --- | --- | --- |
| lunar | `oakd_left_optical_frame` | `footprint` (2D) | `/oakd/{left,right}/{image_rect,camera_info}` |
| hangar | `forward_stereo_left_optical_frame` | `ridgeback_base_link` (3D) | `/forward_stereo/{left,right}/{image_rect,camera_info}` |

Both pairs use the existing 1280×720 mono stereo profile and 0.075 m baseline; the configured model
input is 1024×576. Calibration and mounting are defined by the existing MJCF/xacro and guarded by
`lunar_sim/test/test_husky_mujoco_geometry.py` and `hangar_sim/test/test_forward_stereo_calibration.py`.
The lunar left optical center is (-0.3253, 0.0375, 0.8164193) in `chassis_link`; hangar's is
(0.45, 0.0375, 0.55) in `ridgeback_base_link`. Optical axes are right/down/forward, not base axes.
Core's committed mounting interface uses `physical_base_frame` for camera TF and gravity attitude,
separately from the estimator's `base_frame`. `state_point_in_physical_base` is exactly three finite
body coordinates for a rigid point, in metres; rotation-induced travel and covariance are transported
before projection. The lunar settings use `chassis_link` and `[0, 0, -0.13597]`, the model's fixed URDF
footprint point. That point is not instantaneous terrain contact or a vertical ground projection on a
slope. Hangar uses `ridgeback_base_link` and a zero offset. These are model geometry settings, not
hardware-calibration or independent-attitude qualification; `exact_extrinsic` remains false by default.
The robot settings own the physical frame and state point; a profile may repeat but not change
that wiring. Keep characterization notes outside the `sensor` ROS mapping; only supported parameter
keys are accepted. `extrinsic_provenance` identifies the fixed/exact mounting assumption required
by this interface, not a supported uncertain-extrinsic covariance input. No estimator-to-physics TF is required.

An external profile has `observation_noise.stddev_px` and `observation_noise.provenance`, plus a
`sensor` mapping containing `exact_extrinsic`, `extrinsic_provenance` and
`independent_measurement_profile`. These assert characterized original-resolution pixel noise,
fixed calibration/mounting and independence assumptions. Synthetic tests use 0.05-pixel independent
Gaussian noise only; that number is deliberately absent from robot settings. Unknown provenance
must not be filled with a made-up production profile or RANSAC residual-derived covariance.

The sensor also requires positive `maximum_linear_velocity` (m/s) and
`maximum_angular_velocity` (rad/s) bounds in the profile. Characterize full spatial motion at the
rigid state point, including terrain tilt, rather than copying a planar command cap or a synthetic
test value. The adapter serializes these as ROS doubles; shipped zero bounds deliberately leave
fusion unavailable. Core applies its robust loss to eligible constraints, not to rescue an invalid
profile or implausible motion. The angular bound times `fusion_maximum_interval_ms / 1000` must be
below π; otherwise even a valid edge is rotationally ambiguous. An optional positive
`robust_loss_scale` sets Core's Huber-loss scale; it does not replace characterization.

The producer emits `/stereo_visual_odometry/increment`, not the placeholder-covariance accumulated
Odometry. Its `/visual_odometry/admitted` feedback uses `moveit_pro_nav_msgs/VisualOdometryAdmission`
with both original endpoints, session and continuity, not a generic Header heartbeat. Producer and
sensor use the same feedback topic. Core retains
original capture endpoints, session identity and disjoint image-pair history; it rejects stale,
out-of-order, duplicate, retired-session and discontinuous increments. No adapter restamps data,
publishes odometry twist or adds TF authority.

## Lunar terrain prerequisite — not yet deployment-qualified

The current Core 2D contract needs `nav_msgs/Odometry` gravity attitude at the exact previous image
capture, with gravity-aligned `header.frame_id`, `child_frame_id=physical_base_frame` (`chassis_link`
for the lunar settings), characterized left-rotation
covariance/provenance and independence from VO, baseline inputs and other consumed attitude samples.
The profile fields are `attitude_topic`, `attitude_world_frame`, `attitude_provenance` and
`independent_attitude_profile`.

Lunar's existing IMU is **not independent**: `Imu2D` uses its quaternion to remove gravity from
forward acceleration even though orientation is not fused as a state. MuJoCo supplies that quaternion
from `framequat` physics truth. Do not convert truth or the baseline IMU to an Odometry topic and call
it an independent deployment sensor. Its current covariance has not been recharacterized here.

The physical-frame/point interface avoids using an estimated planar TF as camera calibration.
Its conditional CPU tests do not establish actual compiled simulator TF ancestry, source uncertainty
or deployed performance. A supported correlated-attitude source/likelihood is still needed before a
positive lunar deployment profile can be provided. The baseline's shared attitude cannot be made
independent by renaming its topic or setting a boolean. Hangar retains full 3D displacement/rotation;
lunar projects full xyz and tilt at the rigid state point, never assuming level terrain or zero height.

## CPU tests versus later target qualification

The shared package registers configuration, launch-action and installed-Fuse baseline replay tests:

```bash
colcon build --packages-up-to picknik_accessories lunar_sim hangar_sim
colcon test --packages-select picknik_accessories lunar_sim hangar_sim
colcon test-result --all --verbose
```

Configuration positives use declared synthetic profiles for both existing estimator dimensions.
Baseline replay uses real installed Fuse with synthetic wheel/IMU messages, no models, GPU or
simulator. The registered conditional fusion replay drives the companion-generated 2D/3D config
through real installed Fuse and verifies capture/session admission; the control suite exercises
START/STATUS/RESET/STOP without model prerequisites. Public-launch baseline tests cover disabled,
unconfigured, missing-model and unknown-profile cases without manual VO commands. Conditional
2D/3D replay exercises valid increments, automatic rejection of unknown noise, stale captures and
invalid rotation, then valid recovery while wheel/IMU output continues. These synthetic injections
exercise the installed consumer, not learned inference or a production lunar attitude source.
They explicitly skip when the installed Core
predates the managed sensor. A skipped test is not positive qualification. The physical-frame/point
fixtures cover physical-body camera TF with no estimator-to-body transform. Core's own
`moveit_pro_nav_ros` fixtures, not registered by this workspace, check analytical point displacement
and covariance. Injected increment covariance is a
separate synthetic consumer fixture, not a covariance derived from learned-feature pixel noise.
These tests provide conditional CPU evidence, not product-image or live qualification. They do not establish
actual simulator source calibration, supported shared-attitude correlation, the current Fuse package
or learned-feature/deployment performance. Actual image replay needs pinned models, stereo data, capture/calibration and
characterized uncertainty. Thor/OAK-D access/data and protected real-time qualification have not been verified for
this fusion integration. Earlier observational route measurements do not qualify managed Fuse VO.
