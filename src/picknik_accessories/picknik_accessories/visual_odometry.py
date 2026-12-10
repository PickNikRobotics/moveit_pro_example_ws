# Copyright 2026 PickNik Inc.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the PickNik Inc. nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""Small simulator adapter for Core's managed VO producer and Fuse sensor."""

from copy import deepcopy
from dataclasses import dataclass, field
import math
import os
from pathlib import Path
import shutil
import sys
import tempfile
import xml.etree.ElementTree as ET

import yaml


class _RosDumper(yaml.SafeDumper):
    """Preserve ROS string types without unsupported YAML aliases."""

    def ignore_aliases(self, data):
        return True


_RosDumper.add_representer(
    str,
    lambda dumper, value: dumper.represent_scalar(
        "tag:yaml.org,2002:str", value, style='"'
    ),
)

_ENCODING = "utf-8"
_RUNTIME_STRINGS = (
    "bundle_manifest",
    "device",
    "camera_frame",
    "odom_frame",
    "left_image_topic",
    "right_image_topic",
    "left_camera_info_topic",
    "right_camera_info_topic",
)
_RUNTIME_INTS = {
    "model_width": 4096,
    "model_height": 4096,
    "queue_depth": 32,
    "input_timeout_ms": 20000,
    "min_pnp_points": 2147483647,
    "pnp_iterations": 2147483647,
    "reset_after_failures": 2147483647,
    "max_consecutive_reinitializations": 2147483647,
}
_RUNTIME_MINIMA = {"min_pnp_points": 6, "model_width": 2, "model_height": 2}
_RUNTIME_DOUBLES = (
    "score_threshold",
    "pose_variance",
    "pose_discontinuity_variance",
    "min_disparity_px",
    "max_epipolar_error_px",
    "max_depth_m",
    "min_match_score",
    "min_pnp_inlier_ratio",
    "min_pnp_spatial_condition",
    "min_pnp_image_spread_ratio",
    "pnp_reprojection_error_px",
    "max_pnp_reprojection_residual_px",
    "pnp_confidence",
    "max_linear_velocity_mps",
    "max_angular_velocity_rps",
)
_BOUND_MAXIMA = {
    "fusion_startup_ms": 60000,
    "fusion_qualification_ms": 60000,
    "fusion_maximum_interval_ms": 10000,
    "fusion_maximum_silence_ms": 10000,
    "fusion_maximum_source_age_ms": 10000,
    "fusion_maximum_inference_ms": 10000,
    "fusion_recovery_ms": 10000,
}
_SENSOR_STRINGS = (
    "base_frame",
    "physical_base_frame",
    "topic",
    "admission_topic",
    "extrinsic_provenance",
    "attitude_topic",
    "attitude_world_frame",
    "attitude_provenance",
)
_SENSOR_BOOLS = (
    "exact_extrinsic",
    "independent_measurement_profile",
    "independent_attitude_profile",
)
_SENSOR_FIELDS = set(_SENSOR_STRINGS + _SENSOR_BOOLS) | {
    "dimensions",
    "state_point_in_physical_base",
    "maximum_linear_velocity",
    "maximum_angular_velocity",
    "robust_loss_scale",
}
_ROBOT_WIRING = (
    "dimensions",
    "base_frame",
    "topic",
    "admission_topic",
    "physical_base_frame",
    "state_point_in_physical_base",
)


def dump_parameters(parameters):
    """Keep all string values typed as strings in rcl's YAML parser."""
    return yaml.dump(parameters, Dumper=_RosDumper)


@dataclass
class Configuration:
    """A baseline-preserving launch decision, not a VO readiness indication."""

    estimator: dict
    producer: dict = field(default_factory=dict)
    reason: str = "disabled"
    cpus: tuple = ()
    baseline_cpus: tuple = ()
    address_space_mb: int = 0


def _positive(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be numeric")
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be finite and positive")
    return value


def _integer(value, name, maximum):
    _positive(value, name)
    if not isinstance(value, int) or value > maximum:
        raise ValueError(f"{name} must be an integer at most {maximum}")
    return value


def _strings(mapping, keys, *, allow_empty=False):
    for key in keys:
        value = mapping.get(key)
        if not isinstance(value, str) or (not allow_empty and not value.strip()):
            raise ValueError(
                f"{key} must be a {'possibly empty ' if allow_empty else 'nonempty '}string"
            )


def _runtime(settings):
    supplied = settings["runtime"]
    allowed = set(_RUNTIME_STRINGS + _RUNTIME_DOUBLES) | set(_RUNTIME_INTS)
    if set(supplied) - allowed:
        raise ValueError(f"unsupported runtime keys: {sorted(set(supplied) - allowed)}")
    runtime = deepcopy(supplied)
    _strings(runtime, _RUNTIME_STRINGS)
    if runtime["device"] not in ("cpu", "cuda"):
        raise ValueError("device must be cpu or cuda; no provider fallback")
    if not os.path.isabs(runtime["bundle_manifest"]):
        raise ValueError("an absolute, operator-supplied bundle_manifest is required")
    for key in ("model_width", "model_height", "queue_depth"):
        if key not in runtime:
            raise ValueError(f"{key} is required")
    for key in set(runtime) & set(_RUNTIME_INTS):
        minimum = _RUNTIME_MINIMA.get(key, 1)
        runtime[key] = _integer(runtime[key], key, _RUNTIME_INTS[key])
        if runtime[key] < minimum:
            raise ValueError(f"{key} must be at least {minimum}")
    for key in set(runtime) & set(_RUNTIME_DOUBLES):
        runtime[key] = _runtime_double(runtime[key], key)
    _runtime_relationships(runtime)
    return runtime


def _runtime_double(value, key):
    allow_zero = key in ("score_threshold", "min_match_score")
    if allow_zero and type(value) in (int, float) and value == 0:
        return 0.0
    value = float(_positive(value, key))
    closed_unit = key in (
        "score_threshold",
        "min_pnp_inlier_ratio",
        "min_pnp_spatial_condition",
        "min_pnp_image_spread_ratio",
    )
    open_unit = key in ("min_match_score", "pnp_confidence")
    if (closed_unit and value > 1) or (open_unit and value >= 1):
        raise ValueError(f"{key} must lie within its Core unit-interval bound")
    return value


def _runtime_relationships(runtime):
    if runtime["camera_frame"] == runtime["odom_frame"]:
        raise ValueError("camera_frame and odom_frame must differ")
    for lower, upper, lower_default, upper_default in (
        ("pose_variance", "pose_discontinuity_variance", 1e6, 1e9),
        ("max_pnp_reprojection_residual_px", "pnp_reprojection_error_px", 1.5, 2.0),
        ("max_epipolar_error_px", "min_disparity_px", 1.0, 2.0),
    ):
        if runtime.get(lower, lower_default) >= runtime.get(upper, upper_default):
            raise ValueError(f"{lower} must be strictly below {upper}")


def _isolation(settings, device, available_cpus):
    isolation = settings["isolation"]
    affinity = isolation["cpu_affinity"]
    if (
        not isinstance(affinity, str)
        or not affinity
        or any(not part.strip().isdecimal() for part in affinity.split(","))
    ):
        raise ValueError(
            "cpu_affinity must be quoted comma-separated Linux CPU IDs; ranges are unsupported"
        )
    cpus = tuple(int(value) for value in affinity.split(","))
    available = set(available_cpus)
    if len(cpus) != len(set(cpus)) or not set(cpus) < available:
        raise ValueError("VO CPU affinity must leave at least one baseline CPU")
    address_space = _integer(
        isolation["address_space_limit_mb"], "address_space_limit_mb", 1048576
    )
    rss = _integer(
        isolation["maximum_process_rss_mb"], "maximum_process_rss_mb", 1048576
    )
    if rss >= address_space:
        raise ValueError("integer RSS bound must be below address-space limit")
    if isolation["resource_budget_verified"] is not True:
        raise ValueError("CPU/memory isolation requires operator verification")
    if device == "cuda" and isolation.get("gpu_budget_verified") is not True:
        raise ValueError("CUDA requires separately verified GPU resource isolation")
    return cpus, tuple(sorted(available - set(cpus))), address_space, rss


def _bounds(settings, parameters):
    supplied = settings["bounds"]
    if set(supplied) != set(_BOUND_MAXIMA):
        raise ValueError(
            "bounds must contain exactly the seven supported fusion timing keys"
        )
    bounds = {
        key: _integer(supplied[key], key, maximum)
        for key, maximum in _BOUND_MAXIMA.items()
    }
    if bounds["fusion_qualification_ms"] >= bounds["fusion_startup_ms"]:
        raise ValueError("qualification must fit inside startup")
    lag = _positive(parameters["lag_duration"], "baseline lag_duration")
    if (
        bounds["fusion_maximum_source_age_ms"] + bounds["fusion_maximum_interval_ms"]
    ) / 1000 >= lag:
        raise ValueError("both source endpoints must fit unchanged baseline history")
    return bounds


def _wiring(settings, parameters):
    sensor = settings["sensor"]
    expected = {"fuse_models::Unicycle2D": 2, "fuse_models::Omnidirectional3D": 3}
    model = parameters["motion_models"]["mobile_base_motion"]["type"]
    if type(sensor["dimensions"]) is not int or sensor["dimensions"] != expected[model]:
        raise ValueError("VO dimensions must match the unchanged baseline motion model")
    if sensor["base_frame"] != parameters["filtered_publisher"]["base_link_frame_id"]:
        raise ValueError("VO base must match the unchanged baseline state body")
    if sensor["topic"] != "/stereo_visual_odometry/increment":
        raise ValueError(
            "sensor topic must match the installed producer's incremental topic"
        )
    _strings(sensor, ("base_frame", "topic", "admission_topic"))


def _physical_point(sensor):
    sensor.setdefault("physical_base_frame", sensor["base_frame"])
    _strings(sensor, ("physical_base_frame",))
    if (
        "state_point_in_physical_base" not in sensor
        and sensor["physical_base_frame"] != sensor["base_frame"]
    ):
        raise ValueError(
            "state_point_in_physical_base must be explicit for a distinct physical_base_frame"
        )
    sensor.setdefault("state_point_in_physical_base", [0.0, 0.0, 0.0])
    point = sensor["state_point_in_physical_base"]
    if not isinstance(point, (list, tuple)) or len(point) != 3:
        raise ValueError("state_point_in_physical_base needs three body coordinates")
    if any(
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
        for value in point
    ):
        raise ValueError(
            "state_point_in_physical_base coordinates must be finite numbers"
        )
    sensor["state_point_in_physical_base"] = [float(value) for value in point]


def _absolute_topic(topic):
    return "/" + "/".join(part for part in topic.strip().split("/") if part)


def _attitude(sensor, parameters):
    if sensor["dimensions"] != 2:
        return
    _strings(sensor, ("attitude_topic", "attitude_world_frame", "attitude_provenance"))
    attitude_topic = _absolute_topic(sensor["attitude_topic"])
    baseline_topics = {
        _absolute_topic(value["topic"])
        for value in parameters.values()
        if isinstance(value, dict) and isinstance(value.get("topic"), str)
    }
    if (
        sensor.get("independent_attitude_profile") is not True
        or attitude_topic in baseline_topics
    ):
        raise ValueError(
            "Core requires independent gravity attitude; baseline IMU is correlated"
        )
    if attitude_topic.startswith("/ground_truth/"):
        raise ValueError(
            "simulator truth is not a production independent attitude source"
        )


def _sensor(settings, profile, parameters, bounds):
    sensor = deepcopy(settings["sensor"])
    overrides = profile["sensor"]
    if (set(sensor) | set(overrides)) - _SENSOR_FIELDS:
        raise ValueError(
            "unsupported sensor keys; keep characterization notes outside the ROS parameter mapping"
        )
    for key in _ROBOT_WIRING:
        if key in overrides and overrides[key] != sensor.get(key):
            raise ValueError(f"profile cannot override robot wiring: {key}")
    sensor.update(overrides)
    _physical_point(sensor)
    for key in ("maximum_linear_velocity", "maximum_angular_velocity"):
        sensor[key] = float(_positive(sensor.get(key, 0.0), key))
    if (
        sensor["maximum_angular_velocity"] * bounds["fusion_maximum_interval_ms"] / 1000
        >= math.pi
    ):
        raise ValueError(
            "maximum_angular_velocity times fusion_maximum_interval_ms must be below pi"
        )
    for key in _SENSOR_BOOLS:
        if key in sensor and not isinstance(sensor[key], bool):
            raise ValueError(f"{key} must be boolean")
    for key in ("exact_extrinsic", "independent_measurement_profile"):
        if sensor.get(key) is not True:
            raise ValueError(f"characterized {key} is required")
    _strings(sensor, ("extrinsic_provenance",))
    _strings(sensor, set(sensor) & set(_SENSOR_STRINGS), allow_empty=True)
    _attitude(sensor, parameters)
    if "robust_loss_scale" in sensor:
        sensor["robust_loss_scale"] = float(
            _positive(sensor["robust_loss_scale"], "robust_loss_scale")
        )
    sensor["maximum_source_age"] = bounds["fusion_maximum_source_age_ms"] / 1000
    return sensor


def configure(baseline, settings, profile, available_cpus):
    """Validate only supported ROS fields; invalid VO leaves the baseline untouched."""
    result = Configuration(deepcopy(baseline))
    try:
        mode = settings["mode"]
        if mode not in ("disabled", "observational", "optional", "required"):
            raise ValueError(
                "mode must be disabled, observational, optional or required"
            )
        if mode == "disabled":
            return result
        runtime = _runtime(settings)
        parameters = result.estimator["state_estimator"]["ros__parameters"]
        _wiring(settings, parameters)
        bounds = _bounds(settings, parameters)
        result.cpus, result.baseline_cpus, result.address_space_mb, rss = _isolation(
            settings, runtime["device"], available_cpus
        )
        runtime.update(bounds)
        runtime.update(
            fusion_mode=mode,
            autostart=mode in ("optional", "required"),
            fusion_resource_budget_verified=True,
            fusion_maximum_process_rss_mb=rss,
            fusion_admission_topic=settings["sensor"]["admission_topic"],
            observation_noise_stddev_px=0.0,
            observation_noise_provenance="",
        )
        result.producer = {"stereo_visual_odometry": {"ros__parameters": runtime}}
        if mode == "observational":
            result.reason = "observational only; manually controlled, no Fuse sensor"
            return result
        if not profile:
            result.reason = "unknown measurement profile; observation may run but Fuse input is absent"
            return result
        sensor = _sensor(settings, profile, parameters, bounds)
        noise = profile["observation_noise"]
        stddev = float(
            _positive(
                noise["stddev_px"], "characterized original-resolution pixel noise"
            )
        )
        _strings(noise, ("provenance",))
        parameters["sensor_models"]["visual_odometry"] = {
            "type": "moveit_pro_nav_ros::VisualOdometry",
            "motion_models": ["mobile_base_motion"],
        }
        parameters["visual_odometry"] = sensor
        runtime.update(
            observation_noise_stddev_px=stddev,
            observation_noise_provenance=noise["provenance"],
        )
        result.reason = (
            "conditional sensor configured; readiness requires live Core STATUS"
        )
    except (KeyError, TypeError, ValueError, AttributeError, OverflowError) as error:
        result.estimator = deepcopy(baseline)
        result.producer = {}
        result.reason = f"VO unavailable: {error}; baseline unchanged"
    return result


def load_configuration(
    baseline_path, settings_path, profile_path="", available_cpus=None
):
    """Read baseline first and contain all optional-file failures."""
    with open(baseline_path, encoding=_ENCODING) as stream:
        baseline = yaml.safe_load(stream)
    try:
        with open(settings_path, encoding=_ENCODING) as stream:
            settings = yaml.safe_load(stream)
        profile = None
        if profile_path:
            with open(profile_path, encoding=_ENCODING) as stream:
                profile = yaml.safe_load(stream)
        return configure(
            baseline,
            settings,
            profile,
            os.sched_getaffinity(0) if available_cpus is None else available_cpus,
        )
    except (OSError, yaml.YAMLError, TypeError, ValueError) as error:
        return Configuration(
            baseline, reason=f"VO unavailable: {error}; baseline unchanged"
        )


def _remove_vo(config, reason):
    parameters = config.estimator["state_estimator"]["ros__parameters"]
    parameters.pop("visual_odometry", None)
    parameters["sensor_models"].pop("visual_odometry", None)
    config.producer = {}
    config.reason = reason


def _check_core(config):
    from ament_index_python.packages import get_package_prefix

    if not config.producer:
        return
    try:
        if not shutil.which("taskset"):
            raise ValueError(
                "taskset is missing; install util-linux before enabling bounded VO"
            )
        core = Path(get_package_prefix("moveit_pro_nav_ros"))
        share = core / "share/moveit_pro_nav_ros"
        if not (share / "launch/stereo_visual_odometry.launch.py").is_file():
            raise ValueError("installed Core producer launch file is absent")
        sensors = config.estimator["state_estimator"]["ros__parameters"][
            "sensor_models"
        ]
        if "visual_odometry" in sensors:
            classes = (
                ET.parse(share / "visual_odometry_plugins.xml")
                .getroot()
                .findall("class")
            )
            if not any(
                item.get("name") == "moveit_pro_nav_ros::VisualOdometry"
                for item in classes
            ):
                raise ValueError(
                    "installed Core lacks the managed VisualOdometry sensor"
                )
            if not (core / "lib/libvisual_odometry_sensor.so").is_file():
                raise ValueError("installed Core sensor library is absent")
    except (OSError, ET.ParseError, ValueError, LookupError) as error:
        _remove_vo(config, f"managed Core unavailable: {error}; baseline unchanged")


def _parameter_file(parameters):
    with tempfile.NamedTemporaryFile(mode="w", suffix=".yaml", delete=False) as stream:
        path = Path(stream.name)
        try:
            stream.write(dump_parameters(parameters))
        except Exception:
            path.unlink(missing_ok=True)
            raise
    return path


def _cleanup_file(path):
    from launch.actions import RegisterEventHandler
    from launch.event_handlers import OnShutdown

    return RegisterEventHandler(
        OnShutdown(on_shutdown=lambda event, context: path.unlink(missing_ok=True))
    )


def _producer_actions(config):
    from launch.actions import ExecuteProcess, LogInfo

    path = None
    try:
        path = _parameter_file(config.producer)
        process = ExecuteProcess(
            cmd=[
                sys.executable,
                str(Path(__file__).with_name("vo_process.py")),
                ",".join(map(str, config.cpus)),
                str(config.address_space_mb),
                "ros2",
                "launch",
                "moveit_pro_nav_ros",
                "stereo_visual_odometry.launch.py",
                f"vo_parameters_file:={path}",
            ],
            output="screen",
            sigterm_timeout="5",
            sigkill_timeout="5",
        )
        return [process, _cleanup_file(path)]
    except (OSError, ValueError, yaml.YAMLError) as error:
        if path is not None:
            path.unlink(missing_ok=True)
        return [
            LogInfo(msg=f"VO process setup unavailable: {error}; baseline continues")
        ]


def launch_estimator(context, *, package, condition=None):
    """Reuse the same launch actions for planar lunar and spatial hangar Fuse."""
    from ament_index_python.packages import get_package_share_directory
    from launch.actions import LogInfo
    from launch.substitutions import LaunchConfiguration
    from moveit_studio_utils_py.launch_common import NodeWithAnsiLogging

    share = Path(get_package_share_directory(package))
    prefix = package.upper()
    config = load_configuration(
        share / "config/fuse/fuse.yaml",
        os.environ.get(f"{prefix}_VO_SETTINGS", share / "config/visual_odometry.yaml"),
        os.environ.get(f"{prefix}_VO_PROFILE", ""),
    )
    _check_core(config)
    cleanup = []
    try:
        path = _parameter_file(config.estimator)
        estimator_parameters = str(path)
        cleanup = [_cleanup_file(path)]
    except (OSError, ValueError, yaml.YAMLError) as error:
        _remove_vo(
            config,
            f"VO parameter setup unavailable: {error}; using installed baseline file",
        )
        estimator_parameters = str(share / "config/fuse/fuse.yaml")
    baseline_prefix = (
        ["taskset --cpu-list " + ",".join(map(str, config.baseline_cpus))]
        if config.producer
        else []
    )
    actions = [
        LogInfo(msg=f"{package} VO: {config.reason}"),
        NodeWithAnsiLogging(
            package="fuse_optimizers",
            executable="fixed_lag_smoother_node",
            name="state_estimator",
            parameters=[
                estimator_parameters,
                {"use_sim_time": LaunchConfiguration("use_sim_time")},
            ],
            prefix=baseline_prefix,
            condition=condition,
            respawn=LaunchConfiguration("use_respawn"),
            respawn_delay=2.0,
        ),
    ] + cleanup
    observational = (
        bool(config.producer)
        and config.producer["stereo_visual_odometry"]["ros__parameters"]["fusion_mode"]
        == "observational"
    )
    if config.producer and (
        observational or condition is None or condition.evaluate(context)
    ):
        actions.extend(_producer_actions(config))
    return actions
