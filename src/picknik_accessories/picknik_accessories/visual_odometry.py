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

import yaml


class _RosDumper(yaml.SafeDumper):
    """ROS's YAML parser treats unquoted axis names y/n as boolean values."""


_RosDumper.add_representer(
    str,
    lambda dumper, value: dumper.represent_scalar(
        "tag:yaml.org,2002:str", value, style='"'
    ),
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


def configure(baseline, settings, profile, available_cpus):
    """Add only a qualified sensor; invalid VO never removes baseline parameters.

    Profiles are supplied by the operator, never inferred from simulator truth.
    Core still decides live readiness from timely graph-confirmed increments.
    """
    result = Configuration(deepcopy(baseline))
    try:
        mode = settings["mode"]
        if mode not in ("disabled", "observational", "optional", "required"):
            raise ValueError(
                "mode must be disabled, observational, optional or required"
            )
        if mode == "disabled":
            return result
        runtime = deepcopy(settings["runtime"])
        if runtime["device"] not in ("cpu", "cuda"):
            raise ValueError("device must be cpu or cuda; no provider fallback")
        if not os.path.isabs(runtime["bundle_manifest"]):
            raise ValueError(
                "an absolute, operator-supplied bundle_manifest is required"
            )
        isolation = settings["isolation"]
        cpus = tuple(int(value) for value in isolation["cpu_affinity"].split(","))
        available = set(available_cpus)
        if not cpus or len(cpus) != len(set(cpus)) or not set(cpus) < available:
            raise ValueError("VO CPU affinity must leave at least one baseline CPU")
        address_space = isolation["address_space_limit_mb"]
        if not isinstance(address_space, int) or isinstance(address_space, bool):
            raise ValueError("address_space_limit_mb must be an integer")
        _positive(address_space, "address_space_limit_mb")
        if isolation["resource_budget_verified"] is not True:
            raise ValueError("CPU/memory isolation requires operator verification")
        if (
            runtime["device"] == "cuda"
            and isolation.get("gpu_budget_verified") is not True
        ):
            raise ValueError("CUDA requires separately verified GPU resource isolation")
        rss = _positive(isolation["maximum_process_rss_mb"], "maximum_process_rss_mb")
        if not isinstance(rss, int) or rss >= address_space:
            raise ValueError("integer RSS bound must be below address-space limit")
        bounds = settings["bounds"]
        for name, maximum in (
            ("fusion_startup_ms", 60000),
            ("fusion_qualification_ms", 60000),
            ("fusion_maximum_interval_ms", 10000),
            ("fusion_maximum_silence_ms", 10000),
            ("fusion_maximum_source_age_ms", 10000),
            ("fusion_maximum_inference_ms", 10000),
            ("fusion_recovery_ms", 10000),
        ):
            value = _positive(bounds[name], name)
            if not isinstance(value, int) or value > maximum:
                raise ValueError(f"{name} must be an integer at most {maximum}")
        if bounds["fusion_qualification_ms"] >= bounds["fusion_startup_ms"]:
            raise ValueError("qualification must fit inside startup")
        parameters = result.estimator["state_estimator"]["ros__parameters"]
        expected = {"fuse_models::Unicycle2D": 2, "fuse_models::Omnidirectional3D": 3}
        model = parameters["motion_models"]["mobile_base_motion"]["type"]
        if settings["sensor"]["dimensions"] != expected[model]:
            raise ValueError(
                "VO dimensions must match the unchanged baseline motion model"
            )
        if (
            settings["sensor"]["base_frame"]
            != parameters["filtered_publisher"]["base_link_frame_id"]
        ):
            raise ValueError("VO base must match the unchanged baseline state body")
        if settings["sensor"]["topic"] != "/stereo_visual_odometry/increment":
            raise ValueError(
                "sensor topic must match the installed producer's incremental topic"
            )
        lag = _positive(parameters["lag_duration"], "baseline lag_duration")
        if (
            bounds["fusion_maximum_source_age_ms"]
            + bounds["fusion_maximum_interval_ms"]
        ) / 1000 >= lag:
            raise ValueError(
                "both source endpoints must fit unchanged baseline history"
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
        result.cpus = cpus
        result.baseline_cpus = tuple(sorted(available - set(cpus)))
        result.address_space_mb = address_space
        if mode == "observational":
            result.reason = "observational only; manually controlled, no Fuse sensor"
            return result
        if not profile:
            result.reason = "unknown measurement profile; observation may run but Fuse input is absent"
            return result
        sensor = deepcopy(settings["sensor"])
        sensor.update(profile["sensor"])
        for key in ("dimensions", "base_frame", "topic", "admission_topic"):
            if sensor[key] != settings["sensor"][key]:
                raise ValueError(f"profile cannot override robot wiring: {key}")
        physical_frame = sensor.get("physical_base_frame", sensor["base_frame"])
        if not isinstance(physical_frame, str) or not physical_frame.strip():
            raise ValueError("physical_base_frame must name the calibrated rigid body")
        point = sensor.get("state_point_in_physical_base", [0.0, 0.0, 0.0])
        if not isinstance(point, (list, tuple)) or len(point) != 3:
            raise ValueError(
                "state_point_in_physical_base needs three body coordinates"
            )
        if any(
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
            for value in point
        ):
            raise ValueError(
                "state_point_in_physical_base coordinates must be finite numbers"
            )
        sensor["physical_base_frame"] = physical_frame
        sensor["state_point_in_physical_base"] = [float(value) for value in point]
        for key in ("maximum_linear_velocity", "maximum_angular_velocity"):
            sensor[key] = float(_positive(sensor.get(key, 0.0), key))
        expected_dimensions = settings["sensor"]["dimensions"]
        for key in ("exact_extrinsic", "independent_measurement_profile"):
            if sensor.get(key) is not True:
                raise ValueError(f"characterized {key} is required")
        if not sensor.get("extrinsic_provenance"):
            raise ValueError("extrinsic provenance is required")
        if expected_dimensions == 2:
            for key in (
                "attitude_topic",
                "attitude_world_frame",
                "attitude_provenance",
            ):
                if not sensor.get(key):
                    raise ValueError(f"source-stamped gravity {key} is required")
            if sensor.get("independent_attitude_profile") is not True:
                raise ValueError(
                    "Core requires independent gravity attitude; baseline IMU is correlated"
                )
        noise = profile["observation_noise"]
        _positive(noise["stddev_px"], "characterized original-resolution pixel noise")
        if not noise["provenance"]:
            raise ValueError("pixel noise/correlation provenance is required")
        sensor["maximum_source_age"] = bounds["fusion_maximum_source_age_ms"] / 1000
        parameters["sensor_models"]["visual_odometry"] = {
            "type": "moveit_pro_nav_ros::VisualOdometry",
            "motion_models": ["mobile_base_motion"],
        }
        parameters["visual_odometry"] = sensor
        runtime.update(
            observation_noise_stddev_px=noise["stddev_px"],
            observation_noise_provenance=noise["provenance"],
        )
        result.reason = (
            "conditional sensor configured; readiness requires live Core STATUS"
        )
    except (KeyError, TypeError, ValueError, AttributeError, OverflowError) as error:
        # A malformed profile must not leave a partially qualified producer or sensor.
        result.estimator = deepcopy(baseline)
        result.producer = {}
        result.reason = f"VO unavailable: {error}; baseline unchanged"
    return result


def load_configuration(
    baseline_path, settings_path, profile_path="", available_cpus=None
):
    """Read baseline first and contain all optional-file failures."""
    with open(baseline_path, encoding="utf-8") as stream:
        baseline = yaml.safe_load(stream)
    try:
        with open(settings_path, encoding="utf-8") as stream:
            settings = yaml.safe_load(stream)
        profile = None
        if profile_path:
            with open(profile_path, encoding="utf-8") as stream:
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


def launch_estimator(context, *, package, condition=None):
    """Reuse the same launch actions for planar lunar and spatial hangar Fuse."""
    from ament_index_python.packages import get_package_share_directory
    from launch.actions import ExecuteProcess, LogInfo, RegisterEventHandler
    from launch.event_handlers import OnShutdown
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import Node
    import sys
    import tempfile

    share = Path(get_package_share_directory(package))
    prefix = package.upper()
    config = load_configuration(
        share / "config/fuse/fuse.yaml",
        os.environ.get(f"{prefix}_VO_SETTINGS", share / "config/visual_odometry.yaml"),
        os.environ.get(f"{prefix}_VO_PROFILE", ""),
    )
    if config.producer:
        try:
            from ament_index_python.packages import get_package_prefix
            import xml.etree.ElementTree as ET

            core = Path(get_package_prefix("moveit_pro_nav_ros"))
            core_share = core / "share/moveit_pro_nav_ros"
            if not (core_share / "launch/stereo_visual_odometry.launch.py").is_file():
                raise ValueError("installed Core producer launch file is absent")
            sensors = config.estimator["state_estimator"]["ros__parameters"][
                "sensor_models"
            ]
            if "visual_odometry" in sensors:
                description = core_share / "visual_odometry_plugins.xml"
                classes = ET.parse(description).getroot().findall("class")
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
            config.estimator["state_estimator"]["ros__parameters"].pop(
                "visual_odometry", None
            )
            config.estimator["state_estimator"]["ros__parameters"]["sensor_models"].pop(
                "visual_odometry", None
            )
            config.producer = {}
            config.reason = f"managed Core unavailable: {error}; baseline unchanged"
    use_sim_time = LaunchConfiguration("use_sim_time")
    baseline_prefix = []
    if config.producer:
        baseline_prefix = [
            "taskset --cpu-list " + ",".join(map(str, config.baseline_cpus))
        ]

    def parameter_file(parameters):
        with tempfile.NamedTemporaryFile(
            mode="w", suffix=".yaml", delete=False
        ) as stream:
            path = Path(stream.name)
            try:
                stream.write(dump_parameters(parameters))
            except Exception:
                path.unlink(missing_ok=True)
                raise
        return path

    estimator_path = parameter_file(config.estimator)
    actions = [
        LogInfo(msg=f"{package} VO: {config.reason}"),
        Node(
            package="fuse_optimizers",
            executable="fixed_lag_smoother_node",
            name="state_estimator",
            parameters=[
                str(estimator_path),
                {"use_sim_time": use_sim_time},
            ],
            prefix=baseline_prefix,
            condition=condition,
            respawn=LaunchConfiguration("use_respawn"),
            respawn_delay=2.0,
            output="screen",
        ),
    ]
    actions.append(
        RegisterEventHandler(
            OnShutdown(
                on_shutdown=lambda event, context: estimator_path.unlink(
                    missing_ok=True
                )
            )
        )
    )
    observational = bool(config.producer) and (
        config.producer["stereo_visual_odometry"]["ros__parameters"]["fusion_mode"]
        == "observational"
    )
    if config.producer and (
        observational or condition is None or condition.evaluate(context)
    ):
        path = None
        try:
            path = parameter_file(config.producer)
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
            )
            actions.extend(
                [
                    process,
                    RegisterEventHandler(
                        OnShutdown(
                            on_shutdown=lambda event, context: path.unlink(
                                missing_ok=True
                            )
                        )
                    ),
                ]
            )
        except (OSError, ValueError, yaml.YAMLError) as error:
            if path is not None:
                path.unlink(missing_ok=True)
            actions.append(
                LogInfo(
                    msg=f"VO process setup unavailable: {error}; baseline continues"
                )
            )
    return actions
