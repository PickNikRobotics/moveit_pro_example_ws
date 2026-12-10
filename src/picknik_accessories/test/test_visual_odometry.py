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

"""CPU configuration fixtures; synthetic profiles never qualify deployment inputs."""

import os
from pathlib import Path
import subprocess
import sys

import pytest
import yaml

from picknik_accessories.visual_odometry import configure, load_configuration


ROOT = Path(__file__).parents[2]


def inputs(package):
    root = ROOT / package / "config"
    return (
        yaml.safe_load((root / "fuse/fuse.yaml").read_text()),
        yaml.safe_load((root / "visual_odometry.yaml").read_text()),
    )


def qualified_settings(package, mode="optional"):
    baseline, settings = inputs(package)
    settings["mode"] = mode
    settings["runtime"]["bundle_manifest"] = "/fixture/models/manifest.yaml"
    settings["isolation"].update(
        cpu_affinity="1",
        address_space_limit_mb=2048,
        maximum_process_rss_mb=1024,
        resource_budget_verified=True,
    )
    return baseline, settings


def synthetic_profile():
    """Declared independent low-noise fixture, not an IMU/deployed-feature claim."""
    return {
        "sensor": {
            "exact_extrinsic": True,
            "extrinsic_provenance": "CPU fixture fixed transform",
            "independent_measurement_profile": True,
            "maximum_linear_velocity": 2.0,
            "maximum_angular_velocity": 2.0,
            "attitude_topic": "/fixture/gravity_attitude",
            "attitude_world_frame": "fixture_gravity",
            "attitude_provenance": "independently sampled synthetic attitude errors",
            "independent_attitude_profile": True,
        },
        "observation_noise": {
            "stddev_px": 0.05,
            "provenance": "CPU Gaussian independent original-resolution pixels, exact calibration",
        },
    }


@pytest.mark.parametrize("package", ["lunar_sim", "hangar_sim"])
def test_disabled_ignores_models_resources_and_profiles(package):
    baseline, settings = inputs(package)
    settings["runtime"] = None
    settings["isolation"] = None
    decision = configure(baseline, settings, None, {0})
    assert decision.estimator == baseline
    assert not decision.producer


@pytest.mark.parametrize("package", ["lunar_sim", "hangar_sim"])
@pytest.mark.parametrize("mode", ["observational", "optional", "required"])
def test_unknown_profile_never_modifies_baseline(package, mode):
    baseline, settings = qualified_settings(package, mode)
    result = configure(baseline, settings, None, {0, 1})
    assert result.estimator == baseline
    runtime = result.producer["stereo_visual_odometry"]["ros__parameters"]
    assert runtime["fusion_mode"] == mode
    assert runtime["autostart"] is (mode != "observational")
    assert runtime["observation_noise_stddev_px"] == 0
    assert runtime["observation_noise_provenance"] == ""
    assert result.cpus == (1,)
    assert result.baseline_cpus == (0,)


@pytest.mark.parametrize("package", ["lunar_sim", "hangar_sim"])
def test_conditional_positive_profile_preserves_baseline_and_history(package):
    baseline, settings = qualified_settings(package)
    result = configure(baseline, settings, synthetic_profile(), {0, 1})
    parameters = result.estimator["state_estimator"]["ros__parameters"]
    sensor = parameters.pop("visual_odometry")
    assert (
        parameters["sensor_models"].pop("visual_odometry")["type"]
        == "moveit_pro_nav_ros::VisualOdometry"
    )
    assert result.estimator == baseline
    assert sensor["dimensions"] == (2 if package == "lunar_sim" else 3)
    assert sensor["maximum_source_age"] == 0.2
    producer = result.producer["stereo_visual_odometry"]["ros__parameters"]
    assert producer["fusion_admission_topic"] == sensor["admission_topic"]
    assert producer["observation_noise_stddev_px"] == 0.05
    assert "CPU" in producer["observation_noise_provenance"]
    assert producer["camera_frame"] == settings["runtime"]["camera_frame"]
    assert baseline["state_estimator"]["ros__parameters"]["lag_duration"] == 0.5


@pytest.mark.parametrize(
    "section,key,value",
    [
        ("runtime", "bundle_manifest", "relative/manifest.yaml"),
        ("runtime", "device", "fallback"),
        ("runtime", "device", "cuda"),
        ("isolation", "cpu_affinity", "0,1"),
        ("isolation", "cpu_affinity", "9"),
        ("isolation", "cpu_affinity", "1,1"),
        ("isolation", "resource_budget_verified", False),
        ("isolation", "address_space_limit_mb", 0),
        ("isolation", "maximum_process_rss_mb", 0),
        ("isolation", "maximum_process_rss_mb", 2048),
        ("bounds", "fusion_startup_ms", 0),
        ("bounds", "fusion_recovery_ms", 10001),
        ("bounds", "fusion_qualification_ms", 5000),
        ("bounds", "fusion_maximum_source_age_ms", 300),
        ("sensor", "dimensions", 3),
        ("sensor", "base_frame", "chassis_link"),
        ("sensor", "topic", "/stereo_visual_odometry/odometry"),
    ],
)
def test_invalid_vo_is_contained(section, key, value):
    baseline, settings = qualified_settings("lunar_sim")
    settings[section][key] = value
    result = configure(baseline, settings, synthetic_profile(), {0, 1})
    assert result.estimator == baseline
    assert not result.producer
    assert "unavailable" in result.reason


def test_baseline_imu_cannot_be_relabeled_independent():
    baseline, settings = qualified_settings("lunar_sim")
    profile = synthetic_profile()
    profile["sensor"]["attitude_topic"] = "/imu_sensor_broadcaster/imu"
    profile["sensor"]["independent_attitude_profile"] = False
    result = configure(baseline, settings, profile, {0, 1})
    assert result.estimator == baseline
    assert "correlated" in result.reason


@pytest.mark.parametrize(
    "field,value", [("dimensions", 3), ("base_frame", "chassis_link")]
)
def test_profile_cannot_redesign_lunar_state(field, value):
    baseline, settings = qualified_settings("lunar_sim")
    profile = synthetic_profile()
    profile["sensor"][field] = value
    result = configure(baseline, settings, profile, {0, 1})
    assert result.estimator == baseline
    assert not result.producer


@pytest.mark.parametrize("contents", ["[broken", "null", "mode: optional"])
def test_bad_settings_file_preserves_baseline(tmp_path, contents):
    baseline = ROOT / "lunar_sim/config/fuse/fuse.yaml"
    path = tmp_path / "settings.yaml"
    path.write_text(contents)
    result = load_configuration(baseline, path, available_cpus={0, 1})
    assert result.estimator == yaml.safe_load(baseline.read_text())
    assert not result.producer


def test_missing_profile_does_not_break_baseline(tmp_path):
    baseline = ROOT / "lunar_sim/config/fuse/fuse.yaml"
    result = load_configuration(baseline, tmp_path / "absent", tmp_path / "profile")
    assert result.estimator == yaml.safe_load(baseline.read_text())
    assert not result.producer


@pytest.mark.parametrize("package", ["lunar_sim", "hangar_sim"])
def test_conditional_physical_mounting_preserves_state_identity(package):
    baseline, settings = qualified_settings(package)
    profile = synthetic_profile()
    result = configure(baseline, settings, profile, {0, 1})
    sensor = result.estimator["state_estimator"]["ros__parameters"]["visual_odometry"]
    assert (
        sensor["base_frame"]
        == baseline["state_estimator"]["ros__parameters"]["filtered_publisher"][
            "base_link_frame_id"
        ]
    )
    assert sensor["physical_base_frame"] == settings["sensor"]["physical_base_frame"]
    assert (
        sensor["state_point_in_physical_base"]
        == settings["sensor"]["state_point_in_physical_base"]
    )
    assert all(
        isinstance(coordinate, float)
        for coordinate in sensor["state_point_in_physical_base"]
    )


@pytest.mark.parametrize(
    "key,value",
    [
        ("physical_base_frame", ""),
        ("physical_base_frame", None),
        ("state_point_in_physical_base", [0.0, 0.0]),
        ("state_point_in_physical_base", [0.0, 0.0, float("nan")]),
        ("state_point_in_physical_base", [0.0, float("inf"), 0.0]),
        ("state_point_in_physical_base", [False, 0.0, 0.0]),
        ("state_point_in_physical_base", "0 0 0"),
    ],
)
def test_invalid_physical_mounting_does_not_enable_inference(key, value):
    baseline, settings = qualified_settings("lunar_sim")
    profile = synthetic_profile()
    profile["sensor"][key] = value
    result = configure(baseline, settings, profile, {0, 1})
    assert result.estimator == baseline
    assert not result.producer
    assert key in result.reason


def test_omitted_physical_fields_keep_legacy_zero_point_contract():
    baseline, settings = qualified_settings("hangar_sim")
    settings["sensor"].pop("physical_base_frame")
    settings["sensor"].pop("state_point_in_physical_base")
    result = configure(baseline, settings, synthetic_profile(), {0, 1})
    sensor = result.estimator["state_estimator"]["ros__parameters"]["visual_odometry"]
    assert sensor["physical_base_frame"] == sensor["base_frame"]
    assert sensor["state_point_in_physical_base"] == [0.0, 0.0, 0.0]


@pytest.mark.parametrize("package", ["lunar_sim", "hangar_sim"])
@pytest.mark.parametrize("key", ["maximum_linear_velocity", "maximum_angular_velocity"])
@pytest.mark.parametrize("value", [0.0, -1.0, float("nan"), float("inf"), True, None])
def test_invalid_platform_bounds_cannot_enable_fusion(package, key, value):
    baseline, settings = qualified_settings(package)
    profile = synthetic_profile()
    profile["sensor"][key] = value
    result = configure(baseline, settings, profile, {0, 1})
    assert result.estimator == baseline
    assert not result.producer
    assert key in result.reason


@pytest.mark.parametrize("package", ["lunar_sim", "hangar_sim"])
def test_integer_platform_bounds_are_serialized_as_ros_doubles(package):
    baseline, settings = qualified_settings(package)
    profile = synthetic_profile()
    profile["sensor"]["maximum_linear_velocity"] = 2
    result = configure(baseline, settings, profile, {0, 1})
    sensor = result.estimator["state_estimator"]["ros__parameters"]["visual_odometry"]
    assert sensor["maximum_linear_velocity"] == 2.0
    assert isinstance(sensor["maximum_linear_velocity"], float)


def test_process_bounds_are_inherited_by_child():
    wrapper = Path(__file__).parents[1] / "picknik_accessories/vo_process.py"
    cpu = min(os.sched_getaffinity(0))
    child = subprocess.run(
        [
            sys.executable,
            str(wrapper),
            str(cpu),
            "128",
            sys.executable,
            "-c",
            "import os,resource; print(sorted(os.sched_getaffinity(0))); "
            "print(resource.getrlimit(resource.RLIMIT_AS))",
        ],
        capture_output=True,
        text=True,
        check=True,
    )
    assert child.stdout.splitlines() == [f"[{cpu}]", str((128 * 1024 * 1024,) * 2)]


@pytest.mark.parametrize("mode", ["optional", "required"])
@pytest.mark.parametrize(
    "key,value",
    [
        ("notes", []),
        ("extrinsic_covariance", [[1.0], [2.0]]),
        ("attitude_provenance", []),
        ("robust_loss_scale", []),
    ],
)
def test_unsupported_profile_parameters_cannot_break_baseline(mode, key, value):
    baseline, settings = qualified_settings("lunar_sim", mode)
    profile = synthetic_profile()
    profile["sensor"][key] = value
    result = configure(baseline, settings, profile, {0, 1})
    assert result.estimator == baseline
    assert not result.producer


@pytest.mark.parametrize(
    "key,value",
    [
        ("notes", []),
        ("queue_depth", []),
        ("model_width", True),
        ("camera_frame", []),
        ("pose_variance", float("nan")),
    ],
)
def test_runtime_schema_rejects_ros_invalid_values(key, value):
    baseline, settings = qualified_settings("lunar_sim")
    settings["runtime"][key] = value
    result = configure(baseline, settings, synthetic_profile(), {0, 1})
    assert result.estimator == baseline
    assert not result.producer


def test_integer_noise_and_runtime_doubles_are_normalized():
    baseline, settings = qualified_settings("lunar_sim")
    settings["runtime"]["pose_variance"] = 1
    profile = synthetic_profile()
    profile["observation_noise"]["stddev_px"] = 1
    runtime = configure(baseline, settings, profile, {0, 1}).producer[
        "stereo_visual_odometry"
    ]["ros__parameters"]
    assert isinstance(runtime["pose_variance"], float)
    assert isinstance(runtime["observation_noise_stddev_px"], float)


@pytest.mark.parametrize("affinity", [1, "", "0-1", "1,", "1,other"])
def test_cpu_affinity_error_names_expected_form(affinity):
    baseline, settings = qualified_settings("lunar_sim")
    settings["isolation"]["cpu_affinity"] = affinity
    result = configure(baseline, settings, None, {0, 1})
    assert result.estimator == baseline
    assert "cpu_affinity" in result.reason
    assert "comma-separated" in result.reason


@pytest.mark.parametrize("topic", ["/imu_sensor_broadcaster/imu", "/ground_truth/odom"])
def test_known_correlated_or_truth_attitude_cannot_be_asserted_independent(topic):
    baseline, settings = qualified_settings("lunar_sim")
    profile = synthetic_profile()
    profile["sensor"]["attitude_topic"] = topic
    result = configure(baseline, settings, profile, {0, 1})
    assert result.estimator == baseline
    assert not result.producer


def test_yaml_shared_lists_do_not_emit_ros_unsupported_aliases():
    from picknik_accessories.visual_odometry import dump_parameters

    shared = ["x", "y"]
    encoded = dump_parameters(
        {"node": {"ros__parameters": {"first": shared, "second": shared}}}
    )
    # A serialized ROS parameter contract must not contain YAML aliases.
    assert yaml.safe_load(encoded) == {
        "node": {"ros__parameters": {"first": shared, "second": shared}}
    }
    assert not list(
        event
        for event in yaml.parse(encoded)
        if isinstance(event, yaml.events.AliasEvent)
    )


@pytest.mark.parametrize(
    "key,value,accepted",
    [
        ("fusion_startup_ms", 60000, True),
        ("fusion_startup_ms", 60001, False),
        ("fusion_qualification_ms", 4999, True),
        ("fusion_qualification_ms", 5000, False),
        ("fusion_maximum_source_age_ms", 299, True),
        ("fusion_maximum_source_age_ms", 300, False),
    ],
)
def test_timing_boundaries_preserve_strict_eligibility(key, value, accepted):
    baseline, settings = qualified_settings("lunar_sim")
    settings["bounds"][key] = value
    result = configure(baseline, settings, synthetic_profile(), {0, 1})
    assert bool(result.producer) is accepted


def test_lunar_state_point_tracks_authoritative_rigid_urdf_chain():
    import xml.etree.ElementTree as ET

    _, settings = inputs("lunar_sim")
    joint = ET.parse(ROOT / "lunar_sim/description/husky_a300_mujoco.xacro").find(
        ".//joint[@name='footprint_joint']"
    )
    assert joint.get("type") == "fixed"
    assert joint.find("parent").get("link") == settings["sensor"]["base_frame"]
    assert joint.find("child").get("link") == "base_link"
    assert [float(v) for v in joint.find("origin").get("rpy").split()] == [
        0.0,
        0.0,
        0.0,
    ]
    offset = [float(v) for v in joint.find("origin").get("xyz").split()]
    platform = ET.parse(
        ROOT
        / "external_dependencies/clearpath_common/clearpath_platform_description/urdf/a300/a300.urdf.xacro"
    )
    block = next(
        element
        for element in platform.getroot().iter()
        if element.tag.endswith("}if") and "diff_4wd" in element.get("value", "")
    )
    properties = {
        element.get("name"): element.get("value")
        for element in block
        if element.tag.endswith("}property")
    }
    assert [float(properties["chassis_" + axis]) for axis in "xyz"] == [0.0, 0.0, 0.0]
    assert settings["sensor"]["physical_base_frame"] == "chassis_link"
    assert settings["sensor"]["state_point_in_physical_base"] == [
        -value for value in offset
    ]


@pytest.mark.parametrize(
    "package,model",
    [("lunar_sim", "husky_a300.xml"), ("hangar_sim", "ur5e_ridgeback.xml")],
)
def test_physical_camera_site_is_rigidly_carried_by_configured_body(package, model):
    import xml.etree.ElementTree as ET

    _, settings = inputs(package)
    tree = ET.parse(ROOT / package / "description" / model)
    body = tree.find(f".//body[@name='{settings['sensor']['physical_base_frame']}']")
    site = body.find(f"site[@name='{settings['runtime']['camera_frame']}']")
    assert site is not None
    assert len([float(v) for v in site.get("pos").split()]) == 3
    assert [float(v) for v in site.get("xyaxes").split()] == [0, -1, 0, 0, 0, -1]


@pytest.mark.parametrize(
    "topic",
    [
        "imu_sensor_broadcaster/imu",
        "//imu_sensor_broadcaster/imu",
        "ground_truth/odom",
        "/odom_filtered",
    ],
)
def test_independent_attitude_guard_normalizes_topic_spelling(topic):
    baseline, settings = qualified_settings("lunar_sim")
    profile = synthetic_profile()
    profile["sensor"]["attitude_topic"] = topic
    result = configure(baseline, settings, profile, {0, 1})
    assert result.estimator == baseline
    assert not result.producer


@pytest.mark.parametrize(
    "key,value,accepted",
    [
        ("queue_depth", 32, True),
        ("queue_depth", 33, False),
        ("min_pnp_points", 5, False),
        ("min_pnp_points", 6, True),
        ("model_width", 1, False),
        ("model_width", 4097, False),
        ("score_threshold", 0, True),
        ("score_threshold", 1.1, False),
        ("min_match_score", 0, True),
        ("min_match_score", 1, False),
        ("pnp_confidence", 1, False),
        ("min_pnp_inlier_ratio", 1.1, False),
        ("max_epipolar_error_px", 2, False),
        ("max_pnp_reprojection_residual_px", 2, False),
        ("pose_discontinuity_variance", 1e6, False),
    ],
)
def test_runtime_native_boundaries_are_mirrored(key, value, accepted):
    baseline, settings = qualified_settings("lunar_sim")
    settings["runtime"][key] = value
    result = configure(baseline, settings, synthetic_profile(), {0, 1})
    assert bool(result.producer) is accepted


def test_runtime_camera_and_odom_frames_must_differ():
    baseline, settings = qualified_settings("lunar_sim")
    settings["runtime"]["odom_frame"] = settings["runtime"]["camera_frame"]
    result = configure(baseline, settings, synthetic_profile(), {0, 1})
    assert result.estimator == baseline
    assert not result.producer


@pytest.mark.parametrize("limit,accepted", [(15.7, True), (15.8, False)])
def test_angular_bound_capture_interval_remains_unambiguous(limit, accepted):
    baseline, settings = qualified_settings("lunar_sim")
    profile = synthetic_profile()
    profile["sensor"]["maximum_angular_velocity"] = limit
    result = configure(baseline, settings, profile, {0, 1})
    assert bool(result.producer) is accepted
