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

"""Exercise actual shared launch actions without loading models or a simulator."""

from pathlib import Path
from unittest.mock import patch

import pytest
import yaml

from launch import LaunchContext
from launch.actions import ExecuteProcess, RegisterEventHandler
from launch.conditions import IfCondition
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from test_visual_odometry import synthetic_profile
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
from picknik_accessories.visual_odometry import launch_estimator


ROOT = Path(__file__).parents[2]


@pytest.fixture(autouse=True)
def cleanup_launch_files(monkeypatch):
    created = []
    original = launch_estimator

    def tracked(*args, **kwargs):
        actions = original(*args, **kwargs)
        created.extend(actions)
        return actions

    monkeypatch.setitem(globals(), "launch_estimator", tracked)
    yield
    for action in created:
        if isinstance(action, RegisterEventHandler):
            action.event_handler.handle(
                Shutdown(reason="test complete"), LaunchContext()
            )


@pytest.mark.parametrize("package", ["lunar_sim", "hangar_sim"])
def test_disabled_creates_only_baseline_estimator(package):
    context = LaunchContext()
    context.launch_configurations.update(use_sim_time="false", use_respawn="false")
    with patch(
        "ament_index_python.packages.get_package_share_directory",
        return_value=str(ROOT / package),
    ), patch(
        "moveit_studio_utils_py.launch_common.NodeWithAnsiLogging", wraps=Node
    ) as constructor:
        actions = launch_estimator(context, package=package)
    params_path = Path(constructor.call_args.kwargs["parameters"][0])
    baseline = yaml.safe_load((ROOT / package / "config/fuse/fuse.yaml").read_text())
    assert yaml.safe_load(params_path.read_text()) == baseline
    for action in actions:
        if isinstance(action, RegisterEventHandler):
            action.event_handler.handle(Shutdown(reason="test complete"), context)
    assert not params_path.exists()
    assert len([action for action in actions if isinstance(action, Node)]) == 1
    assert not any(
        isinstance(action, ExecuteProcess) and not isinstance(action, Node)
        for action in actions
    )


@pytest.mark.parametrize("package", ["lunar_sim", "hangar_sim"])
@pytest.mark.parametrize("mode", ["optional", "required"])
def test_invalid_model_resource_setup_cannot_remove_baseline(
    package, mode, tmp_path, monkeypatch
):
    settings = yaml.safe_load(
        (ROOT / package / "config/visual_odometry.yaml").read_text()
    )
    settings["mode"] = mode
    path = tmp_path / "settings.yaml"
    path.write_text(yaml.safe_dump(settings))
    monkeypatch.setenv(f"{package.upper()}_VO_SETTINGS", str(path))
    context = LaunchContext()
    context.launch_configurations.update(use_sim_time="false", use_respawn="false")
    with patch(
        "ament_index_python.packages.get_package_share_directory",
        return_value=str(ROOT / package),
    ):
        actions = launch_estimator(context, package=package)
    assert len(actions) == 3
    assert isinstance(actions[1], Node)


@pytest.mark.parametrize("package", ["lunar_sim", "hangar_sim"])
def test_optional_process_is_separate_and_configuration_is_cleaned(
    package, tmp_path, monkeypatch
):
    settings = yaml.safe_load(
        (ROOT / package / "config/visual_odometry.yaml").read_text()
    )
    settings["mode"] = "optional"
    settings["runtime"]["bundle_manifest"] = "/fixture/absent-manifest.yaml"
    settings["isolation"].update(
        cpu_affinity="1",
        address_space_limit_mb=2048,
        maximum_process_rss_mb=1024,
        resource_budget_verified=True,
    )
    path = tmp_path / "settings.yaml"
    path.write_text(yaml.safe_dump(settings))
    monkeypatch.setenv(f"{package.upper()}_VO_SETTINGS", str(path))
    context = LaunchContext()
    context.launch_configurations.update(use_sim_time="false", use_respawn="false")
    core = tmp_path / "installed-core"
    (core / "share/moveit_pro_nav_ros/launch").mkdir(parents=True)
    (core / "share/moveit_pro_nav_ros/launch/stereo_visual_odometry.launch.py").touch()
    (core / "share/moveit_pro_nav_ros/visual_odometry_plugins.xml").write_text(
        '<library><class name="moveit_pro_nav_ros::VisualOdometry"/></library>'
    )
    (core / "lib").mkdir()
    (core / "lib/libvisual_odometry_sensor.so").touch()
    with patch(
        "ament_index_python.packages.get_package_share_directory",
        return_value=str(ROOT / package),
    ), patch("os.sched_getaffinity", return_value={0, 1}), patch(
        "ament_index_python.packages.get_package_prefix", return_value=str(core)
    ):
        actions = launch_estimator(context, package=package)
    assert isinstance(actions[1], Node)
    assert isinstance(actions[3], ExecuteProcess)
    command = [
        perform_substitutions(context, substitutions)
        for substitutions in actions[3].cmd
    ]
    assert command[1].endswith("vo_process.py")
    assert command[2:4] == ["1", "2048"]
    assert "stereo_visual_odometry.launch.py" in command
    params_path = Path(command[-1].split(":=", 1)[1])
    try:
        parameters = yaml.safe_load(params_path.read_text())["stereo_visual_odometry"][
            "ros__parameters"
        ]
        assert parameters["autostart"] is True
        assert parameters["observation_noise_stddev_px"] == 0.0
        assert parameters["fusion_admission_topic"] == "/visual_odometry/admitted"
    finally:
        for action in actions:
            if isinstance(action, RegisterEventHandler):
                action.event_handler.handle(Shutdown(reason="test complete"), context)
    assert not params_path.exists()


@pytest.mark.parametrize("package", ["lunar_sim", "hangar_sim"])
@pytest.mark.parametrize("mode", ["observational", "optional", "required"])
def test_missing_installed_core_preserves_baseline(
    package, mode, tmp_path, monkeypatch
):
    settings = yaml.safe_load(
        (ROOT / package / "config/visual_odometry.yaml").read_text()
    )
    settings["mode"] = mode
    settings["runtime"]["bundle_manifest"] = "/fixture/manifest.yaml"
    settings["isolation"].update(
        cpu_affinity="1",
        address_space_limit_mb=2048,
        maximum_process_rss_mb=1024,
        resource_budget_verified=True,
    )
    path = tmp_path / "settings.yaml"
    path.write_text(yaml.safe_dump(settings))
    monkeypatch.setenv(f"{package.upper()}_VO_SETTINGS", str(path))
    context = LaunchContext()
    context.launch_configurations.update(use_sim_time="false", use_respawn="false")
    with patch(
        "ament_index_python.packages.get_package_share_directory",
        return_value=str(ROOT / package),
    ), patch("os.sched_getaffinity", return_value={0, 1}), patch(
        "ament_index_python.packages.get_package_prefix",
        return_value=str(tmp_path / "missing-core"),
    ):
        actions = launch_estimator(context, package=package)
    assert len(actions) == 3
    assert isinstance(actions[1], Node)


@pytest.mark.parametrize("package", ["lunar_sim", "hangar_sim"])
@pytest.mark.parametrize("mode", ["observational", "optional", "required"])
@pytest.mark.parametrize("use_fuse", ["true", "false"])
@pytest.mark.parametrize("sensor_available", [True, False])
def test_observer_is_independent_of_fuse_prerequisites(
    package, mode, use_fuse, sensor_available, tmp_path, monkeypatch
):
    settings = yaml.safe_load(
        (ROOT / package / "config/visual_odometry.yaml").read_text()
    )
    settings["mode"] = mode
    settings["runtime"]["bundle_manifest"] = "/fixture/manifest.yaml"
    settings["isolation"].update(
        cpu_affinity="1",
        address_space_limit_mb=2048,
        maximum_process_rss_mb=1024,
        resource_budget_verified=True,
    )
    settings_path = tmp_path / "settings.yaml"
    settings_path.write_text(yaml.safe_dump(settings))
    profile_path = tmp_path / "profile.yaml"
    profile_path.write_text(yaml.safe_dump(synthetic_profile()))
    monkeypatch.setenv(f"{package.upper()}_VO_SETTINGS", str(settings_path))
    monkeypatch.setenv(f"{package.upper()}_VO_PROFILE", str(profile_path))
    core = tmp_path / "core"
    share = core / "share/moveit_pro_nav_ros"
    (share / "launch").mkdir(parents=True)
    (share / "launch/stereo_visual_odometry.launch.py").touch()
    if sensor_available:
        (share / "visual_odometry_plugins.xml").write_text(
            '<library><class name="moveit_pro_nav_ros::VisualOdometry"/></library>'
        )
        (core / "lib").mkdir()
        (core / "lib/libvisual_odometry_sensor.so").touch()
    context = LaunchContext()
    context.launch_configurations.update(
        use_sim_time="false", use_respawn="false", use_fuse=use_fuse
    )
    with patch(
        "ament_index_python.packages.get_package_share_directory",
        return_value=str(ROOT / package),
    ), patch(
        "ament_index_python.packages.get_package_prefix", return_value=str(core)
    ), patch(
        "os.sched_getaffinity", return_value={0, 1}
    ), patch(
        "moveit_studio_utils_py.launch_common.NodeWithAnsiLogging", wraps=Node
    ) as constructor:
        actions = launch_estimator(
            context,
            package=package,
            condition=IfCondition(LaunchConfiguration("use_fuse")),
        )
    estimator = next(action for action in actions if isinstance(action, Node))
    assert estimator.condition.evaluate(context) is (use_fuse == "true")
    estimator_path = Path(constructor.call_args.kwargs["parameters"][0])
    parameters = yaml.safe_load(estimator_path.read_text())["state_estimator"][
        "ros__parameters"
    ]
    assert ("visual_odometry" in parameters["sensor_models"]) is (
        mode != "observational" and sensor_available
    )
    producers = [
        action
        for action in actions
        if isinstance(action, ExecuteProcess) and not isinstance(action, Node)
    ]
    expected_producer = mode == "observational" or (
        sensor_available and use_fuse == "true"
    )
    assert len(producers) == int(expected_producer)
    if producers:
        command = [perform_substitutions(context, part) for part in producers[0].cmd]
        runtime_path = Path(command[-1].split(":=", 1)[1])
        runtime = yaml.safe_load(runtime_path.read_text())["stereo_visual_odometry"][
            "ros__parameters"
        ]
        assert runtime["fusion_mode"] == mode
        assert runtime["autostart"] is (mode != "observational")


@pytest.mark.parametrize("package", ["lunar_sim", "hangar_sim"])
def test_parameter_file_failure_uses_installed_baseline(package):
    context = LaunchContext()
    context.launch_configurations.update(use_sim_time="false", use_respawn="false")
    with patch(
        "ament_index_python.packages.get_package_share_directory",
        return_value=str(ROOT / package),
    ), patch(
        "picknik_accessories.visual_odometry._parameter_file",
        side_effect=OSError("fixture disk full"),
    ), patch(
        "moveit_studio_utils_py.launch_common.NodeWithAnsiLogging", wraps=Node
    ) as constructor:
        actions = launch_estimator(context, package=package)
    assert constructor.call_args.kwargs["parameters"][0] == str(
        ROOT / package / "config/fuse/fuse.yaml"
    )
    assert any(isinstance(action, Node) for action in actions)
    assert not any(
        isinstance(action, ExecuteProcess) and not isinstance(action, Node)
        for action in actions
    )


@pytest.mark.parametrize("package", ["lunar_sim", "hangar_sim"])
def test_baseline_dump_preserves_real_rcl_parameter_types(package, tmp_path):
    import rclpy
    from rclpy.context import Context
    from picknik_accessories.visual_odometry import dump_parameters

    baseline = yaml.safe_load((ROOT / package / "config/fuse/fuse.yaml").read_text())
    params = baseline["state_estimator"]["ros__parameters"]
    shared = ["x", "y"]
    params["alias_first"] = shared
    params["alias_second"] = shared
    path = tmp_path / "rcl.yaml"
    path.write_text(dump_parameters(baseline))
    context = Context()
    rclpy.init(args=["--ros-args", "--params-file", str(path)], context=context)
    node = None
    try:
        node = rclpy.create_node(
            "state_estimator",
            context=context,
            automatically_declare_parameters_from_overrides=True,
        )

        def leaves(mapping, prefix=""):
            for key, value in mapping.items():
                name = prefix + key
                if isinstance(value, dict):
                    yield from leaves(value, name + ".")
                else:
                    yield name, value

        for name, value in leaves(params):
            actual = node.get_parameter(name).value
            assert actual == value, name
            assert type(actual) is type(value), name
    finally:
        if node is not None:
            node.destroy_node()
        context.shutdown()


def test_missing_taskset_cannot_remove_baseline(tmp_path, monkeypatch):
    from test_visual_odometry import qualified_settings

    baseline, settings = qualified_settings("lunar_sim")
    path = tmp_path / "settings.yaml"
    path.write_text(yaml.safe_dump(settings))
    monkeypatch.setenv("LUNAR_SIM_VO_SETTINGS", str(path))
    context = LaunchContext()
    context.launch_configurations.update(use_sim_time="false", use_respawn="false")
    with patch(
        "ament_index_python.packages.get_package_share_directory",
        return_value=str(ROOT / "lunar_sim"),
    ), patch("os.sched_getaffinity", return_value={0, 1}), patch(
        "shutil.which", return_value=None
    ), patch(
        "moveit_studio_utils_py.launch_common.NodeWithAnsiLogging", wraps=Node
    ) as constructor:
        actions = launch_estimator(context, package="lunar_sim")
    assert (
        yaml.safe_load(Path(constructor.call_args.kwargs["parameters"][0]).read_text())
        == baseline
    )
    assert constructor.call_args.kwargs["prefix"] == []
    assert not any(
        isinstance(action, ExecuteProcess) and not isinstance(action, Node)
        for action in actions
    )
