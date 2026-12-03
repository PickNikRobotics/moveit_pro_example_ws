# Copyright 2026 PickNik Inc.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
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

"""Exercise idle mapping availability through ROS launch conditions."""

import ast
import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import GroupAction, IncludeLaunchDescription
from launch_ros.actions import Node
import pytest
import yaml

PACKAGE = Path(__file__).resolve().parents[1]


@pytest.fixture
def driver_launch(monkeypatch):
    """Load the driver launch interface without requiring an installed workspace."""
    spec = importlib.util.spec_from_file_location(
        "hangar_driver_launch",
        PACKAGE / "launch/sim/robot_drivers_to_persist_sim.launch.py",
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, "get_package_share_directory", lambda _: str(PACKAGE))
    monkeypatch.setattr(module, "_slam_from_config", lambda: "False")
    return module.generate_launch_description()


LAUNCH_BOOLEANS = [
    ("false", False),
    ("False", False),
    ("0", False),
    ("true", True),
    ("True", True),
    ("1", True),
]


@pytest.mark.parametrize("slam, slam_enabled", LAUNCH_BOOLEANS)
@pytest.mark.parametrize("localization, localization_enabled", LAUNCH_BOOLEANS)
@pytest.mark.parametrize("use_fuse", ["false", "true"])
def test_idle_mapping_requires_localization(
    driver_launch, slam, slam_enabled, localization, localization_enabled, use_fuse
):
    """The truth-only fallback cannot start Build Map; localized operation can."""
    context = LaunchContext()
    context.launch_configurations.update(
        slam=slam, localization=localization, use_fuse=use_fuse
    )
    actions = [
        child
        for group in driver_launch.entities
        if isinstance(group, GroupAction)
        for child in group.get_sub_entities()
    ]
    (mapping_launch,) = [
        action
        for action in actions
        if isinstance(action, IncludeLaunchDescription)
        and dict(action.launch_arguments).get("use_lifecycle_manager") == "true"
    ]
    (mapping_manager,) = [
        action
        for action in actions
        if isinstance(action, Node) and action.node_executable == "lifecycle_manager"
    ]
    expected = not slam_enabled and localization_enabled
    assert mapping_launch.condition.evaluate(context) is expected
    assert mapping_manager.condition.evaluate(context) is expected


def test_scan_gate_stops_before_amcl_and_shares_its_scan_topic() -> None:
    """The manager stops the shared scan gate before AMCL and both use its output."""
    launch = ast.parse((PACKAGE / "launch/sim/localization_launch.py").read_text())
    assert any(
        isinstance(node, ast.List)
        and [getattr(item, "value", None) for item in node.elts]
        == ["map_server", "amcl", "amcl_scan_gate"]
        for node in ast.walk(launch)
    )
    for key in ("output_topic", "scan_topic"):
        assert any(
            isinstance(node, ast.Dict)
            and any(
                isinstance(k, ast.Constant)
                and k.value == key
                and isinstance(v, ast.Name)
                and v.id == "AMCL_SCAN_TOPIC"
                for k, v in zip(node.keys, node.values)
            )
            for node in ast.walk(launch)
        )


@pytest.mark.parametrize(
    "node_key, substituted, overrides",
    [
        (key, substituted, None)
        for key in ("amcl", "/amcl", "/**", "/**/amcl")
        for substituted in (False, True)
    ]
    + [
        ("amcl", False, values)
        for values in (
            {"scan_topic": None, "transform_tolerance": None},
            {"scan_topic": ""},
            {"point_cloud_topic": "/points"},
        )
    ],
)
@pytest.mark.parametrize("namespace", ["", "robot"])
def test_scan_gate_resolves_amcl_parameter_files(
    tmp_path, monkeypatch, node_key, substituted, namespace, overrides
):
    """The gate uses ROS node matching and evaluates AMCL's supported substitutions."""
    spec = importlib.util.spec_from_file_location(
        "localization_launch", PACKAGE / "launch/sim/localization_launch.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, "NodeWithAnsiLogging", lambda **kwargs: kwargs)
    if hasattr(module, "get_package_share_directory"):
        monkeypatch.setattr(
            module, "get_package_share_directory", lambda _: str(PACKAGE)
        )
    opaque_calls = []
    composable_calls = []
    opaque = module.OpaqueFunction
    composable = module.ComposableNode

    def record_opaque(**kwargs):
        opaque_calls.append(kwargs)
        return opaque(**kwargs)

    def record_composable(**kwargs):
        composable_calls.append(kwargs)
        return composable(**kwargs)

    monkeypatch.setattr(module, "OpaqueFunction", record_opaque)
    monkeypatch.setattr(module, "ComposableNode", record_composable)
    module.generate_launch_description()
    (gate_call,) = [
        call for call in opaque_calls if call["function"] is module._scan_gate
    ]
    (amcl,) = [call for call in composable_calls if call["name"] == "amcl"]
    assert gate_call["args"][0] is amcl["parameters"][0]
    params_file = tmp_path / "params.yaml"
    scan = "$(var scan_source)" if substituted else "/custom_scan"
    tolerance = "$(var tolerance)" if substituted else "1.25"
    params_file.write_text(
        f'{node_key}:\n  ros__parameters:\n    scan_topic: "{scan}"\n    transform_tolerance: {tolerance}\n'
    )
    if node_key == "/**/amcl":
        with params_file.open("a") as stream:
            stream.write(
                "/**:\n  ros__parameters:\n    scan_topic: /generic\n    transform_tolerance: 0.5\n"
            )
    if overrides is not None:
        content = yaml.safe_load(params_file.read_text())
        for section in content.values():
            for key, value in overrides.items():
                if value is None:
                    section["ros__parameters"].pop(key, None)
                else:
                    section["ros__parameters"][key] = value
        params_file.write_text(yaml.safe_dump(content))
    context = LaunchContext()
    context.launch_configurations.update(
        params_file=str(params_file),
        scan_source="/custom_scan",
        tolerance="1.25",
        namespace=namespace,
        ros_namespace=namespace,
        use_sim_time="false",
        map="unused.yaml",
    )
    if overrides and overrides.get("point_cloud_topic"):
        with pytest.raises(RuntimeError, match="supports LaserScan only"):
            module._scan_gate(context, *gate_call["args"])
        return
    (gate,) = module._scan_gate(context, *gate_call["args"])
    parameters = gate["parameters"][0]
    assert parameters["input_topic"] == (
        "scan" if overrides is not None else "/custom_scan"
    )
    assert parameters["output_topic"] == "/amcl_scan"
    assert parameters["transform_timeout_sec"] == pytest.approx(
        1.0
        if overrides and overrides.get("transform_tolerance", "present") is None
        else 1.25
    )
