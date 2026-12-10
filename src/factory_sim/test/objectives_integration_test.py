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

"""Integration tests for the factory_sim objective library."""

import time

import pytest
from controller_manager_msgs.srv import ListControllers

from moveit_pro_test_utils.objective_helpers import DEFAULT_OBJECTIVE_WAIT_S
from moveit_pro_test_utils.objective_test_fixture import (
    ExecuteObjectiveResource,
    MUJOCO_RESET_HOOK,
    SIM_RESETTER,
    execute_objective_resource as execute_objective_resource,
    get_objective_pytest_params,
    reset_simulation_before_test as reset_simulation_before_test,
    run_objective,
)

# Execution timeouts (seconds) for objectives that legitimately run longer than
# DEFAULT_OBJECTIVE_WAIT_S. The bracket demo runs three full pick -> jig ->
# re-pick -> right-bin cycles plus automated tool changing (~100-135 s locally).
objective_wait_overrides: dict[str, float] = {
    "Pick and Place Brackets from Left Bin": 240.0,
    "Pick and Place Brackets with Lookahead": 240.0,
}

# config.yaml's controllers_active_at_startup. The agent heartbeat the fixture waits on does
# not cover the spawners, which load serially and can still be running when the first
# Objective starts.
STARTUP_CONTROLLERS = (
    "joint_trajectory_admittance_controller",
    "joint_state_broadcaster",
    "force_torque_sensor_broadcaster",
    "suction_cup_state_broadcaster",
    "tool_attach_controller",
    "suction_cup_controller",
)
CONTROLLERS_READY_TIMEOUT_S = 240.0


@pytest.fixture(scope="module", autouse=True)
def controllers_active(execute_objective_resource):
    """Block until every startup controller is active, so the first Objective is not a race.

    Without it a test can fail with "is not an existing controller" while the spawners are still loading.
    """
    context = execute_objective_resource
    client = context.list_controllers_client()
    assert client.wait_for_service(
        timeout_sec=CONTROLLERS_READY_TIMEOUT_S
    ), "controller_manager/list_controllers never appeared"
    deadline = time.monotonic() + CONTROLLERS_READY_TIMEOUT_S
    missing = set(STARTUP_CONTROLLERS)
    while missing and time.monotonic() < deadline:
        listed = context.spin_until_future_complete(
            client.call_async(ListControllers.Request()), timeout_sec=10.0
        )
        if listed is not None:
            missing = set(STARTUP_CONTROLLERS) - {
                c.name for c in listed.controller if c.state == "active"
            }
        if missing:
            time.sleep(2.0)
    assert not missing, f"controllers never became active: {sorted(missing)}"


# factory_sim is a MuJoCo-backed sim: reset the keyframe between tests with the
# default reset hook.
SIM_RESETTER.register("factory_sim", MUJOCO_RESET_HOOK)

# Looping objectives to cancel partway through rather than run to completion.
cancel_objectives: set[str] = set()

# Objectives to skip entirely. The automask objectives run ML segmentation off
# a camera feed, which the headless CI backend cannot satisfy. Expand this
# set from the first weekly CI run rather than guessing more aggressively up
# front.
skip_objectives: set[str] = {
    "Automask from File",  # ML segmentation model.
    "Automask from Camera",  # ML segmentation model + camera feed.
    "Automask Camera Iterate Masks",  # ML segmentation model + camera feed.
    "Mask Object from Clicked Points",  # Three clicks require a connected UI.
    # SAM3 segmentation needs the moveit_pro_sam3 model package, which the CI image does
    # not ship, and runs about 42 s per pass on CPU (hangar_sim skips its SAM3 Objectives
    # for the same reasons).
    "Pick and Place Brackets until Bin Empty",
    # Not yet validated headless; shares the pick subtree with the covered
    # "Pick and Place Brackets from Left Bin" but lacks its jig/place coverage.
    "Pick Brackets from Left Bin",
    # Core-library objectives require operator input unavailable in headless CI.
    "Collect Planar Waypoints",  # Confirmed planar selection needs an operator.
    "Teleoperate",  # DoTeleoperateAction rejects the goal with no UI subscribed.
    "Marker Visualization Example",  # GetTextFromUser server unavailable headless.
    # Factory demos are not deterministic as standalone success checks in
    # headless CI: planning-scene setup is not idempotent across the sweep,
    # reachability loops exceed the fixture timeout, and surface-planning demos
    # intermittently hit MTC planning failures.
    "Inspect Convex Bowl",
    "Plan Path Along Surface",
    "Reachability Analysis - blocks",
    "Reachability Analysis - bowls",
    "Setup Initial Planning Scene",
}


@pytest.mark.parametrize(
    "objective_id, should_cancel",
    get_objective_pytest_params("factory_sim", cancel_objectives, skip_objectives),
)
def test_all_objectives(
    objective_id: str,
    should_cancel: bool,
    execute_objective_resource: ExecuteObjectiveResource,
) -> None:
    """Run (or cancel) each factory_sim objective and assert it completes without error."""
    try:
        run_objective(
            objective_id,
            should_cancel,
            execute_objective_resource,
            objective_wait_time=objective_wait_overrides.get(
                objective_id, DEFAULT_OBJECTIVE_WAIT_S
            ),
        )
    except AssertionError as e:
        mode = "cancel" if should_cancel else "execute"
        pytest.fail(f"Objective '{objective_id}' failed to {mode}: {e}")
    except Exception as e:
        mode = "cancel" if should_cancel else "execute"
        pytest.fail(
            f"Objective '{objective_id}' hit an unexpected error during {mode}: "
            f"{type(e).__name__}: {e}"
        )
