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

"""Disconfirm wrapper-only cleanup using a child with ROS-like signal handling."""

import os
import signal
import subprocess
import sys
import time

from vo_test_process import live_group_members, stop_process_group


def test_wrapper_exit_does_not_prove_its_child_stopped(tmp_path):
    child_pid = tmp_path / "child.pid"
    parent = tmp_path / "parent.py"
    parent.write_text(
        "import os,signal,sys,time\n"
        "pid=os.fork()\n"
        "if pid==0:\n"
        " signal.signal(signal.SIGTERM, lambda *args: None)\n"
        " signal.signal(signal.SIGINT, lambda *args: sys.exit(0))\n"
        " open(sys.argv[1], 'w').write(str(os.getpid()))\n"
        " while True: time.sleep(0.1)\n"
        "else:\n"
        " while True: time.sleep(0.1)\n"
    )
    process = subprocess.Popen(
        [sys.executable, str(parent), str(child_pid)], start_new_session=True
    )
    try:
        deadline = time.monotonic() + 3
        while not child_pid.exists() and time.monotonic() < deadline:
            time.sleep(0.01)
        assert child_pid.exists(), "child failed to start"
        child = int(child_pid.read_text())
        # The previous fixture waited for only this wrapper after SIGTERM.
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=3)
        assert child in live_group_members(process.pid)
        # Correct teardown must check the same exact group despite wrapper exit.
        stop_process_group(process)
        assert not live_group_members(process.pid)
    finally:
        stop_process_group(process)


def test_production_wrapper_reaps_blocked_nested_child(tmp_path):
    from pathlib import Path

    wrapper = Path(__file__).parents[1] / "picknik_accessories/vo_process.py"
    child_pid = tmp_path / "nested.pid"
    nested = tmp_path / "nested.py"
    nested.write_text(
        "import os,signal,sys,time\n"
        "if os.fork()==0:\n"
        " signal.signal(signal.SIGINT,signal.SIG_IGN)\n"
        " signal.signal(signal.SIGTERM,signal.SIG_IGN)\n"
        " open(sys.argv[1],'w').write(str(os.getpid()))\n"
        " while True: time.sleep(0.01)\n"
        "else:\n"
        " while True: time.sleep(0.01)\n"
    )
    process = subprocess.Popen(
        [
            sys.executable,
            str(wrapper),
            str(min(os.sched_getaffinity(0))),
            "128",
            sys.executable,
            str(nested),
            str(child_pid),
        ],
        start_new_session=True,
    )
    try:
        deadline = time.monotonic() + 3
        while not child_pid.exists() and time.monotonic() < deadline:
            time.sleep(0.01)
        assert child_pid.exists()
        child = int(child_pid.read_text())
        process.send_signal(signal.SIGINT)
        assert process.wait(timeout=4) == 0
        assert not Path(
            f"/proc/{child}"
        ).exists(), "production wrapper left a live or unreaped child"
    finally:
        stop_process_group(process)
