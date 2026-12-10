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

"""Bound and reap the separate Linux VO launch group, never the baseline."""

import ctypes
import os
import resource
import signal
import subprocess
import sys
import time


def _signal_group(group, sig):
    try:
        os.killpg(group, sig)
    except ProcessLookupError:
        pass


def _reap_group(group):
    """Reap adopted descendants after their ros2 launcher exits."""
    try:
        while os.waitpid(-group, os.WNOHANG)[0]:
            pass
    except ChildProcessError:
        pass
    try:
        os.killpg(group, 0)
        return False
    except ProcessLookupError:
        return True


def main():
    """Inherit bounds and contain shutdown within the outer launch's grace time."""
    cpus, limit_mb, *command = sys.argv[1:]
    os.sched_setaffinity(0, {int(cpu) for cpu in cpus.split(",")})
    limit = int(limit_mb) * 1024 * 1024
    resource.setrlimit(resource.RLIMIT_AS, (limit, limit))
    # Adopt the container process if the nested ros2 launcher exits first.
    libc = ctypes.CDLL(None, use_errno=True)
    if libc.prctl(36, 1, 0, 0, 0) != 0:  # PR_SET_CHILD_SUBREAPER
        raise OSError(ctypes.get_errno(), "cannot establish VO child reaper")
    requested = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda received, frame: requested.append(received))
    process = subprocess.Popen(command, start_new_session=True)
    try:
        while process.poll() is None and not requested:
            time.sleep(0.02)
    finally:
        _shutdown(process, requested[0] if requested else signal.SIGTERM)
    return process.returncode if not requested else 0


def _shutdown(process, first):
    for sig in (first, signal.SIGTERM, signal.SIGKILL):
        _signal_group(process.pid, sig)
        deadline = time.monotonic() + 0.8
        while time.monotonic() < deadline:
            process.poll()
            if process.returncode is not None and _reap_group(process.pid):
                return
            time.sleep(0.02)
    process.wait(timeout=0.2)
    if not _reap_group(process.pid):
        raise RuntimeError("VO process group did not stop within shutdown budget")


if __name__ == "__main__":
    sys.exit(main())
