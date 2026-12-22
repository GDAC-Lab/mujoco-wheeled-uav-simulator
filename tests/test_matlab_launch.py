"""uavsim.Launch (MATLAB) starts the simulator, sees its UDP port and stops it again on Linux and macOS.

system() hands the command line to a shell before bash runs it, so a $ or a " that
is quoted for one shell only is lost: `echo $!` then prints no process id and the
simulator is never stopped. The MATLAB code runs in GNU Octave; the tests are
skipped when octave-cli is not on PATH. A small program stands in for the simulator.
"""

from __future__ import annotations

import json
import os
import shutil
import socket
import subprocess
import sys
import time
from pathlib import Path

import pytest

REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
OCTAVE = shutil.which("octave-cli")

pytestmark = [
    pytest.mark.skipif(OCTAVE is None, reason="GNU Octave (octave-cli) is not installed"),
    pytest.mark.skipif(os.name != "posix", reason="Windows starts the simulator through PowerShell"),
]

# Stands in for `python -m wheeled_uav.cli simulate ...`: notes how it was called,
# opens the port the launcher waits for and runs until it is stopped.
_STAND_IN = """
import json, os, socket, sys, time
port, note = int(os.environ["STAND_IN_PORT"]), os.environ["STAND_IN_NOTE"]
with open(note, "w", encoding="utf-8") as f:
    json.dump({"pid": os.getpid(), "cwd": os.getcwd(), "arguments": sys.argv[1:]}, f)
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.bind(("127.0.0.1", port))
time.sleep(60)
"""


def _free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def _run_octave(script: str, **variables: str) -> dict:
    result = subprocess.run(
        [OCTAVE, "--no-gui", "--quiet", "--eval", f"addpath('{REPOSITORY_ROOT / 'matlab'}'); {script}"],
        capture_output=True, text=True, timeout=120, check=True, env={**os.environ, **variables},
    )
    return json.loads(result.stdout.strip().splitlines()[-1])


def _is_running(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    return True


def test_a_port_in_use_is_seen():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        script = "printf('%s\\n', jsonencode(struct('used', {0}({1}), 'free', {0}({2}))));"
        seen = _run_octave(script.format("uavsim.Launch.does_udp_port_exist", s.getsockname()[1], _free_port()))
    assert seen == {"used": True, "free": False}


def test_the_simulator_is_started_and_stopped(tmp_path):
    # A folder name with the characters that a shell would act on.
    root = tmp_path / 'my $HOME "sim" `x`'
    interpreter = root / ".venv" / "bin" / "python"
    interpreter.parent.mkdir(parents=True)
    (tmp_path / "stand_in.py").write_text(_STAND_IN, encoding="utf-8")
    interpreter.write_text(f'#!/bin/sh\nexec "{sys.executable}" "{tmp_path / "stand_in.py"}" "$@"\n', encoding="utf-8")
    interpreter.chmod(0o755)
    note = tmp_path / "note.json"
    port = _free_port()
    script = (
        f"root = '{root}'; port = {port};"
        "options = struct('auto_launch', true, 'shutdown_on_exit', true, 'simulator_receive_port', port,"
        " 'wait_for_startup_seconds', 20, 'instance_id', 3, 'num_uavs', 2, 'spawn_radius', 1.5,"
        " 'working_directory', root, 'simulator_root', root, 'params_path', [root '/params.json'],"
        " 'generated_xml_directory', [root '/xml'], 'headless', true, 'simulation_duration_seconds', 12.5,"
        " 'record_path', [root '/a b.mp4']);"
        "pid = uavsim.Launch.launch_simulator_if_requested(options);"
        "opened = uavsim.Launch.does_udp_port_exist(port);"
        "again = uavsim.Launch.launch_simulator_if_requested(options);"
        "uavsim.Launch.cleanup_simulator_process(pid, options);"
        "printf('%s\\n', jsonencode(struct('pid', pid, 'opened', opened, 'started_twice', ~isempty(again))));"
    )

    launched = _run_octave(script, STAND_IN_PORT=str(port), STAND_IN_NOTE=str(note))

    called = json.loads(note.read_text(encoding="utf-8"))
    try:
        assert launched == {"pid": called["pid"], "opened": True, "started_twice": False}
        assert Path(called["cwd"]) == root.resolve()
        assert called["arguments"] == [
            "-m", "wheeled_uav.cli", "simulate", "--instance-id", "3", "--num-uavs", "2", "--spawn-radius", "1.5",
            "--params-file", f"{root}/params.json", "--generated-xml-dir", f"{root}/xml",
            "--headless", "--duration-seconds", "12.5", "--record", f"{root}/a b.mp4",
        ]  # fmt: skip
        deadline = time.monotonic() + 5
        while _is_running(called["pid"]) and time.monotonic() < deadline:
            time.sleep(0.05)
        assert not _is_running(called["pid"])
    finally:
        if _is_running(called["pid"]):
            os.kill(called["pid"], 9)
