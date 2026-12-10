"""MuJoCo resets a simulation that has become unstable: its time goes back to 0 and the vehicles to the default pose.

The UDP loops (with or without parallel physics) and the in-process Simulator stop with SimulationResetError
instead of going on from the reset state; the command-line entry points report it in one line and exit with 1.
"""

from __future__ import annotations

import json
import sys
from unittest.mock import Mock, patch

import mujoco
import numpy as np
import pytest

from wheeled_uav.cli import main
from wheeled_uav.px4_hitl.__main__ import main as hitl_main
from wheeled_uav.runtime.loop import SimulationResetError, SimulationRuntime, run_headless_loop
from wheeled_uav.runtime.scene import SimulationRequest, load_simulation_scene
from wheeled_uav.sim import Simulator

_COMMAND = json.dumps({"rotor_thrusts": [0.0, 0.0, 0.0, 0.0]}).encode("utf-8")


class _ControllerSocket:
    """Stands in for the simulator's UDP socket: keeps the state packets sent and (``answer``) answers each one."""

    def __init__(self, answer: bool):
        self.states: list[dict] = []
        self._answer = answer
        self._commands: list[bytes] = []

    def recvfrom(self, _buffer_size: int) -> tuple[bytes, tuple[str, int]]:
        if not self._commands:
            raise BlockingIOError()
        return self._commands.pop(0), ("127.0.0.1", 5000)

    def sendto(self, payload: bytes, _endpoint: tuple[str, int]) -> None:
        self.states.append(json.loads(payload))
        if self._answer:
            self._commands.append(_COMMAND)


@pytest.fixture(autouse=True)
def _mujoco_log_in_tmp_path(tmp_path, monkeypatch):
    # MuJoCo appends its "simulation is unstable" warning to MUJOCO_LOG.TXT in the working directory.
    monkeypatch.chdir(tmp_path)


def _scene(tmp_path, **request):
    return load_simulation_scene(SimulationRequest(generated_xml_dir=tmp_path, headless=True, duration_seconds=1.0, **request))


def _nan_velocity_before_step(monkeypatch, at_step: int) -> None:
    """From now on, put a NaN in qvel just before the given mj_step: MuJoCo then resets the simulation."""
    real_step = mujoco.mj_step
    calls = {"n": 0}

    def step_with_nan(model, data, *args, **kwargs):
        calls["n"] += 1
        if calls["n"] == at_step:
            data.qvel[0] = np.nan
        real_step(model, data, *args, **kwargs)

    monkeypatch.setattr(mujoco, "mj_step", step_with_nan)


def test_stepping_loop_stops_when_the_simulation_resets(tmp_path, monkeypatch):
    # The loop went on from the reset state: the published time went back to 0, the vehicle jumped back, and the run
    # ended (exit status 0) only once the time had reached the duration again. No command comes, so the vehicle is
    # held at its spawn state all along: that rewrite of qpos and qvel leaves the time alone and is not a reset.
    scene = _scene(tmp_path, pacing_mode="accelerated")
    _nan_velocity_before_step(monkeypatch, 300)
    controller = _ControllerSocket(answer=False)
    with pytest.raises(SimulationResetError, match="the simulation reset at t=0.299 s"):
        run_headless_loop(scene, controller)
    times = [state["sim_time"] for state in controller.states]
    assert times == sorted(times) and times[-1] < 0.3  # nothing was published after the reset


def test_lockstep_loop_stops_when_the_simulation_resets(tmp_path, monkeypatch):
    scene = _scene(tmp_path, pacing_mode="lockstep")
    _nan_velocity_before_step(monkeypatch, 300)
    controller = _ControllerSocket(answer=True)
    with pytest.raises(SimulationResetError, match="the simulation reset at t=0.299 s"):
        run_headless_loop(scene, controller)
    times = [state["sim_time"] for state in controller.states]
    assert times == sorted(times) and times[-1] < 0.3


@pytest.mark.parametrize("uav_index", [0, 1])
def test_parallel_physics_stops_when_any_world_resets(tmp_path, uav_index):
    # Each vehicle steps in a world of its own, and the time came back from the first world only: when MuJoCo reset
    # the second vehicle's world, that vehicle jumped to the world's default pose and the run went on.
    scene = _scene(tmp_path, num_uavs=2, spawn_radius=2.0, physics_threads=2, pacing_mode="lockstep")
    runtime = SimulationRuntime(scene)
    try:
        for _ in range(10):
            runtime.advance(5)  # one batch of steps per control period
        model = scene.model
        joint_id = int(model.body_jntadr[model.body(scene.uav_specs[uav_index].body_name).id])
        scene.data.qvel[int(model.jnt_dofadr[joint_id])] = np.nan
        runtime.parallel_physics.load_state(scene.data)
        with pytest.raises(SimulationResetError, match="the simulation reset at t=0.050 s"):
            runtime.advance(5)
    finally:
        runtime.close()


def test_simulator_step_raises_when_the_simulation_resets():
    with Simulator() as sim:
        sim.reset()
        for _ in range(10):
            sim.step([0.0, 0.0, 0.0, 0.0])
        sim.scene.data.qvel[0] = np.nan
        with pytest.raises(SimulationResetError, match="the simulation reset at t=0.050 s"):
            sim.step([0.0, 0.0, 0.0, 0.0])
        assert sim.reset()["sim_time"] == 0.0  # a new run
        assert sim.step([0.0, 0.0, 0.0, 0.0])["sim_time"] == pytest.approx(sim.control_period)


def test_simulate_command_reports_a_reset_in_one_line(capsys):
    error = SimulationResetError("the simulation reset at t=0.299 s (MuJoCo found it unstable)")
    with patch("wheeled_uav.runtime.run_simulation", side_effect=error):
        assert main(["simulate", "--headless"]) == 1
    assert capsys.readouterr().err == f"error: {error}\n"


@pytest.mark.parametrize("arguments", [["excite", "--out", "flight.npz"], ["predict", "flight.npz"]], ids=["excite", "predict"])
def test_identification_commands_report_a_reset_in_one_line(arguments, monkeypatch, capsys):
    # excite and predict step the in-process Simulator: a reset in it ended them with a traceback.
    error = SimulationResetError("the simulation reset at t=0.299 s (MuJoCo found it unstable)")
    monkeypatch.setattr("wheeled_uav.cli._run_identification_command", Mock(side_effect=error))
    assert main(arguments) == 1
    assert capsys.readouterr().err == f"error: {error}\n"


def test_hitl_entry_point_reports_a_reset_in_one_line(monkeypatch, capsys):
    error = SimulationResetError("the simulation reset at t=0.299 s (MuJoCo found it unstable)")
    monkeypatch.setattr("wheeled_uav.px4_hitl.__main__.run_bridge", Mock(side_effect=error))
    monkeypatch.setattr(sys, "argv", ["wheeled_uav.px4_hitl", "--device", "FAKE"])
    assert hitl_main() == 1
    assert capsys.readouterr().err == f"error: {error}\n"
