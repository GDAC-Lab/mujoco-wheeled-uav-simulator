# mujoco-wheeled-uav-simulator

> 日本語のドキュメントは [README.ja.md](README.ja.md) をご覧ください。

A [MuJoCo](https://mujoco.org/)-based simulator for a wheel-equipped quadrotor, connecting a Python physics simulator with MATLAB or Python controllers over UDP. It is designed both as a reusable simulation base for research projects and as a reference implementation for reproducing control methods from papers.

![Minimal wall-riding demo: approach, wall contact, climb, hold, and descent, shown from two camera angles](docs/media/wall_demo.gif)

*Bundled `wall_demo` preset: an unmodified hover controller whose target position is placed behind the wall face, so wall reaction supplies the pressing force while the wheels roll along the wall. **Left** (3/4 view): green vertical line shows the climb path and green sphere shows the moving reference. **Right** (side view): contact points and contact-force arrows drawn at the wheel–wall interface. Recorded via `simulate --preset wall_demo --record wall_demo.gif`.*

---

## Quick Navigation

| Section | What you'll find |
|---|---|
| [Quick Start](#quick-start) | Install with `uv`, launch the simulator, and connect a MATLAB or Python controller |
| [Common Workflows](#common-workflows) | Hover, wall-riding demo, remote/HIL, multi-UAV formation, large teams, multi-instance, model checks |
| [Documentation Map](#documentation-map) | Deep dives on plant models, system ID, aerodynamics, extensions, timing, fidelity modes, and packet formats |
| [Using From Your Own Repository](#using-from-your-own-repository) | How to embed this simulator as a Git submodule with custom meshes and parameters |
| [Advanced Reference](#advanced-reference) | Repository layout, ports, `vehicle_params.json` keys, curved surfaces, tilted rotors, logging, troubleshooting |

---

## Highlights & Run Scenarios

- **Wheel-equipped quadrotor physics** on planes, slopes, walls, and function-based curved terrain (or plain multicopters via `drone.wheels.enabled: false`)
- **Shared configuration**: Python simulator and MATLAB controllers read the same `vehicle_params.json`
- **Flexible topologies**: single-UAV, multi-instance, single-world multi-UAV formations, remote/HIL, in-process Python `Simulator`, and PX4 HITL
- **Rich logging & media**: `.mat` state/control/contact logs and multi-view offscreen `.mp4`/`.gif` recording

| Goal | Simulator `pacing_mode` | Controller |
|---|---|---|
| Interactive use, remote HIL | `realtime` (default) | `hover-controller` or MATLAB controller |
| Minimal wall-riding demo | `realtime` | `wall_demo_controller` (MATLAB) + `--preset wall_demo` |
| CI, batch sweeps, fast experiments | `accelerated` | Same (never waits on wall clock; uses `state.time`) |
| Deterministic co-simulation, exact replays | `lockstep` | Same (physics blocks until each command arrives) |

> [!TIP]
> Override pacing per run with `--pacing-mode` (or in JSON via `simulation.pacing_mode`). Full launch examples and timing diagnostics are in [docs/CONTROLLERS.md](docs/CONTROLLERS.md).

---

## Documentation Map

| Topic | Summary | Docs |
|---|---|---|
| **Sample Controllers & Scenarios** | `realtime` / `accelerated` / `lockstep`, HIL, CI launch recipes | [docs/CONTROLLERS.md](docs/CONTROLLERS.md) ([JA](docs/CONTROLLERS.ja.md)) |
| **Time Synchronization** | Simulator time vs wall clock, UDP cadence, controller rules | [docs/TIMING.md](docs/TIMING.md) ([JA](docs/TIMING.ja.md)) |
| **Plant Model & Python API** | Opt-in rotor lag/delay, battery sag, drag, ground effect, sensor noise/dropouts, randomization, in-process `Simulator` | [docs/PLANT_MODEL.md](docs/PLANT_MODEL.md) ([JA](docs/PLANT_MODEL.ja.md)) |
| **System Identification** | Identify delay, motor time constant, thrust scale, drag, battery, and k-step prediction error from flight logs | [docs/SYSTEM_IDENTIFICATION.md](docs/SYSTEM_IDENTIFICATION.md) ([JA](docs/SYSTEM_IDENTIFICATION.ja.md)) |
| **Aerodynamics** | Config-gated wall-effect force injection | [docs/AERODYNAMICS.md](docs/AERODYNAMICS.md) ([JA](docs/AERODYNAMICS.ja.md)) |
| **Scene Extensions** | Opt-in Python hooks adding custom bodies, joints, forces, commands, and states | [docs/EXTENSIONS.md](docs/EXTENSIONS.md) ([JA](docs/EXTENSIONS.ja.md)) |
| **Fidelity Modes** | `baseline` vs `hil` semantics and publication-oriented logging metrics | [docs/FIDELITY_MODES.md](docs/FIDELITY_MODES.md) ([JA](docs/FIDELITY_MODES.ja.md)) |
| **Binary State Packets** | Compact fixed-layout UDP packets for large multi-UAV teams | [docs/STATE_PACKETS.md](docs/STATE_PACKETS.md) ([JA](docs/STATE_PACKETS.ja.md)) |
| **PX4 HITL (Real Pixhawk)** | MuJoCo as plant with real PX4 EKF2/control stack (`uv sync --extra hil`, then `uv run python -m wheeled_uav.px4_hitl --help`; customizable via `HilConfig.controls_to_ctrl` and `run_bridge(..., link=...)`) | CLI `--help` |

---

## Requirements

- **Python 3.12+** and **[uv](https://docs.astral.sh/uv/)**
- **Local GUI environment** capable of opening the MuJoCo viewer
- **MATLAB** (for MATLAB sample controllers; optional if using Python controllers only)

<details>
<summary>MuJoCo 4 dependency & migration notes</summary>

`uv sync` installs MuJoCo 4.2 from `uv.lock` (`pyproject.toml` declares `mujoco>=3.6.0`; the test suite passes on 3.6.0, 4.0.1, 4.1.0, and 4.2.0).

- **Package split**: MuJoCo 4 splits the package into `mujoco-core` and `mujoco-studio`. `uv sync` migrates existing 3.x environments automatically; for `pip`-managed environments, run `pip uninstall -y mujoco` before upgrading.
- **`RK4` integrator**: MuJoCo 4 integrates free/ball joint orientations to 4th order, so `RK4` trajectories differ slightly from MuJoCo 3. The default (`Euler`) is unchanged.
- **Viewer lighting**: The viewer headlight defaults to `auto`, which can change scene brightness compared to MuJoCo 3 (physics is unaffected).

</details>

---

## Quick Start

### 1. Install dependencies

```powershell
uv sync
```

### 2. Start the simulator (Terminal 1)

`wuav` is a short alias for `mujoco-wheeled-uav-simulator`:

```powershell
uv run wuav simulate
# equivalent: uv run mujoco-wheeled-uav-simulator simulate
```

To record an offscreen video (`.mp4` or `.gif`; resolution and FPS come from `environment.recording` in params):

```powershell
uv run wuav simulate --record logs/run.mp4
```

### 3. Start a controller (Terminal 2 or MATLAB)

**MATLAB:**

```matlab
hovering_controller
```

**Or Python (no MATLAB required):**

```powershell
uv run wuav hover-controller
```

---

## Common Workflows

### Single-UAV Hover

```powershell
# Simulator
uv run wuav simulate

# Python controller (alternative to MATLAB `hovering_controller`)
uv run wuav hover-controller
```

### Minimal Wall-Riding Demo

A deliberately trivial baseline with **no wall-specific control law**: it runs the unmodified hover controller and places its target behind the wall face, following a scripted climb/hold/descend profile while the wheels roll along the wall. Intended to demonstrate end-to-end wheel-on-wall spawning, contact reporting, and logging.

```powershell
# Terminal: simulator with wall_demo preset
uv run wuav simulate --preset wall_demo
```

```matlab
% MATLAB: wall demo controller
wall_demo_controller
```

### Remote / Distributed & HIL Mode

Clone the same repository on both machines so `vehicle_params.json` and packet layouts stay aligned. Replace `192.168.0.42` with the controller host IP and `192.168.0.10` with the simulator host IP:

```powershell
# Machine running MuJoCo
uv run wuav simulate --bind-ip 0.0.0.0 --state-target-ip 192.168.0.42

# Machine running the controller
uv run wuav hover-controller --bind-ip 0.0.0.0 --target-ip 192.168.0.10
```

Add `--fidelity-mode hil` on both ends to enable `network_fidelity` (transmit/receive delay, jitter, packet loss, stale-command handling):

```powershell
uv run wuav simulate --fidelity-mode hil --bind-ip 0.0.0.0 --state-target-ip 192.168.0.42
uv run wuav hover-controller --fidelity-mode hil --bind-ip 0.0.0.0 --target-ip 192.168.0.10
```

| Mode | Behavior |
|---|---|
| `--fidelity-mode baseline` | Idealized reference path: no injected network delay, packet loss, or extra sensor/actuator degradation. |
| `--fidelity-mode hil` | Honors `network_fidelity` settings in `vehicle_params.json`. Logs preserve packet metadata (`sequence`, `source_state_sequence`, `wall_time_send_ns`, `state_age_ms`, compute time). |

<details>
<summary>Single-UAV UDP packet contract (Python & MATLAB)</summary>

- **State packets** (JSON): contain at least `time`, `position` (3), `velocity` (3), `angular_velocity_body` (3), and `rotation_matrix` (9, flattened row-major 3×3).
- **Command packets** (JSON): carry `rotor_thrusts` (4), `rotor_omega` (4), or `wrench` (`[f_z, M_x, M_y, M_z]` body wrench mixed via the pseudo-inverse of the geometry-derived allocation matrix).
- **Scene extensions**: when configured, command packets may include `extensions` (`{name: command}`) and state packets return extension states under `extensions` ([docs/EXTENSIONS.md](docs/EXTENSIONS.md)).
- **Single-UAV check**: `hover-controller` rejects multi-UAV packets (containing `uavs`) with an explicit error.
- **Allocation consistency**: both Python and MATLAB derive allocation matrices from `actuation.rotors` (position, thrust axis, spin sign), keeping arbitrary rotor ordering and fixed-tilt rotors consistent with MuJoCo actuators.

</details>

### Multi-UAV Formation & Large Teams

Run multiple UAVs inside a single MuJoCo world:

```powershell
uv run wuav simulate --num-uavs 3
```

```matlab
multi_uav_formation_controller('num_uavs', 3)
multi_uav_formation_controller('num_uavs', 3, 'formation_radius', 2.0, 'spawn_radius', 2.0, 'base_height', 1.8)
```

For large teams (e.g., 32+ UAVs), enable parallel per-UAV worlds and compact binary state packets (both off by default):

```powershell
uv run wuav simulate --num-uavs 32 --physics-threads 8 --state-format binary
```

- **`--physics-threads N`** (`simulation.physics_threads`): steps each UAV in its own physics world across `N` threads. Results are independent of `N`. Inter-vehicle collisions are disabled (a one-time proximity warning prints if two vehicles get close enough to touch). Not compatible with `--record`.
- **`--state-format binary`** (`simulation.state_format`): sends fixed-layout binary packets ([docs/STATE_PACKETS.md](docs/STATE_PACKETS.md)) at ~1/4 the size of JSON — fitting up to ~170 UAVs in one UDP datagram (vs ~40 for JSON). Both `uavsim.Protocol.read_latest_state` and the Python controller decode JSON and binary into identical values. Carries contact summaries only (no per-contact details; incompatible with actuator, sensor-truth, and aerodynamics logs).

### Multiple Independent Simulator Instances

Useful for isolated single-UAV comparisons:

```powershell
uv run wuav simulate --instance-id 0
uv run wuav simulate --instance-id 1
uv run wuav simulate --instance-id 0 --bind-ip 0.0.0.0 --state-target-ip 192.168.0.42
```

```matlab
hovering_controller('instance_id', 0)
hovering_controller('instance_id', 1)
```

### Model Validation Only

Verify XML generation and MuJoCo loading without starting a simulation loop:

```powershell
uv run wuav check-model
uv run wuav check-model --instance-id 1
uv run wuav check-model --num-uavs 3
```

---

## Using From Your Own Repository

This repository is intentionally kept as a reusable simulator base plus a small set of samples. To build your own research project on top of it:

1. Add this repository as a **Git submodule**.
2. Keep your controllers, configs, and meshes in your own repository.
3. Pass your parameter file via `simulate --params-file <your_params.json>`.

Relative mesh paths in a parameter file resolve relative to that parameter file's directory first, so your repository can ship custom vehicle meshes and calibrated parameters without modifying the simulator.

---

## Advanced Reference

<details>
<summary>Repository layout (top-level, Python package, MATLAB library)</summary>

### Top-level files

| Path | Role |
|---|---|
| `wheeled_uav/` | Main Python simulator package |
| `hovering_controller.m` | Thin MATLAB root entry point → `matlab/controllers/hovering_controller_impl.m` |
| `wall_demo_controller.m` | Thin MATLAB root entry point → `matlab/controllers/wall_demo_controller_impl.m` |
| `multi_uav_formation_controller.m` | Thin MATLAB root entry point → `matlab/controllers/multi_uav_formation_controller_impl.m` |
| `matlab/+uavsim/` | Shared MATLAB library package (session, UDP protocol, params, control math, joystick) |
| `matlab/shared/simulation_logger.m` | MATLAB `.mat` logger class (outputs under `logs/`) |
| `vehicle_params.json` | Shared vehicle, actuator, and environment parameters |
| `configs/` | Parameter presets (e.g., `vehicle_params.wall_demo.json`) |
| `wheeled_uav.template.xml` | MuJoCo XML template rendered into `build/generated_xml/` at runtime |
| `pyproject.toml` / `uv.lock` | Python packaging and lockfile (CLIs: `mujoco-wheeled-uav-simulator`, `wuav`) |

### Python package (`wheeled_uav/`)

| Module | Role |
|---|---|
| `cli.py` | CLI dispatcher (`simulate`, `check-model`, `hover-controller`, `identify`, `predict`, `excite`, `convert-ulog`) |
| `config.py` / `paths.py` / `types.py` | Parameter loading, path constants, and shared dataclasses |
| `protocol.py` / `timing.py` | MuJoCo-free UDP wire format, pacing modes, and timing helpers |
| `model/` | XML generation: `builder.py`, `surface.py`, `poses.py`, `xml_format.py` |
| `runtime/` | Execution engine: `scene.py`, `loop.py`, `state_publisher.py`, `command_dispatcher.py`, `fidelity.py`, `contact.py`, `aerodynamics.py`, `visuals.py` |
| `controllers/` | MuJoCo-free reference controllers (`hover.py`) for controller-only hosts |
| `plant/` | Opt-in plant model ([docs/PLANT_MODEL.md](docs/PLANT_MODEL.md)) |
| `sim.py` | In-process `Simulator` API (stepped directly from Python without UDP) |
| `extensions/` | Scene extension loader and `Marker` example ([docs/EXTENSIONS.md](docs/EXTENSIONS.md)) |
| `flightlog.py` / `flightlog_ulog.py` | Neutral flight-log format and PX4 ULog converter |
| `sysid/` | System identification and k-step prediction error ([docs/SYSTEM_IDENTIFICATION.md](docs/SYSTEM_IDENTIFICATION.md)) |

### MATLAB library (`matlab/`)

Root `.m` files only add paths and forward to `matlab/controllers/*_impl.m`, so you can invoke `hovering_controller` from the repository root with zero path setup.

| Path | Role |
|---|---|
| `matlab/+uavsim/Session.m` | Session bootstrap: params, UDP socket with port diagnostics, optional auto-launch |
| `matlab/+uavsim/Protocol.m` | UDP wire format: JSON/binary state decode, duplicate filtering, command build/send |
| `matlab/+uavsim/Params.m` | `vehicle_params.json` parser and geometry-derived allocation matrix / mixer |
| `matlab/+uavsim/Control.m` | Hover PD, SO(3) attitude moments, wrench-to-thrust mixing |
| `matlab/+uavsim/Joystick.m` | Joystick input (`sim3d.io.Joystick` / `vrjoystick`) with deadzone & axis mapping |
| `matlab/+uavsim/Launch.m` | Simulator launch command builders and UDP port checks |
| `matlab/+uavsim/RunOptions.m`, `Metrics.m`, `LogFiles.m`, `Util.m` | Option parsing, runtime metrics, log discovery, shared utilities |
| `matlab/controllers/` | Sample controller implementations (`*_impl.m`) |
| `matlab/shared/simulation_logger.m` | `.mat` logger for state, control, reference, and contact data |

</details>

<details>
<summary>Ports, runtime modes, and communication</summary>

In single-instance mode (`instance_id = 0`), Python sends state to `127.0.0.1:5001` and receives control commands on `127.0.0.1:5000`.

For `instance_id = i`:

| Direction | Port |
|---|---|
| Simulator receive (commands in) | `5000 + 2*i` |
| Simulator send (state out) | `5001 + 2*i` |

For example, `instance_id = 1` uses `5002` (commands) and `5003` (state); start MATLAB with `hovering_controller('instance_id', 1)`.

- **Port conflict diagnostics**: If a local UDP port is already held by another MATLAB session or controller process, `uavsim.Session` stops early and reports the port (plus the owning process on Windows when available).
- **Single-world multi-UAV**: `multi_uav_formation_controller` + `simulate --num-uavs N` runs all `N` UAVs in one MuJoCo world and exchanges array state/command packets on a single port pair (recommended for formation studies).

</details>

<details>
<summary>Parameter management (vehicle_params.json)</summary>

Both Python and MATLAB read `vehicle_params.json`. Python renders `wheeled_uav.template.xml` into `build/generated_xml/wheeled_uav.generated.xml` (or `wheeled_uav.generated.instance_N.xml` for nonzero `instance_id`).

#### Simulation & solver

- Gravity, simulation timestep, and optional solver overrides: `simulation.integrator` (`Euler`, `RK4`, `implicit`, `implicitfast`), `simulation.cone` (`pyramidal`, `elliptic`), `simulation.iterations`, `simulation.noslip_iterations`.
- Publishing & viewer rates: `simulation.state_publish_every_n_steps` (default `1`; bundled config uses `5` = 200 Hz), `simulation.viewer_fps` (default `60`, decoupled from physics).
- Large teams: `simulation.physics_threads` (default `0`; `N >= 1` runs one world per UAV on `N` threads) and `simulation.state_format` (`"json"` or `"binary"`). Overridable via `--physics-threads` / `--state-format`.
- Startup freeze: `simulation.hold_until_first_command` (bundled config: `true`) freezes pose and initial velocity until the first command arrives (ground-rest presets set `false`). Override with `--hold-until-first-command` / `--no-hold-until-first-command`. Irrelevant in `lockstep`.

#### Spawning & initial velocity (`drone.initial_spawn`)

- `mode`: `"surface"` (default; wheels settled on terrain), `"wall_contact"` (floor + wall with `wall_clearance_m` default 5 mm and optional `b2_body`/`b3_body`; multi-UAVs line up along the wall with half-length `--spawn-radius`; rotated walls via `environment.wall_euler` require explicit `center_x`), or `"explicit"` (`positions_xy` coordinates, optional `center_x`).
- `yaw_deg`, `forward_speed` [m/s], `turn_rate` [rad/s] (scalar or per-UAV list; default `0`): rotates surface/explicit spawns about world `z`, sets slip-free rolling along `axle × contact_normal`, and adds normal-axis yaw rate. Preserved while held by `hold_until_first_command` and included in the first `lockstep` state.

#### Vehicle geometry, inertia & wheels

- **Inertial reference (`drone.inertial_reference`)**: Always set either `"body_only"` (`drone.mass`/`drone.inertia` exclude wheels) or `"total_vehicle"` (analytic wheel contributions subtracted when building the central body). Omitting it assumes `"body_only"` and triggers warnings in Python (`InertialReferenceWarning`) and MATLAB (`uavsim:Params:inertialReferenceUnset`).
- **Axle offset (`drone.wheels.offset_z`, default `0`)**: wheel axle height along body `z` from origin. With `"total_vehicle"`, origin stays at total-vehicle COM; spawns place the axle.
- **Wheel-less multicopters**: set `drone.wheels.enabled: false` (or omit `drone.wheels`). Wheel keys and `inertial_reference` correction are ignored, surface spawns place body origin at `initial_position.z` tilted to terrain slope, `wall_contact` requires explicit `initial_spawn.center_x`, and wheel contact groups remain empty.
- **Actuation**: arm lengths or explicit per-rotor list `actuation.rotors` (position, thrust axis, spin sign, yaw moment ratio), `max_rotor_thrust`, `thrust_coefficient`, `yaw_moment_ratio`.

#### Contacts, friction, recording, fidelity & aerodynamics

- **Contact parameters**: `solref` plus optional `solimp` and `condim`. Note nesting: nested for wheels (`drone.wheels.solimp`/`condim`) and surface (`environment.surface.solimp`/`condim`), flat-prefixed for wall (`environment.wall_solimp`, `environment.wall_condim`).
- **Friction**: `drone.wheels.friction` and `environment.wall_friction` are 3-element MuJoCo vectors `[sliding, torsional, rolling]`. The sliding entry of `drone.wheels.friction` sets the lateral traction μ on the wall.
- **Offscreen recording (`environment.recording`)**: `width`, `height`, `fps`, optional `views` (list of `{azimuth, elevation, distance_scale}` side-by-side panels), and `show_contacts: true` (draws contact points/forces in recordings without changing interactive viewer toggles).
- **Fidelity & aerodynamics**: `fidelity_mode`, `network_fidelity`, `actuator_dynamics`, `sensor_fidelity`, `logging_config` (`include_contact_details` toggles per-contact records; summaries always sent) — see [docs/FIDELITY_MODES.md](docs/FIDELITY_MODES.md) and [docs/AERODYNAMICS.md](docs/AERODYNAMICS.md).
- **Sensors**: MuJoCo sensor names and target body.

#### Controller & formation defaults

- **`controller` section**: `desired_heading`, `position_gain`, `velocity_gain`, `attitude_gain`, `angular_velocity_gain`, and large-displacement safety clamps `position_error_limit_m` (default `1.5` m) / `max_tilt_deg` (default `35°`; `<= 0` disables) shared by MATLAB and Python hover laws.
- **`formation` section**: `num_uavs`, `spawn_radius`, `base_height`, `centroid_target_xy`, `formation_radius`, `centroid_gain`, `formation_gain`, `duration_seconds`, `idle_sleep_seconds`, `status_display_interval`, plus optional gain/clamp overrides inheriting from `controller`.
- **Formation logs**: saves a single `formation_bundle*.mat` by default (`formation_log.logs` cell array and `formation_log.uavs.uav_1`, …). Pass `multi_uav_formation_controller('formation_log_mode', 'bundle_and_individual')` to also keep per-UAV files.

</details>

<details>
<summary>Curved surface environments</summary>

Configure flat planes or `z = h(x, y)` curved surfaces under `environment.surface`. For routine switching, change `environment.surface.mode` (`"plane"` / `"floor"`, `"slope"`, `"paraboloid"`, `"sinusoidal"`, `"gaussian"`):

```json
"surface": {
  "mode": "slope"
}
```

- `mode` is a convenience toggle; detailed geometry comes from `type`, `plane`, `height_function`, and `parameters`.
- `follow_surface_for_initial_position` (default `true`) interprets `initial_position.z` relative to local terrain height to avoid spawning inside curved surfaces. Ground-contact initialization computes roll from left/right wheel contact and pitch from `dh/dx`, with clearance `initial_wheel_contact_clearance` (default `0.0001` m).
- `type = "plane"` uses a MuJoCo plane geom.
- `type = "height_function"` uses named functions (`flat`, `slope`, `paraboloid`, `sinusoidal`, `gaussian` — never raw expression eval for safety): planar functions (`flat`, `slope`) auto-convert to plane geoms; nonplanar shapes embed as MuJoCo hfields. For `gaussian`, set `amplitude` (negative = bowl), `center_x`, `center_y`, `sigma_x`, `sigma_y`.

```json
"surface": {
  "type": "height_function",
  "material": "floor_mat",
  "solref": [0.002, 1.0],
  "contact": {
    "contype": 1,
    "conaffinity": 1
  },
  "height_function": {
    "x_range": [-3.0, 3.0],
    "y_range": [-3.0, 3.0],
    "grid_resolution": [121, 121],
    "name": "slope",
    "parameters": {
      "z_offset": 0.0,
      "slope_x": 0.08,
      "slope_y": 0.0
    }
  }
}
```

</details>

<details>
<summary>Fixed tilt rotors and input modes</summary>

Define fixed-tilt rotors via `actuation.rotors` (thrust axes are normalized automatically; `spin_sign` is `1` or `-1`):

```json
"actuation": {
  "command_mode": "omega",
  "max_rotor_thrust": 20.0,
  "yaw_moment_ratio": 0.02,
  "thrust_coefficient": 2.0e-5,
  "rotors": [
    {
      "name": "fr",
      "position_body": [0.08, -0.1, 0.012],
      "thrust_axis_body": [-0.14834, 0.197905, 0.968912],
      "yaw_moment_ratio": 0.02,
      "spin_sign": 1
    }
  ]
}
```

- Default `vehicle_params.json` uses upward axes `[0, 0, 1]`. See [vehicle_params.tilted_rotor_example.json](vehicle_params.tilted_rotor_example.json) for a symmetric ~14.3° outward-tilted quadrotor (inspect with `uv run wuav check-model`).
- **`actuation.command_mode`** (default `"omega"`):
  - `"thrust"`: MATLAB sends `rotor_thrusts` directly.
  - `"omega"`: MATLAB sends `rotor_omega = sqrt(T / k_f)` and Python converts back using `thrust_coefficient`. First-order motor lag/rate limits are available via `actuator_dynamics` (`hil` mode, [docs/FIDELITY_MODES.md](docs/FIDELITY_MODES.md)) or `plant.actuation` (all modes, separate up/down time constants and command delay, [docs/PLANT_MODEL.md](docs/PLANT_MODEL.md)).

</details>

<details>
<summary>Auto launch from MATLAB</summary>

Sample controllers accept `'auto_launch', true` to start MuJoCo from MATLAB (disabled by default; running the simulator in its own terminal is recommended for debugging):

```matlab
hovering_controller('auto_launch', true)
wall_demo_controller('auto_launch', true, 'shutdown_on_exit', true)
```

Flow: (1) MATLAB binds the UDP receive port (`uavsim.Session`), (2) runs `.venv\Scripts\python.exe -m wheeled_uav.cli simulate ...` if present, otherwise falls back to `uv run --project <simulator_root> mujoco-wheeled-uav-simulator simulate ...`. `'shutdown_on_exit', true` terminates the spawned simulator on exit.

</details>

<details>
<summary>Logging and analysis</summary>

`matlab/shared/simulation_logger.m` writes `.mat` logs under `logs/` (git-ignored) with groups:

| Group | Contents |
|---|---|
| `meta` | Save timestamp and metadata |
| `config` | Controller gains, allocation matrix, targets, and settings |
| `state` | Time, position, velocity, angular velocity, rotation matrix |
| `control` | Per-rotor thrust and (when applicable) rotor speed |
| `reference` | Target position |
| `contact` | Overall and per-group (`left_wheel`, `right_wheel`, `surface`, `wall`) summaries + `details` (counterpart geoms, contact position, penetration, contact-frame force/torque, normal force) + `surface_contact`/`surface_height`/`surface_normal` |

- Change save mode (`finalize`, `periodic`, `periodic_and_finalize`) in the controller's `uavsim.RunOptions.build_logging_options` call.
- Each vehicle's contact data includes only contacts involving its own geoms (vehicle–vehicle contacts appear for both; contacts between unrelated custom XML objects appear for neither). Forces are recorded directly from MuJoCo per step without impulse post-processing.

</details>

<details>
<summary>Troubleshooting</summary>

- **`uv` not found**: install `uv` and reopen your shell.
- **MuJoCo window does not appear**: ensure you are running in a local environment with GUI support.
- **MATLAB UDP port conflict**: check for stale `udpport` objects or another active controller session on the same `instance_id` (MATLAB attempts to release stale `udpport` objects on startup).
- **Auto-launch fails**: verify either `.venv` or `uv` resolves a working Python interpreter.

</details>

---

## Notes

- **Root file layout & overrides**: `vehicle_params.json` and `wheeled_uav.template.xml` live at the repository root. Python paths can also be overridden via `WHEELED_UAV_PARAMS_PATH`, `WHEELED_UAV_XML_TEMPLATE_PATH`, and `WHEELED_UAV_GENERATED_XML_DIR`.
- **Visual meshes (optional, zero physics impact)**:
  - Body: `drone.mesh.file` (STL; resolves relative to the params file directory first, then the template directory). Without it, primitive geoms are rendered.
  - Wheels & propellers: `drone.wheels.mesh.left` / `.right` (attached to wheel bodies so they spin with wheels) and `drone.propeller.mesh.cw` / `.ccw` (`spin_sign = 1` → `cw`, `-1` → `ccw`, mesh hub at rotor point + `pos`, `+z` along thrust axis). Parts exported from one CAD assembly keep their assembly frame via `pos` / `quat`, with `scale`, `rgba`, and `contact` configurable per part or per block.
  - Visual-only meshes carry no contact or mass unless `contact` is set — physics stays bit-for-bit identical. Hide underlying collision/site primitives from the viewer by setting `drone.wheels.contact.group` and `drone.propeller.group` to `3` (MuJoCo displays groups 0–2 by default; press `3` to toggle).
- **Default networking**: UDP defaults to `127.0.0.1` (override with `--bind-ip` / `--state-target-ip` / `--target-ip` for remote setups).

## Citation & License

If you use this simulator in your research, please cite this repository using [CITATION.cff](CITATION.cff) (GitHub's **Cite this repository** button). Refer to [MuJoCo](https://mujoco.org/) documentation for citing MuJoCo itself.

Released under the [MIT License](LICENSE).
