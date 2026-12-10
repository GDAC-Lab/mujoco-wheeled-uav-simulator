"""Command-line entry point.

Subcommands:
  simulate          Run the MuJoCo simulator (viewer or headless).
  check-model       Render the XML, compile it, print a JSON summary, exit.
  hover-controller  Run the Python reference hover controller over UDP.
  identify          Identify the plant (actuation, drag, battery, correction) from a flight log.
  predict           k-step prediction error of the simulator against a flight log.
  excite            Fly an excitation flight in the simulator and save its flight log.
  convert-ulog      Convert a PX4 ULog into a flight log (needs pyulog).

Heavy imports (MuJoCo) are deferred into the subcommand handlers so that
``hover-controller`` also works on controller-only hosts without MuJoCo.
"""

from __future__ import annotations

import argparse
import sys
from importlib.metadata import PackageNotFoundError, version

from .paths import DEFAULT_GENERATED_XML_DIR, REPO_ROOT
from .protocol import PORT_RECV, PORT_SEND

__all__ = ["build_cli_parser", "main", "resolve_params_file"]


def resolve_params_file(params_file: str | None, preset: str | None) -> str | None:
    """--params-file wins; otherwise --preset NAME maps to configs/vehicle_params.NAME.json."""
    if params_file is not None:
        return params_file
    if preset is None:
        return None
    preset_path = REPO_ROOT / "configs" / f"vehicle_params.{preset}.json"
    if not preset_path.is_file():
        # List the names the user can actually type after --preset, not filenames.
        available = sorted(
            candidate.name.removeprefix("vehicle_params.").removesuffix(".json")
            for candidate in (REPO_ROOT / "configs").glob("vehicle_params.*.json")
        )
        raise SystemExit(
            f"error: preset parameter file not found: {preset_path}\n"
            f"available presets: {', '.join(available) if available else '(none)'}"
        )
    return str(preset_path)


def _package_version() -> str:
    try:
        return version("mujoco-wheeled-uav-simulator")
    except PackageNotFoundError:  # editable/source checkout without install metadata
        return "unknown"


def _add_model_arguments(subparser: argparse.ArgumentParser) -> None:
    subparser.add_argument("--instance-id", type=int, default=0, help="Simulation instance id used to derive default ports and XML output")
    subparser.add_argument("--num-uavs", type=int, default=1, help="Number of UAVs to place in a single MuJoCo world")
    subparser.add_argument("--spawn-radius", type=float, default=1.5, help="Radius of the ring that places multiple UAVs around the spawn point (surface spawns), or half the length of the row along the wall (wall_contact spawns); unused by explicit spawns and single-UAV runs")
    subparser.add_argument("--params-file", default=None, help="Path to a vehicle_params.json file to load instead of the repository default")
    subparser.add_argument("--preset", default=None, metavar="NAME", help="Bundled parameter preset: NAME resolves to configs/vehicle_params.NAME.json (e.g. wall_demo). --params-file wins if both are given")
    subparser.add_argument("--xml-template-file", default=None, help="Path to a MuJoCo XML template file to use instead of wheeled_uav.template.xml")
    subparser.add_argument("--generated-xml-dir", default=None, help=f"Directory to write generated XML files into instead of {DEFAULT_GENERATED_XML_DIR}")
    subparser.add_argument("--fidelity-mode", choices=("baseline", "hil"), default=None, help="Select whether the run is tagged as baseline physics mode or HIL mode (default: fidelity_mode from the params file)")
    subparser.add_argument("--seed", type=int, default=None, help="Random seed of the run: network delays and losses, sensor noise, and the draws of the randomization section (default: simulation.seed from the params file, else 0)")


def build_cli_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="mujoco-wheeled-uav-simulator",
        description="MuJoCo wheeled UAV simulator utilities",
    )
    parser.add_argument("--version", action="version", version=f"%(prog)s {_package_version()}")
    # Defaults for a bare invocation (no subcommand -> simulate). Every option
    # read by the simulate handler must appear here or a bare run raises
    # AttributeError; test_cli.py pins this by asserting parse_args([]).
    parser.set_defaults(instance_id=0, num_uavs=1, spawn_radius=1.5, recv_port=None, send_port=None, bind_ip=None, state_target_ip=None, params_file=None, preset=None, xml_template_file=None, generated_xml_dir=None, fidelity_mode=None, pacing_mode=None, headless=False, duration_seconds=None, record=None, hold_until_first_command=None, physics_threads=None, state_format=None, seed=None)
    subparsers = parser.add_subparsers(dest="command")

    simulate_parser = subparsers.add_parser("simulate", help="Run the MuJoCo simulator with viewer")
    check_model_parser = subparsers.add_parser("check-model", help="Render the XML/model and exit")
    hover_controller_parser = subparsers.add_parser("hover-controller", help="Run a Python hover controller that communicates over UDP")

    for subparser in (simulate_parser, check_model_parser):
        _add_model_arguments(subparser)

    simulate_parser.add_argument("--recv-port", type=int, default=None, help=f"UDP port to receive commands on (default: {PORT_RECV} + 2 * instance-id)")
    simulate_parser.add_argument("--send-port", type=int, default=None, help=f"UDP port to send state on (default: {PORT_SEND} + 2 * instance-id)")
    simulate_parser.add_argument("--bind-ip", default=None, help="Local IP address to bind the simulator command socket to (default: 127.0.0.1)")
    simulate_parser.add_argument("--state-target-ip", default=None, help="Destination IP address used when sending simulator state packets (default: 127.0.0.1)")
    simulate_parser.add_argument("--headless", action="store_true", help="Run without opening the MuJoCo viewer")
    simulate_parser.add_argument("--duration-seconds", type=float, default=None, help="Optional simulation duration limit in seconds")
    simulate_parser.add_argument(
        "--hold-until-first-command",
        action=argparse.BooleanOptionalAction,
        default=None,
        help=(
            "Freeze the vehicles at their spawn state (pose and initial velocity) until the first control command arrives "
            "(recommended for automatic/scripted runs; presets that start resting on the ground "
            "disable it in their JSON instead). Overrides simulation.hold_until_first_command in the params file; "
            "the default vehicle_params.json enables it. No effect in lockstep pacing, where "
            "physics only advances on received commands anyway."
        ),
    )
    simulate_parser.add_argument(
        "--physics-threads",
        type=int,
        default=None,
        metavar="N",
        help=(
            "Simulate each UAV in a physics world of its own and step the worlds on N threads "
            "(0: one world for all UAVs, the default). Vehicles in separate worlds do not collide "
            "with each other. Overrides simulation.physics_threads in the params file."
        ),
    )
    simulate_parser.add_argument(
        "--state-format",
        choices=("json", "binary"),
        default=None,
        help=(
            "Encoding of the state packets: json (default) or binary, a compact fixed layout that "
            "keeps large teams within one UDP datagram (uavsim decodes both). Overrides "
            "simulation.state_format in the params file."
        ),
    )
    simulate_parser.add_argument("--record", default=None, metavar="PATH", help="Also write an offscreen render of the run to this video file (extension picks the format, e.g. .mp4 or .gif). Resolution/fps come from environment.recording in the params.")
    simulate_parser.add_argument(
        "--pacing-mode",
        choices=("realtime", "accelerated", "lockstep"),
        default=None,
        help=(
            "Simulator wall-clock pacing: realtime (default, RTF~1 for HIL/interactive), "
            "accelerated (no pacing, run as fast as CPU allows), or lockstep "
            "(deterministic co-simulation: block until a control command arrives "
            "before advancing each control period). "
            "Overrides simulation.pacing_mode in vehicle_params.json when set."
        ),
    )

    hover_controller_parser.add_argument("--instance-id", type=int, default=0, help="Controller instance id used to derive default ports")
    hover_controller_parser.add_argument("--bind-ip", default="127.0.0.1", help="Local IP address to bind the controller state-receive socket to")
    hover_controller_parser.add_argument("--target-ip", default="127.0.0.1", help="Destination IP address used when sending control commands to the simulator")
    hover_controller_parser.add_argument("--local-port", type=int, default=None, help=f"UDP port to receive simulator state on (default: {PORT_SEND} + 2 * instance-id)")
    hover_controller_parser.add_argument("--target-port", type=int, default=None, help=f"UDP port to send control commands to (default: {PORT_RECV} + 2 * instance-id)")
    hover_controller_parser.add_argument("--params-file", default=None, help="Path to a vehicle_params.json file to load instead of the repository default")
    hover_controller_parser.add_argument("--target-position", nargs=3, type=float, metavar=("X", "Y", "Z"), default=[0.0, 0.0, 1.5], help="Hover target position in world coordinates")
    hover_controller_parser.add_argument("--fidelity-mode", choices=("baseline", "hil"), default=None, help="Tag outgoing controller packets as baseline physics mode or HIL mode (default: fidelity_mode from the params file)")
    hover_controller_parser.add_argument(
        "--duration-seconds",
        type=float,
        default=None,
        help="Stop after this many simulation seconds (state.time elapsed). Works with both realtime and accelerated simulator pacing.",
    )
    hover_controller_parser.add_argument("--state-timeout-seconds", type=float, default=10.0, help="Maximum wall-clock time to wait for state packets before stopping")
    hover_controller_parser.add_argument("--status-display-interval", type=float, default=2.0, help="Interval for controller status printouts in simulation seconds")

    identify_parser = subparsers.add_parser("identify", help="Identify the plant from a flight log (docs/SYSTEM_IDENTIFICATION.md)")
    identify_parser.add_argument("log", help="Flight log (.npz, wheeled_uav.flightlog)")
    _add_params_arguments(identify_parser)
    identify_parser.add_argument("--start", type=float, default=None, help="Use the log from this time [s]")
    identify_parser.add_argument("--end", type=float, default=None, help="Use the log up to this time [s]")
    identify_parser.add_argument("--max-delay", type=float, default=0.04, help="Largest command delay to search [s] (default 0.04)")
    identify_parser.add_argument("--smooth", type=float, default=0.0, help="Smoothing window for derived accelerations [s] (default 0: none)")
    identify_parser.add_argument("--quadratic-drag", action="store_true", help="Also fit a quadratic (body) drag in body x and y")
    identify_parser.add_argument("--correction", choices=("knn", "linear"), default=None, help="Also fit a data-fitted correction to the remaining force")
    identify_parser.add_argument("--correction-out", default=None, help="Where to save the correction (default: next to --out, or correction.json)")
    identify_parser.add_argument("--out", default=None, help="Write the result (fits and the proposed plant section) to this JSON file")

    predict_parser = subparsers.add_parser("predict", help="k-step prediction error against a flight log")
    predict_parser.add_argument("log", help="Flight log (.npz)")
    _add_params_arguments(predict_parser)
    predict_parser.add_argument("--horizons", type=float, nargs="+", default=[0.05, 0.1, 0.2, 0.5], help="Prediction horizons [s]")
    predict_parser.add_argument("--stride", type=float, default=0.25, help="Time between prediction starts [s]")
    predict_parser.add_argument("--out", default=None, help="Write the result to this JSON file")

    excite_parser = subparsers.add_parser("excite", help="Fly an excitation flight in the simulator and save its flight log")
    _add_params_arguments(excite_parser)
    excite_parser.add_argument("--out", required=True, help="Flight log to write (.npz)")
    excite_parser.add_argument("--duration", type=float, default=20.0, help="Excitation time after take-off [s]")
    excite_parser.add_argument("--seed", type=int, default=0, help="Seed of the excitation and of the run")
    excite_parser.add_argument("--measured", action="store_true", help="Log what the controller measures (plant sensors) instead of the true state")

    convert_parser = subparsers.add_parser("convert-ulog", help="Convert a PX4 ULog into a flight log (needs pyulog)")
    convert_parser.add_argument("ulog", help="PX4 log (.ulg)")
    convert_parser.add_argument("--out", required=True, help="Flight log to write (.npz)")
    convert_parser.add_argument("--mapping", default=None, help="JSON overriding the topic mapping (wheeled_uav.flightlog_ulog.DEFAULT_MAPPING)")
    convert_parser.add_argument("--start", type=float, default=None, help="Start [s from the first sample]")
    convert_parser.add_argument("--end", type=float, default=None, help="End [s from the first sample]")

    return parser


def _add_params_arguments(subparser: argparse.ArgumentParser) -> None:
    subparser.add_argument("--params-file", default=None, help="vehicle_params.json of the vehicle (default: the repository's)")
    subparser.add_argument("--preset", default=None, metavar="NAME", help="Bundled parameter preset (configs/vehicle_params.NAME.json)")
    subparser.add_argument(
        "--plant",
        default=None,
        metavar="JSON",
        help="Plant section to use instead of the params file's: an identify result (its 'plant'), or a JSON object of the section",
    )


def _load_json(path: str) -> dict:
    import json
    from pathlib import Path

    return json.loads(Path(path).read_text(encoding="utf-8"))


def _plant_overrides(plant_path: str | None) -> dict | None:
    """{"plant": section} from an identify result or a bare section; a relative correction file is taken next to it."""
    if plant_path is None:
        return None
    from pathlib import Path

    document = _load_json(plant_path)
    plant = dict(document.get("plant", document))
    correction = plant.get("correction")
    if isinstance(correction, dict) and isinstance(correction.get("file"), str) and not Path(correction["file"]).is_absolute():
        plant["correction"] = {**correction, "file": str(Path(plant_path).resolve().parent / correction["file"])}
    return {"plant": plant}


def _run_identification_command(command: str, arguments: argparse.Namespace) -> int:
    import json
    import os
    from pathlib import Path

    from .config import load_vehicle_params
    from .flightlog import FlightLog

    params_path = resolve_params_file(arguments.params_file, arguments.preset)
    params = load_vehicle_params(params_path)
    plant_overrides = _plant_overrides(arguments.plant)
    if plant_overrides is not None:
        params["plant"] = plant_overrides["plant"]  # instead of the file's section, not merged into it
    if command == "excite":
        from .sim import Simulator
        from .sysid import excitation_flight

        with Simulator(params_path, params=params, seed=arguments.seed) as sim:
            log = excitation_flight(sim, duration_s=arguments.duration, seed=arguments.seed, measured=arguments.measured)
        written = log.save(arguments.out)
        print(f"wrote {written}: {len(log)} samples over {log.time[-1] - log.time[0]:.1f} s")
        return 0
    log = FlightLog.load(arguments.log)
    if command == "identify":
        from .sysid import identify

        log = log.window(arguments.start, arguments.end)
        correction_path = arguments.correction_out
        if arguments.correction is not None and correction_path is None:
            correction_path = str(Path(arguments.out).with_name(Path(arguments.out).stem + ".correction.json")) if arguments.out else "correction.json"
        for written in (arguments.out, correction_path if arguments.correction is not None else None):
            if written:
                Path(written).resolve().parent.mkdir(parents=True, exist_ok=True)
        result = identify(
            log,
            params,
            max_delay_s=arguments.max_delay,
            smooth_s=arguments.smooth,
            quadratic_drag=arguments.quadratic_drag,
            correction=arguments.correction,
            correction_path=correction_path,
        )
    else:
        from .sim import Simulator
        from .sysid import prediction_error

        with Simulator(params_path, params=params) as sim:
            result = prediction_error(log, sim, horizons_s=arguments.horizons, stride_s=arguments.stride)
    if command == "identify" and "correction" in result["plant"]:
        # --plant reads a relative correction file from the result's folder: name it from there,
        # so the two can move together (absolute without --out, or on another drive).
        correction_file = Path(result["plant"]["correction"]["file"]).resolve()
        name = str(correction_file)
        if arguments.out:
            try:
                name = Path(os.path.relpath(correction_file, Path(arguments.out).resolve().parent)).as_posix()
            except ValueError:
                pass
        result["plant"]["correction"]["file"] = name
    text = json.dumps(result, indent=1)
    if arguments.out:
        Path(arguments.out).write_text(text + "\n", encoding="utf-8")
        print(f"wrote {arguments.out}")
    print(text)
    return 0


def _validate_arguments(parser: argparse.ArgumentParser, arguments: argparse.Namespace) -> None:
    if arguments.instance_id < 0:
        parser.error("--instance-id must be non-negative")
    if arguments.num_uavs <= 0:
        parser.error("--num-uavs must be positive")
    if arguments.spawn_radius < 0.0:
        parser.error("--spawn-radius must be non-negative")
    if arguments.duration_seconds is not None and arguments.duration_seconds <= 0.0:
        parser.error("--duration-seconds must be positive")
    if getattr(arguments, "physics_threads", None) is not None and arguments.physics_threads < 0:
        parser.error("--physics-threads must be non-negative")
    if getattr(arguments, "seed", None) is not None and arguments.seed < 0:
        parser.error("--seed must be non-negative")
    if getattr(arguments, "state_timeout_seconds", 1.0) <= 0.0:
        parser.error("--state-timeout-seconds must be positive")
    if getattr(arguments, "status_display_interval", 1.0) <= 0.0:
        parser.error("--status-display-interval must be positive")


def main(argv: list[str] | None = None) -> int:
    parser = build_cli_parser()
    arguments = parser.parse_args(argv)
    command = arguments.command or "simulate"
    _validate_arguments(parser, arguments)

    if command == "simulate":
        from .runtime import SimulationRequest, run_simulation
        from .runtime.loop import SimulationResetError

        try:
            run_simulation(
                SimulationRequest(
                    instance_id=arguments.instance_id,
                    recv_port=arguments.recv_port,
                    send_port=arguments.send_port,
                    bind_ip=arguments.bind_ip or "127.0.0.1",
                    state_target_ip=arguments.state_target_ip or "127.0.0.1",
                    num_uavs=arguments.num_uavs,
                    spawn_radius=arguments.spawn_radius,
                    params_path=resolve_params_file(arguments.params_file, arguments.preset),
                    template_path=arguments.xml_template_file,
                    generated_xml_dir=arguments.generated_xml_dir,
                    fidelity_mode=arguments.fidelity_mode,
                    pacing_mode=arguments.pacing_mode,
                    headless=arguments.headless,
                    duration_seconds=arguments.duration_seconds,
                    record_path=arguments.record,
                    hold_until_first_command=arguments.hold_until_first_command,
                    physics_threads=arguments.physics_threads,
                    state_format=arguments.state_format,
                    seed=arguments.seed,
                )
            )
        except SimulationResetError as error:
            print(f"error: {error}", file=sys.stderr)
            return 1
        return 0
    if command == "check-model":
        from .runtime import SimulationRequest, validate_model

        return validate_model(
            SimulationRequest(
                instance_id=arguments.instance_id,
                num_uavs=arguments.num_uavs,
                spawn_radius=arguments.spawn_radius,
                params_path=resolve_params_file(arguments.params_file, arguments.preset),
                template_path=arguments.xml_template_file,
                generated_xml_dir=arguments.generated_xml_dir,
                fidelity_mode=arguments.fidelity_mode,
                seed=arguments.seed,
            )
        )
    if command == "hover-controller":
        from .controllers.hover import run_hover_controller

        run_hover_controller(
            instance_id=arguments.instance_id,
            bind_ip=arguments.bind_ip,
            target_ip=arguments.target_ip,
            local_port=arguments.local_port,
            target_port=arguments.target_port,
            params_path=arguments.params_file,
            target_position=arguments.target_position,
            duration_seconds=arguments.duration_seconds,
            state_timeout_seconds=arguments.state_timeout_seconds,
            status_display_interval=arguments.status_display_interval,
            fidelity_mode=arguments.fidelity_mode,
        )
        return 0

    if command in ("identify", "predict", "excite"):
        from .runtime.loop import SimulationResetError

        try:
            return _run_identification_command(command, arguments)
        except SimulationResetError as error:
            print(f"error: {error}", file=sys.stderr)
            return 1
    if command == "convert-ulog":
        from .flightlog_ulog import convert_ulog

        log = convert_ulog(arguments.ulog, _load_json(arguments.mapping) if arguments.mapping else None, start_s=arguments.start, end_s=arguments.end)
        written = log.save(arguments.out)
        valid = log.valid_mask()
        print(f"wrote {written}: {len(log)} samples over {log.time[-1] - log.time[0]:.1f} s, {int((~valid).sum())} invalid (topic gaps); channels: {', '.join(log.channels)}")
        return 0

    parser.error(f"Unsupported command: {command}")
    return 2


if __name__ == "__main__":
    # `python -m wheeled_uav.cli` is how the MATLAB side launches the simulator
    # (uavsim.Launch, whenever a .venv interpreter is found). Without this the
    # module merely imports and exits 0 in silence, so the launcher sees a
    # successful start, no process on the UDP port, and blames the timeout on
    # a slow simulator.
    raise SystemExit(main())
