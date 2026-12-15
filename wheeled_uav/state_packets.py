"""Binary state packets: an opt-in, compact alternative to the JSON format.

A JSON state packet grows by about 1.5 KiB per UAV and passes the 64 KiB limit
of a UDP datagram at around 40 UAVs. With ``simulation.state_format = "binary"``
the simulator sends the same content in a fixed little-endian layout instead
(about a quarter of the size, see docs/STATE_PACKETS.md):

    header    magic b"WUAV", layout version, protocol version, UAV count,
              record length, fidelity and pacing codes, timing-field flags,
              instance id, sequence, send time [ns], simulation time, realtime
              factor, then the ten timing values (NaN where absent)
    names     UTF-8 UAV names joined by newlines (uint16 length first), padded
              to a multiple of 8 bytes
    records   one row of float64 per UAV: position, velocity, angular velocity
              (world, then body), rotation matrix (row-major), and the contact
              summary (totals, then the left_wheel, right_wheel, surface and
              wall groups, five values each)

``decode_state_packet`` turns a datagram of either format into the dict that
``json.loads`` gives for the JSON packet of the same state, so a controller can
accept both. Binary packets carry no per-contact details and no actuator,
sensor-truth or aerodynamics logs.

This module is free of MuJoCo and NumPy imports, like :mod:`wheeled_uav.protocol`.
"""

from __future__ import annotations

import json
import math
import struct
from typing import Any

__all__ = [
    "STATE_PACKET_MAGIC",
    "decode_state_packet",
    "encode_state_packet",
]

STATE_PACKET_MAGIC = b"WUAV"
_LAYOUT_VERSION = 1
_HEADER = struct.Struct("<4sHHHHBBHiqqdd")
_UINT16 = struct.Struct("<H")
_PADDING = tuple(b"\x00" * i for i in range(8))
_TIMING_FIELDS = (
    "physics_timestep_seconds",
    "control_period_seconds",
    "publish_every_n_steps",
    "session_wall_elapsed_seconds",
    "session_sim_elapsed_seconds",
    "sim_wall_skew_seconds",
    "realtime_factor",
    "step_wall_seconds",
    "publish_wall_seconds",
    "command_wait_wall_seconds",
)
_TIMING_ALLOWED_KEYS = frozenset(_TIMING_FIELDS) | {"pacing_mode"}
_TIMING = struct.Struct(f"<{len(_TIMING_FIELDS)}d")
# Flag bits: one per timing field, then pacing_mode, and "the packet has a timing block".
_FLAG_PACING_MODE = 1 << len(_TIMING_FIELDS)
_FLAG_TIMING = 1 << 15
_FIDELITY_MODES = ("baseline", "hil")
_FIDELITY_MODE_TO_CODE = {mode: index for index, mode in enumerate(_FIDELITY_MODES)}
_NO_FIDELITY_MODE = 255
_PACING_MODES = ("realtime", "accelerated", "lockstep")
_PACING_MODE_TO_CODE = {mode: index for index, mode in enumerate(_PACING_MODES)}
_VECTORS = (
    ("position", 3),
    ("velocity", 3),
    ("angular_velocity_world", 3),
    ("angular_velocity_body", 3),
    ("rotation_matrix", 9),
)
_CONTACT_FIELDS = ("count", "total_force_magnitude", "max_force_magnitude", "total_normal_force", "max_normal_force")
_CONTACT_GROUPS = ("left_wheel", "right_wheel", "surface", "wall")
RECORD_LENGTH = sum(size for _, size in _VECTORS) + len(_CONTACT_FIELDS) * (1 + len(_CONTACT_GROUPS))
_RECORD = struct.Struct(f"<{RECORD_LENGTH}d")
_UAV_KEYS = frozenset(
    (
        "name", "time", "position", "velocity", "angular_velocity_world", "angular_velocity_body",
        "rotation_matrix", "z", "vz", "yaw_rate", "realtime_factor", "instance_id", "contact_summary", "contacts",
    )
)


def _pack_preamble(
    packet: dict[str, Any],
    *,
    num_uavs: int,
    names_bytes: bytes,
    instance_id: int,
    realtime_factor: float,
) -> bytes:
    flags = 0
    timing_values = [math.nan] * len(_TIMING_FIELDS)
    pacing_code = 0
    timing = packet.get("timing")
    if timing is not None:
        if not _TIMING_ALLOWED_KEYS.issuperset(timing):
            unknown = set(timing) - _TIMING_ALLOWED_KEYS
            raise ValueError(f"binary state packets cannot carry the timing fields {sorted(unknown)}")
        flags |= _FLAG_TIMING
        for index, name in enumerate(_TIMING_FIELDS):
            value = timing.get(name)
            if value is not None:
                flags |= 1 << index
                timing_values[index] = float(value)
        pacing_mode = timing.get("pacing_mode")
        if pacing_mode is not None:
            flags |= _FLAG_PACING_MODE
            try:
                pacing_code = _PACING_MODE_TO_CODE[pacing_mode]
            except KeyError as exc:
                raise ValueError(f"{pacing_mode!r} is not in list") from exc
    fidelity_mode = packet["fidelity_mode"]
    if fidelity_mode is None:
        fidelity_code = _NO_FIDELITY_MODE
    else:
        try:
            fidelity_code = _FIDELITY_MODE_TO_CODE[fidelity_mode]
        except KeyError as exc:
            raise ValueError(f"{fidelity_mode!r} is not in list") from exc
    header = _HEADER.pack(
        STATE_PACKET_MAGIC,
        _LAYOUT_VERSION,
        int(packet["protocol_version"]),
        num_uavs,
        RECORD_LENGTH,
        fidelity_code,
        pacing_code,
        flags,
        int(instance_id),
        int(packet["sequence"]),
        int(packet["wall_time_send_ns"]),
        float(packet["sim_time"]),
        float(realtime_factor),
    )
    preamble_len = _HEADER.size + _TIMING.size + _UINT16.size + len(names_bytes)
    return header + _TIMING.pack(*timing_values) + _UINT16.pack(len(names_bytes)) + names_bytes + _PADDING[-preamble_len % 8]


def encode_state_packet_rows(
    packet: dict[str, Any],
    names: list[str] | tuple[str, ...],
    rows: list[tuple[float, ...]],
    *,
    instance_id: int,
    realtime_factor: float,
) -> bytes:
    """Encode a binary state packet directly from pre-packed per-UAV float rows."""
    names_bytes = "\n".join(names).encode("utf-8")
    preamble = _pack_preamble(
        packet,
        num_uavs=len(rows),
        names_bytes=names_bytes,
        instance_id=instance_id,
        realtime_factor=realtime_factor,
    )
    record_size = _RECORD.size
    out = bytearray(len(preamble) + record_size * len(rows))
    out[: len(preamble)] = preamble
    offset = len(preamble)
    pack_into = _RECORD.pack_into
    for row in rows:
        pack_into(out, offset, *row)
        offset += record_size
    return bytes(out)


def encode_state_packet(packet: dict[str, Any], uav_states: list[dict[str, Any]]) -> bytes:
    """Binary form of the state whose JSON form is ``packet`` plus ``uav_states``.

    ``packet`` holds the packet-level fields (metadata, ``sim_time`` and the
    optional ``timing`` block) and ``uav_states`` one dict per UAV, as the
    state publisher builds them.
    """
    for uav_state in uav_states:
        if not _UAV_KEYS.issuperset(uav_state) or uav_state["contacts"]:
            extra = set(uav_state) - _UAV_KEYS
            raise ValueError(
                "binary state packets carry no per-contact details and no actuator, sensor-truth or "
                "aerodynamics logs; turn those off or use the JSON state format "
                f"(found {sorted(extra) if extra else ['contacts']})"
            )
    first = uav_states[0]
    names_bytes = "\n".join(str(uav_state["name"]) for uav_state in uav_states).encode("utf-8")
    preamble = _pack_preamble(
        packet,
        num_uavs=len(uav_states),
        names_bytes=names_bytes,
        instance_id=int(first["instance_id"]),
        realtime_factor=float(first["realtime_factor"]),
    )
    record_size = _RECORD.size
    out = bytearray(len(preamble) + record_size * len(uav_states))
    out[: len(preamble)] = preamble
    offset = len(preamble)
    pack_into = _RECORD.pack_into
    for uav_state in uav_states:
        summary = uav_state["contact_summary"]
        lw = summary["left_wheel"]
        rw = summary["right_wheel"]
        sf = summary["surface"]
        wl = summary["wall"]
        pack_into(
            out,
            offset,
            *uav_state["position"],
            *uav_state["velocity"],
            *uav_state["angular_velocity_world"],
            *uav_state["angular_velocity_body"],
            *uav_state["rotation_matrix"],
            summary["count"],
            summary["total_force_magnitude"],
            summary["max_force_magnitude"],
            summary["total_normal_force"],
            summary["max_normal_force"],
            lw["count"], lw["total_force_magnitude"], lw["max_force_magnitude"], lw["total_normal_force"], lw["max_normal_force"],
            rw["count"], rw["total_force_magnitude"], rw["max_force_magnitude"], rw["total_normal_force"], rw["max_normal_force"],
            sf["count"], sf["total_force_magnitude"], sf["max_force_magnitude"], sf["total_normal_force"], sf["max_normal_force"],
            wl["count"], wl["total_force_magnitude"], wl["max_force_magnitude"], wl["total_normal_force"], wl["max_normal_force"],
        )
        offset += record_size
    return bytes(out)


def _decode_binary(datagram: bytes) -> dict[str, Any]:
    (
        _,
        layout_version,
        protocol_version,
        num_uavs,
        record_length,
        fidelity_code,
        pacing_code,
        flags,
        instance_id,
        sequence,
        wall_time_send_ns,
        sim_time,
        realtime_factor,
    ) = _HEADER.unpack_from(datagram, 0)
    if layout_version != _LAYOUT_VERSION or record_length < RECORD_LENGTH:
        raise ValueError(f"unsupported binary state packet (layout {layout_version}, record length {record_length})")
    offset = _HEADER.size
    timing_values = _TIMING.unpack_from(datagram, offset)
    offset += _TIMING.size
    (names_length,) = _UINT16.unpack_from(datagram, offset)
    offset += 2
    names = datagram[offset : offset + names_length].decode("utf-8").split("\n")
    offset += names_length
    offset += -offset % 8

    packet: dict[str, Any] = {
        "protocol_version": protocol_version,
        "sequence": sequence,
        "wall_time_send_ns": wall_time_send_ns,
        "fidelity_mode": None if fidelity_code == _NO_FIDELITY_MODE else _FIDELITY_MODES[fidelity_code],
        "sim_time": sim_time,
    }
    if flags & _FLAG_TIMING:
        timing: dict[str, Any] = {}
        for index, name in enumerate(_TIMING_FIELDS):
            if name == "session_wall_elapsed_seconds" and flags & _FLAG_PACING_MODE:
                timing["pacing_mode"] = _PACING_MODES[pacing_code]
            if flags & (1 << index):
                timing[name] = timing_values[index]
        packet["timing"] = timing

    record = _RECORD if record_length == RECORD_LENGTH else struct.Struct(f"<{record_length}d")
    unpack_from = record.unpack_from
    record_size = record.size
    uav_states = []
    for uav_index in range(num_uavs):
        v = unpack_from(datagram, offset + uav_index * record_size)
        uav_states.append(
            {
                "name": names[uav_index],
                "time": sim_time,
                "position": [v[0], v[1], v[2]],
                "velocity": [v[3], v[4], v[5]],
                "angular_velocity_world": [v[6], v[7], v[8]],
                "angular_velocity_body": [v[9], v[10], v[11]],
                "rotation_matrix": [v[12], v[13], v[14], v[15], v[16], v[17], v[18], v[19], v[20]],
                "z": v[2],
                "vz": v[5],
                "yaw_rate": v[8],
                "realtime_factor": realtime_factor,
                "instance_id": instance_id,
                "contact_summary": {
                    "count": int(v[21]),
                    "total_force_magnitude": v[22],
                    "max_force_magnitude": v[23],
                    "total_normal_force": v[24],
                    "max_normal_force": v[25],
                    "left_wheel": {
                        "count": v[26],
                        "total_force_magnitude": v[27],
                        "max_force_magnitude": v[28],
                        "total_normal_force": v[29],
                        "max_normal_force": v[30],
                    },
                    "right_wheel": {
                        "count": v[31],
                        "total_force_magnitude": v[32],
                        "max_force_magnitude": v[33],
                        "total_normal_force": v[34],
                        "max_normal_force": v[35],
                    },
                    "surface": {
                        "count": v[36],
                        "total_force_magnitude": v[37],
                        "max_force_magnitude": v[38],
                        "total_normal_force": v[39],
                        "max_normal_force": v[40],
                    },
                    "wall": {
                        "count": v[41],
                        "total_force_magnitude": v[42],
                        "max_force_magnitude": v[43],
                        "total_normal_force": v[44],
                        "max_normal_force": v[45],
                    },
                },
                "contacts": [],
            }
        )

    if num_uavs == 1:
        return {**packet, **uav_states[0]}
    return {
        **packet,
        "time": sim_time,
        "instance_id": instance_id,
        "num_uavs": num_uavs,
        "realtime_factor": realtime_factor,
        "uavs": uav_states,
    }


def decode_state_packet(datagram: bytes) -> dict[str, Any]:
    """Decode a state datagram of either format into the JSON packet's dict."""
    if datagram.startswith(STATE_PACKET_MAGIC):
        return _decode_binary(datagram)
    return json.loads(datagram.decode("utf-8"))
