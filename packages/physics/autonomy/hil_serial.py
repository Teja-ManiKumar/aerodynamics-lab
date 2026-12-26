"""MAVLink v2 USB/COM Serial Hardware-in-the-Loop (HIL) Codec and Transport Probe."""

from __future__ import annotations

import glob
import math
import os
import struct
import sys
from typing import Any

# Canonical MAVLink v2 message registry entries:
# msg_id -> (crc_extra, base_wire_len, struct_fmt_prefix_little_endian, name)
# Note: wire layouts follow MAVLink XML type-size descending reordering:
# - #0   HEARTBEAT             (9 B): custom_mode(u32), type(u8), autopilot(u8), base_mode(u8), system_status(u8), mavlink_version(u8)
# - #93  HIL_ACTUATOR_CONTROLS (81 B): time_usec(u64), flags(u64), controls[16](f32), mode(u8)
# - #107 HIL_SENSOR            (64 B base, 65 B v2): time_usec(u64), 13*float, fields_updated(u32), [id(u8)]
_MAVLINK_REGISTRY: dict[int, tuple[int, int, str, str]] = {
    0: (50, 9, "<IBBBBB", "HEARTBEAT"),
    30: (39, 28, "<Iffffff", "ATTITUDE"),
    93: (47, 81, "<QQ16fB", "HIL_ACTUATOR_CONTROLS"),
    107: (108, 64, "<QfffffffffffffI", "HIL_SENSOR"),
    113: (124, 36, "<Iffffffff", "HIL_GPS"),
    115: (4, 64, "<Qffffffffffffff", "HIL_STATE_QUATERNION"),
}

_MAVLINK_EXTENSION_LEN: dict[int, int] = {
    107: 65,  # optional v2 extension uint8_t id
}


def mavlink_crc(data: bytes, crc_extra: int) -> int:
    """Compute X.25 CRC-16/MCRF4XX checksum with MAVLink message CRC_EXTRA seed."""
    acc = 0xFFFF
    for b in data + bytes([crc_extra & 0xFF]):
        tmp = b ^ (acc & 0xFF)
        tmp = (tmp ^ ((tmp << 4) & 0xFF)) & 0xFF
        acc = ((acc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return acc


def encode_mavlink_v2(
    msg_id: int,
    payload: bytes,
    crc_extra: int,
    *,
    seq: int = 0,
    sys_id: int = 1,
    comp_id: int = 1,
    incompat_flags: int = 0,
    compat_flags: int = 0,
) -> bytes:
    """Encode a complete MAVLink v2 frame (STX=0xFD)."""
    if incompat_flags != 0:
        raise ValueError("MAVLink v2 signed/incompatible frames are unsupported")
    # MAVLink v2 strips trailing zero bytes (leaving at least 1 byte when non-empty).
    trimmed = payload.rstrip(b"\x00")
    if not trimmed and payload:
        trimmed = b"\x00"
    header = struct.pack(
        "<BBBBBBBHB",
        0xFD,
        len(trimmed),
        incompat_flags & 0xFF,
        compat_flags & 0xFF,
        seq & 0xFF,
        sys_id & 0xFF,
        comp_id & 0xFF,
        msg_id & 0xFFFF,
        (msg_id >> 16) & 0xFF,
    )
    crc = mavlink_crc(header[1:] + trimmed, crc_extra)
    return header + trimmed + struct.pack("<H", crc)


def encode_hil_sensor(
    *,
    time_usec: int,
    acc_m_s2: tuple[float, float, float],
    gyro_rad_s: tuple[float, float, float],
    abs_pressure_hpa: float = 1013.25,
    fields_updated: int = 0x1FFF,
    seq: int = 0,
) -> bytes:
    """Encode MAVLink v2 HIL_SENSOR (#107, CRC_EXTRA=108)."""
    for v in (*acc_m_s2, *gyro_rad_s, abs_pressure_hpa):
        if not math.isfinite(float(v)):
            raise ValueError("HIL_SENSOR quantities must be finite")
    payload = struct.pack(
        "<QfffffffffffffI",
        int(time_usec),
        float(acc_m_s2[0]), float(acc_m_s2[1]), float(acc_m_s2[2]),
        float(gyro_rad_s[0]), float(gyro_rad_s[1]), float(gyro_rad_s[2]),
        0.21, 0.0, 0.42,  # mag x/y/z Gauss
        float(abs_pressure_hpa), 0.0, 250.0, 22.0,  # abs_p, diff_p, alt, temp
        int(fields_updated),
    )
    return encode_mavlink_v2(107, payload, 108, seq=seq)


def encode_hil_actuator_controls(
    controls_16: list[float],
    *,
    time_usec: int = 0,
    flags: int = 0,
    mode: int = 128,
    seq: int = 0,
) -> bytes:
    """Encode MAVLink v2 HIL_ACTUATOR_CONTROLS (#93, CRC_EXTRA=47, layout <QQ16fB)."""
    if len(controls_16) > 16:
        raise ValueError(f"HIL_ACTUATOR_CONTROLS supports at most 16 channels, got {len(controls_16)}")
    vals = [float(v) for v in controls_16]
    if any(not math.isfinite(v) for v in vals):
        raise ValueError("HIL_ACTUATOR_CONTROLS channel values must be finite")
    if time_usec < 0 or flags < 0 or not (0 <= int(mode) <= 255):
        raise ValueError("Invalid MAVLink #93 timestamp, flags, or mode")
    padded = (vals + [0.0] * 16)[:16]
    payload = struct.pack("<QQ16fB", int(time_usec), int(flags), *padded, int(mode))
    return encode_mavlink_v2(93, payload, 47, seq=seq)


def decode_mavlink_v2_frame(frame: bytes) -> dict[str, Any]:
    """Decode and CRC-verify an unsigned MAVLink v2 frame."""
    if len(frame) < 12 or frame[0] != 0xFD:
        raise ValueError("Invalid MAVLink v2 start byte or short frame")
    plen = frame[1]
    incompat_flags = frame[2]
    compat_flags = frame[3]
    if incompat_flags != 0:
        raise ValueError(f"Unsupported MAVLink v2 incompat_flags={incompat_flags:#x} (signing/extension flags rejected)")
    expected_frame_len = 10 + plen + 2
    if len(frame) < expected_frame_len:
        raise ValueError("Truncated MAVLink v2 packet")
    if len(frame) != expected_frame_len:
        raise ValueError(f"MAVLink v2 frame length mismatch: got {len(frame)} bytes, expected {expected_frame_len}")

    msg_id = frame[7] | (frame[8] << 8) | (frame[9] << 16)
    if msg_id not in _MAVLINK_REGISTRY:
        raise ValueError(f"Unsupported MAVLink message id {msg_id}")
    crc_extra, base_len, fmt, msg_name = _MAVLINK_REGISTRY[msg_id]
    max_wire_len = _MAVLINK_EXTENSION_LEN.get(msg_id, base_len)
    if plen > max_wire_len:
        raise ValueError(f"MAVLink {msg_name} (#{msg_id}) payload length {plen} exceeds schema max {max_wire_len}")

    raw_crc = struct.unpack_from("<H", frame, 10 + plen)[0]
    exp_crc = mavlink_crc(frame[1 : 10 + plen], crc_extra)
    if raw_crc != exp_crc:
        raise ValueError(f"MAVLink CRC mismatch: got {raw_crc:#x}, expected {exp_crc:#x}")

    # Zero-pad trailing zero-trimmed MAVLink v2 payload to exact base struct size.
    raw_payload = frame[10 : 10 + plen]
    payload = raw_payload[:base_len].ljust(base_len, b"\x00")
    out: dict[str, Any] = {
        "msg_id": msg_id,
        "msg_name": msg_name,
        "seq": frame[4],
        "sys_id": frame[5],
        "comp_id": frame[6],
        "incompat_flags": incompat_flags,
        "compat_flags": compat_flags,
        "payload_len": plen,
        "crc_ok": True,
    }
    if msg_id == 0:
        custom_mode, mtype, autopilot, base_mode, sys_status, mav_ver = struct.unpack_from(fmt, payload, 0)
        out.update(
            {
                "custom_mode": int(custom_mode),
                "type": int(mtype),
                "autopilot": int(autopilot),
                "base_mode": int(base_mode),
                "system_status": int(sys_status),
                "mavlink_version": int(mav_ver),
            }
        )
    elif msg_id == 93:
        vals = struct.unpack_from(fmt, payload, 0)
        out["time_usec"] = int(vals[0])
        out["flags"] = int(vals[1])
        out["controls"] = [float(v) for v in vals[2:18]]
        out["mode"] = int(vals[18])
    elif msg_id == 107:
        vals = struct.unpack_from(fmt, payload, 0)
        out["time_usec"] = int(vals[0])
        out["acc_m_s2"] = [float(vals[1]), float(vals[2]), float(vals[3])]
        out["gyro_rad_s"] = [float(vals[4]), float(vals[5]), float(vals[6])]
        out["mag_gauss"] = [float(vals[7]), float(vals[8]), float(vals[9])]
        out["abs_pressure_hpa"] = float(vals[10])
        out["diff_pressure_hpa"] = float(vals[11])
        out["pressure_alt_m"] = float(vals[12])
        out["temperature_c"] = float(vals[13])
        out["fields_updated"] = int(vals[14])
        if plen >= 65:
            out["sensor_id"] = int(raw_payload[64])
    return out


def scan_serial_ports() -> list[dict[str, str]]:
    """Enumerate available USB/COM serial ports for physical Pixhawk/ArduPilot/PX4 HIL connection."""
    ports: list[dict[str, str]] = []
    if sys.platform == "win32":
        try:
            import winreg
            key = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DEVICEMAP\SERIALCOMM")
            idx = 0
            while True:
                try:
                    dev_name, com_name, _ = winreg.EnumValue(key, idx)
                    ports.append({"port": str(com_name), "device": str(dev_name)})
                    idx += 1
                except OSError:
                    break
        except OSError:
            pass
    else:
        for pat in ("/dev/ttyACM*", "/dev/ttyUSB*", "/dev/cu.usb*"):
            for p in sorted(glob.glob(pat)):
                ports.append({"port": p, "device": os.path.basename(p)})
    return ports


def run_hil_bridge_probe(spec: dict[str, Any]) -> dict[str, Any]:
    """Run COM port scan + deterministic MAVLink v2 software codec check (never claims hardware from static rx bytes)."""
    mode = str(spec.get("mode", "loopback")).lower()
    ports = scan_serial_ports()
    throttle = max(0.0, min(1.0, float(spec.get("rc_throttle", 0.58))))
    sensor_pkt = encode_hil_sensor(
        time_usec=1000000,
        acc_m_s2=(0.0, 0.0, -9.80665),
        gyro_rad_s=(0.01, -0.02, 0.0),
    )
    act_pkt = encode_hil_actuator_controls([throttle, throttle, throttle, throttle], time_usec=1004000)
    dec_sensor = decode_mavlink_v2_frame(sensor_pkt)
    dec_act = decode_mavlink_v2_frame(act_pkt)

    serial_rx = spec.get("serial_rx_bytes")
    synthetic_heartbeat_valid = False
    if isinstance(serial_rx, (bytes, bytearray)) and len(serial_rx) >= 12:
        dec_rx = decode_mavlink_v2_frame(bytes(serial_rx))
        synthetic_heartbeat_valid = bool(dec_rx["crc_ok"] and dec_rx["msg_id"] == 0)

    # Port enumeration and caller-supplied frames cannot establish a hardware link.
    if synthetic_heartbeat_valid:
        evidence_class = "synthetic_packet_injection"
    elif mode == "udp_loopback":
        evidence_class = "software_udp_roundtrip_test"
    elif mode == "loopback":
        evidence_class = "software_loopback_codec_test"
    else:
        evidence_class = "live_serial_unconnected"

    norm_4 = [round(float(v), 6) for v in dec_act["controls"][:4]]
    result = {
        "schema_version": "1.0",
        "hil_mode": mode,
        "evidence_classification": evidence_class,
        "physical_board_connected": False,
        "mavlink_heartbeat_verified": False,
        "synthetic_heartbeat_crc_ok": synthetic_heartbeat_valid,
        "physical_validation_status": "UNVALIDATED_HIL_SOFTWARE_PROBE",
        "serial_ports_detected": ports,
        "mavlink_loopback_ok": bool(dec_sensor["crc_ok"] and dec_act["crc_ok"]),
        "sensor_frame_bytes": len(sensor_pkt),
        "actuator_frame_bytes": len(act_pkt),
        "decoded_controls_norm": [round(float(v), 6) for v in dec_act["controls"]],
        "decoded_controls_norm_4": norm_4,
        "controls_unit": "normalized_[-1,1]_or_[0,1]_not_pwm_us",
        "note": (
            "Static serial_rx_bytes decoded cleanly as synthetic packet injection; no live serial port I/O performed."
            if synthetic_heartbeat_valid
            else (
                f"Detected {len(ports)} serial port(s). No serial port opened or hardware link verified."
                if ports
                else "MAVLink v2 HIL software codec verified. No serial ports enumerated or hardware link verified."
            )
        ),
    }
    if evidence_class == "software_udp_roundtrip_test":
        result["udp_roundtrip"] = run_udp_lockstep_hil_roundtrip(
            inject_disconnect=spec.get("inject_disconnect") is True
        )
        result["note"] = "Local UDP software peer only. No live serial port I/O."
    return result


def run_udp_lockstep_hil_roundtrip(*, timeout_s: float = 0.05, inject_disconnect: bool = False) -> dict[str, Any]:
    """Exercise one sensor/request and actuator/reply through a synthetic loopback peer."""
    import socket
    import time

    if not math.isfinite(timeout_s) or timeout_s <= 0.0:
        raise ValueError("UDP loopback timeout must be finite and positive")

    result: dict[str, Any] = {
        "socket_transport_ok": False,
        "disconnect_triggered": False,
        "measured_rtt_ms": None,
        "request_message_id": None,
        "reply_message_id": None,
        "request_bytes": 0,
        "rx_bytes": 0,
        "failure_reason": None,
    }
    sensor_time_us, sequence = 2_500_000, 17
    sensor = encode_hil_sensor(time_usec=sensor_time_us, acc_m_s2=(0.12, -0.04, -9.79),
                               gyro_rad_s=(0.01, 0.0, -0.02), seq=sequence)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as plant, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as peer:
        plant.bind(("127.0.0.1", 0))
        peer.bind(("127.0.0.1", 0))
        started = time.perf_counter()
        deadline = started + timeout_s

        def receive(sock: socket.socket) -> tuple[bytes, tuple[str, int]]:
            remaining = deadline - time.perf_counter()
            if remaining <= 0.0:
                raise TimeoutError
            sock.settimeout(remaining)
            return sock.recvfrom(512)

        try:
            plant.sendto(sensor, peer.getsockname())
            request_wire, sender = receive(peer)
            request = decode_mavlink_v2_frame(request_wire)
            result["request_message_id"] = request["msg_id"]
            result["request_bytes"] = len(request_wire)
            if (sender, request["msg_id"], request.get("time_usec"), request["seq"]) != (
                plant.getsockname(), 107, sensor_time_us, sequence
            ):
                result["failure_reason"] = "SENSOR_REQUEST_MISMATCH"
                return result

            rate = request["gyro_rad_s"]
            fixture_controls = [-rate[0], -rate[1], 0.5, -rate[2]]
            reply_time_us = sensor_time_us + 2_000
            reply_wire = encode_hil_actuator_controls(fixture_controls, time_usec=reply_time_us, seq=sequence)
            if not inject_disconnect:
                peer.sendto(reply_wire, sender)
            received_wire, responder = receive(plant)
            reply = decode_mavlink_v2_frame(received_wire)
            result["reply_message_id"] = reply["msg_id"]
            result["rx_bytes"] = len(received_wire)
            if (responder, received_wire, reply["msg_id"], reply.get("time_usec"), reply["seq"]) != (
                peer.getsockname(), reply_wire, 93, reply_time_us, sequence
            ):
                result["failure_reason"] = "ACTUATOR_REPLY_MISMATCH"
                return result
            result["socket_transport_ok"] = True
            result["measured_rtt_ms"] = round((time.perf_counter() - started) * 1000.0, 4)
        except TimeoutError:
            result["disconnect_triggered"] = result["request_message_id"] == 107
            result["failure_reason"] = "REPLY_TIMEOUT" if result["disconnect_triggered"] else "REQUEST_TIMEOUT"
        except ValueError:
            result["failure_reason"] = "INVALID_MAVLINK_FRAME"
    return result
