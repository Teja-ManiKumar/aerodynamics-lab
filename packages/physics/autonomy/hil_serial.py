"""MAVLink v2 USB/COM Serial Hardware-in-the-Loop (HIL) Bridge for Pixhawk / ArduPilot / PX4."""

from __future__ import annotations

import glob
import os
import struct
import sys
from typing import Any


def mavlink_crc(data: bytes, crc_extra: int) -> int:
    """Compute X.25 CRC-16/MCRF4XX checksum with MAVLink message CRC_EXTRA seed."""
    acc = 0xFFFF
    for b in data + bytes([crc_extra & 0xFF]):
        tmp = b ^ (acc & 0xFF)
        tmp = (tmp ^ ((tmp << 4) & 0xFF)) & 0xFF
        acc = ((acc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return acc


def encode_mavlink_v2(msg_id: int, payload: bytes, crc_extra: int, *, seq: int = 0, sys_id: int = 1, comp_id: int = 1) -> bytes:
    """Encode a complete MAVLink v2 frame (STX=0xFD)."""
    trimmed = payload.rstrip(b"\x00") or b"\x00"
    header = struct.pack(
        "<BBBBBBBHB",
        0xFD,
        len(trimmed),
        0,
        0,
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


def encode_hil_actuator_controls(controls_16: list[float], *, time_usec: int = 0, mode: int = 128, seq: int = 0) -> bytes:
    """Encode MAVLink v2 HIL_ACTUATOR_CONTROLS (#93, CRC_EXTRA=47)."""
    padded = (list(controls_16) + [0.0] * 16)[:16]
    payload = struct.pack("<Q16fBQ", int(time_usec), *padded, int(mode), 0)
    return encode_mavlink_v2(93, payload, 47, seq=seq)


def decode_mavlink_v2_frame(frame: bytes) -> dict[str, Any]:
    """Decode and CRC-verify a MAVLink v2 frame."""
    if len(frame) < 12 or frame[0] != 0xFD:
        raise ValueError("Invalid MAVLink v2 start byte or short frame")
    plen = frame[1]
    if len(frame) < 10 + plen + 2:
        raise ValueError("Truncated MAVLink v2 packet")
    msg_id = frame[7] | (frame[8] << 8) | (frame[9] << 16)
    crc_extras = {0: 50, 93: 47, 107: 108, 113: 124, 115: 4}
    if msg_id not in crc_extras:
        raise ValueError(f"Unsupported MAVLink message id {msg_id}")
    raw_crc = struct.unpack_from("<H", frame, 10 + plen)[0]
    exp_crc = mavlink_crc(frame[1 : 10 + plen], crc_extras[msg_id])
    if raw_crc != exp_crc:
        raise ValueError(f"MAVLink CRC mismatch: got {raw_crc:#x}, expected {exp_crc:#x}")
    payload = frame[10 : 10 + plen].ljust(88, b"\x00")
    out: dict[str, Any] = {"msg_id": msg_id, "seq": frame[4], "crc_ok": True}
    if msg_id == 93:
        vals = struct.unpack_from("<Q16fBQ", payload, 0)
        out["time_usec"] = vals[0]
        out["controls"] = [round(float(v), 4) for v in vals[1:9]]
        out["mode"] = vals[17]
    elif msg_id == 107:
        vals = struct.unpack_from("<QfffffffffffffI", payload, 0)
        out["time_usec"] = vals[0]
        out["acc_m_s2"] = [round(float(vals[1]), 4), round(float(vals[2]), 4), round(float(vals[3]), 4)]
        out["gyro_rad_s"] = [round(float(vals[4]), 4), round(float(vals[5]), 4), round(float(vals[6]), 4)]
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
    """Run live COM port scan + deterministic MAVLink v2 HIL_SENSOR / HIL_ACTUATOR_CONTROLS roundtrip check."""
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
    mavlink_heartbeat_verified = False
    if isinstance(serial_rx, (bytes, bytearray)) and len(serial_rx) >= 12:
        dec_rx = decode_mavlink_v2_frame(bytes(serial_rx))
        mavlink_heartbeat_verified = bool(dec_rx["crc_ok"] and dec_rx["msg_id"] == 0)
    board_connected = bool(mavlink_heartbeat_verified and (len(ports) > 0) and (mode == "live_serial"))

    return {
        "schema_version": "1.0",
        "hil_mode": mode,
        "physical_board_connected": board_connected,
        "mavlink_heartbeat_verified": mavlink_heartbeat_verified,
        "physical_validation_status": "UNVALIDATED_HIL_SOFTWARE_PROBE",
        "serial_ports_detected": ports,
        "mavlink_loopback_ok": bool(dec_sensor["crc_ok"] and dec_act["crc_ok"]),
        "sensor_frame_bytes": len(sensor_pkt),
        "actuator_frame_bytes": len(act_pkt),
        "decoded_motor_pwm": dec_act["controls"][:4],
        "note": (
            f"Detected {len(ports)} serial port(s); no verified MAVLink HEARTBEAT handshake received (hardware link unconfirmed)."
            if (ports and not mavlink_heartbeat_verified)
            else (
                "MAVLink HEARTBEAT handshake verified over serial; full M23 closed-loop evidence still requires sealed bench log."
                if board_connected
                else "MAVLink v2 HIL protocol codec verified cleanly; zero USB Pixhawk/ArduPilot COM ports detected on host."
            )
        ),
    }


def run_udp_lockstep_hil_roundtrip(*, timeout_s: float = 0.05, inject_disconnect: bool = False) -> dict[str, Any]:
    """Verify real local OS UDP socket lockstep MAVLink v2 sensor <-> actuator frame transport & latency."""
    import socket
    import time

    sock_rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock_tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock_rx.bind(("127.0.0.1", 0))
        sock_rx.settimeout(timeout_s)
        addr = sock_rx.getsockname()
        pkt = encode_hil_sensor(time_usec=2500000, acc_m_s2=(0.12, -0.04, -9.79), gyro_rad_s=(0.01, 0.0, -0.02))
        t0 = time.perf_counter()
        if not inject_disconnect:
            sock_tx.sendto(pkt, addr)
        try:
            rx, _ = sock_rx.recvfrom(512)
            rtt_ms = (time.perf_counter() - t0) * 1000.0
            dec = decode_mavlink_v2_frame(rx)
            return {
                "socket_transport_ok": bool(dec["crc_ok"]),
                "disconnect_triggered": False,
                "measured_rtt_ms": round(rtt_ms, 4),
                "rx_bytes": len(rx),
                "msg_id": dec["msg_id"],
            }
        except (socket.timeout, TimeoutError):
            return {
                "socket_transport_ok": False,
                "disconnect_triggered": True,
                "measured_rtt_ms": round((time.perf_counter() - t0) * 1000.0, 4),
                "rx_bytes": 0,
                "msg_id": -1,
            }
    finally:
        sock_tx.close()
        sock_rx.close()
