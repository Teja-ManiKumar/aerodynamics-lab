"""Integration tests for MAVLink v2 USB/COM HIL probe and reproducible Windows installer bundle."""

from __future__ import annotations

import json
import socket
import subprocess
import sys
from pathlib import Path

from physics.autonomy.hil_serial import (
    decode_mavlink_v2_frame,
    encode_hil_actuator_controls,
    encode_hil_sensor,
    run_hil_bridge_probe,
    run_udp_lockstep_hil_roundtrip,
)

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.build_windows_installer import build_release_bundle


def test_mavlink_v2_hil_codec_and_probe() -> None:
    s_pkt = encode_hil_sensor(time_usec=42000, acc_m_s2=(0.1, -0.2, -9.81), gyro_rad_s=(0.05, 0.0, -0.01))
    s_dec = decode_mavlink_v2_frame(s_pkt)
    assert s_dec["msg_id"] == 107 and s_dec["crc_ok"]
    assert abs(s_dec["acc_m_s2"][2] + 9.81) < 1e-3

    a_pkt = encode_hil_actuator_controls([0.52, 0.54, 0.52, 0.54], time_usec=45000)
    a_dec = decode_mavlink_v2_frame(a_pkt)
    assert a_dec["msg_id"] == 93 and a_dec["crc_ok"]
    assert len(a_dec["controls"]) == 16
    assert abs(a_dec["controls"][1] - 0.54) < 1e-6

    probe = run_hil_bridge_probe({"mode": "loopback", "rc_throttle": 0.62})
    assert probe["mavlink_loopback_ok"] is True
    assert probe["evidence_classification"] == "software_loopback_codec_test"
    assert probe["decoded_controls_norm_4"] == [0.62, 0.62, 0.62, 0.62]

    # Live serial without verified MAVLink HEARTBEAT rx bytes must never claim physical board connected
    unverified_live = run_hil_bridge_probe({"mode": "live_serial", "rc_throttle": 0.50})
    assert unverified_live["physical_board_connected"] is False
    assert unverified_live["mavlink_heartbeat_verified"] is False


def test_udp_software_peer_requires_actuator_reply(monkeypatch) -> None:
    sent = []

    class RecordedSocket(socket.socket):
        def sendto(self, data, address):
            sent.append((decode_mavlink_v2_frame(data), self.getsockname(), address))
            return super().sendto(data, address)

    monkeypatch.setattr(socket, "socket", RecordedSocket)
    roundtrip = run_udp_lockstep_hil_roundtrip(timeout_s=0.5)
    assert roundtrip["socket_transport_ok"]
    assert roundtrip["measured_rtt_ms"] >= 0.0
    assert len(sent) == 2
    (sensor, plant, peer), (actuator, sender, recipient) = sent
    assert (sender, recipient) == (peer, plant)
    assert (sensor["msg_id"], actuator["msg_id"]) == (107, 93)
    assert actuator["seq"] == sensor["seq"]
    assert actuator["time_usec"] - sensor["time_usec"] == 2_000
    assert actuator["controls"][:4] == [-sensor["gyro_rad_s"][0], 0.0, 0.5, -sensor["gyro_rad_s"][2]]

    sent.clear()
    disconnected = run_udp_lockstep_hil_roundtrip(timeout_s=0.05, inject_disconnect=True)
    assert len(sent) == 1 and sent[0][0]["msg_id"] == 107
    assert disconnected["request_message_id"] == 107 and disconnected["reply_message_id"] is None
    assert disconnected["disconnect_triggered"] and disconnected["failure_reason"] == "REPLY_TIMEOUT"
    assert not disconnected["socket_transport_ok"] and disconnected["measured_rtt_ms"] is None

    class WrongReplySocket(RecordedSocket):
        def sendto(self, data, address):
            if decode_mavlink_v2_frame(data)["msg_id"] == 93:
                data = encode_hil_actuator_controls([0.5], time_usec=2_502_000, seq=16)
            return super().sendto(data, address)

    monkeypatch.setattr(socket, "socket", WrongReplySocket)
    mismatch = run_udp_lockstep_hil_roundtrip(timeout_s=0.5)
    assert not mismatch["socket_transport_ok"] and not mismatch["disconnect_triggered"]
    assert mismatch["failure_reason"] == "ACTUATOR_REPLY_MISMATCH" and mismatch["measured_rtt_ms"] is None


def test_cli_udp_software_probe_reports_its_scope(tmp_path: Path) -> None:
    inp, out = tmp_path / "input.json", tmp_path / "output.json"
    inp.write_text(json.dumps({"mode": "udp_loopback"}), encoding="utf-8")
    proc = subprocess.run([sys.executable, str(ROOT / "scripts/lab_project.py"), "hil-probe", str(inp), str(out)],
                          capture_output=True, text=True)
    assert proc.returncode == 0, proc.stderr
    report = json.loads(out.read_text(encoding="utf-8"))
    assert report["evidence_classification"] == "software_udp_roundtrip_test"
    assert report["physical_validation_status"] == "UNVALIDATED_HIL_SOFTWARE_PROBE"
    assert not report["physical_board_connected"] and not report["mavlink_heartbeat_verified"]
    assert report["udp_roundtrip"]["request_message_id"] == 107
    assert report["udp_roundtrip"]["reply_message_id"] == 93
    assert report["udp_roundtrip"]["socket_transport_ok"]


def test_cli_hil_probe_and_release_installer(tmp_path: Path) -> None:
    inp = tmp_path / "hil_in.json"
    out = tmp_path / "hil_out.json"
    inp.write_text(json.dumps({"mode": "loopback", "rc_throttle": 0.55}), encoding="utf-8")
    proc = subprocess.run([sys.executable, str(ROOT / "scripts/lab_project.py"), "hil-probe", str(inp), str(out)], capture_output=True, text=True)
    assert proc.returncode == 0, proc.stderr
    res = json.loads(out.read_text(encoding="utf-8"))
    assert res["mavlink_loopback_ok"] is True

    rel_dir = tmp_path / "rel"
    zip_out = tmp_path / "AerodynamicsLab-win64-setup.zip"
    bundle = build_release_bundle(rel_dir, zip_path=zip_out)
    assert (rel_dir / "AerodynamicsLab.iss").is_file()
    assert (rel_dir / "Install-AerodynamicsLab.ps1").is_file()
    assert (rel_dir / "LICENSES_AND_NOTICES.txt").is_file()
    lic_txt = (rel_dir / "LICENSES_AND_NOTICES.txt").read_text(encoding="utf-8")
    assert "Copyright 2026 Teja-ManiKumar" in lic_txt and "Elastic License 2.0" in lic_txt and "Dear ImGui" in lic_txt and "GLFW" in lic_txt
    assert (rel_dir / "SHA256SUMS.txt").is_file()
    assert (rel_dir / "SBOM_CycloneDX.json").is_file()
    sbom_data = json.loads((rel_dir / "SBOM_CycloneDX.json").read_text(encoding="utf-8"))
    assert "NOTICE" in sbom_data["notice_files"] and sbom_data["counts"]["c_cpp_native"] >= 2
    assert zip_out.is_file() and bundle["checksum_files_count"] >= 250
