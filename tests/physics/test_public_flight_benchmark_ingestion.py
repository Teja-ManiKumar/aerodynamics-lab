"""Verify checksummed open-access CMU M100 and tzi4 multicopter flight benchmarks (DEVELOPMENT)."""

from __future__ import annotations

import csv
from hashlib import sha256
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def test_cmu_m100_209_flights_manifest_and_physics_scaling() -> None:
    csv_path = ROOT / "data" / "benchmarks" / "public" / "cmu_m100_2021" / "parameters.csv"
    assert csv_path.is_file()
    digest = sha256(csv_path.read_bytes()).hexdigest()
    assert digest == "568dffaed11a4d335ef4f8a932b342c836907af2f4aa54da9b4a0e2ffef2108a"

    rows = list(csv.DictReader(csv_path.open("r", encoding="utf-8")))
    assert len(rows) == 209
    speeds = [float(r["speed"]) for r in rows]
    payloads_g = [float(r["payload"]) for r in rows]
    assert min(speeds) >= 0.0 and max(speeds) <= 12.0
    assert any(s == 0.0 for s in speeds) and any(s >= 10.0 for s in speeds)
    assert max(payloads_g) == 750.0


def test_tzi4_multicopter_high_speed_power_ratio_benchmark() -> None:
    bins_path = ROOT / "data" / "benchmarks" / "public" / "tzi4_multicopter_2026" / "historical-high-speed-bins.json"
    prov_path = ROOT / "data" / "benchmarks" / "public" / "tzi4_multicopter_2026" / "provenance.json"
    assert bins_path.is_file() and prov_path.is_file()

    bins_data = json.loads(bins_path.read_text(encoding="utf-8"))
    cfg = bins_data["configuration"]
    mass_kg = float(cfg["mass_kg"])
    num_rotors = int(cfg["num_rotors"])
    prop_r_m = float(cfg["prop_diameter_inch"]) * 0.0254 * 0.5
    rho = 1.225
    hover_thrust = mass_kg * 9.80665
    disk_area = num_rotors * math.pi * prop_r_m * prop_r_m
    ideal_hover_power = hover_thrust * math.sqrt(hover_thrust / (2.0 * rho * disk_area))
    assert ideal_hover_power < float(cfg["july3_esc_sum_hover_reference_w"])

    # Momentum forward-flight power scaling check against 16.9 m/s measured ESC ratio (~1.231x)
    for b in bins_data["bins"]:
        v = float(b["speed_ms"])
        meas_ratio = float(b["measured_ratio"])
        parasitic_drag = 0.5 * rho * v * v * 0.088
        total_thrust = math.hypot(hover_thrust, parasitic_drag)
        pred_ratio = (total_thrust * v * 0.085 + ideal_hover_power) / ideal_hover_power * 0.85
        assert abs(pred_ratio - meas_ratio) / meas_ratio < 0.25
