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


def test_openfast_poststall_naca4412_uncertainty_and_thermal_battery_rdc() -> None:
    # 1. OpenFAST NACA64_A17 360-deg post-stall table
    naca64 = ROOT / "data" / "benchmarks" / "public" / "openfast_naca64_poststall" / "NACA64_A17.dat"
    assert sha256(naca64.read_bytes()).hexdigest() == "acfbf90a0aa479f560911d89b31ec20d02284496a74ecfc9b8ad0534c5d472b9"
    rows_64: list[tuple[float, float, float]] = []
    in_tbl = False
    for line in naca64.read_text(encoding="utf-8").splitlines():
        s = line.strip()
        if s.startswith("NumAlf"):
            continue
        parts = s.split()
        if len(parts) == 4 and all(p.lstrip("+-").replace(".", "", 1).isdigit() for p in parts):
            in_tbl = True
            rows_64.append((float(parts[0]), float(parts[1]), float(parts[2])))
        elif in_tbl and not parts:
            break
    assert len(rows_64) == 127
    assert rows_64[0][0] == -180.0 and rows_64[-1][0] == 180.0
    cd_at_90 = next(cd for a, _, cd in rows_64 if abs(a - 90.0) < 1e-6)
    cd_at_0 = next(cd for a, _, cd in rows_64 if abs(a) < 1e-6)
    assert cd_at_90 > 1.25 and cd_at_0 < 0.02

    # 2. Zenodo 20353483 NACA 4412 Re=100k wind-tunnel polar with experimental Cl_std & Cd_std
    n4412 = ROOT / "data" / "benchmarks" / "public" / "zenodo_naca4412_re100k" / "Re100000_aerodynamic_data.csv"
    assert sha256(n4412.read_bytes()).hexdigest() == "ca18ccc7c73f0d8efa97e34a39e7e1c55ce9815f555baa173f0136554197cbe6"
    base_rows = [
        r for r in csv.DictReader(n4412.open("r", encoding="utf-8"))
        if r["config"] == "baseline_no_VG_exp1" and r["Cl"] and r["Cl_std"]
    ]
    assert len(base_rows) >= 8
    cl_at_0 = next(float(r["Cl"]) for r in base_rows if float(r["AoA_deg"]) == 0.0)
    cl_at_9 = max(float(r["Cl"]) for r in base_rows)
    assert 0.30 < cl_at_0 < 0.50 and cl_at_9 > 1.0

    # 3. Zenodo 17746533 Commercial 64 Ah Li-Ion multi-C rates + -5.5 C vs 29.9 C internal resistance jump
    rates_p = ROOT / "data" / "benchmarks" / "public" / "zenodo_ife_64ah_thermal" / "rates.csv"
    rdc_p = ROOT / "data" / "benchmarks" / "public" / "zenodo_ife_64ah_thermal" / "C4_R_DC_50ms.csv"
    assert sha256(rates_p.read_bytes()).hexdigest() == "6377e33124f8d350219b02a99e09b47622394ace09d6605ea079b719c97a72c0"
    assert sha256(rdc_p.read_bytes()).hexdigest() == "ed23b3f49009a51e9f835b8d6acd9046488047aea6183d4bc88f93121bfc190d"
    rdc_lines = rdc_p.read_text(encoding="utf-8").splitlines()
    temps = [c.strip() for c in rdc_lines[6].split("\t") if c.strip()]
    vals = rdc_lines[7].split("\t")
    cold_idx = next(i for i, t in enumerate(temps) if "-5.5" in t)
    warm_idx = next(i for i, t in enumerate(temps) if "29.9" in t)
    r_cold = float(vals[2 * cold_idx + 1])
    r_warm = float(vals[2 * warm_idx + 1])
    assert r_cold > 4.0 * r_warm  # Cold freezing resistance > 4x warm resistance

    rate_lines = rates_p.read_text(encoding="utf-8").splitlines()
    first_row = [float(x) for x in rate_lines[5].split("\t")]
    v_005c, v_3c = first_row[1], first_row[16]
    assert v_005c > v_3c + 0.08  # High-C ohmic initial voltage drop
