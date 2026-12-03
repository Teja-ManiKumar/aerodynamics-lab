"""Stable, documented Python SDK exposing Aerodynamics Lab engineering workers, unit conversions & macro batch studies."""

from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
import sys
from typing import Any

__version__ = "1.0.0"

_REPO_ROOT = Path(__file__).resolve().parents[2]


class UnitConverter:
    """Explicit SI <-> Aviation Imperial unit conversion helpers at API/UI presentation boundaries."""

    @staticmethod
    def meters_to_feet(m: float) -> float:
        return float(m) * 3.280839895013123

    @staticmethod
    def feet_to_meters(ft: float) -> float:
        return float(ft) / 3.280839895013123

    @staticmethod
    def mps_to_knots(mps: float) -> float:
        return float(mps) * 1.9438444924406

    @staticmethod
    def knots_to_mps(kts: float) -> float:
        return float(kts) / 1.9438444924406

    @staticmethod
    def kg_to_lbm(kg: float) -> float:
        return float(kg) * 2.20462262185

    @staticmethod
    def newtons_to_lbf(n: float) -> float:
        return float(n) * 0.22480894387

    @staticmethod
    def mpa_to_ksi(mpa: float) -> float:
        return float(mpa) * 0.1450377377


class AerolabSession:
    """High-level session API driving C++20/Python CAD, CFD, FEA, Flight, Vault & HTML reporting workflows."""

    def __init__(self, repo_root: Path | None = None, *, workspace_dir: Path | None = None) -> None:
        self.repo_root = Path(repo_root) if repo_root else _REPO_ROOT
        self.workspace_dir = Path(workspace_dir) if workspace_dir else (self.repo_root / ".local" / "sdk_runs")
        self.workspace_dir.mkdir(parents=True, exist_ok=True)
        self.history: list[dict[str, Any]] = []

    def _python_exe(self) -> str:
        for cand in (
            self.repo_root / ".local" / "cad-venv" / "Scripts" / "python.exe",
            self.repo_root / ".local" / "cad-venv" / "bin" / "python",
        ):
            if cand.is_file():
                return str(cand)
        return sys.executable

    def run_worker_command(self, command: str, payload: dict[str, Any], *, tag: str | None = None) -> dict[str, Any]:
        """Execute any local Aerodynamics Lab worker command cleanly via JSON IPC."""
        stem = tag or f"{command}_{len(self.history)}"
        in_p = self.workspace_dir / f"{stem}_in.json"
        out_p = self.workspace_dir / f"{stem}_out.json"
        in_p.write_text(json.dumps(payload, indent=2), encoding="utf-8")

        env = dict(os.environ)
        env["PYTHONPATH"] = os.pathsep.join(
            [str(self.repo_root / "packages"), str(self.repo_root / "packages" / "shared-schemas"), str(self.repo_root / "apps" / "api")]
        )
        proc = subprocess.run(
            [self._python_exe(), str(self.repo_root / "scripts" / "lab_project.py"), command, str(in_p), str(out_p)],
            cwd=str(self.repo_root),
            env=env,
            capture_output=True,
            text=True,
            timeout=120,
        )
        if proc.returncode != 0:
            raise RuntimeError(f"Aerolab worker '{command}' failed (rc={proc.returncode}): {proc.stderr or proc.stdout}")
        res = json.loads(out_p.read_text(encoding="utf-8"))
        self.history.append({"command": command, "payload": payload, "result": res})
        return res

    def solve_viscous_cfd(
        self, airspeed_m_s: float = 35.0, alpha_deg: float = 4.0, wingspan_m: float = 1.65, closure: str = "RANS_KW_SST"
    ) -> dict[str, Any]:
        return self.run_worker_command(
            "viscous-3d-cfd",
            {"airspeed_m_s": airspeed_m_s, "alpha_deg": alpha_deg, "wingspan_m": wingspan_m, "closure": closure},
        )

    def solve_nonlinear_fea(
        self, mode: str = "progressive_composite_cdm", aero_lift_n: float = 280.0, load_factor_g: float = 4.5
    ) -> dict[str, Any]:
        return self.run_worker_command(
            "nonlinear-fea",
            {"mode": mode, "aero_lift_n": aero_lift_n, "load_factor_g": load_factor_g},
        )

    def build_class_a_surface(
        self, length_m: float = 1.25, width_m: float = 0.45, crown_height_m: float = 0.14, export_dir: Path | None = None
    ) -> dict[str, Any]:
        spec: dict[str, Any] = {"length_m": length_m, "width_m": width_m, "crown_height_m": crown_height_m}
        if export_dir is not None:
            spec["export_dir"] = str(export_dir)
        return self.run_worker_command("class-a-surface", spec)

    def export_html_report(self, spec: dict[str, Any], output_html: Path | None = None) -> dict[str, Any]:
        out_path = output_html or (self.workspace_dir / "engineering_report.html")
        payload = {**spec, "output_html": str(out_path)}
        return self.run_worker_command("export-html-report", payload)

    def run_parametric_sweep(self, airspeeds_m_s: list[float], alpha_deg: float = 4.0) -> list[dict[str, Any]]:
        return [self.solve_viscous_cfd(airspeed_m_s=float(v), alpha_deg=alpha_deg) for v in airspeeds_m_s]
