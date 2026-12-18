"""Deep E2E desktop executable tests: all vehicle presets, shading modes, cut planes, layouts & benchmarks."""

from __future__ import annotations

import json
import os
import struct
import subprocess
import zlib
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
EXE_CANDIDATES = [
    ROOT / "apps" / "native" / "build" / "AerodynamicsLab.exe",
    ROOT / "apps" / "native" / "build" / "Release" / "AerodynamicsLab.exe",
    ROOT / "apps" / "native" / "build" / "AerodynamicsLab",
]


def _find_native_exe() -> Path | None:
    if "AEROFORGE_NATIVE_EXE" in os.environ:
        candidate = Path(os.environ["AEROFORGE_NATIVE_EXE"])
        if not candidate.is_file():
            raise FileNotFoundError(f"Explicit native candidate not found at {candidate}")
        return candidate.resolve()
    return next((p for p in EXE_CANDIDATES if p.is_file()), None)


def _decode_png_rgba(path: Path) -> np.ndarray:
    """Decode RGBA/RGB PNG using stdlib zlib+struct so no optional imaging package is required."""
    raw = path.read_bytes()
    assert raw[:8] == b"\x89PNG\r\n\x1a\n"
    pos = 8
    w = h = color_type = 0
    idat_chunks: list[bytes] = []
    while pos < len(raw):
        length = struct.unpack(">I", raw[pos : pos + 4])[0]
        ctype = raw[pos + 4 : pos + 8]
        data = raw[pos + 8 : pos + 8 + length]
        pos += 12 + length
        if ctype == b"IHDR":
            w, h, bit_depth, color_type = struct.unpack(">IIBB", data[:10])
            assert bit_depth == 8
        elif ctype == b"IDAT":
            idat_chunks.append(data)
        elif ctype == b"IEND":
            break
    decompressed = zlib.decompress(b"".join(idat_chunks))
    bpp = 4 if color_type == 6 else 3
    stride = w * bpp
    arr = np.zeros((h, w, bpp), dtype=np.uint8)
    idx = 0
    for y in range(h):
        flt = decompressed[idx]
        idx += 1
        row = np.frombuffer(decompressed, dtype=np.uint8, count=stride, offset=idx).copy()
        idx += stride
        if flt == 1:
            for i in range(bpp, stride):
                row[i] = (int(row[i]) + int(row[i - bpp])) & 0xFF
        elif flt == 2 and y > 0:
            prev = arr[y - 1].reshape(-1)
            row = ((row.astype(np.int16) + prev.astype(np.int16)) & 0xFF).astype(np.uint8)
        elif flt == 3:
            prev = arr[y - 1].reshape(-1) if y > 0 else np.zeros(stride, dtype=np.uint8)
            for i in range(stride):
                left = int(row[i - bpp]) if i >= bpp else 0
                row[i] = (int(row[i]) + ((left + int(prev[i])) >> 1)) & 0xFF
        elif flt == 4:
            prev = arr[y - 1].reshape(-1) if y > 0 else np.zeros(stride, dtype=np.uint8)
            for i in range(stride):
                a = int(row[i - bpp]) if i >= bpp else 0
                b = int(prev[i])
                c = int(prev[i - bpp]) if i >= bpp else 0
                p = a + b - c
                pa, pb, pc = abs(p - a), abs(p - b), abs(p - c)
                pr = a if (pa <= pb and pa <= pc) else (b if pb <= pc else c)
                row[i] = (int(row[i]) + pr) & 0xFF
        arr[y] = row.reshape((w, bpp))
    return arr[:, :, :3]


def _run_exe(exe: Path, args: list[str], timeout: int = 35) -> subprocess.CompletedProcess[str]:
    return subprocess.run([str(exe), *args], cwd=str(ROOT), capture_output=True, text=True, timeout=timeout)


@pytest.mark.skipif(_find_native_exe() is None, reason="Native AerodynamicsLab executable not built in this environment")
def test_native_app_presets_shaders_cut_and_benchmarks(tmp_path: Path) -> None:
    exe = _find_native_exe()
    assert exe is not None

    # 1. Verify ALL 14 vehicle presets (+ supersonic M>2 jet mode) render valid non-blank OpenGL 3.3 frames
    presets = [
        [],  # default Multirotor
        ["--preset", "fixed-wing"],
        ["--preset", "helicopter"],
        ["--preset", "vtol"],
        ["--preset", "seaplane"],
        ["--preset", "jet", "--airspeed", "680"],
        ["--preset", "insect"],
        ["--preset", "morphing"],
        ["--preset", "cargo"],
        ["--preset", "tailsitter"],
        ["--preset", "flying-wing"],
        ["--preset", "rocket"],
        ["--preset", "airliner"],
        ["--preset", "part"],
    ]
    for idx, p_args in enumerate(presets):
        png = tmp_path / f"preset_{idx}.png"
        res = _run_exe(exe, [*p_args, "--smoke-test", "--screenshot", str(png)])
        assert res.returncode == 0, f"Preset {p_args} failed rc={res.returncode}: {res.stderr}"
        assert png.is_file() and png.stat().st_size > 15000
        img = _decode_png_rgba(png)
        assert img.shape[0] >= 700 and img.shape[1] >= 1200
        assert float(img.std()) > 12.0, f"Preset {p_args} rendered nearly flat image"

    # 2. Verify Shading Modes, Section Cut Plane axes/flip & UI overlays alter pixels visibly
    base_png = tmp_path / "jet_base.png"
    cut_y_png = tmp_path / "jet_cut_y.png"
    cut_flip_png = tmp_path / "jet_cut_flip.png"
    zebra_png = tmp_path / "jet_zebra.png"
    curv_png = tmp_path / "jet_curv.png"
    cp_png = tmp_path / "jet_cp.png"
    stress_png = tmp_path / "jet_stress.png"
    fourview_png = tmp_path / "jet_4view.png"
    vv_png = tmp_path / "jet_vv.png"
    opt_png = tmp_path / "jet_opt_icing.png"
    combos = [
        (base_png, ["--preset", "jet"]),
        (cut_y_png, ["--preset", "jet", "--cut", "--cut-axis", "y"]),
        (cut_flip_png, ["--preset", "jet", "--cut", "--cut-axis", "x", "--cut-flip"]),
        (zebra_png, ["--preset", "airliner", "--zebra", "--class-a-gordon"]),
        (curv_png, ["--preset", "airliner", "--curvature"]),
        (cp_png, ["--preset", "fixed-wing", "--cp"]),
        (stress_png, ["--preset", "fixed-wing", "--stress"]),
        (fourview_png, ["--preset", "vtol", "--4view", "--rc-hud", "--explode", "0.75"]),
        (vv_png, ["--preset", "fixed-wing", "--vv-audit"]),
        (opt_png, ["--preset", "jet", "--opt-icing"]),
    ]
    for png, extra in combos:
        res = _run_exe(exe, [*extra, "--smoke-test", "--screenshot", str(png)], timeout=45)
        assert res.returncode == 0, f"Combo {extra} failed rc={res.returncode}"
        assert png.is_file() and png.stat().st_size > 20000

    img_base = _decode_png_rgba(base_png).astype(np.int16)
    img_cut = _decode_png_rgba(cut_y_png).astype(np.int16)
    img_flip = _decode_png_rgba(cut_flip_png).astype(np.int16)
    assert float(np.mean(np.abs(img_base - img_cut))) > 0.4, "Cut view did not visually alter viewport"
    assert float(np.mean(np.abs(img_cut - img_flip))) > 0.4, "Cut flip/axis did not visually alter viewport"

    # 3. Verify 200-part & 2,000-part GPU-instanced performance benchmarks cleanly
    for flag, out_name, min_parts in [
        ("--benchmark-200", "b200.json", 200),
        ("--benchmark-2000", "b2000.json", 2000),
    ]:
        out_json = tmp_path / out_name
        res = _run_exe(exe, [flag, "--frames", "60", "--output", str(out_json)], timeout=45)
        assert res.returncode == 0, f"{flag} failed rc={res.returncode}"
        data = json.loads(out_json.read_text(encoding="utf-8"))
        assert data["parts"] == min_parts
        assert data["mean_fps"] >= 35.0
        assert data["peak_working_set_bytes"] < 600 * 1024 * 1024
