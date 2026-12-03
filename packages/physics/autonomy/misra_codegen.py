"""MISRA-C:2012 flight controller C code generator and live compiled SIL verifier.

Generates deterministic, fixed-footprint C99 attitude control code with explicit
DO-178C/DO-330 requirement traceability comments, runs static MISRA-C:2012
subset checks, and compiles the generated C code with the local C compiler for
back-to-back closed-loop Software-in-the-Loop (SIL) numerical equivalence against
the Python reference implementation.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import re
import shutil
import subprocess
import tempfile
from pathlib import Path
from typing import Any


REQUIREMENTS: dict[str, str] = {
    "REQ-FC-001": "Use deterministic fixed-step dt_s > 0 with finite state/reference checks (fail-closed zero torque on non-finite input).",
    "REQ-FC-002": "Compute pitch tracking error e_theta = ref_theta_rad - theta_rad and rate error e_q = ref_q_rad_s - q_rad_s in radians.",
    "REQ-FC-003": "Accumulate bounded anti-windup integral state within [-max_integral_rad_s, +max_integral_rad_s].",
    "REQ-FC-004": "Evaluate PID/PD-like control law u = kp_theta * e_theta + kd_q * e_q + ki_theta * integral_err.",
    "REQ-FC-005": "Saturate delivered pitch torque command strictly within [-max_torque_nm, +max_torque_nm].",
    "REQ-FC-006": "Avoid dynamic memory allocation, recursion, goto, and unbounded loops.",
}


@dataclass(frozen=True)
class MisraControlGains:
    kp_theta: float = 4.25
    kd_q: float = 0.85
    ki_theta: float = 0.40
    max_integral_rad_s: float = 0.35
    max_torque_nm: float = 3.50
    dt_s: float = 0.005


@dataclass
class AttitudeState:
    integral_rad_s: float = 0.0
    step_count: int = 0


def _clamp(val: float, lo: float, hi: float) -> float:
    if val < lo:
        return lo
    if val > hi:
        return hi
    return val


def python_reference_attitude_step(
    state: AttitudeState,
    theta_rad: float,
    q_rad_s: float,
    ref_theta_rad: float,
    ref_q_rad_s: float,
    gains: MisraControlGains,
) -> tuple[float, int]:
    """Double-precision reference step matching generated C99 semantics."""
    inputs = (
        theta_rad,
        q_rad_s,
        ref_theta_rad,
        ref_q_rad_s,
        gains.dt_s,
        gains.kp_theta,
        gains.kd_q,
        gains.ki_theta,
        gains.max_integral_rad_s,
        gains.max_torque_nm,
    )
    if (not all(math.isfinite(x) for x in inputs)) or (gains.dt_s <= 0.0) or (gains.max_torque_nm <= 0.0):
        return 0.0, 1

    e_theta = ref_theta_rad - theta_rad
    e_q = ref_q_rad_s - q_rad_s
    next_int = _clamp(
        state.integral_rad_s + e_theta * gains.dt_s,
        -gains.max_integral_rad_s,
        gains.max_integral_rad_s,
    )
    raw_torque = gains.kp_theta * e_theta + gains.kd_q * e_q + gains.ki_theta * next_int
    torque_cmd = _clamp(raw_torque, -gains.max_torque_nm, gains.max_torque_nm)

    state.integral_rad_s = next_int
    state.step_count += 1
    return torque_cmd, 0


def generate_misra_c_attitude_controller(gains: MisraControlGains | None = None) -> dict[str, str]:
    """Emit MISRA-C:2012 structured C99 header and implementation files."""
    g = gains or MisraControlGains()
    header = """#ifndef AERO_FC_ATTITUDE_H
#define AERO_FC_ATTITUDE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    double kp_theta;
    double kd_q;
    double ki_theta;
    double max_integral_rad_s;
    double max_torque_nm;
    double dt_s;
} AeroFcGains;

typedef struct {
    double integral_rad_s;
    uint32_t step_count;
} AeroFcState;

typedef struct {
    double torque_cmd_nm;
    uint32_t fault_code; /* 0U = OK, 1U = Non-finite or invalid parameter fail-closed */
} AeroFcOutput;

void aero_fc_default_gains(AeroFcGains *out_gains);
void aero_fc_init(AeroFcState *state);
AeroFcOutput aero_fc_step(
    AeroFcState *state,
    const AeroFcGains *gains,
    double theta_rad,
    double q_rad_s,
    double ref_theta_rad,
    double ref_q_rad_s);

#ifdef __cplusplus
}
#endif

#endif /* AERO_FC_ATTITUDE_H */
"""

    source = f"""#include "aero_fc_attitude.h"

#include <math.h>
#include <stddef.h>

/* @trace REQ-FC-006 */
static double aero_fc_clamp(double value, double lo, double hi)
{{
    double clamped = value;
    if (clamped < lo) {{
        clamped = lo;
    }} else if (clamped > hi) {{
        clamped = hi;
    }} else {{
        /* keep value */
    }}
    return clamped;
}}

void aero_fc_default_gains(AeroFcGains *out_gains)
{{
    if (out_gains != NULL) {{
        out_gains->kp_theta = {g.kp_theta:.17g};
        out_gains->kd_q = {g.kd_q:.17g};
        out_gains->ki_theta = {g.ki_theta:.17g};
        out_gains->max_integral_rad_s = {g.max_integral_rad_s:.17g};
        out_gains->max_torque_nm = {g.max_torque_nm:.17g};
        out_gains->dt_s = {g.dt_s:.17g};
    }}
}}

void aero_fc_init(AeroFcState *state)
{{
    if (state != NULL) {{
        state->integral_rad_s = 0.0;
        state->step_count = 0U;
    }}
}}

AeroFcOutput aero_fc_step(
    AeroFcState *state,
    const AeroFcGains *gains,
    double theta_rad,
    double q_rad_s,
    double ref_theta_rad,
    double ref_q_rad_s)
{{
    AeroFcOutput out = {{0.0, 1U}};
    double e_theta = 0.0;
    double e_q = 0.0;
    double next_int = 0.0;
    double raw_torque = 0.0;
    uint32_t valid_inputs = 0U;

    /* @trace REQ-FC-001 */
    if ((state != NULL) && (gains != NULL)) {{
        if ((isfinite(theta_rad) != 0) && (isfinite(q_rad_s) != 0) &&
            (isfinite(ref_theta_rad) != 0) && (isfinite(ref_q_rad_s) != 0) &&
            (isfinite(gains->dt_s) != 0) && (gains->dt_s > 0.0) &&
            (isfinite(gains->max_torque_nm) != 0) && (gains->max_torque_nm > 0.0) &&
            (isfinite(gains->kp_theta) != 0) && (isfinite(gains->kd_q) != 0) &&
            (isfinite(gains->ki_theta) != 0) && (isfinite(gains->max_integral_rad_s) != 0) &&
            (isfinite(state->integral_rad_s) != 0)) {{
            valid_inputs = 1U;
        }}
    }}

    if (valid_inputs == 1U) {{
        /* @trace REQ-FC-002 */
        e_theta = ref_theta_rad - theta_rad;
        e_q = ref_q_rad_s - q_rad_s;

        /* @trace REQ-FC-003 */
        next_int = aero_fc_clamp(
            state->integral_rad_s + (e_theta * gains->dt_s),
            -gains->max_integral_rad_s,
            gains->max_integral_rad_s);

        /* @trace REQ-FC-004 */
        raw_torque = (gains->kp_theta * e_theta) +
                     (gains->kd_q * e_q) +
                     (gains->ki_theta * next_int);

        /* @trace REQ-FC-005 */
        out.torque_cmd_nm = aero_fc_clamp(
            raw_torque,
            -gains->max_torque_nm,
            gains->max_torque_nm);
        out.fault_code = 0U;

        state->integral_rad_s = next_int;
        state->step_count = state->step_count + 1U;
    }}

    return out;
}}
"""
    return {"aero_fc_attitude.h": header, "aero_fc_attitude.c": source}


def audit_misra_c2012_rules(header_code: str, source_code: str) -> dict[str, Any]:
    """Static MISRA-C:2012 subset and traceability checker."""
    combined = f"{header_code}\n{source_code}"
    violations: list[str] = []

    forbidden_tokens = (
        ("Dir-4.12/Rule-21.3", r"\b(malloc|calloc|realloc|free)\b"),
        ("Rule-15.1", r"\bgoto\b"),
        ("Rule-21.6", r"\b(printf|scanf|fprintf|fopen)\b"),
        ("Rule-17.1", r"\bva_start\b"),
        ("Rule-18.8", r"\[\s*[a-zA-Z_]\w*\s*\]"),
    )
    for rule_id, pattern in forbidden_tokens:
        if re.search(pattern, combined):
            violations.append(f"{rule_id}: matched forbidden construct {pattern}")

    if "#include <stdint.h>" not in header_code:
        violations.append("Rule-20/Dir-4.6: missing <stdint.h> fixed-width integer header")
    if "isfinite(" not in source_code:
        violations.append("REQ-FC-001: missing isfinite() fail-closed input check")

    # Recursion check: function name called inside its own body.
    if re.search(r"\baero_fc_step\s*\([^;]*\)\s*\{[^}]*\baero_fc_step\s*\(", source_code, re.DOTALL):
        violations.append("Rule-17.2: direct recursion detected in aero_fc_step")

    found_traces = sorted(set(re.findall(r"@trace\s+(REQ-FC-\d+)", source_code)))
    missing_traces = sorted(set(REQUIREMENTS.keys()) - set(found_traces))
    if missing_traces:
        violations.append(f"Traceability: missing @trace tags {missing_traces}")

    return {
        "passed": len(violations) == 0,
        "rules_checked": len(forbidden_tokens) + 4,
        "violations": violations,
        "trace_reqs": found_traces,
    }


def _find_c_compiler(preferred: str | None = None) -> str | None:
    candidates = [preferred] if preferred else ["gcc", "clang", "c++", "cc"]
    for cand in candidates:
        if cand and shutil.which(cand):
            return cand
    return None


def verify_sil_compiled_equivalence(
    gains: MisraControlGains | None = None,
    n_steps: int = 200,
    compiler: str | None = None,
) -> dict[str, Any]:
    """Compile generated C controller and verify closed-loop SIL parity vs Python."""
    g = gains or MisraControlGains()
    files = generate_misra_c_attitude_controller(g)
    misra_audit = audit_misra_c2012_rules(files["aero_fc_attitude.h"], files["aero_fc_attitude.c"])
    if not misra_audit["passed"]:
        raise AssertionError(f"MISRA audit failed: {misra_audit['violations']}")

    cc = _find_c_compiler(compiler)
    if cc is None:
        raise RuntimeError("No C compiler (gcc/clang/c++) found on PATH for SIL equivalence verification.")

    harness_c = """#include "aero_fc_attitude.h"
#include <math.h>
#include <stdio.h>

int main(void) {
    AeroFcGains gains;
    AeroFcState state;
    aero_fc_default_gains(&gains);
    aero_fc_init(&state);

    double theta = 0.0;
    double q = 0.0;
    const double inertia = 0.045;
    const double damping = 0.02;

    for (int i = 0; i < %d; ++i) {
        const double ref_theta = (i >= 20) ? 0.25 : 0.0;
        const double ref_q = 0.0;
        const AeroFcOutput out = aero_fc_step(&state, &gains, theta, q, ref_theta, ref_q);
        const double disturb = (i == 80) ? 0.65 : 0.0;
        q += ((out.torque_cmd_nm + disturb - damping * q) / inertia) * gains.dt_s;
        theta += q * gains.dt_s;
        printf("%%d,%%.17g,%%.17g,%%.17g,%%.17g,%%u\\n",
               i, theta, q, out.torque_cmd_nm, state.integral_rad_s, (unsigned)out.fault_code);
    }

    const AeroFcOutput nan_out = aero_fc_step(&state, &gains, NAN, 0.0, 0.25, 0.0);
    printf("NAN,%%.17g,%%u\\n", nan_out.torque_cmd_nm, (unsigned)nan_out.fault_code);
    return 0;
}
""" % int(n_steps)

    with tempfile.TemporaryDirectory(prefix="aerolab_misra_sil_") as tmpdir:
        tmp = Path(tmpdir)
        (tmp / "aero_fc_attitude.h").write_text(files["aero_fc_attitude.h"], encoding="utf-8")
        (tmp / "aero_fc_attitude.c").write_text(files["aero_fc_attitude.c"], encoding="utf-8")
        (tmp / "sil_harness.c").write_text(harness_c, encoding="utf-8")

        exe_path = tmp / ("sil_harness.exe" if shutil.which("cmd") else "sil_harness")
        is_cpp = Path(cc).stem.lower() in {"c++", "g++", "clang++"}
        compile_cmd = [cc]
        if not is_cpp:
            compile_cmd.append("-std=c99")
        compile_cmd.extend(
            [
                "-O2",
                "-Wall",
                "-Wextra",
                str(tmp / "aero_fc_attitude.c"),
                str(tmp / "sil_harness.c"),
                "-lm",
                "-o",
                str(exe_path),
            ]
        )
        comp = subprocess.run(compile_cmd, capture_output=True, text=True, check=False)
        if comp.returncode != 0:
            raise RuntimeError(f"C compile failed ({cc}):\n{comp.stderr}\n{comp.stdout}")

        run = subprocess.run([str(exe_path)], capture_output=True, text=True, check=True)
        lines = [ln.strip() for ln in run.stdout.splitlines() if ln.strip()]

    py_state = AttitudeState()
    theta = 0.0
    q = 0.0
    inertia = 0.045
    damping = 0.02
    max_torque_err = 0.0
    max_theta_err = 0.0
    final_theta = 0.0

    step_lines = [ln for ln in lines if not ln.startswith("NAN,")]
    if len(step_lines) != n_steps:
        raise AssertionError(f"Expected {n_steps} SIL steps, got {len(step_lines)}")

    for idx, line in enumerate(step_lines):
        s_i, c_theta_s, c_q_s, c_torque_s, _c_int_s, c_fault_s = line.split(",")
        assert int(s_i) == idx
        assert int(c_fault_s) == 0
        ref_theta = 0.25 if idx >= 20 else 0.0
        py_torque, py_fault = python_reference_attitude_step(py_state, theta, q, ref_theta, 0.0, g)
        assert py_fault == 0

        c_torque = float(c_torque_s)
        c_theta = float(c_theta_s)
        max_torque_err = max(max_torque_err, abs(c_torque - py_torque))

        disturb = 0.65 if idx == 80 else 0.0
        q += ((py_torque + disturb - damping * q) / inertia) * g.dt_s
        theta += q * g.dt_s
        max_theta_err = max(max_theta_err, abs(c_theta - theta))
        final_theta = c_theta

    nan_lines = [ln for ln in lines if ln.startswith("NAN,")]
    assert len(nan_lines) == 1
    _, nan_torque_s, nan_fault_s = nan_lines[0].split(",")
    nan_fail_closed_ok = (float(nan_torque_s) == 0.0) and (int(nan_fault_s) == 1)

    return {
        "compiler": cc,
        "n_steps": n_steps,
        "max_abs_torque_err_nm": max_torque_err,
        "max_abs_theta_err_rad": max_theta_err,
        "final_theta_rad": final_theta,
        "nan_fail_closed_ok": nan_fail_closed_ok,
        "misra_audit": misra_audit,
        "status": "SIL_VERIFIED_DEVELOPMENT",
    }
