"""2-RC Thevenin electro-thermal battery model (transient polarization + thermal sag/cutoff).

Exact continuous/ZOH equivalent circuit over each constant-current step dt:
    OCV(SOC) - V_terminal = I * R0 + v1 + v2
    dv_j/dt = I / C_j - v_j / (R_j * C_j),    j in {1, 2}

For positive constant R_j and C_j, the exact irreversible resistor power at time t is:
    P_loss(t) = I^2 * R0 + v1(t)^2 / R1 + v2(t)^2 / R2
satisfying the exact circuit power identity:
    OCV * I - V_terminal * I = P_loss + d/dt (0.5 * C1 * v1^2 + 0.5 * C2 * v2^2).

To preserve discrete energy conservation at arbitrary timestep dt without endpoint
quadrature bias, each constant-current interval integrates v_j(s)^2 / R_j analytically
over s in [0, dt] and advances pack temperature with the exact ZOH affine thermal solution.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any


@dataclass(frozen=True)
class Thevenin2RcParams:
    ocv_full_v: float = 25.2
    ocv_empty_v: float = 19.2
    capacity_ah: float = 16.0
    r0_ohm: float = 0.018
    r1_ohm: float = 0.008
    c1_f: float = 2500.0
    r2_ohm: float = 0.012
    c2_f: float = 12000.0
    thermal_cap_j_k: float = 650.0
    thermal_cond_w_k: float = 3.2
    max_temp_c: float = 65.0
    cutoff_voltage_v: float = 19.2
    provenance_status: str = "UNVERIFIED_ESTIMATE"


def _validate_battery_params(params: Thevenin2RcParams, ambient_temp_c: float) -> None:
    scalars = (
        ("ocv_full_v", params.ocv_full_v, True),
        ("ocv_empty_v", params.ocv_empty_v, True),
        ("capacity_ah", params.capacity_ah, True),
        ("r0_ohm", params.r0_ohm, False),
        ("r1_ohm", params.r1_ohm, True),
        ("c1_f", params.c1_f, True),
        ("r2_ohm", params.r2_ohm, True),
        ("c2_f", params.c2_f, True),
        ("thermal_cap_j_k", params.thermal_cap_j_k, True),
        ("thermal_cond_w_k", params.thermal_cond_w_k, False),
        ("max_temp_c", params.max_temp_c, False),
        ("cutoff_voltage_v", params.cutoff_voltage_v, True),
    )
    for name, val, strict_pos in scalars:
        if not math.isfinite(val):
            raise ValueError(f"Battery parameter {name} must be finite")
        if strict_pos and val <= 0.0:
            raise ValueError(f"Battery parameter {name} must be > 0, got {val}")
        if not strict_pos and val < 0.0:
            raise ValueError(f"Battery parameter {name} must be >= 0, got {val}")
    if params.ocv_empty_v > params.ocv_full_v:
        raise ValueError("ocv_empty_v cannot exceed ocv_full_v")
    if not math.isfinite(ambient_temp_c) or ambient_temp_c <= -273.15:
        raise ValueError("ambient_temp_c must be finite and above absolute zero (-273.15 C)")
    if params.max_temp_c <= -273.15:
        raise ValueError("max_temp_c must be above absolute zero (-273.15 C)")


def _exact_rc_step(v_old: float, current_a: float, r_ohm: float, c_f: float, dt_s: float) -> tuple[float, float, float]:
    """Advance one RC branch over constant-current interval [0, dt_s].

    Returns (v_new, exact_int_v_dt, exact_resistor_energy_j).
    For v(s) = A + B * exp(-s/tau) with A = I*R, B = v_old - I*R, tau = R*C:
      int_0^dt (I * v(s)) ds = int_0^dt (v(s)^2 / R) ds + 0.5 * C * (v_new^2 - v_old^2).
    """
    tau = r_ohm * c_f
    if not math.isfinite(tau) or tau <= 0:
        raise ValueError("RC branch time constant is outside the representable range")
    a_val = current_a * r_ohm
    b_val = v_old - a_val
    u = dt_s / tau
    e1 = math.exp(-u)
    one_minus_e1 = -math.expm1(-u)
    one_minus_e2 = -math.expm1(-2.0 * u)
    v_new = v_old - b_val * one_minus_e1 if u < 0.5 else a_val + b_val * e1
    int_v_ds = a_val * dt_s + b_val * tau * one_minus_e1
    int_v2_ds = (
        a_val * a_val * dt_s
        + 2.0 * a_val * b_val * tau * one_minus_e1
        + 0.5 * b_val * b_val * tau * one_minus_e2
    )
    e_loss_j = int_v2_ds / r_ohm
    return v_new, int_v_ds, e_loss_j


def simulate_thevenin_2rc_discharge(
    params: Thevenin2RcParams,
    *,
    current_profile_a: list[float],
    dt_s: float = 0.1,
    ambient_temp_c: float = 25.0,
    initial_soc: float = 1.0,
    initial_v1_v: float = 0.0,
    initial_v2_v: float = 0.0,
    initial_temp_c: float | None = None,
) -> dict[str, Any]:
    """Simulate causal 2-RC polarization dynamics and cell-pack temperature evolution."""
    if not math.isfinite(dt_s) or dt_s <= 0.0 or not current_profile_a:
        raise ValueError("dt_s > 0 (finite) and non-empty current_profile_a required")
    _validate_battery_params(params, ambient_temp_c)
    if not math.isfinite(initial_soc) or not (0.0 <= initial_soc <= 1.0):
        raise ValueError("initial_soc must be finite and in [0, 1]")
    if not (math.isfinite(initial_v1_v) and math.isfinite(initial_v2_v)):
        raise ValueError("initial RC polarization voltages must be finite")
    temp_c = float(ambient_temp_c if initial_temp_c is None else initial_temp_c)
    if not math.isfinite(temp_c) or temp_c <= -273.15:
        raise ValueError("initial_temp_c must be finite and above absolute zero")

    soc = float(initial_soc)
    v1 = float(initial_v1_v)
    v2 = float(initial_v2_v)
    temp0_c = temp_c

    voltages: list[float] = []
    temps: list[float] = []
    socs: list[float] = []
    p_loss_series: list[float] = []
    times_s: list[float] = []
    verdict = "NO_MODELED_LIMIT_BREACHED"
    abort_reason: str | None = None
    event_crossing_mode = "NONE"

    elapsed_s = 0.0
    cum_ocv_minus_v_i_j = 0.0
    cum_resistor_loss_j = 0.0
    cum_heat_rejected_j = 0.0
    capacity_c = params.capacity_ah * 3600.0
    available_c = initial_soc * capacity_c
    if not math.isfinite(capacity_c) or (initial_soc > 0.0 and available_c == 0.0):
        raise ValueError("Battery charge is outside the representable range")
    removed_c = correction_c = 0.0
    e_rc_init = 0.5 * params.c1_f * v1 * v1 + 0.5 * params.c2_f * v2 * v2

    for index, current_a in enumerate(current_profile_a):
        if not math.isfinite(current_a) or current_a < 0.0:
            raise ValueError("Discharge current must be finite and >= 0")

        if soc <= 0.0 and current_a > 0.0:
            verdict = "FAIL"
            abort_reason = "Usable battery charge exhausted (SOC = 0%)"
            event_crossing_mode = "EXACT_ANALYTICAL_DEPLETION_SUBSTEP"
            break

        # Compensate the coulomb sum across the profile. Repeatedly subtracting
        # fractional SOC can move a depletion event across a sample boundary.
        increment_c = current_a * dt_s - correction_c
        proposed_c = removed_c + increment_c
        exhausted_in_step = current_a > 0.0 and proposed_c >= available_c
        end_s = (index + 1) * dt_s
        h_step = dt_s
        if exhausted_in_step:
            if proposed_c > available_c:
                remaining_c = (available_c - removed_c) + correction_c
                h_step = min(dt_s, remaining_c / current_a)
                end_s = elapsed_s + h_step
            removed_c = available_c
            soc = 0.0
        elif current_a > 0.0:
            correction_c = (proposed_c - removed_c) - increment_c
            removed_c = proposed_c
            soc = (available_c - removed_c) / capacity_c

        if h_step <= 0.0 or not math.isfinite(end_s) or end_s <= elapsed_s:
            raise ValueError("Battery interval cannot advance the simulation clock")
        v1_new, int_v1_ds, e_r1_j = _exact_rc_step(v1, current_a, params.r1_ohm, params.c1_f, h_step)
        v2_new, int_v2_ds, e_r2_j = _exact_rc_step(v2, current_a, params.r2_ohm, params.c2_f, h_step)
        e_r0_j = (current_a * current_a * params.r0_ohm) * h_step
        step_loss_j = e_r0_j + e_r1_j + e_r2_j

        # Exact circuit interval work difference over actual h_step: int_0^h_step (OCV - V_term) * I ds
        cum_ocv_minus_v_i_j += e_r0_j + current_a * (int_v1_ds + int_v2_ds)
        cum_resistor_loss_j += step_loss_j

        v1, v2 = v1_new, v2_new
        ocv = params.ocv_empty_v + (params.ocv_full_v - params.ocv_empty_v) * soc
        v_term = ocv - current_a * params.r0_ohm - v1 - v2

        # Instantaneous endpoint resistor Joule heating (0 in unpolarized R1/R2 at t=0+)
        p_loss_end_w = (
            current_a * current_a * params.r0_ohm
            + (v1 * v1) / params.r1_ohm
            + (v2 * v2) / params.r2_ohm
        )

        # Integrate the average heat input without subtracting two large P/G terms.
        u_th = (params.thermal_cond_w_k / params.thermal_cap_j_k) * h_step
        loss = -math.expm1(-u_th)
        phi = loss / u_th if u_th > 0 else 1.0
        cooling = (temp_c - ambient_temp_c) * loss
        cum_heat_rejected_j += params.thermal_cap_j_k * cooling + step_loss_j * (1.0 - phi)
        temp_c += step_loss_j / params.thermal_cap_j_k * phi - cooling
        if not all(map(math.isfinite, (u_th, temp_c, v_term, p_loss_end_w, cum_heat_rejected_j,
                                       cum_ocv_minus_v_i_j, cum_resistor_loss_j))):
            raise ValueError("Battery interval result is outside the representable range")

        elapsed_s = end_s
        voltages.append(float(v_term))
        temps.append(float(temp_c))
        socs.append(float(soc * 100.0))
        p_loss_series.append(float(p_loss_end_w))
        times_s.append(float(elapsed_s))

        if v_term < params.cutoff_voltage_v:
            verdict = "FAIL"
            abort_reason = f"Loaded voltage {v_term:.2f} V dropped below cutoff {params.cutoff_voltage_v:.2f} V"
            event_crossing_mode = "END_OF_STEP_SAMPLED"
            break
        if temp_c > params.max_temp_c:
            verdict = "FAIL"
            abort_reason = f"Pack core temperature {temp_c:.1f} C exceeded limit {params.max_temp_c:.1f} C"
            event_crossing_mode = "END_OF_STEP_SAMPLED"
            break
        if exhausted_in_step or (soc <= 0.0 and current_a > 0.0):
            verdict = "FAIL"
            abort_reason = "Usable battery charge exhausted (SOC = 0%)"
            event_crossing_mode = "EXACT_ANALYTICAL_DEPLETION_SUBSTEP"
            break

    e_rc_final = 0.5 * params.c1_f * v1 * v1 + 0.5 * params.c2_f * v2 * v2
    delta_e_rc_j = e_rc_final - e_rc_init
    elec_balance_err_j = abs(cum_ocv_minus_v_i_j - (cum_resistor_loss_j + delta_e_rc_j))

    thermal_stored_j = params.thermal_cap_j_k * (temp_c - temp0_c)
    thermal_balance_err_j = abs(cum_resistor_loss_j - (thermal_stored_j + cum_heat_rejected_j))

    if not all(map(math.isfinite, (elec_balance_err_j, thermal_balance_err_j, params.ocv_empty_v - v1 - v2))):
        raise ValueError("Battery energy or voltage is outside the representable range")
    return {
        "schema_version": "1.0",
        "model": "thevenin_2rc_electrothermal",
        "provenance_status": params.provenance_status,
        "status": "failed" if abort_reason else "completed",
        "verdict": verdict,
        "abort_reason": abort_reason,
        "event_crossing_mode": event_crossing_mode,
        "duration_s": float(elapsed_s),
        "times_s": times_s,
        "final_voltage_v": voltages[-1] if voltages else params.ocv_empty_v - v1 - v2,
        "final_temp_c": temps[-1] if temps else float(temp0_c),
        "final_soc_pct": socs[-1] if socs else float(initial_soc * 100.0),
        "final_p_loss_w": p_loss_series[-1] if p_loss_series else 0.0,
        "voltages_v": voltages,
        "temps_c": temps,
        "p_loss_w": p_loss_series,
        "rc_stored_energy_j": float(e_rc_final),
        "cumulative_ocv_minus_terminal_energy_j": float(cum_ocv_minus_v_i_j),
        "cumulative_resistor_loss_j": float(cum_resistor_loss_j),
        "electrical_energy_balance_err_j": float(elec_balance_err_j),
        "thermal_energy_generated_j": float(cum_resistor_loss_j),
        "thermal_energy_stored_j": float(thermal_stored_j),
        "thermal_heat_rejected_j": float(cum_heat_rejected_j),
        "thermal_energy_balance_err_j": float(thermal_balance_err_j),
        "charge_removed_ah": removed_c / 3600.0,
        "physical_validation_status": "UNVALIDATED",
    }
