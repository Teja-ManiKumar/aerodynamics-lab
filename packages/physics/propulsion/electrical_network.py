"""Lumped DC Motor/ESC Electromechanical Model & Steady Kirchhoff Electrical Network Solver.

Equations & Applicability Contracts:
1. Lumped DC equivalent motor circuit (scalar SI convention where Kt == Ke in N*m/A == V/(rad/s)):
       V_eff = duty * V_bus = I * R_winding + L * (dI/dt) + K_e * omega
       tau_em = K_t * I
       J_m * (domega/dt) = tau_em - tau_load - b_visc * omega - tau_coulomb
   Power balance (steady, dI/dt = 0, domega/dt = 0):
       P_elec_in = V_eff * I
       P_mech_out = tau_load * omega
       P_losses = I^2 * R_winding + (b_visc * omega + tau_coulomb) * omega
       P_elec_in == P_mech_out + P_losses   (exact algebraic identity, zero efficiency clamping)
   With ESC switching/conduction R_esc and non-zero (dI/dt, domega/dt):
       P_bus = V_bus * I_bus, I_bus = duty * I / eta_conv (here ideal buck: I_bus = duty * I)
       V_esc_out = duty * (V_bus - I_bus * 0.0) - I * R_esc

   NOTE: Numerical identity Kt == Ke assumes consistent SI equivalent-DC units. Cross-convention
   BLDC parameters (line-to-line vs phase, peak vs RMS back-EMF) must be converted explicitly;
   non-SI/incompatible convention labels are rejected fail-closed.

2. Steady resistive electrical distribution network (KCL / KVL):
       R_seg = rho_e * (L / A) * (1 + alpha_T * (T - T_ref))
       I_seg = (V_u - V_v) / R_seg,   V_drop = I_seg * R_seg,   P_loss = I_seg^2 * R_seg
   Assembles nodal conductance matrix G v = i_inj with grounded reference and source constraints,
   rejecting disconnected sources, open circuits, contradictory parallel ideal sources, and
   battery/ESC voltage incompatibilities.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any

import numpy as np


COPPER_RESISTIVITY_20C_OHM_M = 1.68e-8
COPPER_TEMP_COEFF_PER_K = 0.00393


@dataclass(frozen=True)
class DcMotorParams:
    kv_rpm_per_v: float
    winding_r_ohm: float
    esc_r_ohm: float = 0.0
    no_load_current_a: float = 0.0
    viscous_b_nms_rad: float = 0.0
    inductance_h: float = 0.0
    rotor_inertia_kg_m2: float = 0.0
    max_current_a: float = 80.0
    max_voltage_v: float = 52.0
    min_voltage_v: float = 6.0
    convention: str = "SI_DC_EQUIVALENT_KE_KT"
    provenance_status: str = "UNVERIFIED_ESTIMATE"


def evaluate_motor_esc_operating_point(
    motor: DcMotorParams,
    *,
    v_bus_v: float,
    duty_cycle: float,
    omega_rad_s: float,
    di_dt_a_s: float = 0.0,
    domega_dt_rad_s2: float = 0.0,
    required_shaft_torque_nm: float | None = None,
) -> dict[str, Any]:
    """Evaluate exact motor/ESC electromechanical operating point & power conservation."""
    if motor.convention != "SI_DC_EQUIVALENT_KE_KT":
        raise ValueError(
            f"Unsupported motor electrical convention {motor.convention!r}: "
            "convert BLDC phase/line/RMS constants explicitly to SI_DC_EQUIVALENT_KE_KT first."
        )
    for name, val, pos in (
        ("kv_rpm_per_v", motor.kv_rpm_per_v, True),
        ("winding_r_ohm", motor.winding_r_ohm, True),
        ("esc_r_ohm", motor.esc_r_ohm, False),
        ("no_load_current_a", motor.no_load_current_a, False),
        ("viscous_b_nms_rad", motor.viscous_b_nms_rad, False),
        ("inductance_h", motor.inductance_h, False),
        ("rotor_inertia_kg_m2", motor.rotor_inertia_kg_m2, False),
        ("max_current_a", motor.max_current_a, True),
        ("max_voltage_v", motor.max_voltage_v, True),
        ("min_voltage_v", motor.min_voltage_v, False),
        ("v_bus_v", v_bus_v, True),
        ("omega_rad_s", omega_rad_s, False),
    ):
        if not math.isfinite(val) or (pos and val <= 0.0) or (not pos and val < 0.0):
            raise ValueError(f"Invalid parameter {name}={val}")
    if not math.isfinite(duty_cycle) or not (0.0 <= duty_cycle <= 1.0):
        raise ValueError(f"ESC duty_cycle must be in [0, 1], got {duty_cycle}")
    if not (math.isfinite(di_dt_a_s) and math.isfinite(domega_dt_rad_s2)):
        raise ValueError("di_dt_a_s and domega_dt_rad_s2 must be finite")

    ke_v_s_rad = 60.0 / (2.0 * math.pi * motor.kv_rpm_per_v)
    kt_nm_a = ke_v_s_rad  # Valid only under declared SI_DC_EQUIVALENT_KE_KT convention

    r_total = motor.winding_r_ohm + motor.esc_r_ohm
    v_applied = duty_cycle * v_bus_v
    v_emf = ke_v_s_rad * omega_rad_s
    v_ind = motor.inductance_h * di_dt_a_s
    current_a = (v_applied - v_emf - v_ind) / r_total

    tau_em_nm = kt_nm_a * current_a
    tau_coulomb = kt_nm_a * motor.no_load_current_a if omega_rad_s > 0.0 else 0.0
    tau_visc = motor.viscous_b_nms_rad * omega_rad_s
    tau_inertial = motor.rotor_inertia_kg_m2 * domega_dt_rad_s2
    tau_shaft_nm = tau_em_nm - tau_coulomb - tau_visc - tau_inertial

    p_elec_in_w = v_applied * current_a
    p_copper_w = (current_a * current_a) * motor.winding_r_ohm
    p_esc_w = (current_a * current_a) * motor.esc_r_ohm
    p_mech_loss_w = (tau_coulomb + tau_visc) * omega_rad_s
    p_mag_storage_w = motor.inductance_h * current_a * di_dt_a_s
    p_rot_storage_w = motor.rotor_inertia_kg_m2 * omega_rad_s * domega_dt_rad_s2
    p_shaft_out_w = tau_shaft_nm * omega_rad_s
    p_loss_total_w = p_copper_w + p_esc_w + p_mech_loss_w

    power_balance_err_w = abs(
        p_elec_in_w - (p_shaft_out_w + p_loss_total_w + p_mag_storage_w + p_rot_storage_w)
    )
    eta = (p_shaft_out_w / p_elec_in_w) if (p_elec_in_w > 1e-12 and p_shaft_out_w >= 0.0) else None

    limit_issues: list[str] = []
    if v_bus_v > motor.max_voltage_v:
        limit_issues.append(f"overvoltage: V_bus={v_bus_v:.2f}V > max {motor.max_voltage_v:.2f}V")
    if v_bus_v < motor.min_voltage_v:
        limit_issues.append(f"undervoltage: V_bus={v_bus_v:.2f}V < min {motor.min_voltage_v:.2f}V")
    if abs(current_a) > motor.max_current_a:
        limit_issues.append(f"overcurrent: |I|={abs(current_a):.2f}A > max {motor.max_current_a:.2f}A")
    if required_shaft_torque_nm is not None and tau_shaft_nm + 1e-12 < required_shaft_torque_nm:
        limit_issues.append(
            f"torque_insufficient: available={tau_shaft_nm:.4f}Nm < required={required_shaft_torque_nm:.4f}Nm"
        )

    return {
        "schema_version": "1.0",
        "convention": motor.convention,
        "provenance_status": motor.provenance_status,
        "ke_v_s_rad": ke_v_s_rad,
        "kt_nm_a": kt_nm_a,
        "v_applied_v": v_applied,
        "v_emf_v": v_emf,
        "motor_current_a": current_a,
        "bus_current_a": duty_cycle * current_a,
        "tau_em_nm": tau_em_nm,
        "tau_shaft_nm": tau_shaft_nm,
        "p_elec_in_w": p_elec_in_w,
        "p_shaft_out_w": p_shaft_out_w,
        "p_copper_loss_w": p_copper_w,
        "p_esc_loss_w": p_esc_w,
        "p_mech_loss_w": p_mech_loss_w,
        "p_stored_rate_w": p_mag_storage_w + p_rot_storage_w,
        "power_balance_err_w": power_balance_err_w,
        "efficiency": eta,
        "within_limits": len(limit_issues) == 0,
        "limit_issues": limit_issues,
        "achieved_feasible": len(limit_issues) == 0,
    }


@dataclass(frozen=True)
class ConductorSpec:
    segment_id: str
    from_node: str
    to_node: str
    length_m: float
    area_m2: float
    resistivity_ohm_m: float = COPPER_RESISTIVITY_20C_OHM_M
    temp_c: float = 20.0
    temp_coeff_per_k: float = COPPER_TEMP_COEFF_PER_K
    ref_temp_c: float = 20.0
    max_current_a: float | None = None

    def resistance_ohm(self) -> float:
        if not (math.isfinite(self.length_m) and math.isfinite(self.area_m2) and math.isfinite(self.resistivity_ohm_m)):
            raise ValueError(f"Conductor {self.segment_id} geometry/resistivity must be finite")
        if self.length_m <= 0.0 or self.area_m2 <= 0.0 or self.resistivity_ohm_m <= 0.0:
            raise ValueError(f"Conductor {self.segment_id} length, area, and resistivity_ohm_m must be > 0")
        if not math.isfinite(self.temp_c) or self.temp_c <= -273.15:
            raise ValueError(f"Conductor {self.segment_id} temperature must be > -273.15 C")
        scale = 1.0 + self.temp_coeff_per_k * (self.temp_c - self.ref_temp_c)
        if scale <= 0.0:
            raise ValueError(f"Conductor {self.segment_id} thermal resistance factor <= 0")
        return self.resistivity_ohm_m * (self.length_m / self.area_m2) * scale


@dataclass(frozen=True)
class DcSourceSpec:
    node: str
    voltage_v: float
    min_compatible_voltage_v: float = 0.0
    max_compatible_voltage_v: float = 1e6


@dataclass(frozen=True)
class DcLoadSpec:
    load_id: str
    node: str
    current_draw_a: float
    min_voltage_v: float = 0.0
    max_voltage_v: float = 1e6


def solve_dc_electrical_network(
    *,
    sources: list[DcSourceSpec],
    conductors: list[ConductorSpec],
    loads: list[DcLoadSpec],
) -> dict[str, Any]:
    """Solve steady resistive DC aircraft power distribution network via nodal KCL/KVL."""
    if not sources:
        return {
            "ok": False,
            "error": "disconnected_power_source: at least one DC power source node is required",
        }
    nodes_set = {s.node for s in sources}
    seen_segments: set[str] = set()
    for c in conductors:
        if not c.segment_id or c.segment_id in seen_segments:
            return {"ok": False, "error": f"duplicate_or_empty_segment_id: {c.segment_id!r}"}
        seen_segments.add(c.segment_id)
        nodes_set.add(c.from_node)
        nodes_set.add(c.to_node)
        if c.from_node == c.to_node:
            return {"ok": False, "error": f"self_loop_conductor: {c.segment_id} connects {c.from_node} to itself"}
    seen_loads: set[str] = set()
    for ld in loads:
        if not ld.load_id or ld.load_id in seen_loads:
            return {"ok": False, "error": f"duplicate_or_empty_load_id: {ld.load_id!r}"}
        seen_loads.add(ld.load_id)
        if not math.isfinite(ld.current_draw_a) or ld.current_draw_a < 0.0:
            return {"ok": False, "error": f"invalid_load_current: {ld.load_id}"}
        nodes_set.add(ld.node)

    # Check contradictory ideal voltage sources on same node (0.0 V allowed as reference ground if >= 1 positive source)
    src_by_node: dict[str, float] = {}
    for s in sources:
        if not math.isfinite(s.voltage_v) or s.voltage_v < 0.0:
            return {"ok": False, "error": f"invalid_source_voltage at node {s.node}"}
        if s.node in src_by_node and abs(src_by_node[s.node] - s.voltage_v) > 1e-12:
            return {
                "ok": False,
                "error": f"contradictory_parallel_sources at {s.node}: {src_by_node[s.node]}V vs {s.voltage_v}V",
            }
        src_by_node[s.node] = float(s.voltage_v)
    if not any(v > 0.0 for v in src_by_node.values()):
        return {"ok": False, "error": "invalid_source_voltage: at least one positive-voltage source required"}

    node_list = sorted(nodes_set)
    node_idx = {n: i for i, n in enumerate(node_list)}
    adj: dict[str, list[str]] = {n: [] for n in node_list}
    seg_res: list[tuple[ConductorSpec, float]] = []
    for c in conductors:
        r_ohm = c.resistance_ohm()
        seg_res.append((c, r_ohm))
        adj[c.from_node].append(c.to_node)
        adj[c.to_node].append(c.from_node)

    # BFS reachability from powered sources -> detect open circuits / disconnected loads
    visited = set(src_by_node.keys())
    queue = list(src_by_node.keys())
    while queue:
        cur = queue.pop(0)
        for nxt in adj[cur]:
            if nxt not in visited:
                visited.add(nxt)
                queue.append(nxt)
    unreached_loads = [ld.load_id for ld in loads if ld.node not in visited]
    if unreached_loads:
        return {
            "ok": False,
            "error": f"open_circuit: load(s) {unreached_loads} unreachable from any power source",
        }
    unreached_nodes = [n for n in node_list if n not in visited]
    if unreached_nodes:
        return {
            "ok": False,
            "error": f"open_circuit: isolated floating node(s) {unreached_nodes}",
        }

    # Build reduced nodal KCL linear system for non-source nodes: G_ff * V_f = -i_load_f - G_fs * V_s
    free_nodes = [n for n in node_list if n not in src_by_node]
    n_tot = len(node_list)
    g_full = np.zeros((n_tot, n_tot), dtype=float)
    for c, r_ohm in seg_res:
        g = 1.0 / r_ohm
        iu, iv = node_idx[c.from_node], node_idx[c.to_node]
        g_full[iu, iu] += g
        g_full[iv, iv] += g
        g_full[iu, iv] -= g
        g_full[iv, iu] -= g

    load_i = np.zeros(n_tot, dtype=float)
    for ld in loads:
        load_i[node_idx[ld.node]] += ld.current_draw_a

    voltages = np.zeros(n_tot, dtype=float)
    for n, v in src_by_node.items():
        voltages[node_idx[n]] = v

    if free_nodes:
        free_idx = [node_idx[n] for n in free_nodes]
        src_idx = [node_idx[n] for n in sorted(src_by_node)]
        g_ff = g_full[np.ix_(free_idx, free_idx)]
        g_fs = g_full[np.ix_(free_idx, src_idx)]
        v_s = np.array([voltages[i] for i in src_idx], dtype=float)
        rhs = -np.array([load_i[i] for i in free_idx], dtype=float) - g_fs @ v_s
        try:
            v_f = np.linalg.solve(g_ff, rhs)
        except np.linalg.LinAlgError as exc:
            return {"ok": False, "error": f"singular_network: {exc}"}
        if not np.all(np.isfinite(v_f)):
            return {"ok": False, "error": "nonfinite_nodal_voltages"}
        for idx_local, i_global in enumerate(free_idx):
            voltages[i_global] = float(v_f[idx_local])

    node_voltages = {n: float(voltages[node_idx[n]]) for n in node_list}

    # Branch currents, voltage drops, and Joule heating
    branch_results: list[dict[str, Any]] = []
    total_wire_loss_w = 0.0
    max_kcl_residual_a = 0.0
    compat_issues: list[str] = []
    for c, r_ohm in seg_res:
        vu = node_voltages[c.from_node]
        vv = node_voltages[c.to_node]
        dv = vu - vv
        i_branch = dv / r_ohm
        p_loss = i_branch * i_branch * r_ohm
        total_wire_loss_w += p_loss
        if c.max_current_a is not None and abs(i_branch) > c.max_current_a:
            compat_issues.append(f"conductor {c.segment_id} overcurrent {abs(i_branch):.2f}A > {c.max_current_a:.2f}A")
        branch_results.append(
            {
                "segment_id": c.segment_id,
                "resistance_ohm": r_ohm,
                "current_a": i_branch,
                "voltage_drop_v": dv,
                "power_loss_w": p_loss,
            }
        )

    # Verify KCL residual at every free node and total power conservation
    kcl_vec = g_full @ voltages + load_i
    for n in free_nodes:
        max_kcl_residual_a = max(max_kcl_residual_a, abs(float(kcl_vec[node_idx[n]])))

    p_sources_w = 0.0
    for s in sources:
        i_src = float(kcl_vec[node_idx[s.node]])
        v_s = node_voltages[s.node]
        p_sources_w += v_s * i_src
        if not (s.min_compatible_voltage_v <= v_s <= s.max_compatible_voltage_v):
            compat_issues.append(f"source {s.node} voltage {v_s:.2f}V outside compatible bounds")

    p_loads_w = 0.0
    for ld in loads:
        v_ld = node_voltages[ld.node]
        p_loads_w += v_ld * ld.current_draw_a
        if v_ld < ld.min_voltage_v:
            compat_issues.append(f"load {ld.load_id} undervoltage {v_ld:.2f}V < {ld.min_voltage_v:.2f}V")
        if v_ld > ld.max_voltage_v:
            compat_issues.append(f"load {ld.load_id} overvoltage {v_ld:.2f}V > {ld.max_voltage_v:.2f}V")

    power_balance_err_w = abs(p_sources_w - (p_loads_w + total_wire_loss_w))
    return {
        "ok": len(compat_issues) == 0,
        "network_solved": True,
        "compatible": len(compat_issues) == 0,
        "compatibility_issues": compat_issues,
        "node_voltages_v": node_voltages,
        "branches": branch_results,
        "p_sources_w": float(p_sources_w),
        "p_loads_w": float(p_loads_w),
        "p_wiring_loss_w": float(total_wire_loss_w),
        "power_balance_err_w": float(power_balance_err_w),
        "max_kcl_residual_a": float(max_kcl_residual_a),
    }


def solve_rc_series_transient(
    *,
    source_voltage_v: float,
    r_ohm: float,
    c_f: float,
    duration_s: float,
    dt_s: float,
    initial_vc_v: float = 0.0,
) -> dict[str, Any]:
    """Exact analytical ZOH step integration of series ideal V_src - R - C charging/discharging."""
    for name, val, pos in (
        ("source_voltage_v", source_voltage_v, False),
        ("r_ohm", r_ohm, True),
        ("c_f", c_f, True),
        ("duration_s", duration_s, True),
        ("dt_s", dt_s, True),
        ("initial_vc_v", initial_vc_v, False),
    ):
        if not math.isfinite(val) or (pos and val <= 0.0):
            raise ValueError(f"RC transient parameter {name} invalid: {val}")
    count = duration_s / dt_s
    if not math.isfinite(count) or count > 200000:
        raise ValueError("RC transient step count exceeds 200000")
    steps = max(1, math.ceil(count))
    tau_s = r_ohm * c_f
    if not math.isfinite(tau_s) or tau_s <= 0:
        raise ValueError("RC time constant is outside the representable range")
    vc = float(initial_vc_v)
    e_c0 = 0.5 * c_f * vc * vc
    e_src = 0.0
    e_loss = 0.0
    t = 0.0
    times_s = [0.0]
    vc_v = [vc]
    currents_a = [(source_voltage_v - vc) / r_ohm]
    for i in range(1, steps + 1):
        end = duration_s if i == steps else min(duration_s, i * dt_s)
        if end <= t:
            break
        h = end - t
        u = h / tau_s
        dv = source_voltage_v - vc
        e_src += source_voltage_v * c_f * dv * (-math.expm1(-u))
        e_loss += 0.5 * c_f * dv * dv * (-math.expm1(-2.0 * u))
        vc = vc - dv * math.expm1(-u) if u < 0.5 else source_voltage_v - dv * math.exp(-u)
        t = end
        times_s.append(t)
        vc_v.append(vc)
        currents_a.append((source_voltage_v - vc) / r_ohm)
    e_c1 = 0.5 * c_f * vc * vc
    balance = abs(e_src - ((e_c1 - e_c0) + e_loss))
    if t != duration_s or not all(map(math.isfinite, (vc, currents_a[0], currents_a[-1], balance))):
        raise ValueError("RC transient result is outside the representable range")
    return {
        "schema_version": "1.0",
        "tau_s": tau_s,
        "final_time_s": t,
        "final_vc_v": vc,
        "final_current_a": (source_voltage_v - vc) / r_ohm,
        "capacitor_energy_j": e_c1,
        "cumulative_source_energy_j": e_src,
        "cumulative_resistor_loss_j": e_loss,
        "energy_balance_err_j": balance,
        "times_s": times_s,
        "vc_v": vc_v,
        "currents_a": currents_a,
    }
