#include "lab/electrical_systems.hpp"

#include "lab/units_and_sparse.hpp"

#include <algorithm>
#include <cmath>
#include <queue>
#include <set>
#include <stdexcept>

namespace lab {

namespace {

bool eval_conductor_resistance(const DcConductorSpec &c, double &out_r, std::string &out_err) {
    if (c.segment_id.empty() || c.from_node.empty() || c.to_node.empty()) {
        out_err = "Conductor segment_id and terminal node identifiers must be non-empty";
        return false;
    }
    if (c.from_node == c.to_node) {
        out_err = "self_loop_conductor: " + c.segment_id + " connects " + c.from_node + " to itself";
        return false;
    }
    if (!std::isfinite(c.length_m) || !std::isfinite(c.area_m2) || !std::isfinite(c.resistivity_ohm_m) ||
        !std::isfinite(c.temp_c) || !std::isfinite(c.temp_coeff_per_k) || !std::isfinite(c.ref_temp_c)) {
        out_err = "Conductor " + c.segment_id + " contains non-finite electrical parameters";
        return false;
    }
    if (c.length_m <= 0.0 || c.area_m2 <= 0.0 || c.resistivity_ohm_m <= 0.0) {
        out_err = "Conductor " + c.segment_id + " length, area, and resistivity_ohm_m must be > 0";
        return false;
    }
    if (c.temp_c <= -273.15) {
        out_err = "Conductor " + c.segment_id + " temperature must exceed absolute zero (-273.15 C)";
        return false;
    }
    const double scale = 1.0 + c.temp_coeff_per_k * (c.temp_c - c.ref_temp_c);
    if (scale <= 0.0) {
        out_err = "Conductor " + c.segment_id + " thermal resistance multiplier <= 0";
        return false;
    }
    out_r = c.resistivity_ohm_m * (c.length_m / c.area_m2) * scale;
    if (!std::isfinite(out_r) || out_r <= 0.0) {
        out_err = "Conductor " + c.segment_id + " resistance must be finite and > 0";
        return false;
    }
    return true;
}

} // namespace

DcNetworkResult solve_dc_electrical_network(
    const std::vector<DcSourceSpec> &sources,
    const std::vector<DcConductorSpec> &conductors,
    const std::vector<DcLoadSpec> &loads) {
    DcNetworkResult res;
    if (sources.empty()) {
        res.error_or_status = "disconnected_power_source: at least one DC power source node is required";
        return res;
    }

    std::set<std::string> nodes_set;
    std::set<std::string> seen_seg_ids;
    std::set<std::string> seen_load_ids;

    std::map<std::string, double> src_by_node;
    bool has_positive_source = false;
    for (const auto &s : sources) {
        if (s.node.empty() || !std::isfinite(s.voltage_v) || s.voltage_v < 0.0 ||
            !std::isfinite(s.min_compatible_voltage_v) || !std::isfinite(s.max_compatible_voltage_v)) {
            res.error_or_status = "invalid_source_voltage at node " + s.node;
            return res;
        }
        if (s.voltage_v > 0.0) has_positive_source = true;
        auto it = src_by_node.find(s.node);
        if (it != src_by_node.end() && std::abs(it->second - s.voltage_v) > 1e-12) {
            res.error_or_status = "contradictory_parallel_sources at node " + s.node;
            return res;
        }
        src_by_node[s.node] = s.voltage_v;
        nodes_set.insert(s.node);
    }
    if (!has_positive_source) {
        res.error_or_status = "invalid_source_voltage: at least one positive-voltage source required";
        return res;
    }

    std::vector<double> branch_r;
    branch_r.reserve(conductors.size());
    for (const auto &c : conductors) {
        if (!seen_seg_ids.insert(c.segment_id).second) {
            res.error_or_status = "duplicate_conductor_segment_id: " + c.segment_id;
            return res;
        }
        double r_ohm = 0.0;
        std::string err;
        if (!eval_conductor_resistance(c, r_ohm, err)) {
            res.error_or_status = err;
            return res;
        }
        branch_r.push_back(r_ohm);
        nodes_set.insert(c.from_node);
        nodes_set.insert(c.to_node);
    }

    for (const auto &ld : loads) {
        if (ld.load_id.empty() || ld.node.empty()) {
            res.error_or_status = "load_id and node must be non-empty";
            return res;
        }
        if (!seen_load_ids.insert(ld.load_id).second) {
            res.error_or_status = "duplicate_load_id: " + ld.load_id;
            return res;
        }
        if (!std::isfinite(ld.current_draw_a) || ld.current_draw_a < 0.0) {
            res.error_or_status = "invalid_load_current: " + ld.load_id;
            return res;
        }
        nodes_set.insert(ld.node);
    }

    const std::vector<std::string> node_list(nodes_set.begin(), nodes_set.end());
    const int n_tot = static_cast<int>(node_list.size());
    std::map<std::string, int> node_idx;
    for (int i = 0; i < n_tot; ++i) node_idx[node_list[i]] = i;

    std::vector<std::vector<int>> adj(static_cast<std::size_t>(n_tot));
    for (const auto &c : conductors) {
        const int u = node_idx[c.from_node];
        const int v = node_idx[c.to_node];
        adj[u].push_back(v);
        adj[v].push_back(u);
    }

    std::vector<bool> visited(static_cast<std::size_t>(n_tot), false);
    std::queue<int> q;
    for (const auto &[snode, _] : src_by_node) {
        const int si = node_idx[snode];
        if (!visited[si]) {
            visited[si] = true;
            q.push(si);
        }
    }
    while (!q.empty()) {
        const int cur = q.front();
        q.pop();
        for (int nxt : adj[cur]) {
            if (!visited[nxt]) {
                visited[nxt] = true;
                q.push(nxt);
            }
        }
    }
    for (const auto &ld : loads) {
        if (!visited[node_idx[ld.node]]) {
            res.error_or_status = "open_circuit: load " + ld.load_id + " unreachable from power source";
            return res;
        }
    }
    for (int i = 0; i < n_tot; ++i) {
        if (!visited[i]) {
            res.error_or_status = "open_circuit: isolated floating node " + node_list[i];
            return res;
        }
    }

    std::vector<double> g_full(static_cast<std::size_t>(n_tot) * static_cast<std::size_t>(n_tot), 0.0);
    for (std::size_t bi = 0; bi < conductors.size(); ++bi) {
        const double g = 1.0 / branch_r[bi];
        const int iu = node_idx[conductors[bi].from_node];
        const int iv = node_idx[conductors[bi].to_node];
        g_full[iu * n_tot + iu] += g;
        g_full[iv * n_tot + iv] += g;
        g_full[iu * n_tot + iv] -= g;
        g_full[iv * n_tot + iu] -= g;
    }

    std::vector<double> load_i(static_cast<std::size_t>(n_tot), 0.0);
    for (const auto &ld : loads) {
        load_i[node_idx[ld.node]] += ld.current_draw_a;
    }

    std::vector<int> free_idx;
    std::vector<int> src_idx;
    std::vector<double> voltages(static_cast<std::size_t>(n_tot), 0.0);
    for (int i = 0; i < n_tot; ++i) {
        auto it = src_by_node.find(node_list[i]);
        if (it != src_by_node.end()) {
            src_idx.push_back(i);
            voltages[i] = it->second;
        } else {
            free_idx.push_back(i);
        }
    }

    const int n_free = static_cast<int>(free_idx.size());
    if (n_free > 0) {
        std::vector<double> g_ff(static_cast<std::size_t>(n_free) * static_cast<std::size_t>(n_free), 0.0);
        std::vector<double> rhs(static_cast<std::size_t>(n_free), 0.0);
        for (int r = 0; r < n_free; ++r) {
            const int ig = free_idx[r];
            double bval = -load_i[ig];
            for (int cs : src_idx) {
                bval -= g_full[ig * n_tot + cs] * voltages[cs];
            }
            rhs[r] = bval;
            for (int c = 0; c < n_free; ++c) {
                g_ff[r * n_free + c] = g_full[ig * n_tot + free_idx[c]];
            }
        }
        std::vector<double> v_free(static_cast<std::size_t>(n_free), 0.0);
        std::string lin_err;
        double rel_res = 0.0;
        if (!solve_dense_linear_checked(n_free, g_ff, rhs, v_free, &rel_res, &lin_err)) {
            res.error_or_status = "singular_or_ill_conditioned_network: " + lin_err;
            return res;
        }
        for (int r = 0; r < n_free; ++r) {
            voltages[free_idx[r]] = v_free[r];
        }
    }

    for (int i = 0; i < n_tot; ++i) {
        res.node_voltages_v[node_list[i]] = voltages[i];
    }

    double total_wire_loss_w = 0.0;
    for (std::size_t bi = 0; bi < conductors.size(); ++bi) {
        const auto &c = conductors[bi];
        const double vu = voltages[node_idx[c.from_node]];
        const double vv = voltages[node_idx[c.to_node]];
        const double dv = vu - vv;
        const double r_ohm = branch_r[bi];
        const double i_br = dv / r_ohm;
        const double p_loss = i_br * i_br * r_ohm;
        total_wire_loss_w += p_loss;
        if (c.max_current_a > 0.0 && std::abs(i_br) > c.max_current_a) {
            res.compatibility_issues.push_back("conductor_overcurrent: " + c.segment_id);
        }
        res.branches.push_back({c.segment_id, c.from_node, c.to_node, r_ohm, i_br, dv, p_loss});
    }

    std::vector<double> kcl_vec(static_cast<std::size_t>(n_tot), 0.0);
    for (int i = 0; i < n_tot; ++i) {
        double sum = load_i[i];
        for (int j = 0; j < n_tot; ++j) sum += g_full[i * n_tot + j] * voltages[j];
        kcl_vec[i] = sum;
    }
    double max_kcl = 0.0;
    for (int ig : free_idx) max_kcl = std::max(max_kcl, std::abs(kcl_vec[ig]));

    double p_src = 0.0;
    for (const auto &s : sources) {
        const int si = node_idx[s.node];
        const double vs = voltages[si];
        p_src += vs * kcl_vec[si];
        if (vs < s.min_compatible_voltage_v || vs > s.max_compatible_voltage_v) {
            res.compatibility_issues.push_back("source_voltage_out_of_bounds: " + s.node);
        }
    }
    double p_ld = 0.0;
    for (const auto &ld : loads) {
        const double vl = voltages[node_idx[ld.node]];
        p_ld += vl * ld.current_draw_a;
        if (vl < ld.min_voltage_v) res.compatibility_issues.push_back("load_undervoltage: " + ld.load_id);
        if (vl > ld.max_voltage_v) res.compatibility_issues.push_back("load_overvoltage: " + ld.load_id);
    }

    res.p_sources_w = p_src;
    res.p_loads_w = p_ld;
    res.p_wiring_loss_w = total_wire_loss_w;
    res.power_balance_err_w = std::abs(p_src - (p_ld + total_wire_loss_w));
    res.max_kcl_residual_a = max_kcl;
    res.network_solved = true;
    res.compatible = res.compatibility_issues.empty();
    res.valid = res.network_solved && res.compatible;
    res.error_or_status = res.compatible ? "CONVERGED" : "COMPATIBILITY_LIMIT_EXCEEDED";
    return res;
}

RcTransientResult solve_rc_series_transient(
    double source_voltage_v,
    double r_ohm,
    double c_f,
    double duration_s,
    double dt_s,
    double initial_vc_v) {
    RcTransientResult res;
    if (!std::isfinite(source_voltage_v) || !std::isfinite(r_ohm) || !std::isfinite(c_f) ||
        !std::isfinite(duration_s) || !std::isfinite(dt_s) || !std::isfinite(initial_vc_v) ||
        r_ohm <= 0.0 || c_f <= 0.0 || duration_s <= 0.0 || dt_s <= 0.0) {
        res.error_or_status = "INVALID_RC_TRANSIENT_PARAMETERS";
        return res;
    }
    const double count = std::ceil(duration_s / dt_s);
    if (!std::isfinite(count) || count > 200000) {
        res.error_or_status = "RC_TRANSIENT_STEP_BUDGET_EXCEEDED";
        return res;
    }
    const int steps = std::max(1, static_cast<int>(count));
    const double tau = r_ohm * c_f;
    if (!std::isfinite(tau) || tau <= 0.0) {
        res.error_or_status = "UNREPRESENTABLE_RC_TIME_CONSTANT";
        return res;
    }
    res.tau_s = tau;

    double vc = initial_vc_v;
    const double e_c0 = 0.5 * c_f * vc * vc;
    double e_loss_total = 0.0;
    double e_src_total = 0.0;
    double t = 0.0;
    res.times_s.push_back(0.0);
    res.vc_v.push_back(vc);
    res.current_a.push_back((source_voltage_v - vc) / r_ohm);

    for (int i = 0; i < steps; ++i) {
        const double end = i + 1 == steps ? duration_s : std::min(duration_s, (i + 1) * dt_s);
        if (end <= t) break;
        const double h = end - t;
        const double u = h / tau;
        const double dv = source_voltage_v - vc;
        // Exact analytical integral over [t, t+h]: i(s) = (V_src - vc)/R * exp(-s/tau)
        const double e_src_step = source_voltage_v * c_f * dv * (-std::expm1(-u));
        const double e_loss_step = 0.5 * c_f * dv * dv * (-std::expm1(-2.0 * u));
        // Avoid losing the entire increment when h is much shorter than tau.
        vc = u < 0.5 ? vc + dv * (-std::expm1(-u)) : source_voltage_v - dv * std::exp(-u);
        e_src_total += e_src_step;
        e_loss_total += e_loss_step;
        t = end;
        res.times_s.push_back(t);
        res.vc_v.push_back(vc);
        res.current_a.push_back((source_voltage_v - vc) / r_ohm);
    }

    const double e_c1 = 0.5 * c_f * vc * vc;
    if (t != duration_s || !std::isfinite(e_c0) || !std::isfinite(e_c1) ||
        !std::isfinite(e_src_total) || !std::isfinite(e_loss_total) ||
        !std::isfinite(res.current_a.front()) || !std::isfinite(res.current_a.back()) ||
        !std::isfinite(e_src_total - ((e_c1 - e_c0) + e_loss_total))) {
        res.error_or_status = "UNREPRESENTABLE_RC_RESULT";
        return res;
    }
    res.final_time_s = t;
    res.final_vc_v = vc;
    res.final_current_a = (source_voltage_v - vc) / r_ohm;
    res.capacitor_energy_j = e_c1;
    res.cumulative_resistor_loss_j = e_loss_total;
    res.cumulative_source_energy_j = e_src_total;
    res.energy_balance_err_j = std::abs(e_src_total - ((e_c1 - e_c0) + e_loss_total));
    res.valid = true;
    res.error_or_status = "CONVERGED";
    return res;
}

LumpedThermalBodyResult integrate_lumped_thermal_body(
    double thermal_cap_j_k,
    double thermal_cond_w_k,
    double initial_temp_c,
    double ambient_temp_c,
    double p_heat_w,
    double duration_s,
    const std::string &heat_source_provenance) {
    LumpedThermalBodyResult res;
    res.heat_source_provenance = heat_source_provenance.empty() ? "UNSPECIFIED" : heat_source_provenance;
    if (!std::isfinite(thermal_cap_j_k) || thermal_cap_j_k <= 0.0 ||
        !std::isfinite(thermal_cond_w_k) || thermal_cond_w_k < 0.0 ||
        !std::isfinite(initial_temp_c) || initial_temp_c <= -273.15 ||
        !std::isfinite(ambient_temp_c) || ambient_temp_c <= -273.15 ||
        !std::isfinite(p_heat_w) || p_heat_w < 0.0 ||
        !std::isfinite(duration_s) || duration_s <= 0.0) {
        res.error_or_status = "INVALID_LUMPED_THERMAL_PARAMETERS";
        return res;
    }

    const double q_in_j = p_heat_w * duration_s;
    // Exact constant-input solution, continuous at zero conductance.
    // Form the rise directly so P/G cannot cancel a near-equal steady-state term.
    const double u = (thermal_cond_w_k / thermal_cap_j_k) * duration_s;
    const double decay_loss = -std::expm1(-u);
    const double phi = u > 0.0 ? decay_loss / u : 1.0;
    const double excess = initial_temp_c - ambient_temp_c;
    const double rise = q_in_j / thermal_cap_j_k * phi - excess * decay_loss;
    const double temp_final = initial_temp_c + rise;
    const double d_e_stored = thermal_cap_j_k * rise;
    const double q_rej_j = thermal_cap_j_k * excess * decay_loss + q_in_j * (1.0 - phi);
    if (!std::isfinite(u) || !std::isfinite(q_in_j) || !std::isfinite(temp_final) ||
        !std::isfinite(d_e_stored) || !std::isfinite(q_rej_j) ||
        !std::isfinite(d_e_stored + q_rej_j) || temp_final <= -273.15) {
        res.error_or_status = "UNREPRESENTABLE_THERMAL_RESULT";
        return res;
    }
    res.final_time_s = duration_s;
    res.final_temp_c = temp_final;
    res.delta_temp_c = rise;
    res.total_heat_in_j = q_in_j;
    res.stored_energy_change_j = d_e_stored;
    res.heat_rejected_j = q_rej_j;
    res.energy_balance_err_j = std::abs(q_in_j - (d_e_stored + q_rej_j));
    res.valid = true;
    res.error_or_status = "CONVERGED";
    return res;
}

} // namespace lab
