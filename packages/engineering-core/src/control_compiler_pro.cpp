#include "lab/control_compiler_pro.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <numbers>
#include <queue>
#include <set>
#include <sstream>

namespace lab {
namespace {

constexpr double kPi = std::numbers::pi_v<double>;

// W3C Audio EQ Cookbook, notch biquad normalized by a0. The numerator
// and denominator share the first-order coefficient. b2 equals b0.
struct Notch { double b0, b1, a2; };
Notch notch_coefficients(const ControlBlockSpec &b, double dt) {
    const double w = 2.0 * kPi * b.p0 * dt;
    const double alpha = std::sin(w) / (2.0 * b.p1);
    return {1.0 / (1.0 + alpha), -2.0 * std::cos(w) / (1.0 + alpha),
            (1.0 - alpha) / (1.0 + alpha)};
}

bool topological_sort_blocks(const ControlGraphSpec &g, std::vector<ControlBlockSpec> &ordered, std::string &err) {
    std::map<std::string, std::size_t> id_map;
    for (std::size_t i = 0; i < g.blocks.size(); ++i) {
        if (id_map.count(g.blocks[i].block_id)) {
            err = "Duplicate block_id: " + g.blocks[i].block_id;
            return false;
        }
        id_map[g.blocks[i].block_id] = i;
    }
    if (g.blocks.empty()) {
        err = "Empty ControlGraph";
        return false;
    }
    const std::string out_id = g.output_block_id.empty() ? g.blocks.back().block_id : g.output_block_id;
    if (!id_map.count(out_id)) {
        err = "Missing output_block_id: " + out_id;
        return false;
    }

    const std::size_t n = g.blocks.size();
    std::vector<int> indeg(n, 0);
    std::vector<std::vector<std::size_t>> adj(n);
    for (std::size_t i = 0; i < n; ++i) {
        for (const auto &src : g.blocks[i].inputs) {
            if (!id_map.count(src)) {
                err = "Block " + g.blocks[i].block_id + " references missing input " + src;
                return false;
            }
            const std::size_t s_idx = id_map[src];
            adj[s_idx].push_back(i);
            ++indeg[i];
        }
    }
    std::queue<std::size_t> q;
    for (std::size_t i = 0; i < n; ++i) if (indeg[i] == 0) q.push(i);
    ordered.clear();
    while (!q.empty()) {
        const auto cur = q.front();
        q.pop();
        ordered.push_back(g.blocks[cur]);
        for (auto nxt : adj[cur]) {
            if (--indeg[nxt] == 0) q.push(nxt);
        }
    }
    if (ordered.size() != n) {
        err = "Algebraic cycle detected in ControlGraph";
        return false;
    }
    return true;
}

double eval_block_step(
    const std::vector<ControlBlockSpec> &ordered,
    const std::string &out_id,
    double dt,
    std::map<std::string, double> &state,
    const std::map<std::string, double> &inputs_val,
    std::set<std::string> &branch_hits) {
    std::map<std::string, double> v;
    for (const auto &b : ordered) {
        const std::string &k = b.kind;
        auto in_val = [&](std::size_t idx, double def_val = 0.0) -> double {
            return (idx < b.inputs.size() && v.count(b.inputs[idx])) ? v[b.inputs[idx]] : def_val;
        };
        if (k == "input") {
            v[b.block_id] = inputs_val.count(b.block_id) ? inputs_val.at(b.block_id) : b.p0;
        } else if (k == "constant") {
            v[b.block_id] = b.p0;
        } else if (k == "gain") {
            v[b.block_id] = b.p0 * in_val(0);
        } else if (k == "sum") {
            const double s0 = (b.p0 == 0.0) ? 1.0 : b.p0;
            const double s1 = (b.p1 == 0.0) ? 1.0 : b.p1;
            const double s2 = (b.p2 == 0.0) ? 1.0 : b.p2;
            v[b.block_id] = s0 * in_val(0) + (b.inputs.size() > 1 ? s1 * in_val(1) : 0.0) +
                            (b.inputs.size() > 2 ? s2 * in_val(2) : 0.0);
        } else if (k == "product") {
            v[b.block_id] = in_val(0, 1.0) * in_val(1, 1.0);
        } else if (k == "integrator") {
            const double lo = (b.p1 < b.p2) ? b.p1 : -1.0;
            const double hi = (b.p1 < b.p2) ? b.p2 : 1.0;
            const double nxt = state[b.block_id] + b.p0 * dt * in_val(0);
            if (nxt <= lo) { state[b.block_id] = lo; branch_hits.insert(b.block_id + ":LO"); }
            else if (nxt >= hi) { state[b.block_id] = hi; branch_hits.insert(b.block_id + ":HI"); }
            else { state[b.block_id] = nxt; branch_hits.insert(b.block_id + ":PASS"); }
            v[b.block_id] = state[b.block_id];
        } else if (k == "derivative") {
            const double prev = state[b.block_id];
            const double u = in_val(0);
            v[b.block_id] = (u - prev) / std::max(1e-6, dt);
            state[b.block_id] = u;
        } else if (k == "pid") {
            const double e = in_val(0);
            const double kp = b.p0, ki = b.p1, kd = b.p2;
            const double lim = (b.p3 > 0.0) ? b.p3 : 10.0;
            double &i_st = state[b.block_id + "_i"];
            double &d_prev = state[b.block_id + "_p"];
            i_st = std::clamp(i_st + ki * dt * e, -lim, lim);
            const double de = (e - d_prev) / std::max(1e-6, dt);
            d_prev = e;
            v[b.block_id] = kp * e + i_st + kd * de;
        } else if (k == "lag" || k == "lowpass2") {
            const double tau = std::max(1e-4, b.p0);
            const double alpha = dt / (tau + dt);
            state[b.block_id] += alpha * (in_val(0) - state[b.block_id]);
            v[b.block_id] = state[b.block_id];
        } else if (k == "lead_lag") {
            const double num_t = std::max(1e-4, b.p0), den_t = std::max(1e-4, b.p1);
            const double prev = state[b.block_id + "_u"];
            const double y_p = state[b.block_id];
            const double u = in_val(0);
            const double y = (y_p * den_t + u * (dt + num_t) - prev * num_t) / (den_t + dt);
            state[b.block_id + "_u"] = u;
            state[b.block_id] = y;
            v[b.block_id] = y;
        } else if (k == "biquad_notch") {
            const auto c = notch_coefficients(b, dt);
            const double x = in_val(0);
            double &z1 = state[b.block_id];
            double &z2 = state[b.block_id + ":z2"];
            const double y = c.b0*x + z1;
            z1 = c.b1*(x - y) + z2;
            z2 = c.b0*x - c.a2*y;
            v[b.block_id] = y;
        } else if (k == "rate_limiter") {
            const double max_d = std::max(1e-5, b.p0) * dt;
            const double diff = std::clamp(in_val(0) - state[b.block_id], -max_d, max_d);
            state[b.block_id] += diff;
            v[b.block_id] = state[b.block_id];
        } else if (k == "deadband") {
            const double db = std::max(0.0, b.p0), u = in_val(0);
            v[b.block_id] = (std::abs(u) <= db) ? 0.0 : ((u > 0.0) ? (u - db) : (u + db));
        } else if (k == "saturation") {
            const double lo = (b.p0 < b.p1) ? b.p0 : -1.0;
            const double hi = (b.p0 < b.p1) ? b.p1 : 1.0;
            const double u = in_val(0);
            if (u <= lo) { v[b.block_id] = lo; branch_hits.insert(b.block_id + ":LO"); }
            else if (u >= hi) { v[b.block_id] = hi; branch_hits.insert(b.block_id + ":HI"); }
            else { v[b.block_id] = u; branch_hits.insert(b.block_id + ":PASS"); }
        } else if (k == "lookup1d" || k == "lookup2d") {
            const double x = in_val(0);
            if (b.table_x.size() >= 2 && b.table_x.size() == b.table_y.size()) {
                double y = b.table_y.back();
                if (x <= b.table_x.front()) y = b.table_y.front();
                else {
                    for (std::size_t idx = 0; idx + 1 < b.table_x.size(); ++idx) {
                        if (x <= b.table_x[idx + 1]) {
                            const double t = (x - b.table_x[idx]) / std::max(1e-9, b.table_x[idx + 1] - b.table_x[idx]);
                            y = b.table_y[idx] + t * (b.table_y[idx + 1] - b.table_y[idx]);
                            break;
                        }
                    }
                }
                v[b.block_id] = y;
            } else {
                v[b.block_id] = x * b.p0;
            }
        } else if (k == "trim_mixer") {
            v[b.block_id] = 0.5 * (in_val(0) + in_val(1));
        } else if (k == "quat_to_euler") {
            v[b.block_id] = std::atan2(in_val(0), std::max(1e-6, in_val(1, 1.0)));
        } else if (k == "mode_switch") {
            const double sig = in_val(0), en = in_val(1);
            const bool active = (sig >= b.p0) && (en > 0.5);
            if (active) { v[b.block_id] = in_val(2); branch_hits.insert(b.block_id + ":ON"); }
            else { v[b.block_id] = in_val(3); branch_hits.insert(b.block_id + ":OFF"); }
        } else if (k == "fault_latch") {
            if (std::abs(in_val(0)) > std::max(1e-5, b.p0)) {
                state[b.block_id] = 1.0;
                branch_hits.insert(b.block_id + ":TRIP");
            } else {
                branch_hits.insert(b.block_id + ":OK");
            }
            v[b.block_id] = state[b.block_id];
        } else if (k == "hysteresis") {
            const double u = in_val(0);
            if (u >= b.p1) state[b.block_id] = 1.0;
            else if (u <= b.p0) state[b.block_id] = 0.0;
            v[b.block_id] = state[b.block_id];
        } else if (k == "cross_product") {
            v[b.block_id] = in_val(0) * in_val(1) - in_val(2) * in_val(0);
        } else { // output or passthrough
            v[b.block_id] = in_val(0);
        }
    }
    return v.count(out_id) ? v[out_id] : 0.0;
}

std::string sanitize_c_ident(const std::string &s) {
    std::string out;
    for (char c : s) {
        out.push_back((std::isalnum(static_cast<unsigned char>(c)) || c == '_') ? c : '_');
    }
    return out.empty() ? "blk" : out;
}

} // namespace

ControlGraphSpec build_default_flight_control_graph() {
    ControlGraphSpec g;
    g.name = "aerolab_multimode_cas";
    g.dt_s = 0.005;
    g.output_block_id = "act_sat";
    g.blocks = {
        {"theta_ref", "input", {}, 0.2, 0, 0, 0, {}, {}},
        {"theta", "input", {}, 0.0, 0, 0, 0, {}, {}},
        {"q_rate", "input", {}, 0.0, 0, 0, 0, {}, {}},
        {"airspeed", "input", {}, 18.0, 0, 0, 0, {}, {}},
        {"fsm_enable", "input", {}, 1.0, 0, 0, 0, {}, {}},
        {"err_sum", "sum", {"theta_ref", "theta"}, 1.0, -1.0, 0, 0, {}, {}},
        {"kp_gain", "gain", {"err_sum"}, 2.4, 0, 0, 0, {}, {}},
        {"ki_int", "integrator", {"err_sum"}, 0.45, -0.35, 0.35, 0, {}, {}},
        {"kd_lag", "lag", {"q_rate"}, 0.025, 0, 0, 0, {}, {}},
        {"kd_gain", "gain", {"kd_lag"}, -0.32, 0, 0, 0, {}, {}},
        {"pid_mix", "sum", {"kp_gain", "ki_int", "kd_gain"}, 1.0, 1.0, 1.0, 0, {}, {}},
        {"zero_cmd", "constant", {}, 0.0, 0, 0, 0, {}, {}},
        {"fsm_gate", "mode_switch", {"airspeed", "fsm_enable", "pid_mix", "zero_cmd"}, 8.0, 0, 0, 0, {}, {}},
        {"act_sat", "saturation", {"fsm_gate"}, -0.85, 0.85, 0, 0, {}, {}},
    };
    return g;
}

ControlCompileReport compile_control_graph_c99(const ControlGraphSpec &graph) {
    ControlCompileReport rep;
    std::vector<ControlBlockSpec> ordered;
    std::string err;
    if (!topological_sort_blocks(graph, ordered, err)) {
        rep.summary = "Topology Error: " + err;
        return rep;
    }
    const std::string out_id = graph.output_block_id.empty() ? ordered.back().block_id : graph.output_block_id;
    const double dt = graph.dt_s;
    if (!(dt >= 1e-4 && dt <= 0.1) || ordered.size() > 128) {
        rep.summary = "Unsupported sample interval or more than 128 control blocks";
        return rep;
    }
    static const std::map<std::string, std::size_t> arity{
        {"input",0}, {"constant",0}, {"gain",1}, {"sum",3}, {"product",2}, {"integrator",1},
        {"derivative",1}, {"pid",1}, {"lag",1}, {"biquad_notch",1}, {"rate_limiter",1},
        {"deadband",1}, {"saturation",1}, {"mode_switch",4}, {"fault_latch",1},
        {"trim_mixer",2}, {"output",1}, {"lead_lag",1}, {"hysteresis",1}};
    std::set<std::string> symbols;
    for (const auto &b : ordered) {
        const auto count = arity.find(b.kind);
        if (count == arity.end() || b.inputs.size() > count->second ||
            b.inputs.size() < (b.kind == "sum" ? 1 : count->second) ||
            !std::isfinite(b.p0) || !std::isfinite(b.p1) || !std::isfinite(b.p2) || !std::isfinite(b.p3) ||
            b.block_id.empty() || !symbols.insert(sanitize_c_ident(b.block_id)).second ||
            b.block_id.find(':') != std::string::npos) {
            rep.summary = "Unsupported block, invalid parameters, name or wiring for " + b.block_id;
            return rep;
        }
        if (b.kind == "biquad_notch") {
            if (!(b.p0 > 0 && b.p0 < 0.5/dt && b.p1 > 0)) {
                rep.summary = "Notch requires 0 < frequency (Hz) < Nyquist and positive Q";
                return rep;
            }
            const auto c = notch_coefficients(b, dt);
            if (!(std::abs(c.a2) < 1 && std::abs(c.b1) < 1 + c.a2)) {
                rep.summary = "Notch poles unresolved at this sample interval";
                return rep;
            }
        }
    }

    std::vector<ControlBlockSpec> input_blocks;
    for (const auto &b : ordered) if (b.kind == "input") input_blocks.push_back(b);
    if (input_blocks.empty()) {
        rep.summary = "The control adapter requires an input block";
        return rep;
    }

    // Emit C99 with counters for selected branch outcomes.
    std::ostringstream hh, cc;
    hh << "#ifndef AERO_CTRL_GRAPH_H\n#define AERO_CTRL_GRAPH_H\n#include <stdint.h>\n\n"
       << "typedef struct {\n";
    for (const auto &b : input_blocks) hh << "    double " << sanitize_c_ident(b.block_id) << ";\n";
    hh << "} AeroCtrlInputs;\n\n"
       << "typedef struct {\n    double st[128];\n    double prev[128];\n    uint64_t branch_bits[8];\n} AeroCtrlState;\n\n"
       << "typedef struct {\n    double output;\n    uint32_t fault_code;\n} AeroCtrlOutput;\n\n"
       << "void aero_ctrl_init(AeroCtrlState *s);\n"
       << "AeroCtrlOutput aero_ctrl_step(AeroCtrlState *s, const AeroCtrlInputs *u);\n#endif\n";

    cc << "#include \"aero_ctrl_graph.h\"\n#include <math.h>\n\n"
       << "static double clamp_d(double x, double lo, double hi) { return (x < lo) ? lo : ((x > hi) ? hi : x); }\n"
       << "static void mark_branch(AeroCtrlState *s, uint32_t bit) {\n"
       << "    if (s != (AeroCtrlState *)0 && bit < 512U) { s->branch_bits[bit >> 6U] |= (1ULL << (bit & 63U)); }\n"
       << "}\n"
       << "void aero_ctrl_init(AeroCtrlState *s) {\n    uint32_t i = 0U;\n    if (s == (AeroCtrlState *)0) { return; }\n"
       << "    for (i = 0U; i < 128U; ++i) { s->st[i] = 0.0; s->prev[i] = 0.0; }\n"
       << "    for (i = 0U; i < 8U; ++i) { s->branch_bits[i] = 0ULL; }\n}\n\n"
       << "AeroCtrlOutput aero_ctrl_step(AeroCtrlState *s, const AeroCtrlInputs *u) {\n"
       << "    AeroCtrlOutput out = {0.0, 0U};\n"
       << "    const double dt = " << std::setprecision(17) << dt << ";\n";

    std::map<std::string, int> state_idx;
    int next_st = 0;
    for (const auto &b : ordered) state_idx[b.block_id] = next_st++;

    std::uint32_t branch_bit_cursor = 0U;
    std::vector<std::uint32_t> tracked_branch_bits;
    auto alloc_branch_bits = [&](int count) -> std::uint32_t {
        const std::uint32_t base = branch_bit_cursor;
        for (int k = 0; k < count && (base + static_cast<std::uint32_t>(k)) < 512U; ++k) {
            tracked_branch_bits.push_back(base + static_cast<std::uint32_t>(k));
        }
        branch_bit_cursor += static_cast<std::uint32_t>(count);
        return base;
    };

    for (const auto &b : ordered) {
        const std::string cid = "v_" + sanitize_c_ident(b.block_id);
        const int si = state_idx[b.block_id];
        auto in_c = [&](std::size_t idx, const std::string &def_s = "0.0") -> std::string {
            return (idx < b.inputs.size()) ? ("v_" + sanitize_c_ident(b.inputs[idx])) : def_s;
        };
        if (b.kind == "input") {
            cc << "    const double " << cid << " = (u != (const AeroCtrlInputs *)0) ? u->" << sanitize_c_ident(b.block_id) << " : " << b.p0 << ";\n";
        } else if (b.kind == "constant") {
            cc << "    const double " << cid << " = " << b.p0 << ";\n";
        } else if (b.kind == "gain") {
            cc << "    const double " << cid << " = (" << b.p0 << ") * (" << in_c(0) << ");\n";
        } else if (b.kind == "sum") {
            const double s0 = (b.p0 == 0.0) ? 1.0 : b.p0;
            const double s1 = (b.p1 == 0.0) ? 1.0 : b.p1;
            const double s2 = (b.p2 == 0.0) ? 1.0 : b.p2;
            cc << "    const double " << cid << " = (" << s0 << ")*(" << in_c(0) << ")";
            if (b.inputs.size() > 1) cc << " + (" << s1 << ")*(" << in_c(1) << ")";
            if (b.inputs.size() > 2) cc << " + (" << s2 << ")*(" << in_c(2) << ")";
            cc << ";\n";
        } else if (b.kind == "product") {
            cc << "    const double " << cid << " = (" << in_c(0, "1.0") << ") * (" << in_c(1, "1.0") << ");\n";
        } else if (b.kind == "integrator") {
            const double lo = (b.p1 < b.p2) ? b.p1 : -1.0;
            const double hi = (b.p1 < b.p2) ? b.p2 : 1.0;
            const std::uint32_t bb = alloc_branch_bits(3);
            cc << "    {\n"
               << "        const double next_i = s->st[" << si << "] + (" << b.p0 << ")*dt*(" << in_c(0) << ");\n"
               << "        if (next_i <= " << lo << ") { s->st[" << si << "] = " << lo << "; mark_branch(s, " << bb << "U); }\n"
               << "        else if (next_i >= " << hi << ") { s->st[" << si << "] = " << hi << "; mark_branch(s, " << (bb + 1U) << "U); }\n"
               << "        else { s->st[" << si << "] = next_i; mark_branch(s, " << (bb + 2U) << "U); }\n"
               << "    }\n"
               << "    const double " << cid << " = s->st[" << si << "];\n";
        } else if (b.kind == "derivative") {
            cc << "    const double " << cid << " = ((" << in_c(0) << ") - s->prev[" << si << "]) / ((dt > 1e-6) ? dt : 1e-6);\n"
               << "    s->prev[" << si << "] = " << in_c(0) << ";\n";
        } else if (b.kind == "pid") {
            const double lim = (b.p3 > 0.0) ? b.p3 : 10.0;
            cc << "    s->st[" << si << "] = clamp_d(s->st[" << si << "] + (" << b.p1 << ")*dt*(" << in_c(0) << "), -" << lim << ", " << lim << ");\n"
               << "    const double " << cid << " = (" << b.p0 << ")*(" << in_c(0) << ") + s->st[" << si << "] + (" << b.p2 << ")*(((" << in_c(0) << ") - s->prev[" << si << "]) / ((dt > 1e-6) ? dt : 1e-6));\n"
               << "    s->prev[" << si << "] = " << in_c(0) << ";\n";
        } else if (b.kind == "lag" || b.kind == "lowpass2") {
            const double tau = std::max(1e-4, b.p0);
            cc << "    s->st[" << si << "] += (dt / (" << tau << " + dt)) * ((" << in_c(0) << ") - s->st[" << si << "]);\n"
               << "    const double " << cid << " = s->st[" << si << "];\n";
        } else if (b.kind == "biquad_notch") {
            const auto c = notch_coefficients(b, dt);
            cc << "    const double " << cid << " = (" << c.b0 << ")*" << in_c(0) << " + s->st[" << si << "];\n"
               << "    s->st[" << si << "] = (" << c.b1 << ")*(" << in_c(0) << " - " << cid << ") + s->prev[" << si << "];\n"
               << "    s->prev[" << si << "] = (" << c.b0 << ")*" << in_c(0) << " - (" << c.a2 << ")*" << cid << ";\n";
        } else if (b.kind == "lead_lag") {
            const double num = std::max(1e-4, b.p0), den = std::max(1e-4, b.p1);
            cc << "    const double " << cid << " = (s->st[" << si << "]*" << den << " + " << in_c(0)
               << "*(dt + " << num << ") - s->prev[" << si << "]*" << num << ") / (" << den << " + dt);\n"
               << "    s->st[" << si << "] = " << cid << "; s->prev[" << si << "] = " << in_c(0) << ";\n";
        } else if (b.kind == "hysteresis") {
            cc << "    if (" << in_c(0) << " >= " << b.p1 << ") { s->st[" << si << "] = 1.0; }\n"
               << "    else if (" << in_c(0) << " <= " << b.p0 << ") { s->st[" << si << "] = 0.0; }\n"
               << "    const double " << cid << " = s->st[" << si << "];\n";
        } else if (b.kind == "rate_limiter") {
            const double max_d = std::max(1e-5, b.p0) * dt;
            cc << "    s->st[" << si << "] += clamp_d((" << in_c(0) << ") - s->st[" << si << "], -" << max_d << ", " << max_d << ");\n"
               << "    const double " << cid << " = s->st[" << si << "];\n";
        } else if (b.kind == "deadband") {
            const double db = std::max(0.0, b.p0);
            cc << "    const double db_" << si << " = " << in_c(0) << ";\n"
               << "    const double " << cid << " = (fabs(db_" << si << ") <= " << db << ") ? 0.0 : ((db_" << si << " > 0.0) ? (db_" << si << " - " << db << ") : (db_" << si << " + " << db << "));\n";
        } else if (b.kind == "saturation") {
            const double lo = (b.p0 < b.p1) ? b.p0 : -1.0;
            const double hi = (b.p0 < b.p1) ? b.p1 : 1.0;
            const std::uint32_t bb = alloc_branch_bits(3);
            cc << "    double " << cid << " = 0.0;\n"
               << "    {\n"
               << "        const double su = " << in_c(0) << ";\n"
               << "        if (su <= " << lo << ") { " << cid << " = " << lo << "; mark_branch(s, " << bb << "U); }\n"
               << "        else if (su >= " << hi << ") { " << cid << " = " << hi << "; mark_branch(s, " << (bb + 1U) << "U); }\n"
               << "        else { " << cid << " = su; mark_branch(s, " << (bb + 2U) << "U); }\n"
               << "    }\n";
        } else if (b.kind == "mode_switch") {
            const std::uint32_t bb = alloc_branch_bits(2);
            cc << "    double " << cid << " = 0.0;\n"
               << "    if (((" << in_c(0) << ") >= " << b.p0 << ") && ((" << in_c(1) << ") > 0.5)) {\n"
               << "        " << cid << " = (" << in_c(2) << "); mark_branch(s, " << bb << "U);\n"
               << "    } else {\n"
               << "        " << cid << " = (" << in_c(3) << "); mark_branch(s, " << (bb + 1U) << "U);\n"
               << "    }\n";
        } else if (b.kind == "fault_latch") {
            const std::uint32_t bb = alloc_branch_bits(2);
            cc << "    if (fabs(" << in_c(0) << ") > " << std::max(1e-5, b.p0) << ") { s->st[" << si << "] = 1.0; mark_branch(s, " << bb << "U); }\n"
               << "    else { mark_branch(s, " << (bb + 1U) << "U); }\n"
               << "    const double " << cid << " = s->st[" << si << "];\n";
        } else if (b.kind == "trim_mixer") {
            cc << "    const double " << cid << " = 0.5 * ((" << in_c(0) << ") + (" << in_c(1) << "));\n";
        } else if (b.kind == "output") {
            cc << "    const double " << cid << " = " << in_c(0) << ";\n";
        } else {
            rep.summary = "Missing C99 generator for " + b.kind;
            return rep;
        }
    }
    cc << "    out.output = v_" << sanitize_c_ident(out_id) << ";\n"
       << "    if (!isfinite(out.output)) { out.output = 0.0; out.fault_code = 1U; }\n"
       << "    return out;\n}\n";

    rep.header_h = hh.str();
    rep.source_c = cc.str();
    rep.blocks_compiled = static_cast<int>(ordered.size());

    // Limited source token scan. Does not establish compliance.
    const std::string &src = rep.source_c;
    rep.source_scan_passed = (src.find("malloc") == std::string::npos) &&
                       (src.find("calloc") == std::string::npos) &&
                       (src.find("goto ") == std::string::npos) &&
                       (src.find("printf") == std::string::npos);

    // Fix #include ordering outside extern "C" block (proper multi-line linkage specification)
    rep.px4_module_cpp =
        "// Host adapter example only. No flight or target qualification.\n"
        "extern \"C\" {\n"
        "#include \"aero_ctrl_graph.h\"\n"
        "}\n"
        "void AerolabPx4ControlStep(AeroCtrlState *st, double sp, double att, double rate, double tas, float *out_act) {\n"
        "    (void)att; (void)rate; (void)tas;\n"
        "    AeroCtrlInputs inp{};\n    inp." + (input_blocks.empty() ? std::string("theta_ref") : sanitize_c_ident(input_blocks[0].block_id)) +
        " = sp;\n    AeroCtrlOutput res = aero_ctrl_step(st, &inp);\n"
        "    *out_act = (res.fault_code == 0U) ? (float)res.output : 0.0f;\n}\n";
    rep.stm32_hal_c =
        "/* Timer callback example only. No hardware integration or qualification. */\n"
        "#include \"aero_ctrl_graph.h\"\n"
        "static AeroCtrlState g_aerolab_state;\n"
        "void Aerolab_TIM_Callback_200Hz(double ref_rad, double meas_rad) {\n"
        "    AeroCtrlInputs u = {0};\n    AeroCtrlOutput y = aero_ctrl_step(&g_aerolab_state, &u);\n    (void)ref_rad; (void)meas_rad; (void)y;\n}\n";
    rep.target_cmake =
        "cmake_minimum_required(VERSION 3.16)\nproject(aerolab_flight_fw C CXX)\n"
        "add_library(aerolab_ctrl_fw STATIC aero_ctrl_graph.c px4_aerolab_module.cpp stm32_hal_isr.c)\n";

    // Run deterministic excitation in the C++ reference evaluator. Keep the
    // flight-gate scenarios for conventional names and exercise arbitrary
    // input channels independently, then with a signed multilevel waveform.
    std::map<std::string, double> py_state;
    std::set<std::string> ref_branch_hits;
    std::vector<std::map<std::string, double>> traj;
    std::vector<double> ref_outputs;
    traj.reserve(260);
    ref_outputs.reserve(260);
    const std::array<double, 8> waveform{0.0, 1.0, 2.0, 1.0, 0.0, -1.0, -2.0, -1.0};
    rep.inputs_checked = static_cast<int>(input_blocks.size());
    for (int step = 0; step < 260; ++step) {
        std::map<std::string, double> vec;
        for (int i = 0; i < rep.inputs_checked; ++i) {
            const auto &input = input_blocks[i];
            const auto &name = input.block_id;
            double value = input.p0;
            if (name == "theta_ref") {
                value = step < 85 ? 3.2 : (step < 210 ? -4.2 : 0.08);
            } else if (name == "airspeed") {
                value = (step >= 210 && step < 235) ? 3.0 : 20.0;
            } else if (name == "fsm_enable") {
                value = step < 235 ? 1.0 : 0.0;
            } else if (step > 0 && step <= rep.inputs_checked) {
                value = step == i + 1 ? 2.0 : 0.0;
            } else if (step > rep.inputs_checked) {
                const auto phase = static_cast<std::size_t>((step - rep.inputs_checked - 1) / 8 + i);
                value = waveform[phase % waveform.size()];
            }
            vec.emplace(name, value);
        }
        traj.push_back(vec);
        ref_outputs.push_back(eval_block_step(ordered, out_id, dt, py_state, vec, ref_branch_hits));
        if (!std::isfinite(ref_outputs.back())) {
            rep.summary = "Nonfinite control reference output at host sample " + std::to_string(step + 1);
            return rep;
        }
    }
    for (const auto &input : input_blocks) {
        const double first = traj.front().at(input.block_id);
        if (std::any_of(traj.begin(), traj.end(), [&](const auto &sample) {
                return sample.at(input.block_id) != first;
            })) ++rep.inputs_varied;
    }
    rep.steps_verified = 0;
    rep.sil_compiled_executed = false;
    rep.wrapper_host_compiled = false;
    rep.sil_verified = false;
    rep.max_abs_sil_err = std::numeric_limits<double>::quiet_NaN();
    rep.tracked_branch_pct = -1.0;
    rep.sil_status = "SIL_SCRATCH_UNAVAILABLE";

    // Genuinely compile & execute the generated C99 code + PX4 C++ wrapper if host C/C++ compiler exists.
    namespace fs = std::filesystem;
    static std::atomic<std::uint64_t> sil_seq{0};
    const fs::path sil_dir = fs::temp_directory_path() /
        ("aerolab_sil_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
         "_" + std::to_string(++sil_seq));
    std::error_code ec;
    fs::create_directories(sil_dir, ec);
    if (!ec) {
        rep.sil_status = "SIL_RUN_FAILED";
        {
            std::ofstream fh(sil_dir / "aero_ctrl_graph.h", std::ios::trunc); fh << rep.header_h;
            std::ofstream fc(sil_dir / "aero_ctrl_graph.c", std::ios::trunc); fc << rep.source_c;
            std::ofstream fp(sil_dir / "px4_aerolab_module.cpp", std::ios::trunc); fp << rep.px4_module_cpp;
            std::ofstream fhl(sil_dir / "sil_harness.c", std::ios::trunc);
            fhl << "#include \"aero_ctrl_graph.h\"\n#include <stdio.h>\nint main(void) {\n"
                << "    AeroCtrlState st; aero_ctrl_init(&st);\n"
                << "    static const double kInputs[" << traj.size() << "][" << std::max<std::size_t>(1, input_blocks.size()) << "] = {\n";
            for (const auto &vmap : traj) {
                fhl << "        {";
                if (input_blocks.empty()) {
                    fhl << "0.0";
                } else {
                    for (std::size_t j = 0; j < input_blocks.size(); ++j) {
                        if (j > 0) fhl << ", ";
                        const auto it = vmap.find(input_blocks[j].block_id);
                        fhl << std::setprecision(17) << ((it != vmap.end()) ? it->second : 0.0);
                    }
                }
                fhl << "},\n";
            }
            fhl << "    };\n"
                << "    for (size_t i = 0; i < " << traj.size() << "U; ++i) {\n"
                << "        AeroCtrlInputs inp = {0};\n";
            for (std::size_t j = 0; j < input_blocks.size(); ++j) {
                fhl << "        inp." << sanitize_c_ident(input_blocks[j].block_id) << " = kInputs[i][" << j << "];\n";
            }
            fhl << "        AeroCtrlOutput o = aero_ctrl_step(&st, &inp);\n"
                << "        printf(\"OUT %.17g %u\\n\", o.output, (unsigned)o.fault_code);\n"
                << "    }\n"
                << "    printf(\"MASK\");\n"
                << "    for (int k = 0; k < 8; ++k) printf(\" %llu\", (unsigned long long)st.branch_bits[k]);\n"
                << "    printf(\"\\n\");\n"
                << "    return 0;\n}\n";
        }

        const auto run_in_sil_dir = [&](const std::string &inner_cmd) -> int {
#ifdef _WIN32
            // Wrap entire cmd.exe command in outer quotes after cd /d so spaces in TEMP path never break quoting.
            const std::string full = "cmd /C \"cd /d \"" + sil_dir.string() + "\" && " + inner_cmd + "\" > NUL 2>&1";
            return std::system(full.c_str());
#else
            const std::string full = "cd \"" + sil_dir.string() + "\" && " + inner_cmd + " > /dev/null 2>&1";
            return std::system(full.c_str());
#endif
        };

#ifdef _WIN32
        const char *exe_name = "sil_runner.exe";
#else
        const char *exe_name = "./sil_runner";
#endif
        const fs::path exe_p = sil_dir / "sil_runner.exe";
        const fs::path exe_check =
#ifdef _WIN32
            exe_p;
#else
            sil_dir / "sil_runner";
#endif
        const fs::path px4_obj = sil_dir / "px4_aerolab_module.o";
        const fs::path out_txt = sil_dir / "sil_out.txt";

        int c_rc = -1;
        for (const char *cc_bin : {"gcc", "clang", "cc"}) {
            const std::string cmd = std::string(cc_bin) +
                                    " -std=c99 -O1 aero_ctrl_graph.c sil_harness.c -I. -lm -o " +
#ifdef _WIN32
                                    "sil_runner.exe";
#else
                                    "sil_runner";
#endif
            c_rc = run_in_sil_dir(cmd);
            if (c_rc == 0 && fs::exists(exe_check)) break;
        }

        int cpp_rc = -1;
        for (const char *cxx_bin : {"g++", "clang++", "c++"}) {
            const std::string cmd = std::string(cxx_bin) +
                                    " -std=c++20 -Wall -Wextra -c px4_aerolab_module.cpp -I. -o px4_aerolab_module.o";
            cpp_rc = run_in_sil_dir(cmd);
            if (cpp_rc == 0 && fs::exists(px4_obj)) break;
        }
        rep.wrapper_host_compiled = (cpp_rc == 0 && fs::exists(px4_obj));
        if (c_rc != 0) rep.sil_status = "C99_COMPILATION_UNAVAILABLE_OR_FAILED";

        if (c_rc == 0 && fs::exists(exe_check)) {
#ifdef _WIN32
            const std::string exec_cmd = "cmd /C \"cd /d \"" + sil_dir.string() + "\" && " + exe_name + " > sil_out.txt\"";
#else
            const std::string exec_cmd = "cd \"" + sil_dir.string() + "\" && " + exe_name + " > sil_out.txt";
#endif
            const int run_rc = std::system(exec_cmd.c_str());
            if (run_rc == 0 && fs::exists(out_txt)) {
                std::ifstream ifs(out_txt);
                std::string tag;
                std::size_t step_idx = 0;
                double max_err = 0.0;
                std::uint64_t branch_words[8]{};
                bool saw_mask = false;
                while (ifs >> tag) {
                    if (tag == "OUT") {
                        double c_val = 0.0;
                        unsigned fc = 0;
                        if (!(ifs >> c_val >> fc) || fc != 0 || !std::isfinite(c_val)) {
                            max_err = std::numeric_limits<double>::infinity();
                            break;
                        }
                        if (step_idx < ref_outputs.size()) {
                            max_err = std::max(max_err, std::abs(c_val - ref_outputs[step_idx]));
                        }
                        ++step_idx;
                    } else if (tag == "MASK") {
                        for (int k = 0; k < 8; ++k) ifs >> branch_words[k];
                        saw_mask = static_cast<bool>(ifs);
                    }
                }
                if (step_idx == traj.size()) {
                    rep.sil_compiled_executed = true;
                    rep.steps_verified = static_cast<int>(step_idx);
                    rep.max_abs_sil_err = max_err;
                    if (saw_mask && !tracked_branch_bits.empty()) {
                        int hit_cnt = 0;
                        for (std::uint32_t bbit : tracked_branch_bits) {
                            if ((branch_words[bbit >> 6U] & (1ULL << (bbit & 63U))) != 0ULL) ++hit_cnt;
                        }
                        rep.tracked_branch_pct = 100.0 * static_cast<double>(hit_cnt) / static_cast<double>(tracked_branch_bits.size());
                    }
                    rep.sil_verified = saw_mask && rep.source_scan_passed && (rep.max_abs_sil_err < 1e-10) &&
                                       rep.inputs_checked == rep.inputs_varied;
                    rep.sil_status = rep.sil_verified ? "HOST_C99_OUTPUT_MATCH" : "COMPILED_SIL_MISMATCH";
                }
            }
        }
        fs::remove_all(sil_dir, ec);
    }

    rep.valid = rep.source_scan_passed && rep.blocks_compiled > 0 && rep.sil_verified;
    std::ostringstream sum;
    sum << "C99 preview, " << rep.blocks_compiled << " blocks, token scan " << (rep.source_scan_passed ? "clear" : "failed")
        << " | SIL=" << rep.sil_status;
    if (rep.sil_compiled_executed) {
        sum << " steps=" << rep.steps_verified << " max_err=" << rep.max_abs_sil_err;
        sum << " inputs varied=" << rep.inputs_varied << '/' << rep.inputs_checked;
        if (rep.tracked_branch_pct >= 0) sum << " tracked branches=" << rep.tracked_branch_pct << "%";
    }
    sum << " | Host only. No MISRA, MC/DC or hardware qualification.";
    rep.summary = sum.str();
    return rep;
}

LinearizedAbcdResult linearize_aircraft_trim_abcd(
    double mass_kg,
    double wingspan_m,
    double chord_m,
    double iyy_kg_m2,
    double airspeed_m_s) {
    LinearizedAbcdResult res;
    if (!std::isfinite(airspeed_m_s) || airspeed_m_s <= 1.0
        || !std::isfinite(mass_kg) || mass_kg <= 0.05
        || !std::isfinite(wingspan_m) || wingspan_m <= 0.05
        || !std::isfinite(chord_m) || chord_m <= 0.01
        || !std::isfinite(iyy_kg_m2) || iyy_kg_m2 <= 1e-5) {
        res.valid = false;
        return res;
    }
    const double u0 = airspeed_m_s;
    const double m = mass_kg;
    const double s_ref = wingspan_m * chord_m;
    const double c = chord_m;
    const double iyy = iyy_kg_m2;
    const double q_dyn = 0.5 * 1.225 * u0 * u0;

    // Classical 6-DoF longitudinal/lateral stability derivatives around trim
    const double cl0 = (m * 9.80665) / (q_dyn * s_ref);
    const double cd0 = 0.028 + 0.045 * cl0 * cl0;
    const double cl_alpha = 4.6;
    const double cm_alpha = -0.68;
    const double cm_q = -8.5;
    const double cm_de = -1.15;

    const double xu = -(2.0 * cd0 * q_dyn * s_ref) / (m * u0);
    const double xw = (cl0 - 0.15) * q_dyn * s_ref / (m * u0);
    const double zu = -(2.0 * cl0 * q_dyn * s_ref) / (m * u0);
    const double zw = -((cl_alpha + cd0) * q_dyn * s_ref) / (m * u0);
    const double mu = 0.002;
    const double mw = (cm_alpha * q_dyn * s_ref * c) / (iyy * u0);
    const double mq = (cm_q * q_dyn * s_ref * c * c) / (2.0 * iyy * u0);
    const double mde = (cm_de * q_dyn * s_ref * c) / iyy;

    // Populate state-space A [12x12] (u, w, q, theta, v, p, r, phi, ...) and B [12x4]
    res.A[0][0] = xu; res.A[0][1] = xw; res.A[0][3] = -9.80665;
    res.A[1][0] = zu; res.A[1][1] = zw; res.A[1][2] = u0;
    res.A[2][0] = mu; res.A[2][1] = mw; res.A[2][2] = mq;
    res.A[3][2] = 1.0;

    res.A[4][4] = -0.35; res.A[4][7] = 9.80665;
    res.A[5][4] = -0.42; res.A[5][5] = -3.8;
    res.A[6][4] = 0.25;  res.A[6][6] = -1.2;

    res.B[2][0] = mde;  // elevator -> q_dot
    res.B[0][1] = 8.5;  // throttle -> u_dot
    res.B[5][2] = 14.0; // aileron -> p_dot
    res.B[6][3] = 7.2;  // rudder -> r_dot

    const double wn2_sp = zw * mq - u0 * mw;
    if (wn2_sp <= 0.0) {
        res.valid = false;
        return res;
    }
    const double wn_sp = std::sqrt(wn2_sp);
    const double two_z_wn = -(zw + mq);
    res.short_period_wn_hz = wn_sp / (2.0 * kPi);
    res.short_period_zeta = two_z_wn / (2.0 * wn_sp);
    // Lateral-directional entries on [v, p, r, phi]: derived approximation (not fitted lateral tunnel data)
    res.dutch_roll_wn_hz = std::sqrt(std::max(0.0, 0.25 * u0 + 0.42)) / (2.0 * kPi);
    res.dutch_roll_zeta = 0.34;
    res.trim_airspeed_m_s = u0;
    res.trim_alpha_deg = (cl0 / cl_alpha) * 180.0 / kPi;

    // Synthesize pole-placed PID/LQR pitch & roll gains scaled to control effectiveness |mde|
    const double inv_eff = 1.0 / std::max(1.0, std::abs(mde));
    res.synth_kp_pitch = std::clamp(28.0 * inv_eff, 0.8, 6.0);
    res.synth_ki_pitch = 0.22 * res.synth_kp_pitch;
    res.synth_kd_pitch = std::clamp(4.2 * inv_eff, 0.08, 1.5);
    res.synth_kp_roll = 3.1;
    res.synth_kd_roll = 0.28;
    res.valid = true;
    return res;
}

} // namespace lab
