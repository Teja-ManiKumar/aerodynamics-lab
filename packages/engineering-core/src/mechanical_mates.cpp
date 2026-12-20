#include "lab/mechanical_mates.hpp"
#include "lab/units_and_sparse.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>
#include <numeric>
#include <set>

namespace lab {
namespace {

constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kGravity = 9.80665;

std::array<double, 3> norm3(std::array<double, 3> v) {
    const double n = std::hypot(v[0], v[1], v[2]);
    if (n <= 1e-12) return {0.0, 0.0, 1.0};
    return {v[0] / n, v[1] / n, v[2] / n};
}

std::array<double, 4> quat_norm(std::array<double, 4> q) {
    const double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (n <= 1e-12) return {1.0, 0.0, 0.0, 0.0};
    return {q[0] / n, q[1] / n, q[2] / n, q[3] / n};
}

std::array<double, 4> quat_mul(const std::array<double, 4> &a, const std::array<double, 4> &b) {
    return quat_norm({
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    });
}

std::array<double, 4> quat_axis_deg(std::array<double, 3> axis, double angle_deg) {
    axis = norm3(axis);
    const double half = 0.5 * angle_deg * (kPi / 180.0);
    const double s = std::sin(half);
    return quat_norm({std::cos(half), axis[0] * s, axis[1] * s, axis[2] * s});
}

std::array<double, 3> quat_rot(const std::array<double, 4> &q, const std::array<double, 3> &v) {
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    const double tx = 2.0 * (y * v[2] - z * v[1]);
    const double ty = 2.0 * (z * v[0] - x * v[2]);
    const double tz = 2.0 * (x * v[1] - y * v[0]);
    return {
        v[0] + w * tx + (y * tz - z * ty),
        v[1] + w * ty + (z * tx - x * tz),
        v[2] + w * tz + (x * ty - y * tx),
    };
}

double dot3(const std::array<double, 3> &a, const std::array<double, 3> &b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

std::array<double, 3> cross3(const std::array<double, 3> &a, const std::array<double, 3> &b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

// Exact 15-axis Separating Axis Theorem signed separation (m) between two OBBs (< 0 => interpenetration).
double obb_sat_separation_m(
    const std::array<double, 3> &pa, const std::array<double, 4> &qa, const std::array<double, 3> &ea,
    const std::array<double, 3> &pb, const std::array<double, 4> &qb, const std::array<double, 3> &eb) {
    const std::array<double, 3> A[3] = {
        quat_rot(qa, {1.0, 0.0, 0.0}),
        quat_rot(qa, {0.0, 1.0, 0.0}),
        quat_rot(qa, {0.0, 0.0, 1.0}),
    };
    const std::array<double, 3> B[3] = {
        quat_rot(qb, {1.0, 0.0, 0.0}),
        quat_rot(qb, {0.0, 1.0, 0.0}),
        quat_rot(qb, {0.0, 0.0, 1.0}),
    };
    const std::array<double, 3> t{pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]};
    double max_sep = -1e9;
    auto test_axis = [&](std::array<double, 3> L) {
        const double ln = std::sqrt(dot3(L, L));
        if (ln <= 1e-8) return;
        L = {L[0] / ln, L[1] / ln, L[2] / ln};
        const double ra = ea[0] * std::abs(dot3(A[0], L)) + ea[1] * std::abs(dot3(A[1], L)) + ea[2] * std::abs(dot3(A[2], L));
        const double rb = eb[0] * std::abs(dot3(B[0], L)) + eb[1] * std::abs(dot3(B[1], L)) + eb[2] * std::abs(dot3(B[2], L));
        max_sep = std::max(max_sep, std::abs(dot3(t, L)) - (ra + rb));
    };
    for (int i = 0; i < 3; ++i) {
        test_axis(A[i]);
        test_axis(B[i]);
    }
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            test_axis(cross3(A[i], B[j]));
        }
    }
    return max_sep;
}

double quat_angle_error_deg(const std::array<double, 4> &qa, const std::array<double, 4> &qb) {
    const double d = std::min(1.0, std::abs(qa[0] * qb[0] + qa[1] * qb[1] + qa[2] * qb[2] + qa[3] * qb[3]));
    return (2.0 * std::acos(d)) * (180.0 / kPi);
}

void orthonormal_basis_from_axis(const std::array<double, 3> &ax_in,
                                 std::array<double, 3> &a,
                                 std::array<double, 3> &u,
                                 std::array<double, 3> &v) {
    a = norm3(ax_in);
    const std::array<double, 3> ref = (std::abs(a[0]) > 0.8) ? std::array<double, 3>{0.0, 1.0, 0.0}
                                                             : std::array<double, 3>{1.0, 0.0, 0.0};
    u = norm3(cross3(a, ref));
    v = norm3(cross3(a, u));
}

struct JacobianRankMetrics {
    int rank = 0;
    bool near_singular = false;
    double min_pivot = 0.0;
};

JacobianRankMetrics matrix_numerical_rank_scaled(
    const std::vector<std::vector<double>> &mat, int n_cols, double l_char, double rtol = 1e-10) {
    JacobianRankMetrics out;
    const int m = static_cast<int>(mat.size());
    if (m <= 0 || n_cols <= 0) return out;
    const double scale = (std::isfinite(l_char) && l_char > 1e-15) ? l_char : 1.0;

    std::vector<double> scaled_flat(static_cast<std::size_t>(m * n_cols), 0.0);
    for (int i = 0; i < m; ++i) {
        bool is_pure_ang = true;
        for (int k = 0; k < n_cols; ++k) {
            if ((k % 6) < 3 && std::abs(mat[static_cast<std::size_t>(i)][static_cast<std::size_t>(k)]) > 0.0) {
                is_pure_ang = false;
                break;
            }
        }
        const double row_fac = is_pure_ang ? scale : 1.0;
        for (int k = 0; k < n_cols; ++k) {
            double val = mat[static_cast<std::size_t>(i)][static_cast<std::size_t>(k)] * row_fac;
            if ((k % 6) >= 3) val /= scale;
            scaled_flat[static_cast<std::size_t>(i * n_cols + k)] = val;
        }
    }

    const auto qr = compute_column_pivoted_qr_rank_nullspace(m, n_cols, scaled_flat, rtol);
    out.rank = qr.rank;
    out.near_singular = qr.near_singular;
    if (!qr.r_diag_abs.empty() && qr.rank > 0) {
        out.min_pivot = qr.r_diag_abs[static_cast<std::size_t>(qr.rank - 1)];
    }
    return out;
}

int free_dof_for_mate(MateKind kind) {
    switch (kind) {
    case MateKind::Rigid: return 0;
    case MateKind::Revolute: return 1;
    case MateKind::Prismatic: return 1;
    case MateKind::Cylindrical: return 2;
    case MateKind::Spherical: return 3;
    case MateKind::Gear: return 0;       // Constrained to driver mate
    case MateKind::RackPinion: return 0; // Constrained to driver mate
    case MateKind::Planar: return 3;     // tx, ty, rot_z
    }
    return 0;
}

MechanicalMatesSolution run_fk_pass(
    const std::vector<RigidBodyNode> &bodies,
    const std::vector<MechanicalMateSpec> &mates,
    bool animate,
    double anim_time_s,
    double external_load_scale,
    const std::string &override_mate_id,
    double override_drive) {
    MechanicalMatesSolution sol;
    std::map<std::string, std::size_t> body_idx;
    sol.body_poses.resize(bodies.size());
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        body_idx[bodies[i].id] = i;
        sol.body_poses[i].body_id = bodies[i].id;
        sol.body_poses[i].visited = bodies[i].grounded;
    }

    // Track primary solved scalar per mate id so Gear/RackPinion can couple accurately
    std::map<std::string, double> mate_scalar;
    std::vector<double> eff_drive(mates.size(), 0.0);
    std::vector<double> eff_sec(mates.size(), 0.0);
    std::vector<bool> violated(mates.size(), false);

    // First pass: resolve primary drivers (non-coupled mates)
    for (std::size_t mi = 0; mi < mates.size(); ++mi) {
        const auto &m = mates[mi];
        if (m.suppressed) continue;
        double d = (!override_mate_id.empty() && m.id == override_mate_id) ? override_drive : m.drive_value;
        double d2 = m.secondary_value;

        if (animate && m.kind != MateKind::Rigid && m.kind != MateKind::Gear && m.kind != MateKind::RackPinion) {
            if (m.kind == MateKind::Revolute || m.kind == MateKind::Spherical) {
                const double span = m.limit_max - m.limit_min;
                if (span > 1e-3 && span < 350.0) {
                    const double s_wave = 0.5 - 0.5 * std::cos(anim_time_s * 2.2);
                    d = m.limit_min + span * s_wave;
                } else {
                    d = m.drive_value + anim_time_s * 180.0;
                }
            } else if (m.kind == MateKind::Prismatic || m.kind == MateKind::Cylindrical || m.kind == MateKind::Planar) {
                const double span = m.limit_max - m.limit_min;
                if (span > 1e-4) {
                    const double s_wave = 0.5 - 0.5 * std::cos(anim_time_s * 2.2);
                    d = m.limit_min + span * s_wave;
                }
                if (m.kind == MateKind::Cylindrical) {
                    d2 = m.secondary_value + anim_time_s * 240.0;
                }
            }
        }

        if (m.enforce_limits && m.kind != MateKind::Gear && m.kind != MateKind::RackPinion && m.kind != MateKind::Rigid) {
            const double span = m.limit_max - m.limit_min;
            if (span < 359.0 || m.kind == MateKind::Prismatic) {
                if (d < m.limit_min - 1e-6 || d > m.limit_max + 1e-6) {
                    violated[mi] = true;
                }
                d = std::clamp(d, m.limit_min, m.limit_max);
            }
        }
        eff_drive[mi] = d;
        eff_sec[mi] = d2;
        mate_scalar[m.id] = d;
    }

    // Propagate Gear and RackPinion couplings (multi-pass for chained couplings)
    for (int pass = 0; pass < 4; ++pass) {
        for (std::size_t mi = 0; mi < mates.size(); ++mi) {
            const auto &m = mates[mi];
            if (m.suppressed) continue;
            if (m.kind == MateKind::Gear) {
                const auto it = mate_scalar.find(m.coupled_mate_id);
                const double parent_deg = (it != mate_scalar.end()) ? it->second : 0.0;
                double d = m.gear_ratio * parent_deg + m.drive_value;
                if (m.enforce_limits && (m.limit_max - m.limit_min) < 359.0) {
                    if (d < m.limit_min - 1e-6 || d > m.limit_max + 1e-6) violated[mi] = true;
                    d = std::clamp(d, m.limit_min, m.limit_max);
                }
                eff_drive[mi] = d;
                mate_scalar[m.id] = d;
            } else if (m.kind == MateKind::RackPinion) {
                const auto it = mate_scalar.find(m.coupled_mate_id);
                const double parent_deg = (it != mate_scalar.end()) ? it->second : 0.0;
                const double rad = parent_deg * (kPi / 180.0);
                double slide_m = m.pitch_radius_m * rad + m.drive_value;
                if (m.enforce_limits && m.limit_max > m.limit_min) {
                    if (slide_m < m.limit_min - 1e-6 || slide_m > m.limit_max + 1e-6) violated[mi] = true;
                    slide_m = std::clamp(slide_m, m.limit_min, m.limit_max);
                }
                eff_drive[mi] = slide_m;
                mate_scalar[m.id] = slide_m;
            }
        }
    }

    auto expected_rel = [&](std::size_t mi) {
        const auto &m = mates[mi];
        const std::array<double, 3> axis_n = norm3(m.axis_local);
        std::array<double, 4> q_rel{1.0, 0.0, 0.0, 0.0};
        std::array<double, 3> slide_local{0.0, 0.0, 0.0};
        if (m.kind == MateKind::Revolute || m.kind == MateKind::Gear) {
            q_rel = quat_axis_deg(axis_n, eff_drive[mi]);
        } else if (m.kind == MateKind::Prismatic || m.kind == MateKind::RackPinion) {
            slide_local = {axis_n[0] * eff_drive[mi], axis_n[1] * eff_drive[mi], axis_n[2] * eff_drive[mi]};
        } else if (m.kind == MateKind::Cylindrical) {
            q_rel = quat_axis_deg(axis_n, eff_sec[mi]);
            slide_local = {axis_n[0] * eff_drive[mi], axis_n[1] * eff_drive[mi], axis_n[2] * eff_drive[mi]};
        } else if (m.kind == MateKind::Spherical) {
            const auto q1 = quat_axis_deg({0.0, 1.0, 0.0}, eff_drive[mi]);
            const auto q2 = quat_axis_deg({1.0, 0.0, 0.0}, eff_sec[mi]);
            q_rel = quat_mul(q1, q2);
        } else if (m.kind == MateKind::Planar) {
            slide_local = {eff_drive[mi], eff_sec[mi], 0.0};
        }
        return std::make_pair(q_rel, slide_local);
    };

    // Deterministic order-independent traversal sorted by canonical mate id
    std::vector<std::size_t> ordered_idx;
    ordered_idx.reserve(mates.size());
    for (std::size_t mi = 0; mi < mates.size(); ++mi) {
        if (!mates[mi].suppressed) ordered_idx.push_back(mi);
    }
    std::sort(ordered_idx.begin(), ordered_idx.end(), [&](std::size_t a, std::size_t b) {
        if (mates[a].id != mates[b].id) return mates[a].id < mates[b].id;
        return a < b;
    });

    // Topological SE(3) propagation across kinematic tree
    std::vector<bool> used_in_tree(mates.size(), false);
    std::map<std::pair<std::string, std::string>, std::string> edge_tree_mate;
    for (std::size_t pass = 0; pass < bodies.size() + 2; ++pass) {
        bool progressed = false;
        for (std::size_t mi : ordered_idx) {
            const auto &m = mates[mi];
            const auto itp = body_idx.find(m.parent_body);
            const auto itc = body_idx.find(m.child_body);
            if (itp == body_idx.end() || itc == body_idx.end()) continue;
            auto &parent_pose = sol.body_poses[itp->second];
            auto &child_pose = sol.body_poses[itc->second];
            if (!parent_pose.visited || child_pose.visited) continue;

            const std::array<double, 3> world_anchor_p = {
                parent_pose.world_pos_m[0] + quat_rot(parent_pose.quat_wxyz, m.anchor_parent_m)[0],
                parent_pose.world_pos_m[1] + quat_rot(parent_pose.quat_wxyz, m.anchor_parent_m)[1],
                parent_pose.world_pos_m[2] + quat_rot(parent_pose.quat_wxyz, m.anchor_parent_m)[2],
            };

            const auto [q_rel, slide_local] = expected_rel(mi);
            const std::array<double, 4> q_child = quat_mul(parent_pose.quat_wxyz, q_rel);
            const std::array<double, 3> slide_world = quat_rot(parent_pose.quat_wxyz, slide_local);
            const std::array<double, 3> child_anchor_world = quat_rot(q_child, m.anchor_child_m);
            child_pose.quat_wxyz = q_child;
            child_pose.world_pos_m = {
                world_anchor_p[0] + slide_world[0] - child_anchor_world[0],
                world_anchor_p[1] + slide_world[1] - child_anchor_world[1],
                world_anchor_p[2] + slide_world[2] - child_anchor_world[2],
            };
            child_pose.visited = true;
            used_in_tree[mi] = true;
            edge_tree_mate[{m.parent_body, m.child_body}] = m.id;
            progressed = true;
        }
        if (!progressed) break;
    }

    // Check disconnected bodies and closing-loop mate residuals
    for (const auto &bp : sol.body_poses) {
        if (!bp.visited) {
            ++sol.disconnected_body_count;
            sol.disconnected_bodies.push_back(bp.body_id);
        }
    }
    std::set<std::string> inconsistent_set;
    for (std::size_t mi : ordered_idx) {
        const auto &m = mates[mi];
        if (used_in_tree[mi]) continue;
        const auto itp = body_idx.find(m.parent_body);
        const auto itc = body_idx.find(m.child_body);
        if (itp == body_idx.end() || itc == body_idx.end()) {
            sol.has_inconsistent_loop = true;
            inconsistent_set.insert(m.id);
            continue;
        }
        const auto &pp = sol.body_poses[itp->second];
        const auto &cp = sol.body_poses[itc->second];
        if (!pp.visited || !cp.visited) continue;
        const auto [q_rel_exp, slide_exp] = expected_rel(mi);
        const auto ap = quat_rot(pp.quat_wxyz, m.anchor_parent_m);
        const auto sw_exp = quat_rot(pp.quat_wxyz, slide_exp);
        const auto ac = quat_rot(cp.quat_wxyz, m.anchor_child_m);
        const double ex = (pp.world_pos_m[0] + ap[0] + sw_exp[0]) - (cp.world_pos_m[0] + ac[0]);
        const double ey = (pp.world_pos_m[1] + ap[1] + sw_exp[1]) - (cp.world_pos_m[1] + ac[1]);
        const double ez = (pp.world_pos_m[2] + ap[2] + sw_exp[2]) - (cp.world_pos_m[2] + ac[2]);
        double residual_mm = std::sqrt(ex * ex + ey * ey + ez * ez) * 1000.0;
        if (m.kind == MateKind::Prismatic || m.kind == MateKind::Cylindrical || m.kind == MateKind::RackPinion) {
            const auto ax = norm3(quat_rot(pp.quat_wxyz, norm3(m.axis_local)));
            const double proj = ex * ax[0] + ey * ax[1] + ez * ax[2];
            const double px = ex - proj * ax[0], py = ey - proj * ax[1], pz = ez - proj * ax[2];
            double perp_mm = std::sqrt(px * px + py * py + pz * pz) * 1000.0;
            if (std::abs(m.drive_value) > 1e-9) {
                residual_mm = std::max(perp_mm, residual_mm);
            } else {
                residual_mm = perp_mm;
            }
        }
        sol.max_loop_error_mm = std::max(sol.max_loop_error_mm, residual_mm);

        const auto q_target = quat_mul(pp.quat_wxyz, q_rel_exp);
        const double rot_err_deg = quat_angle_error_deg(cp.quat_wxyz, q_target);
        sol.max_rot_error_deg = std::max(sol.max_rot_error_deg, rot_err_deg);
        const bool rot_conflict = rot_err_deg > 0.5;
        if (residual_mm > 0.5 || rot_conflict) {
            sol.has_inconsistent_loop = true;
            inconsistent_set.insert(m.id);
            if (auto it_e = edge_tree_mate.find({m.parent_body, m.child_body}); it_e != edge_tree_mate.end()) {
                inconsistent_set.insert(it_e->second);
            } else if (auto it_er = edge_tree_mate.find({m.child_body, m.parent_body}); it_er != edge_tree_mate.end()) {
                inconsistent_set.insert(it_er->second);
            }
        }
    }
    sol.inconsistent_mate_ids.assign(inconsistent_set.begin(), inconsistent_set.end());

    // Build Jacobian for independent mobility DOF & detect redundant constraints
    std::map<std::string, int> col_map;
    int n_cols = 0;
    for (std::size_t mi = 0; mi < mates.size(); ++mi) {
        const auto &m = mates[mi];
        if (m.suppressed) continue;
        for (const std::string &bid : {m.parent_body, m.child_body}) {
            const auto itb = body_idx.find(bid);
            if (itb != body_idx.end() && !bodies[itb->second].grounded && !col_map.contains(bid)) {
                col_map[bid] = n_cols;
                n_cols += 6;
            }
        }
    }
    const int connected_free_cols = n_cols;
    // Include ALL non-grounded unconstrained bodies (each carries 6 free rigid-body DoFs)
    for (const auto &b : bodies) {
        if (!b.grounded && !col_map.contains(b.id)) {
            col_map[b.id] = n_cols;
            n_cols += 6;
        }
    }
    const int disconnected_free_dof = std::max(0, n_cols - connected_free_cols);
    std::vector<std::vector<double>> jac_rows;
    auto add_body_twist_row = [&](const std::string &p_id, const std::string &c_id,
                                  const std::array<double, 6> &rp, const std::array<double, 6> &rc) {
        if (n_cols == 0) return;
        std::vector<double> row(static_cast<std::size_t>(n_cols), 0.0);
        if (const auto itc = col_map.find(c_id); itc != col_map.end()) {
            for (int k = 0; k < 6; ++k) row[itc->second + k] += rc[k];
        }
        if (const auto itp = col_map.find(p_id); itp != col_map.end()) {
            for (int k = 0; k < 6; ++k) row[itp->second + k] -= rp[k];
        }
        jac_rows.push_back(std::move(row));
    };
    auto add_trans_row = [&](const std::string &p_id, const std::string &c_id,
                             const std::array<double, 3> &wj, const std::array<double, 3> &dw) {
        const auto itp = body_idx.find(p_id);
        const auto itc = body_idx.find(c_id);
        const std::array<double, 3> ppos = (itp != body_idx.end()) ? sol.body_poses[itp->second].world_pos_m : std::array<double, 3>{0, 0, 0};
        const std::array<double, 3> cpos = (itc != body_idx.end()) ? sol.body_poses[itc->second].world_pos_m : std::array<double, 3>{0, 0, 0};
        const auto rxd_p = cross3({wj[0] - ppos[0], wj[1] - ppos[1], wj[2] - ppos[2]}, dw);
        const auto rxd_c = cross3({wj[0] - cpos[0], wj[1] - cpos[1], wj[2] - cpos[2]}, dw);
        add_body_twist_row(p_id, c_id, {dw[0], dw[1], dw[2], rxd_p[0], rxd_p[1], rxd_p[2]},
                           {dw[0], dw[1], dw[2], rxd_c[0], rxd_c[1], rxd_c[2]});
    };
    auto add_rot_row = [&](const std::string &p_id, const std::string &c_id, const std::array<double, 3> &dw) {
        add_body_twist_row(p_id, c_id, {0, 0, 0, dw[0], dw[1], dw[2]}, {0, 0, 0, dw[0], dw[1], dw[2]});
    };

    std::map<std::string, const MechanicalMateSpec *> mate_by_id;
    for (const auto &m : mates) {
        if (!m.suppressed) mate_by_id[m.id] = &m;
    }

    // Build mate states, DOF count, reaction forces & bearing/fastener safety
    for (std::size_t mi = 0; mi < mates.size(); ++mi) {
        const auto &m = mates[mi];
        if (m.suppressed) continue;
        ++sol.active_mates;
        sol.nominal_joint_axis_sum += free_dof_for_mate(m.kind);
        if (violated[mi]) sol.any_limit_violated = true;

        if (body_idx.contains(m.parent_body) && body_idx.contains(m.child_body)) {
            const auto &pp = sol.body_poses[body_idx[m.parent_body]];
            const auto wa = quat_rot(pp.quat_wxyz, m.anchor_parent_m);
            const std::array<double, 3> wj{pp.world_pos_m[0] + wa[0], pp.world_pos_m[1] + wa[1], pp.world_pos_m[2] + wa[2]};
            std::array<double, 3> aw, uw, vw;
            orthonormal_basis_from_axis(quat_rot(pp.quat_wxyz, norm3(m.axis_local)), aw, uw, vw);
            if (m.kind == MateKind::Rigid) {
                for (const auto &dv : std::array<std::array<double, 3>, 3>{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}}) {
                    add_trans_row(m.parent_body, m.child_body, wj, dv);
                    add_rot_row(m.parent_body, m.child_body, dv);
                }
            } else if (m.kind == MateKind::Revolute) {
                for (const auto &dv : std::array<std::array<double, 3>, 3>{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}}) {
                    add_trans_row(m.parent_body, m.child_body, wj, dv);
                }
                add_rot_row(m.parent_body, m.child_body, uw);
                add_rot_row(m.parent_body, m.child_body, vw);
            } else if (m.kind == MateKind::Prismatic) {
                add_trans_row(m.parent_body, m.child_body, wj, uw);
                add_trans_row(m.parent_body, m.child_body, wj, vw);
                for (const auto &dv : std::array<std::array<double, 3>, 3>{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}}) {
                    add_rot_row(m.parent_body, m.child_body, dv);
                }
            } else if (m.kind == MateKind::Cylindrical) {
                add_trans_row(m.parent_body, m.child_body, wj, uw);
                add_trans_row(m.parent_body, m.child_body, wj, vw);
                add_rot_row(m.parent_body, m.child_body, uw);
                add_rot_row(m.parent_body, m.child_body, vw);
            } else if (m.kind == MateKind::Spherical) {
                for (const auto &dv : std::array<std::array<double, 3>, 3>{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}}) {
                    add_trans_row(m.parent_body, m.child_body, wj, dv);
                }
            } else if (m.kind == MateKind::Planar) {
                add_trans_row(m.parent_body, m.child_body, wj, aw);
                add_rot_row(m.parent_body, m.child_body, uw);
                add_rot_row(m.parent_body, m.child_body, vw);
            } else if (m.kind == MateKind::Gear || m.kind == MateKind::RackPinion) {
                if (m.kind == MateKind::Gear) {
                    for (const auto &dv : std::array<std::array<double, 3>, 3>{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}}) {
                        add_trans_row(m.parent_body, m.child_body, wj, dv);
                    }
                    add_rot_row(m.parent_body, m.child_body, uw);
                    add_rot_row(m.parent_body, m.child_body, vw);
                } else {
                    add_trans_row(m.parent_body, m.child_body, wj, uw);
                    add_trans_row(m.parent_body, m.child_body, wj, vw);
                    for (const auto &dv : std::array<std::array<double, 3>, 3>{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}}) {
                        add_rot_row(m.parent_body, m.child_body, dv);
                    }
                }
                if (const auto itcm = mate_by_id.find(m.coupled_mate_id); itcm != mate_by_id.end() && n_cols > 0) {
                    const auto *cm = itcm->second;
                    std::array<double, 4> cpq{1, 0, 0, 0};
                    if (const auto itcp = body_idx.find(cm->parent_body); itcp != body_idx.end()) {
                        cpq = sol.body_poses[itcp->second].quat_wxyz;
                    }
                    const auto cax = norm3(quat_rot(cpq, norm3(cm->axis_local)));
                    std::vector<double> row(static_cast<std::size_t>(n_cols), 0.0);
                    if (m.kind == MateKind::Gear) {
                        if (const auto itc = col_map.find(m.child_body); itc != col_map.end())
                            for (int k = 0; k < 3; ++k) row[itc->second + 3 + k] += aw[k];
                        if (const auto itp = col_map.find(m.parent_body); itp != col_map.end())
                            for (int k = 0; k < 3; ++k) row[itp->second + 3 + k] -= aw[k];
                        if (const auto itcc = col_map.find(cm->child_body); itcc != col_map.end())
                            for (int k = 0; k < 3; ++k) row[itcc->second + 3 + k] -= m.gear_ratio * cax[k];
                        if (const auto itcp2 = col_map.find(cm->parent_body); itcp2 != col_map.end())
                            for (int k = 0; k < 3; ++k) row[itcp2->second + 3 + k] += m.gear_ratio * cax[k];
                    } else {
                        if (const auto itc = col_map.find(m.child_body); itc != col_map.end())
                            for (int k = 0; k < 3; ++k) row[itc->second + k] += aw[k];
                        if (const auto itp = col_map.find(m.parent_body); itp != col_map.end())
                            for (int k = 0; k < 3; ++k) row[itp->second + k] -= aw[k];
                        if (const auto itcc = col_map.find(cm->child_body); itcc != col_map.end())
                            for (int k = 0; k < 3; ++k) row[itcc->second + 3 + k] -= m.pitch_radius_m * cax[k];
                        if (const auto itcp2 = col_map.find(cm->parent_body); itcp2 != col_map.end())
                            for (int k = 0; k < 3; ++k) row[itcp2->second + 3 + k] += m.pitch_radius_m * cax[k];
                    }
                    jac_rows.push_back(std::move(row));
                }
            }
        }

        SolvedMateState st;
        st.mate_id = m.id;
        st.kind = m.kind;
        st.effective_drive = eff_drive[mi];
        st.effective_secondary = eff_sec[mi];
        st.limit_violated = violated[mi];
        st.free_dof = free_dof_for_mate(m.kind);

        double child_mass = 0.25;
        const auto itc = body_idx.find(m.child_body);
        if (itc != body_idx.end()) {
            child_mass = bodies[itc->second].mass_kg;
        }
        const auto itp = body_idx.find(m.parent_body);
        if (itp != body_idx.end()) {
            const auto &pp = sol.body_poses[itp->second];
            const auto wa = quat_rot(pp.quat_wxyz, m.anchor_parent_m);
            st.joint_world_pos_m = {pp.world_pos_m[0] + wa[0], pp.world_pos_m[1] + wa[1], pp.world_pos_m[2] + wa[2]};
            st.joint_world_axis = norm3(quat_rot(pp.quat_wxyz, m.axis_local));
        }

        st.reaction_loads_available = false;
        st.reaction_model_status = "UNAVAILABLE_KINEMATIC_ONLY";
        st.reaction_force_n = std::numeric_limits<double>::quiet_NaN();
        st.reaction_torque_nm = std::numeric_limits<double>::quiet_NaN();
        st.joint_fos = std::numeric_limits<double>::quiet_NaN();
        (void)child_mass;
        (void)external_load_scale;
        sol.mate_states.push_back(std::move(st));
    }

    // Multi-body AABB separation / interference scan across non-mated body pairs
    std::map<std::pair<std::string, std::string>, bool> adj;
    for (const auto &m : mates) {
        if (m.suppressed) continue;
        adj[{m.parent_body, m.child_body}] = true;
        adj[{m.child_body, m.parent_body}] = true;
    }
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        if (!bodies[i].collision_enabled) continue;
        for (std::size_t j = i + 1; j < bodies.size(); ++j) {
            if (!bodies[j].collision_enabled) continue;
            if (adj.contains({bodies[i].id, bodies[j].id})) continue;
            const double max_sep = obb_sat_separation_m(
                sol.body_poses[i].world_pos_m, sol.body_poses[i].quat_wxyz, bodies[i].half_extents_m,
                sol.body_poses[j].world_pos_m, sol.body_poses[j].quat_wxyz, bodies[j].half_extents_m);
            sol.min_clearance_mm = std::min(sol.min_clearance_mm, max_sep * 1000.0);
            if (max_sep < -0.002) { // > 2 mm SAT OBB overlap
                sol.any_interference = true;
                sol.interference_pairs.emplace_back(bodies[i].id, bodies[j].id);
            }
        }
    }

    double l_char = 0.0;
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        const auto &wp = sol.body_poses[i].world_pos_m;
        l_char = std::max(l_char, std::sqrt(wp[0] * wp[0] + wp[1] * wp[1] + wp[2] * wp[2]));
        const auto &he = bodies[i].half_extents_m;
        l_char = std::max(l_char, std::sqrt(he[0] * he[0] + he[1] * he[1] + he[2] * he[2]));
    }
    for (const auto &m : mates) {
        if (m.suppressed) continue;
        l_char = std::max(l_char, std::sqrt(m.anchor_parent_m[0]*m.anchor_parent_m[0] + m.anchor_parent_m[1]*m.anchor_parent_m[1] + m.anchor_parent_m[2]*m.anchor_parent_m[2]));
        l_char = std::max(l_char, std::sqrt(m.anchor_child_m[0]*m.anchor_child_m[0] + m.anchor_child_m[1]*m.anchor_child_m[1] + m.anchor_child_m[2]*m.anchor_child_m[2]));
    }
    if (l_char <= 1e-15) l_char = 1.0;

    const int n_jac_rows = static_cast<int>(jac_rows.size());
    const auto rank_res = matrix_numerical_rank_scaled(jac_rows, n_cols, l_char);
    const int jac_rank = rank_res.rank;
    sol.characteristic_scale_m = l_char;
    sol.near_singular_constraint = rank_res.near_singular;
    sol.min_singular_pivot = rank_res.min_pivot;
    sol.mechanism_dof = std::max(0, connected_free_cols - jac_rank);
    sol.disconnected_free_dof = disconnected_free_dof;
    sol.independent_dof = sol.mechanism_dof + sol.disconnected_free_dof;
    sol.redundant_constraints = std::max(0, n_jac_rows - jac_rank);
    sol.total_free_dof = sol.independent_dof;

    sol.swept_min_clearance_mm = sol.min_clearance_mm;
    sol.swept_interference = sol.any_interference;
    sol.valid = !sol.has_inconsistent_loop && (sol.disconnected_body_count == 0 || mates.empty());
    sol.summary = "Mates: " + std::to_string(sol.active_mates) + " | Indep DoF: " + std::to_string(sol.total_free_dof) +
                  (sol.redundant_constraints > 0 ? (" | Redundant Constr: " + std::to_string(sol.redundant_constraints)) : "") +
                  (sol.any_limit_violated ? " | LIMIT BREACH" : " | Limits OK") +
                  (sol.any_interference ? " | INTERFERENCE" : "") +
                  (sol.has_inconsistent_loop ? " | INCONSISTENT LOOP" : "") +
                  (sol.disconnected_body_count > 0 ? " | DISCONNECTED SUBASSEMBLY" : "");
    return sol;
}

} // namespace

const char *mate_kind_name(MateKind kind) {
    switch (kind) {
    case MateKind::Rigid: return "Rigid";
    case MateKind::Revolute: return "Revolute";
    case MateKind::Prismatic: return "Prismatic";
    case MateKind::Cylindrical: return "Cylindrical";
    case MateKind::Spherical: return "Spherical";
    case MateKind::Gear: return "Gear";
    case MateKind::RackPinion: return "Rack & Pinion";
    case MateKind::Planar: return "Planar";
    }
    return "Rigid";
}

MechanicalMatesSolution solve_mechanical_mates(
    const std::vector<RigidBodyNode> &bodies,
    const std::vector<MechanicalMateSpec> &mates,
    bool animate,
    double anim_time_s,
    double external_load_scale,
    const ClosedLoopTarget *loop_closure) {
    for (const auto &mate : mates) {
        if (mate.suppressed) continue;
        const auto &axis = mate.axis_local;
        const double norm = std::hypot(axis[0], axis[1], axis[2]);
        if (!std::isfinite(norm) || norm <= 1e-12) {
            MechanicalMatesSolution invalid;
            invalid.summary = "Invalid axis_local on mate " + mate.id + ": expected a finite nonzero direction";
            return invalid;
        }
    }
    std::string override_id;
    double override_val = 0.0;
    double loop_err_mm = 0.0;

    if (loop_closure && loop_closure->active && !loop_closure->driver_mate_id.empty()) {
        // Closed-loop 1D Gauss-Newton refinement for 4-bar / pushrod closure
        for (const auto &m : mates) {
            if (m.id == loop_closure->driver_mate_id) {
                override_id = m.id;
                override_val = m.drive_value;
                break;
            }
        }
        auto eval_err = [&](double d_val) -> double {
            const auto fk = run_fk_pass(bodies, mates, false, 0.0, external_load_scale, override_id, d_val);
            for (const auto &bp : fk.body_poses) {
                if (bp.body_id == loop_closure->tip_body_id) {
                    const auto tip_off = quat_rot(bp.quat_wxyz, loop_closure->tip_local_offset_m);
                    const double dx = (bp.world_pos_m[0] + tip_off[0]) - loop_closure->target_world_m[0];
                    const double dy = (bp.world_pos_m[1] + tip_off[1]) - loop_closure->target_world_m[1];
                    const double dz = (bp.world_pos_m[2] + tip_off[2]) - loop_closure->target_world_m[2];
                    return std::sqrt(dx * dx + dy * dy + dz * dz);
                }
            }
            return 1e6;
        };
        if (!override_id.empty()) {
            double x = override_val;
            for (int iter = 0; iter < 18; ++iter) {
                const double e0 = eval_err(x);
                if (e0 < 1e-5) break;
                const double step = 0.25;
                const double ep = eval_err(x + step);
                const double em = eval_err(x - step);
                double best_x = x;
                double best_e = e0;
                // Coarse-to-fine coordinate &secant step
                const double g = (ep - em) / (2.0 * step);
                if (std::abs(g) > 1e-7) {
                    const double cand = std::clamp(x - std::clamp(e0 / g, -15.0, 15.0), -180.0, 180.0);
                    const double ec = eval_err(cand);
                    if (ec < best_e) { best_e = ec; best_x = cand; }
                }
                for (double delta : {-4.0, -1.0, -0.25, 0.25, 1.0, 4.0}) {
                    const double ec = eval_err(x + delta);
                    if (ec < best_e) { best_e = ec; best_x = x + delta; }
                }
                x = best_x;
                if (std::abs(e0 - best_e) < 1e-6) break;
            }
            override_val = x;
            loop_err_mm = eval_err(override_val) * 1000.0;
        }
    }

    auto out = run_fk_pass(bodies, mates, animate && override_id.empty(), anim_time_s,
                           external_load_scale, override_id, override_val);
    out.max_loop_error_mm = std::max(out.max_loop_error_mm, loop_err_mm);
    // Dynamic travel-sweep clearance envelope across animated joint limits
    double swept_min_mm = out.min_clearance_mm;
    bool swept_hit = out.any_interference;
    bool has_moving = false;
    for (const auto &m : mates) {
        if (!m.suppressed && m.kind != MateKind::Rigid && m.kind != MateKind::Gear && m.kind != MateKind::RackPinion) {
            has_moving = true;
            break;
        }
    }
    if (has_moving && bodies.size() >= 2 && bodies.size() <= 48) {
        for (int s = 0; s < 5; ++s) {
            const double t_probe = static_cast<double>(s) * (3.14159265358979323846 / (2.2 * 4.0));
            const auto probe = run_fk_pass(bodies, mates, true, t_probe, external_load_scale, "", 0.0);
            swept_min_mm = std::min(swept_min_mm, probe.min_clearance_mm);
            swept_hit = swept_hit || probe.any_interference;
        }
    }
    out.swept_min_clearance_mm = swept_min_mm;
    out.swept_interference = swept_hit;
    return out;
}

} // namespace lab
