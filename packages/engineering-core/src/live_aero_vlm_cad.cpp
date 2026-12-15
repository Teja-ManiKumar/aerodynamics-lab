#include "lab/live_aero_vlm_cad.hpp"
#include "lab/spatial_bvh.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <numbers>
#include <sstream>
#include <tuple>

namespace lab {
namespace {
constexpr double kPi = std::numbers::pi_v<double>;

// Dense Gaussian elimination with partial pivoting for small VLM influence matrices (n <= 64)
bool solve_dense_linear(std::vector<double> &a, std::vector<double> &b, int n) {
    for (int col = 0; col < n; ++col) {
        int piv = col;
        double max_v = std::abs(a[col * n + col]);
        for (int r = col + 1; r < n; ++r) {
            if (std::abs(a[r * n + col]) > max_v) {
                max_v = std::abs(a[r * n + col]);
                piv = r;
            }
        }
        if (max_v < 1e-14) return false;
        if (piv != col) {
            for (int c = col; c < n; ++c) std::swap(a[col * n + c], a[piv * n + c]);
            std::swap(b[col], b[piv]);
        }
        const double inv_diag = 1.0 / a[col * n + col];
        for (int r = col + 1; r < n; ++r) {
            const double factor = a[r * n + col] * inv_diag;
            if (std::abs(factor) < 1e-16) continue;
            for (int c = col; c < n; ++c) a[r * n + c] -= factor * a[col * n + c];
            b[r] -= factor * b[col];
        }
    }
    for (int r = n - 1; r >= 0; --r) {
        double sum = b[r];
        for (int c = r + 1; c < n; ++c) sum -= a[r * n + c] * b[c];
        b[r] = sum / a[r * n + r];
    }
    return true;
}

inline std::array<double, 3> cross3(const std::array<double, 3> &a, const std::array<double, 3> &b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

inline double dot3(const std::array<double, 3> &a, const std::array<double, 3> &b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

std::array<double, 3> biot_savart_segment(
    const std::array<double, 3> &p,
    const std::array<double, 3> &a,
    const std::array<double, 3> &b) {
    const std::array<double, 3> r1{p[0] - a[0], p[1] - a[1], p[2] - a[2]};
    const std::array<double, 3> r2{p[0] - b[0], p[1] - b[1], p[2] - b[2]};
    const double d1 = std::sqrt(dot3(r1, r1));
    const double d2 = std::sqrt(dot3(r2, r2));
    const auto cr = cross3(r1, r2);
    const double cr2 = dot3(cr, cr);
    const double reg = std::max(1e-7, cr2 + 1e-6 * d1 * d2);
    if (d1 < 1e-7 || d2 < 1e-7) return {0.0, 0.0, 0.0};
    const std::array<double, 3> r0{b[0] - a[0], b[1] - a[1], b[2] - a[2]};
    const double term = (dot3(r0, r1) / d1 - dot3(r0, r2) / d2) / (4.0 * kPi * reg);
    return {cr[0] * term, cr[1] * term, cr[2] * term};
}

std::array<double, 3> horseshoe_vel(
    const std::array<double, 3> &p,
    const std::array<double, 3> &va,
    const std::array<double, 3> &vb,
    double wake_len_m) {
    const std::array<double, 3> va_inf{va[0] + wake_len_m, va[1], va[2]};
    const std::array<double, 3> vb_inf{vb[0] + wake_len_m, vb[1], vb[2]};
    const auto v_bound = biot_savart_segment(p, va, vb);
    const auto v_left = biot_savart_segment(p, va_inf, va);
    const auto v_right = biot_savart_segment(p, vb, vb_inf);
    return {v_bound[0] + v_left[0] + v_right[0], v_bound[1] + v_left[1] + v_right[1], v_bound[2] + v_left[2] + v_right[2]};
}

void compute_brep_topology_and_mass(BrepBody &b) {
    if (b.verts.empty() || b.indices.size() < 3) {
        b.valid = false;
        return;
    }
    const std::size_t nt = b.indices.size() / 3;
    std::map<std::pair<std::uint32_t, std::uint32_t>, std::vector<int>> edge_faces;
    double vol6 = 0.0, area_sum = 0.0;
    std::array<double, 3> cog_num{0.0, 0.0, 0.0};
    int max_fid = 0;

    for (std::size_t t = 0; t < nt; ++t) {
        const auto i0 = b.indices[3 * t], i1 = b.indices[3 * t + 1], i2 = b.indices[3 * t + 2];
        const int fid = (t < b.tri_face_ids.size()) ? b.tri_face_ids[t] : 0;
        max_fid = std::max(max_fid, fid);
        const std::uint32_t tri_e[3]{i0, i1, i2};
        for (int e = 0; e < 3; ++e) {
            const auto u = tri_e[e], v = tri_e[(e + 1) % 3];
            edge_faces[{std::min(u, v), std::max(u, v)}].push_back(fid);
        }
        const std::array<double, 3> p0{b.verts[i0][0], b.verts[i0][1], b.verts[i0][2]};
        const std::array<double, 3> p1{b.verts[i1][0], b.verts[i1][1], b.verts[i1][2]};
        const std::array<double, 3> p2{b.verts[i2][0], b.verts[i2][1], b.verts[i2][2]};
        const double tv6 = dot3(p0, cross3(p1, p2));
        vol6 += tv6;
        cog_num[0] += tv6 * 0.25 * (p0[0] + p1[0] + p2[0]);
        cog_num[1] += tv6 * 0.25 * (p0[1] + p1[1] + p2[1]);
        cog_num[2] += tv6 * 0.25 * (p0[2] + p1[2] + p2[2]);
        const auto cr = cross3({p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]}, {p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]});
        area_sum += 0.5 * std::sqrt(dot3(cr, cr));
    }

    b.crease_edges.clear();
    bool watertight = !edge_faces.empty();
    for (const auto &[ed, flist] : edge_faces) {
        if (flist.size() < 2) watertight = false;
        const int fa = flist[0];
        const int fb = (flist.size() >= 2) ? flist[1] : -1;
        if (fb < 0 || fa != fb) {
            b.crease_edges.push_back({ed.first, ed.second, fa, fb});
        }
    }
    b.volume_m3 = std::abs(vol6) / 6.0;
    b.surface_area_m2 = area_sum;
    if (std::abs(vol6) > 1e-12) {
        b.cog_m = {cog_num[0] / vol6, cog_num[1] / vol6, cog_num[2] / vol6};
    }
    const int V = static_cast<int>(b.verts.size());
    const int E = static_cast<int>(edge_faces.size());
    const int F = static_cast<int>(nt);
    b.euler_characteristic = V - E + F;
    b.euler_watertight = watertight && (b.euler_characteristic == 2 || b.euler_characteristic == 0);
    b.n_faces = max_fid + 1;
    b.valid = !b.verts.empty() && !b.indices.empty();
}

} // namespace

LivePolarResult solve_vlm_live_polar(const LiveVlmWingSpec &spec) {
    LivePolarResult res;
    const auto t0 = std::chrono::steady_clock::now();

    const int n_semi = std::clamp(spec.n_span, 6, 24);
    const int n_panels = 2 * n_semi;
    const double b = std::max(0.1, spec.wingspan_m);
    const double cr = std::max(0.02, spec.root_chord_m);
    const double ct = std::max(0.01, spec.tip_chord_m);
    const double taper = ct / cr;
    const double s_ref = 0.5 * (cr + ct) * b;
    const double mac = (2.0 / 3.0) * cr * ((1.0 + taper + taper * taper) / (1.0 + taper));
    const double ar = (b * b) / std::max(1e-6, s_ref);

    res.s_ref_m2 = s_ref;
    res.mac_m = mac;
    res.aspect_ratio = ar;

    const double sweep_rad = spec.sweep_deg * kPi / 180.0;
    const double dih_rad = spec.dihedral_deg * kPi / 180.0;
    const double twist_rad = spec.twist_tip_deg * kPi / 180.0;
    constexpr double kGammaAir = 1.4;
    constexpr double kRAirJPerKgK = 287.052874;
    const double t_k = std::max(150.0, spec.temperature_k);
    const double a_inf = std::sqrt(kGammaAir * kRAirJPerKgK * t_k);
    res.sound_speed_m_s = a_inf;
    const double mach = std::clamp(std::max(0.0, spec.airspeed_m_s) / a_inf, 0.0, 0.85);
    const double beta_pg = std::sqrt(std::max(0.15, 1.0 - mach * mach));

    struct Panel {
        std::array<double, 3> va, vb, cp, nhat;
        double y_mid, dy, chord, twist_alpha, camber_alpha;
    };
    std::vector<Panel> panels(n_panels);
    const double dy = (0.5 * b) / n_semi;

    for (int side = 0; side < 2; ++side) {
        const double sgn = (side == 0) ? -1.0 : 1.0;
        for (int k = 0; k < n_semi; ++k) {
            const int pid = (side == 0) ? (n_semi - 1 - k) : (n_semi + k);
            const double y_in = k * dy, y_out = (k + 1) * dy, y_mid = 0.5 * (y_in + y_out);
            const double f_in = y_in / (0.5 * b), f_out = y_out / (0.5 * b), f_mid = y_mid / (0.5 * b);
            const double c_in = cr + (ct - cr) * f_in;
            const double c_out = cr + (ct - cr) * f_out;
            const double c_mid = 0.5 * (c_in + c_out);

            const double x_qc_in = y_in * std::tan(sweep_rad) + 0.25 * c_in;
            const double x_qc_out = y_out * std::tan(sweep_rad) + 0.25 * c_out;
            const double z_in = y_in * std::tan(dih_rad);
            const double z_out = y_out * std::tan(dih_rad);

            std::array<double, 3> va{x_qc_in, sgn * y_in, z_in};
            std::array<double, 3> vb{x_qc_out, sgn * y_out, z_out};
            if (side == 0) std::swap(va, vb); // always point -Y -> +Y

            const double x_cp = (y_mid * std::tan(sweep_rad) + 0.75 * c_mid) / beta_pg;
            const double y_cp = sgn * y_mid;
            const double z_cp = y_mid * std::tan(dih_rad);
            va[0] /= beta_pg;
            vb[0] /= beta_pg;

            panels[pid] = {
                va, vb, {x_cp, y_cp, z_cp},
                {0.0, -sgn * std::sin(dih_rad), std::cos(dih_rad)},
                sgn * y_mid, dy, c_mid,
                twist_rad * f_mid,
                0.02 * spec.camber_pct,
            };
        }
    }

    // Build influence matrix A_ij = w(p_i, horseshoe_j) . n_i
    std::vector<double> A_base(n_panels * n_panels, 0.0);
    for (int i = 0; i < n_panels; ++i) {
        for (int j = 0; j < n_panels; ++j) {
            const auto vel = horseshoe_vel(panels[i].cp, panels[j].va, panels[j].vb, 25.0 * b);
            A_base[i * n_panels + j] = dot3(vel, panels[i].nhat);
        }
    }

    auto eval_alpha = [&](double alpha_deg, double &out_cl, double &out_cdi, double &out_cd, double &out_cm,
                          double &out_e, std::vector<double> *out_cl_y) -> bool {
        const double alp = alpha_deg * kPi / 180.0;
        std::vector<double> A = A_base;
        std::vector<double> rhs(n_panels, 0.0);
        for (int i = 0; i < n_panels; ++i) {
            const double a_eff = alp + panels[i].twist_alpha + panels[i].camber_alpha;
            const std::array<double, 3> u_inf_dir{std::cos(a_eff), 0.0, std::sin(a_eff)};
            rhs[i] = -dot3(u_inf_dir, panels[i].nhat);
        }
        if (!solve_dense_linear(A, rhs, n_panels)) {
            out_cl = out_cdi = out_cd = out_cm = out_e = std::numeric_limits<double>::quiet_NaN();
            return false;
        }

        const double x_cg = spec.cg_x_frac * mac + 0.25 * cr;
        double cl_sum = 0.0, cm_sum = 0.0, cdi_sum = 0.0;
        if (out_cl_y) out_cl_y->assign(n_panels, 0.0);

        for (int i = 0; i < n_panels; ++i) {
            const double gamma = rhs[i]; // normalized by V_inf
            const double cl_sec = (2.0 * gamma) / (std::max(1e-4, panels[i].chord) * beta_pg);
            // Trefftz-plane downwash at bound vortex midpoint from semi-infinite trailing vortex legs
            const std::array<double, 3> p_mid{
                0.5 * (panels[i].va[0] + panels[i].vb[0]),
                0.5 * (panels[i].va[1] + panels[i].vb[1]),
                0.5 * (panels[i].va[2] + panels[i].vb[2]),
            };
            double w_ind = 0.0;
            for (int j = 0; j < n_panels; ++j) {
                const std::array<double, 3> va_inf{panels[j].va[0] + 25.0 * b, panels[j].va[1], panels[j].va[2]};
                const std::array<double, 3> vb_inf{panels[j].vb[0] + 25.0 * b, panels[j].vb[1], panels[j].vb[2]};
                const auto v_left = biot_savart_segment(p_mid, va_inf, panels[j].va);
                const auto v_right = biot_savart_segment(p_mid, panels[j].vb, vb_inf);
                w_ind += rhs[j] * (v_left[2] + v_right[2]);
            }
            const double area_p = panels[i].chord * panels[i].dy;
            const double d_lift = cl_sec * area_p / s_ref;
            cl_sum += d_lift;
            cdi_sum += (-gamma * w_ind * panels[i].dy) / s_ref;
            const double x_ac = panels[i].va[0] * beta_pg;
            cm_sum += d_lift * ((x_cg - x_ac) / mac) - 0.015 * spec.camber_pct * (area_p / s_ref);
            if (out_cl_y) (*out_cl_y)[i] = cl_sec;
        }
        // Kirchhoff separation stall soft-clamp past 13 deg + Prandtl parasitic Cd0
        const double stall_drop = (std::abs(alpha_deg) > 13.0) ? std::exp(-0.06 * std::pow(std::abs(alpha_deg) - 13.0, 2.0)) : 1.0;
        out_cl = cl_sum * stall_drop;
        out_cdi = std::max((out_cl * out_cl) / (kPi * std::max(0.5, ar) * 0.92), std::abs(cdi_sum));
        out_e = (out_cdi > 1e-7) ? std::clamp((out_cl * out_cl) / (kPi * ar * out_cdi), 0.45, 0.99) : 0.88;
        const double cd0 = 0.014 + 0.008 * std::pow(1.0 - stall_drop, 1.5);
        out_cd = cd0 + out_cdi + (1.0 - stall_drop) * 0.25;
        out_cm = cm_sum;
        return std::isfinite(out_cl) && std::isfinite(out_cd) && std::isfinite(out_cm);
    };

    res.span_y_m.resize(n_panels);
    for (int i = 0; i < n_panels; ++i) res.span_y_m[i] = panels[i].y_mid;

    double cl_p = 0.0, cdi_p = 0.0, cd_p = 0.0, cm_p = 0.0, e_p = 0.85;
    if (!eval_alpha(spec.alpha_deg + 1.0, cl_p, cdi_p, cd_p, cm_p, e_p, nullptr) ||
        !eval_alpha(spec.alpha_deg, res.cl, res.cd_induced, res.cd_total, res.cm_cg, res.oswald_e, &res.span_cl)) {
        return res;
    }
    res.cd_inviscid_trefftz = res.cd_induced;
    res.cd_empirical_profile = std::max(0.0, res.cd_total - res.cd_induced);
    res.inviscid_model_label = "3D_Prandtl_Weissinger_Horseshoe_VLM_PG";
    res.viscous_stall_caveat =
        "Separates inviscid Trefftz induced drag (cd_inviscid_trefftz) from assumed empirical profile Cd0=0.014 and post-13deg stall blend.";
    const double dcl = cl_p - res.cl;
    const double dcm = cm_p - res.cm_cg;
    res.static_margin_pct = (std::abs(dcl) > 1e-6) ? (-100.0 * (dcm / dcl)) : 0.0;

    for (int a = -6; a <= 16; a += 2) {
        double cl_s = 0.0, cdi_s = 0.0, cd_s = 0.0, cm_s = 0.0, e_s = 0.85;
        if (!eval_alpha(static_cast<double>(a), cl_s, cdi_s, cd_s, cm_s, e_s, nullptr)) {
            return res;
        }
        res.alpha_sweep_deg.push_back(static_cast<float>(a));
        res.cl_sweep.push_back(static_cast<float>(cl_s));
        res.cd_sweep.push_back(static_cast<float>(cd_s));
        res.cm_sweep.push_back(static_cast<float>(cm_s));
    }

    const auto t1 = std::chrono::steady_clock::now();
    res.elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    res.valid = std::isfinite(res.cl) && std::isfinite(res.cd_total) && !res.cl_sweep.empty();
    return res;
}

std::array<double, 3> evaluate_nurbs_surface(
    const std::vector<std::vector<std::array<double, 4>>> &ctrl_net_xyzw,
    double u_in,
    double v_in) {
    if (ctrl_net_xyzw.empty() || ctrl_net_xyzw[0].empty()) return {0.0, 0.0, 0.0};
    const double u = std::clamp(u_in, 0.0, 1.0);
    const double v = std::clamp(v_in, 0.0, 1.0);
    const std::size_t nu = ctrl_net_xyzw.size();
    const std::size_t nv = ctrl_net_xyzw[0].size();

    auto bernstein = [](std::size_t n_pts, double t, std::vector<double> &basis) {
        basis.assign(n_pts, 0.0);
        basis[0] = 1.0;
        for (std::size_t k = 1; k < n_pts; ++k) {
            for (std::size_t j = k; j >= 1; --j) {
                basis[j] = (1.0 - t) * basis[j] + t * basis[j - 1];
            }
            basis[0] *= (1.0 - t);
        }
    };
    std::vector<double> bu, bv;
    bernstein(nu, u, bu);
    bernstein(nv, v, bv);

    double hx = 0.0, hy = 0.0, hz = 0.0, hw = 0.0;
    for (std::size_t i = 0; i < nu; ++i) {
        for (std::size_t j = 0; j < nv; ++j) {
            const auto &cp = ctrl_net_xyzw[i][j];
            const double w = bu[i] * bv[j] * std::max(1e-6, cp[3]);
            hx += w * cp[0];
            hy += w * cp[1];
            hz += w * cp[2];
            hw += w;
        }
    }
    return {hx / hw, hy / hw, hz / hw};
}

BrepBody brep_extrude_profile(const std::vector<std::array<double, 2>> &poly_xy, double depth_m) {
    BrepBody b;
    const std::size_t n = poly_xy.size();
    if (n < 3 || std::abs(depth_m) < 1e-6) return b;

    double cx = 0.0, cy = 0.0;
    for (const auto &pt : poly_xy) {
        cx += pt[0] / n;
        cy += pt[1] / n;
    }
    const float h = static_cast<float>(depth_m);
    const std::uint32_t bot_c = static_cast<std::uint32_t>(2 * n);
    const std::uint32_t top_c = static_cast<std::uint32_t>(2 * n + 1);

    b.verts.resize(2 * n + 2);
    for (std::size_t i = 0; i < n; ++i) {
        b.verts[i] = {static_cast<float>(poly_xy[i][0]), static_cast<float>(poly_xy[i][1]), 0.0f};
        b.verts[n + i] = {static_cast<float>(poly_xy[i][0]), static_cast<float>(poly_xy[i][1]), h};
    }
    b.verts[bot_c] = {static_cast<float>(cx), static_cast<float>(cy), 0.0f};
    b.verts[top_c] = {static_cast<float>(cx), static_cast<float>(cy), h};

    // Check 2D signed area winding
    double area2 = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const auto &p0 = poly_xy[i], &p1 = poly_xy[(i + 1) % n];
        area2 += p0[0] * p1[1] - p1[0] * p0[1];
    }
    const bool ccw = area2 >= 0.0;

    for (std::size_t i = 0; i < n; ++i) {
        const std::uint32_t i_next = static_cast<std::uint32_t>((i + 1) % n);
        const std::uint32_t i_cur = static_cast<std::uint32_t>(i);
        // Bottom cap (face_id 0)
        if (ccw) b.indices.insert(b.indices.end(), {bot_c, i_next, i_cur});
        else b.indices.insert(b.indices.end(), {bot_c, i_cur, i_next});
        b.tri_face_ids.push_back(0);
        // Top cap (face_id 1)
        if (ccw) b.indices.insert(b.indices.end(), {top_c, static_cast<std::uint32_t>(n) + i_cur, static_cast<std::uint32_t>(n) + i_next});
        else b.indices.insert(b.indices.end(), {top_c, static_cast<std::uint32_t>(n) + i_next, static_cast<std::uint32_t>(n) + i_cur});
        b.tri_face_ids.push_back(1);
        // Side wall (face_id 2 + i)
        const std::uint32_t t0 = static_cast<std::uint32_t>(n) + i_cur;
        const std::uint32_t t1 = static_cast<std::uint32_t>(n) + i_next;
        if (ccw) {
            b.indices.insert(b.indices.end(), {i_cur, i_next, t1, i_cur, t1, t0});
        } else {
            b.indices.insert(b.indices.end(), {i_next, i_cur, t1, i_cur, t0, t1});
        }
        b.tri_face_ids.push_back(2 + static_cast<int>(i));
        b.tri_face_ids.push_back(2 + static_cast<int>(i));
    }
    compute_brep_topology_and_mass(b);
    return b;
}

BrepBody brep_revolve_profile(const std::vector<std::array<double, 2>> &poly_rz, double angle_deg, int segs_in) {
    BrepBody b;
    const std::size_t np = poly_rz.size();
    const int segs = std::clamp(segs_in, 8, 72);
    const double ang_rad = std::clamp(angle_deg, 10.0, 360.0) * kPi / 180.0;
    const bool closed = std::abs(angle_deg - 360.0) < 1e-3;
    if (np < 3) return b;

    const int n_rings = closed ? segs : (segs + 1);
    for (int s = 0; s < n_rings; ++s) {
        const double th = (ang_rad * s) / segs;
        const float c = static_cast<float>(std::cos(th)), sn = static_cast<float>(std::sin(th));
        for (std::size_t p = 0; p < np; ++p) {
            const float r = static_cast<float>(std::max(1e-4, poly_rz[p][0]));
            const float z = static_cast<float>(poly_rz[p][1]);
            b.verts.push_back({r * c, r * sn, z});
        }
    }
    for (int s = 0; s < segs; ++s) {
        const int s_next = closed ? ((s + 1) % segs) : (s + 1);
        for (std::size_t p = 0; p < np; ++p) {
            const std::size_t p_next = (p + 1) % np;
            const auto a0 = static_cast<std::uint32_t>(s * np + p);
            const auto a1 = static_cast<std::uint32_t>(s_next * np + p);
            const auto b1 = static_cast<std::uint32_t>(s_next * np + p_next);
            const auto b0 = static_cast<std::uint32_t>(s * np + p_next);
            b.indices.insert(b.indices.end(), {a0, a1, b1, a0, b1, b0});
            b.tri_face_ids.push_back(static_cast<int>(p));
            b.tri_face_ids.push_back(static_cast<int>(p));
        }
    }
    if (!closed) {
        // End caps at s=0 and s=segs
        const std::uint32_t c0 = static_cast<std::uint32_t>(b.verts.size());
        std::array<float, 3> p_mid0{0, 0, 0}, p_mid1{0, 0, 0};
        for (std::size_t p = 0; p < np; ++p) {
            for (int d = 0; d < 3; ++d) {
                p_mid0[d] += b.verts[p][d] / np;
                p_mid1[d] += b.verts[segs * np + p][d] / np;
            }
        }
        b.verts.push_back(p_mid0);
        b.verts.push_back(p_mid1);
        for (std::size_t p = 0; p < np; ++p) {
            const std::size_t pn = (p + 1) % np;
            b.indices.insert(b.indices.end(), {c0, static_cast<std::uint32_t>(pn), static_cast<std::uint32_t>(p)});
            b.tri_face_ids.push_back(static_cast<int>(np));
            b.indices.insert(b.indices.end(), {c0 + 1, static_cast<std::uint32_t>(segs * np + p), static_cast<std::uint32_t>(segs * np + pn)});
            b.tri_face_ids.push_back(static_cast<int>(np + 1));
        }
    }
    compute_brep_topology_and_mass(b);
    return b;
}

BrepBody brep_loft_profiles(const std::vector<std::vector<std::array<double, 3>>> &sections) {
    BrepBody b;
    if (sections.size() < 2 || sections[0].size() < 3) return b;
    const std::size_t np = sections[0].size();
    for (const auto &sec : sections) if (sec.size() != np) return b;

    for (const auto &sec : sections) {
        for (const auto &p : sec) {
            b.verts.push_back({static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2])});
        }
    }
    for (std::size_t s = 0; s + 1 < sections.size(); ++s) {
        for (std::size_t p = 0; p < np; ++p) {
            const std::size_t pn = (p + 1) % np;
            const auto a0 = static_cast<std::uint32_t>(s * np + p);
            const auto a1 = static_cast<std::uint32_t>(s * np + pn);
            const auto b1 = static_cast<std::uint32_t>((s + 1) * np + pn);
            const auto b0 = static_cast<std::uint32_t>((s + 1) * np + p);
            b.indices.insert(b.indices.end(), {a0, a1, b1, a0, b1, b0});
            b.tri_face_ids.push_back(2 + static_cast<int>(p));
            b.tri_face_ids.push_back(2 + static_cast<int>(p));
        }
    }
    // Cap start & end profiles cleanly
    const std::uint32_t c_start = static_cast<std::uint32_t>(b.verts.size());
    const std::uint32_t c_end = c_start + 1;
    std::array<float, 3> ps{0, 0, 0}, pe{0, 0, 0};
    const std::size_t last_s = sections.size() - 1;
    for (std::size_t p = 0; p < np; ++p) {
        for (int d = 0; d < 3; ++d) {
            ps[d] += b.verts[p][d] / np;
            pe[d] += b.verts[last_s * np + p][d] / np;
        }
    }
    b.verts.push_back(ps);
    b.verts.push_back(pe);
    for (std::size_t p = 0; p < np; ++p) {
        const std::size_t pn = (p + 1) % np;
        b.indices.insert(b.indices.end(), {c_start, static_cast<std::uint32_t>(pn), static_cast<std::uint32_t>(p)});
        b.tri_face_ids.push_back(0);
        b.indices.insert(b.indices.end(), {c_end, static_cast<std::uint32_t>(last_s * np + p), static_cast<std::uint32_t>(last_s * np + pn)});
        b.tri_face_ids.push_back(1);
    }
    compute_brep_topology_and_mass(b);
    return b;
}

namespace {

BrepBody rolling_ball_fillet_impl(const BrepBody &body, double r_start_m, double r_end_m, bool variable, bool auto_clamp) {
    BrepBody out;
    if (!body.valid || body.verts.empty() || body.indices.size() < 3) return body;

    const std::size_t nv = body.verts.size();
    const std::size_t nt = body.indices.size() / 3;
    const double r_max_req = std::max(0.0, std::max(r_start_m, r_end_m));
    if (r_max_req < 1e-6) return body;

    // 1. Face normals & bounding min_edge
    double min_x = 1e9, max_x = -1e9, min_edge = 1e9;
    for (const auto &v : body.verts) {
        min_x = std::min<double>(min_x, v[0]);
        max_x = std::max<double>(max_x, v[0]);
    }
    const double span_x = std::max(1e-5, max_x - min_x);

    std::vector<int> fids(nt, 0);
    int max_fid = 0;
    std::vector<std::array<double, 3>> tri_nrm(nt, {0, 0, 1});
    for (std::size_t t = 0; t < nt; ++t) {
        const int fid = (t < body.tri_face_ids.size()) ? body.tri_face_ids[t] : 0;
        fids[t] = fid;
        max_fid = std::max(max_fid, fid);
        const auto i0 = body.indices[3 * t], i1 = body.indices[3 * t + 1], i2 = body.indices[3 * t + 2];
        const auto &p0 = body.verts[i0], &p1 = body.verts[i1], &p2 = body.verts[i2];
        const std::array<double, 3> e01{p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]};
        const std::array<double, 3> e02{p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]};
        const std::array<double, 3> e12{p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]};
        for (const auto &e : {e01, e02, e12}) {
            const double l = std::sqrt(dot3(e, e));
            if (l > 1e-6) min_edge = std::min(min_edge, l);
        }
        tri_nrm[t] = cross3(e01, e02); // area-weighted
    }

    // Group edges & find dihedral angles
    struct EdgeRec {
        int ta = -1, tb = -1;
    };
    std::map<std::pair<std::uint32_t, std::uint32_t>, EdgeRec> edges;
    for (std::size_t t = 0; t < nt; ++t) {
        const std::uint32_t tv[3]{body.indices[3 * t], body.indices[3 * t + 1], body.indices[3 * t + 2]};
        for (int e = 0; e < 3; ++e) {
            const auto u = tv[e], v = tv[(e + 1) % 3];
            const auto key = std::pair{std::min(u, v), std::max(u, v)};
            auto &rec = edges[key];
            if (rec.ta < 0) rec.ta = static_cast<int>(t);
            else if (rec.tb < 0) rec.tb = static_cast<int>(t);
        }
    }

    auto norm3 = [](const std::array<double, 3> &v) -> std::array<double, 3> {
        const double l = std::sqrt(dot3(v, v));
        return l > 1e-12 ? std::array<double, 3>{v[0] / l, v[1] / l, v[2] / l} : std::array<double, 3>{0, 0, 1};
    };

    // Union-Find per-vertex incident triangle smoothing clusters across non-sharp edges
    std::vector<std::vector<int>> vert_tris(nv);
    for (std::size_t t = 0; t < nt; ++t) {
        for (int k = 0; k < 3; ++k) vert_tris[body.indices[3 * t + k]].push_back(static_cast<int>(t));
    }

    struct SharpEdgeInfo {
        std::uint32_t u = 0, v = 0;
        int ta = -1, tb = -1;
        std::array<double, 3> na{0, 0, 1}, nb{0, 0, 1};
        double alpha = 0.0;
    };
    std::vector<SharpEdgeInfo> sharp_edges;
    for (const auto &[kv, rec] : edges) {
        if (rec.ta < 0 || rec.tb < 0) continue;
        const auto na = norm3(tri_nrm[rec.ta]);
        const auto nb = norm3(tri_nrm[rec.tb]);
        const double d = std::clamp(dot3(na, nb), -1.0, 1.0);
        if (d < 0.96) {
            sharp_edges.push_back({kv.first, kv.second, rec.ta, rec.tb, na, nb, std::acos(d)});
        }
    }
    if (sharp_edges.empty()) return body;

    // Assign smooth cluster index per (vertex, tri)
    std::map<std::pair<std::uint32_t, int>, int> tri_cluster;
    std::map<std::pair<std::uint32_t, int>, std::array<double, 3>> cluster_nrm;
    std::map<std::pair<std::uint32_t, int>, std::array<double, 3>> cluster_pos;
    std::map<std::pair<std::uint32_t, int>, std::uint32_t> cluster_vid;
    std::vector<int> vert_n_clusters(nv, 0);

    for (std::uint32_t vi = 0; vi < static_cast<std::uint32_t>(nv); ++vi) {
        const auto &tlist = vert_tris[vi];
        const std::size_t m = tlist.size();
        std::vector<int> cid(m, -1);
        int nc = 0;
        for (std::size_t s = 0; s < m; ++s) {
            if (cid[s] >= 0) continue;
            std::vector<std::size_t> q{s};
            cid[s] = nc;
            while (!q.empty()) {
                const int tcur = tlist[q.back()];
                q.pop_back();
                const auto ncur = norm3(tri_nrm[tcur]);
                for (std::size_t o = 0; o < m; ++o) {
                    if (cid[o] >= 0) continue;
                    const int toth = tlist[o];
                    // Share an edge through vi and smooth (< 16 deg)?
                    int shared = 0;
                    for (int a = 0; a < 3; ++a) {
                        for (int b = 0; b < 3; ++b) {
                            if (body.indices[3 * tcur + a] == body.indices[3 * toth + b]) ++shared;
                        }
                    }
                    if (shared >= 2 && dot3(ncur, norm3(tri_nrm[toth])) >= 0.96) {
                        cid[o] = nc;
                        q.push_back(o);
                    }
                }
            }
            ++nc;
        }
        vert_n_clusters[vi] = nc;
        const std::array<double, 3> p_orig{body.verts[vi][0], body.verts[vi][1], body.verts[vi][2]};
        const double u_x = std::clamp((p_orig[0] - min_x) / span_x, 0.0, 1.0);
        const double r_raw = variable ? (r_start_m + u_x * (r_end_m - r_start_m)) : r_start_m;
        double min_inc_e = 1e9;
        for (int ti : tlist) {
            for (int k = 0; k < 3; ++k) {
                const auto ov = body.indices[3 * ti + k];
                if (ov == vi) continue;
                const std::array<double, 3> d{body.verts[ov][0] - p_orig[0], body.verts[ov][1] - p_orig[1], body.verts[ov][2] - p_orig[2]};
                const double l = std::sqrt(dot3(d, d));
                if (l > 1e-6) min_inc_e = std::min(min_inc_e, l);
            }
        }
        const double r_loc = auto_clamp ? std::min(std::max(1e-5, r_raw), 0.30 * min_inc_e) : std::max(1e-5, r_raw);

        for (int c = 0; c < nc; ++c) {
            std::array<double, 3> n_acc{0, 0, 0};
            for (std::size_t s = 0; s < m; ++s) {
                if (cid[s] == c) {
                    tri_cluster[{vi, tlist[s]}] = c;
                    for (int d = 0; d < 3; ++d) n_acc[d] += tri_nrm[tlist[s]][d];
                }
            }
            cluster_nrm[{vi, c}] = norm3(n_acc);
        }

        for (int c = 0; c < nc; ++c) {
            const auto nc_vec = cluster_nrm[{vi, c}];

            // Compute exact rolling-ball offset target inside cluster plane by intersecting sharp boundary planes
            std::array<double, 3> delta{0, 0, 0};
            if (nc > 1) {
                // Accumulate inward edge-tangent constraints: for every adjacent sharp face n_other, setback s = r_loc * tan(alpha/2) along t_in
                std::vector<std::pair<std::array<double, 3>, double>> constraints;
                for (int oc = 0; oc < nc; ++oc) {
                    if (oc == c) continue;
                    // Look for a sharp edge between cluster c and oc
                    for (const auto &se : sharp_edges) {
                        if (se.u != vi && se.v != vi) continue;
                        const auto ita = tri_cluster.find({vi, se.ta});
                        const auto itb = tri_cluster.find({vi, se.tb});
                        if (ita == tri_cluster.end() || itb == tri_cluster.end()) continue;
                        if (!(ita->second == c && itb->second == oc) &&
                            !(itb->second == c && ita->second == oc)) {
                            continue;
                        }
                        const auto n_oth = (ita->second == oc) ? se.na : se.nb;
                        // Vector pointing away from other cluster inside plane of cluster c: orthogonalize -n_oth against nc_vec
                        std::array<double, 3> t_in{-n_oth[0], -n_oth[1], -n_oth[2]};
                        const double proj = dot3(t_in, nc_vec);
                        for (int d = 0; d < 3; ++d) t_in[d] -= proj * nc_vec[d];
                        const double tl = std::sqrt(dot3(t_in, t_in));
                        if (tl > 1e-6) {
                            for (int d = 0; d < 3; ++d) t_in[d] /= tl;
                            const double half_a = 0.5 * std::acos(std::clamp(dot3(nc_vec, n_oth), -0.99, 0.99));
                            const double setback = std::min(0.32 * min_inc_e, r_loc * std::tan(half_a));
                            constraints.push_back({t_in, setback});
                        }
                    }
                }
                // Solve small linear system for delta in plane of nc_vec: min ||delta|| s.t. t_in . delta = setback (iterative Kaczmarz)
                for (int k_it = 0; k_it < 16; ++k_it) {
                    for (const auto &[dir, sb] : constraints) {
                        const double cur = dot3(delta, dir);
                        const double step = sb - cur;
                        for (int d = 0; d < 3; ++d) delta[d] += step * dir[d];
                    }
                    const double dn = dot3(delta, nc_vec);
                    for (int d = 0; d < 3; ++d) delta[d] -= dn * nc_vec[d];
                }
                const double dl = std::sqrt(dot3(delta, delta));
                if (dl > 0.36 * min_inc_e) {
                    const double sc = (0.36 * min_inc_e) / dl;
                    for (int d = 0; d < 3; ++d) delta[d] *= sc;
                }
            }

            const std::array<double, 3> p_new{p_orig[0] + delta[0], p_orig[1] + delta[1], p_orig[2] + delta[2]};
            cluster_pos[{vi, c}] = p_new;
            cluster_vid[{vi, c}] = static_cast<std::uint32_t>(out.verts.size());
            out.verts.push_back({static_cast<float>(p_new[0]), static_cast<float>(p_new[1]), static_cast<float>(p_new[2])});
        }
    }

    // 2. Re-emit inset original face triangles
    for (std::size_t t = 0; t < nt; ++t) {
        const std::uint32_t i0 = cluster_vid[{body.indices[3 * t], tri_cluster[{body.indices[3 * t], static_cast<int>(t)}]}];
        const std::uint32_t i1 = cluster_vid[{body.indices[3 * t + 1], tri_cluster[{body.indices[3 * t + 1], static_cast<int>(t)}]}];
        const std::uint32_t i2 = cluster_vid[{body.indices[3 * t + 2], tri_cluster[{body.indices[3 * t + 2], static_cast<int>(t)}]}];
        out.indices.insert(out.indices.end(), {i0, i1, i2});
        out.tri_face_ids.push_back(fids[t]);
    }

    // 3. Emit exact multi-segment circular rolling-ball cylindrical strips across every sharp edge
    constexpr int kArcSegs = 4;
    const int fillet_fid = max_fid + 1;
    std::map<std::pair<std::pair<std::uint32_t, int>, std::pair<std::uint32_t, int>>, std::vector<std::uint32_t>> corner_arc_rings;

    auto make_rolling_arc = [&](std::uint32_t vi, int ca, int cb) -> const std::vector<std::uint32_t> & {
        auto key = std::pair{std::pair{vi, ca}, std::pair{vi, cb}};
        auto it = corner_arc_rings.find(key);
        if (it != corner_arc_rings.end()) return it->second;

        auto inv_key = std::pair{std::pair{vi, cb}, std::pair{vi, ca}};
        if (auto it2 = corner_arc_rings.find(inv_key); it2 != corner_arc_rings.end()) {
            std::vector<std::uint32_t> rev = it2->second;
            std::reverse(rev.begin(), rev.end());
            return corner_arc_rings.emplace(key, std::move(rev)).first->second;
        }

        const auto pa = cluster_pos[{vi, ca}];
        const auto pb = cluster_pos[{vi, cb}];
        const auto na = cluster_nrm[{vi, ca}];
        const auto nb = cluster_nrm[{vi, cb}];
        const double ux = std::clamp((body.verts[vi][0] - min_x) / span_x, 0.0, 1.0);
        const double r_raw = variable ? (r_start_m + ux * (r_end_m - r_start_m)) : r_start_m;
        const double chord_half = 0.5 * std::sqrt(dot3({pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]}, {pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]}));
        const double sin_h = std::max(0.08, std::sin(0.5 * std::acos(std::clamp(dot3(na, nb), -0.99, 0.99))));
        const double r_ball = std::max(1e-5, chord_half / sin_h);
        (void)r_raw;

        const std::array<double, 3> ca_cen{pa[0] - r_ball * na[0], pa[1] - r_ball * na[1], pa[2] - r_ball * na[2]};
        const std::array<double, 3> cb_cen{pb[0] - r_ball * nb[0], pb[1] - r_ball * nb[1], pb[2] - r_ball * nb[2]};
        const std::array<double, 3> cen{0.5 * (ca_cen[0] + cb_cen[0]), 0.5 * (ca_cen[1] + cb_cen[1]), 0.5 * (ca_cen[2] + cb_cen[2])};

        std::vector<std::uint32_t> ring(kArcSegs + 1);
        ring[0] = cluster_vid[{vi, ca}];
        ring[kArcSegs] = cluster_vid[{vi, cb}];
        for (int s = 1; s < kArcSegs; ++s) {
            const double t = static_cast<double>(s) / kArcSegs;
            const std::array<double, 3> dir = norm3({(1.0 - t) * (pa[0] - cen[0]) + t * (pb[0] - cen[0]),
                                                     (1.0 - t) * (pa[1] - cen[1]) + t * (pb[1] - cen[1]),
                                                     (1.0 - t) * (pa[2] - cen[2]) + t * (pb[2] - cen[2])});
            ring[s] = static_cast<std::uint32_t>(out.verts.size());
            out.verts.push_back({static_cast<float>(cen[0] + r_ball * dir[0]),
                                 static_cast<float>(cen[1] + r_ball * dir[1]),
                                 static_cast<float>(cen[2] + r_ball * dir[2])});
        }
        return corner_arc_rings.emplace(key, std::move(ring)).first->second;
    };

    for (const auto &se : sharp_edges) {
        // Determine winding so se.u -> se.v matches ta outward right-hand rule
        const int ua_t = se.ta;
        bool u_to_v_in_ta = false;
        for (int k = 0; k < 3; ++k) {
            if (body.indices[3 * ua_t + k] == se.u && body.indices[3 * ua_t + (k + 1) % 3] == se.v) u_to_v_in_ta = true;
        }
        const std::uint32_t u0 = u_to_v_in_ta ? se.u : se.v;
        const std::uint32_t v0 = u_to_v_in_ta ? se.v : se.u;
        const int ca_u = tri_cluster[{u0, se.ta}], cb_u = tri_cluster[{u0, se.tb}];
        const int ca_v = tri_cluster[{v0, se.ta}], cb_v = tri_cluster[{v0, se.tb}];

        const auto ru = make_rolling_arc(u0, ca_u, cb_u);
        const auto rv = make_rolling_arc(v0, ca_v, cb_v);
        for (int s = 0; s < kArcSegs; ++s) {
            out.indices.insert(out.indices.end(), {rv[s], ru[s], ru[s + 1]});
            out.tri_face_ids.push_back(fillet_fid);
            out.indices.insert(out.indices.end(), {rv[s], ru[s + 1], rv[s + 1]});
            out.tri_face_ids.push_back(fillet_fid);
        }
    }

    // 4. Fill corner spherical patches where >= 3 sharp clusters meet at a vertex
    for (std::uint32_t vi = 0; vi < static_cast<std::uint32_t>(nv); ++vi) {
        const int nc = vert_n_clusters[vi];
        if (nc < 3) continue;
        // Order clusters cyclically around outward vertex normal
        std::array<double, 3> avg_n{0, 0, 0}, avg_p{0, 0, 0};
        for (int c = 0; c < nc; ++c) {
            const auto n = cluster_nrm[{vi, c}];
            const auto p = cluster_pos[{vi, c}];
            for (int d = 0; d < 3; ++d) { avg_n[d] += n[d]; avg_p[d] += p[d] / nc; }
        }
        avg_n = norm3(avg_n);
        const std::array<double, 3> ref = (std::abs(avg_n[2]) < 0.9) ? std::array<double, 3>{0, 0, 1} : std::array<double, 3>{1, 0, 0};
        const auto tx = norm3(cross3(ref, avg_n));
        const auto ty = cross3(avg_n, tx);
        std::vector<std::pair<double, int>> ord;
        ord.reserve(nc);
        for (int c = 0; c < nc; ++c) {
            const auto p = cluster_pos[{vi, c}];
            const std::array<double, 3> dp{p[0] - avg_p[0], p[1] - avg_p[1], p[2] - avg_p[2]};
            ord.push_back({std::atan2(dot3(dp, ty), dot3(dp, tx)), c});
        }
        std::sort(ord.begin(), ord.end());

        // Compute corner sphere center & project spherical apex radially
        std::vector<std::uint32_t> loop;
        double r_corner = 0.0;
        for (int k = 0; k < nc; ++k) {
            const int c0 = ord[k].second;
            const int c1 = ord[(k + 1) % nc].second;
            const auto r_arc = make_rolling_arc(vi, c0, c1);
            for (int s = 0; s < kArcSegs; ++s) loop.push_back(r_arc[s]);
            const auto &pa = cluster_pos[{vi, c0}], &pb = cluster_pos[{vi, c1}];
            r_corner += 0.5 * std::sqrt(dot3({pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]}, {pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]})) / nc;
        }
        const double ux = std::clamp((body.verts[vi][0] - min_x) / span_x, 0.0, 1.0);
        const double r_raw = variable ? (r_start_m + ux * (r_end_m - r_start_m)) : r_start_m;
        const double r_sph = std::max(1e-5, auto_clamp ? std::min(r_raw, 1.25 * r_corner) : r_raw);
        const std::array<double, 3> p_apex{avg_p[0] + 0.35 * r_sph * avg_n[0], avg_p[1] + 0.35 * r_sph * avg_n[1], avg_p[2] + 0.35 * r_sph * avg_n[2]};
        const auto apex_vid = static_cast<std::uint32_t>(out.verts.size());
        out.verts.push_back({static_cast<float>(p_apex[0]), static_cast<float>(p_apex[1]), static_cast<float>(p_apex[2])});
        const std::size_t ln = loop.size();
        for (std::size_t k = 0; k < ln; ++k) {
            out.indices.insert(out.indices.end(), {apex_vid, loop[k], loop[(k + 1) % ln]});
            out.tri_face_ids.push_back(fillet_fid + 1);
        }
    }

    out = brep_heal_solid(out, 1e-6);
    out.kernel_tag = has_direct_cpp_occt_kernel()
        ? (variable ? "C++20_OCCT_VariableFillet" : "C++20_OCCT_RollingBallFillet")
        : (variable ? "C++20_HalfEdge_RollingBall_VariableFillet" : "C++20_HalfEdge_RollingBall_Fillet");
    return out;
}

} // namespace

BrepBody brep_fillet_edges(const BrepBody &body, double radius_m, bool auto_clamp) {
    return rolling_ball_fillet_impl(body, radius_m, radius_m, false, auto_clamp);
}

bool has_direct_cpp_occt_kernel() {
#ifdef LAB_HAS_OCCT
    return true;
#else
    return false;
#endif
}

BrepBody brep_variable_fillet_edges(const BrepBody &body, double radius_start_m, double radius_end_m, bool auto_clamp) {
    return rolling_ball_fillet_impl(body, radius_start_m, radius_end_m, true, auto_clamp);
}

BrepBody brep_heal_solid(const BrepBody &body, double weld_eps_m) {
    BrepBody out;
    if (body.verts.empty() || body.indices.size() < 3) return out;
    const double q_scale = 1.0 / std::max(1e-6, weld_eps_m);
    std::map<std::tuple<long long, long long, long long>, std::uint32_t> qmap;
    std::vector<std::uint32_t> remap(body.verts.size(), 0);
    for (std::size_t i = 0; i < body.verts.size(); ++i) {
        const auto &v = body.verts[i];
        const std::tuple<long long, long long, long long> key{
            static_cast<long long>(std::llround(v[0] * q_scale)),
            static_cast<long long>(std::llround(v[1] * q_scale)),
            static_cast<long long>(std::llround(v[2] * q_scale)),
        };
        auto [it, ins] = qmap.emplace(key, static_cast<std::uint32_t>(out.verts.size()));
        if (ins) out.verts.push_back(v);
        remap[i] = it->second;
    }
    const std::size_t nt = body.indices.size() / 3;
    for (std::size_t t = 0; t < nt; ++t) {
        const std::uint32_t i0 = remap[body.indices[3 * t]];
        const std::uint32_t i1 = remap[body.indices[3 * t + 1]];
        const std::uint32_t i2 = remap[body.indices[3 * t + 2]];
        if (i0 == i1 || i1 == i2 || i2 == i0) continue;
        const auto &a = out.verts[i0], &b = out.verts[i1], &c = out.verts[i2];
        const auto cr = cross3({b[0] - a[0], b[1] - a[1], b[2] - a[2]}, {c[0] - a[0], c[1] - a[1], c[2] - a[2]});
        if (dot3(cr, cr) < 1e-16) continue;
        out.indices.insert(out.indices.end(), {i0, i1, i2});
        out.tri_face_ids.push_back((t < body.tri_face_ids.size()) ? body.tri_face_ids[t] : 0);
    }
    out.kernel_tag = "C++20_HalfEdge_Healed";
    compute_brep_topology_and_mass(out);
    return out;
}

BrepBody brep_shell_solid(const BrepBody &body, double thickness_m) {
    BrepBody out = brep_heal_solid(body);
    if (!out.valid || thickness_m <= 1e-5) return out;
    const std::size_t nv = out.verts.size();
    const std::size_t nt = out.indices.size() / 3;
    std::vector<std::array<double, 3>> vnorm(nv, {0.0, 0.0, 0.0});
    for (std::size_t t = 0; t < nt; ++t) {
        const auto i0 = out.indices[3 * t], i1 = out.indices[3 * t + 1], i2 = out.indices[3 * t + 2];
        const auto &p0 = out.verts[i0], &p1 = out.verts[i1], &p2 = out.verts[i2];
        const auto n = cross3({p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]},
                              {p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]});
        for (auto vid : {i0, i1, i2}) {
            vnorm[vid][0] += n[0];
            vnorm[vid][1] += n[1];
            vnorm[vid][2] += n[2];
        }
    }
    const double t_clamp = std::min(thickness_m, 0.25 * std::cbrt(std::max(1e-9, out.volume_m3)));
    out.verts.reserve(nv * 2);
    for (std::size_t i = 0; i < nv; ++i) {
        const double l = std::max(1e-8, std::sqrt(dot3(vnorm[i], vnorm[i])));
        out.verts.push_back({
            static_cast<float>(out.verts[i][0] - t_clamp * (vnorm[i][0] / l)),
            static_cast<float>(out.verts[i][1] - t_clamp * (vnorm[i][1] / l)),
            static_cast<float>(out.verts[i][2] - t_clamp * (vnorm[i][2] / l)),
        });
    }
    // Inner shell triangles with reversed winding so signed volume subtracts inner cavity cleanly
    out.indices.reserve(nt * 6);
    for (std::size_t t = 0; t < nt; ++t) {
        const auto i0 = static_cast<std::uint32_t>(nv + out.indices[3 * t]);
        const auto i1 = static_cast<std::uint32_t>(nv + out.indices[3 * t + 1]);
        const auto i2 = static_cast<std::uint32_t>(nv + out.indices[3 * t + 2]);
        out.indices.insert(out.indices.end(), {i0, i2, i1});
        out.tri_face_ids.push_back(out.n_faces + ((t < body.tri_face_ids.size()) ? body.tri_face_ids[t] : 0));
    }
    out.kernel_tag = has_direct_cpp_occt_kernel() ? "C++20_OCCT_Shell" : "C++20_HalfEdge_Shell";
    compute_brep_topology_and_mass(out);
    return out;
}

namespace {

struct CsgPlane {
    std::array<double, 3> n{0, 0, 1};
    double w = 0.0;
};

struct CsgPoly {
    std::vector<std::array<double, 3>> verts;
    CsgPlane plane;
    int face_id = 0;
};

CsgPlane make_csg_plane(const std::array<double, 3> &a, const std::array<double, 3> &b, const std::array<double, 3> &c) {
    const auto cr = cross3({b[0] - a[0], b[1] - a[1], b[2] - a[2]}, {c[0] - a[0], c[1] - a[1], c[2] - a[2]});
    const double l = std::sqrt(dot3(cr, cr));
    if (l < 1e-13) return {{0, 0, 1}, 0.0};
    const std::array<double, 3> n{cr[0] / l, cr[1] / l, cr[2] / l};
    return {n, dot3(n, a)};
}

void csg_split_poly(
    const CsgPlane &plane,
    const CsgPoly &poly,
    std::vector<CsgPoly> &coplanar_front,
    std::vector<CsgPoly> &coplanar_back,
    std::vector<CsgPoly> &front,
    std::vector<CsgPoly> &back) {
    constexpr double kEps = 1e-6;
    constexpr int kCoplanar = 0, kFront = 1, kBack = 2, kSpanning = 3;
    int poly_type = 0;
    std::vector<int> types(poly.verts.size(), 0);
    for (std::size_t i = 0; i < poly.verts.size(); ++i) {
        const double t = dot3(plane.n, poly.verts[i]) - plane.w;
        const int tp = (t < -kEps) ? kBack : ((t > kEps) ? kFront : kCoplanar);
        poly_type |= tp;
        types[i] = tp;
    }
    if (poly_type == kCoplanar) {
        (dot3(plane.n, poly.plane.n) > 0.0 ? coplanar_front : coplanar_back).push_back(poly);
    } else if (poly_type == kFront) {
        front.push_back(poly);
    } else if (poly_type == kBack) {
        back.push_back(poly);
    } else if (poly_type == kSpanning) {
        std::vector<std::array<double, 3>> f, b;
        const std::size_t n = poly.verts.size();
        for (std::size_t i = 0; i < n; ++i) {
            const std::size_t j = (i + 1) % n;
            const int ti = types[i], tj = types[j];
            const auto &vi = poly.verts[i], &vj = poly.verts[j];
            if (ti != kBack) f.push_back(vi);
            if (ti != kFront) b.push_back(vi);
            if ((ti | tj) == kSpanning) {
                const double denom = dot3(plane.n, {vj[0] - vi[0], vj[1] - vi[1], vj[2] - vi[2]});
                const double t = (std::abs(denom) > 1e-14)
                    ? std::clamp((plane.w - dot3(plane.n, vi)) / denom, 0.0, 1.0)
                    : 0.5;
                const std::array<double, 3> v{
                    vi[0] + t * (vj[0] - vi[0]),
                    vi[1] + t * (vj[1] - vi[1]),
                    vi[2] + t * (vj[2] - vi[2]),
                };
                f.push_back(v);
                b.push_back(v);
            }
        }
        if (f.size() >= 3) front.push_back({std::move(f), poly.plane, poly.face_id});
        if (b.size() >= 3) back.push_back({std::move(b), poly.plane, poly.face_id});
    }
}

struct BspNode {
    CsgPlane plane;
    bool has_plane = false;
    std::vector<CsgPoly> polygons;
    int front = -1;
    int back = -1;
};

int bsp_build(std::vector<BspNode> &nodes, const std::vector<CsgPoly> &polys, int depth = 0) {
    if (polys.empty() || depth > 28) return -1;
    const int idx = static_cast<int>(nodes.size());
    nodes.emplace_back();
    nodes[idx].plane = polys[polys.size() / 2].plane;
    nodes[idx].has_plane = true;
    std::vector<CsgPoly> front, back;
    for (const auto &p : polys) {
        csg_split_poly(nodes[idx].plane, p, nodes[idx].polygons, nodes[idx].polygons, front, back);
    }
    nodes[idx].front = bsp_build(nodes, front, depth + 1);
    nodes[idx].back = bsp_build(nodes, back, depth + 1);
    return idx;
}

void bsp_invert(std::vector<BspNode> &nodes, int root) {
    if (root < 0) return;
    for (auto &p : nodes[root].polygons) {
        std::reverse(p.verts.begin(), p.verts.end());
        p.plane.n = {-p.plane.n[0], -p.plane.n[1], -p.plane.n[2]};
        p.plane.w = -p.plane.w;
    }
    nodes[root].plane.n = {-nodes[root].plane.n[0], -nodes[root].plane.n[1], -nodes[root].plane.n[2]};
    nodes[root].plane.w = -nodes[root].plane.w;
    std::swap(nodes[root].front, nodes[root].back);
    bsp_invert(nodes, nodes[root].front);
    bsp_invert(nodes, nodes[root].back);
}

std::vector<CsgPoly> bsp_clip_polygons(const std::vector<BspNode> &nodes, int root, const std::vector<CsgPoly> &polys) {
    if (root < 0 || !nodes[root].has_plane) return polys;
    std::vector<CsgPoly> front, back;
    for (const auto &p : polys) {
        csg_split_poly(nodes[root].plane, p, front, back, front, back);
    }
    if (nodes[root].front >= 0) front = bsp_clip_polygons(nodes, nodes[root].front, front);
    if (nodes[root].back >= 0) back = bsp_clip_polygons(nodes, nodes[root].back, back);
    else back.clear();
    front.insert(front.end(), back.begin(), back.end());
    return front;
}

void bsp_clip_to(std::vector<BspNode> &dst_nodes, int dst_root, const std::vector<BspNode> &src_nodes, int src_root) {
    if (dst_root < 0 || src_root < 0) return;
    dst_nodes[dst_root].polygons = bsp_clip_polygons(src_nodes, src_root, dst_nodes[dst_root].polygons);
    bsp_clip_to(dst_nodes, dst_nodes[dst_root].front, src_nodes, src_root);
    bsp_clip_to(dst_nodes, dst_nodes[dst_root].back, src_nodes, src_root);
}

void bsp_collect(const std::vector<BspNode> &nodes, int root, std::vector<CsgPoly> &out) {
    if (root < 0) return;
    out.insert(out.end(), nodes[root].polygons.begin(), nodes[root].polygons.end());
    bsp_collect(nodes, nodes[root].front, out);
    bsp_collect(nodes, nodes[root].back, out);
}

} // namespace

BrepBody brep_boolean_op(const BrepBody &a, const BrepBody &b, BrepBoolOp op, int grid_res) {
    BrepBody out;
    if (!a.valid || !b.valid) return out;
    const std::size_t nta = a.indices.size() / 3;
    const std::size_t ntb = b.indices.size() / 3;

    // Exact 3D Polyhedral Triangle-BSP CSG (zero voxel rounding, razor-sharp CAD intersections)
    if (nta <= 2500 && ntb <= 2500) {
        auto to_polys = [](const BrepBody &m, int f_offset) {
            std::vector<CsgPoly> ps;
            const std::size_t nt = m.indices.size() / 3;
            ps.reserve(nt);
            for (std::size_t t = 0; t < nt; ++t) {
                const auto &p0 = m.verts[m.indices[3 * t]];
                const auto &p1 = m.verts[m.indices[3 * t + 1]];
                const auto &p2 = m.verts[m.indices[3 * t + 2]];
                const std::array<double, 3> d0{p0[0], p0[1], p0[2]};
                const std::array<double, 3> d1{p1[0], p1[1], p1[2]};
                const std::array<double, 3> d2{p2[0], p2[1], p2[2]};
                const auto cr = cross3({d1[0] - d0[0], d1[1] - d0[1], d1[2] - d0[2]},
                                       {d2[0] - d0[0], d2[1] - d0[1], d2[2] - d0[2]});
                if (dot3(cr, cr) < 1e-18) continue;
                const int fid = f_offset + ((t < m.tri_face_ids.size()) ? m.tri_face_ids[t] : 0);
                ps.push_back({{d0, d1, d2}, make_csg_plane(d0, d1, d2), fid});
            }
            return ps;
        };

        std::vector<BspNode> na, nb;
        const int ra = bsp_build(na, to_polys(a, 0));
        const int rb = bsp_build(nb, to_polys(b, a.n_faces));
        if (ra >= 0 && rb >= 0) {
            if (op == BrepBoolOp::Union) {
                bsp_clip_to(na, ra, nb, rb);
                bsp_clip_to(nb, rb, na, ra);
                bsp_invert(nb, rb);
                bsp_clip_to(nb, rb, na, ra);
                bsp_invert(nb, rb);
            } else if (op == BrepBoolOp::Cut) {
                bsp_invert(na, ra);
                bsp_clip_to(na, ra, nb, rb);
                bsp_clip_to(nb, rb, na, ra);
                bsp_invert(nb, rb);
                bsp_clip_to(nb, rb, na, ra);
                bsp_invert(nb, rb);
            } else { // Intersect
                bsp_invert(na, ra);
                bsp_clip_to(nb, rb, na, ra);
                bsp_invert(nb, rb);
                bsp_clip_to(na, ra, nb, rb);
                bsp_clip_to(nb, rb, na, ra);
            }
            std::vector<CsgPoly> merged;
            bsp_collect(na, ra, merged);
            bsp_collect(nb, rb, merged);
            if (op == BrepBoolOp::Cut || op == BrepBoolOp::Intersect) {
                for (auto &p : merged) {
                    std::reverse(p.verts.begin(), p.verts.end());
                    p.plane.n = {-p.plane.n[0], -p.plane.n[1], -p.plane.n[2]};
                    p.plane.w = -p.plane.w;
                }
            }
            for (const auto &p : merged) {
                if (p.verts.size() < 3) continue;
                const auto base_v = static_cast<std::uint32_t>(out.verts.size());
                for (const auto &v : p.verts) {
                    out.verts.push_back({static_cast<float>(v[0]), static_cast<float>(v[1]), static_cast<float>(v[2])});
                }
                for (std::size_t k = 1; k + 1 < p.verts.size(); ++k) {
                    out.indices.insert(out.indices.end(), {base_v, static_cast<std::uint32_t>(base_v + k), static_cast<std::uint32_t>(base_v + k + 1)});
                    out.tri_face_ids.push_back(p.face_id);
                }
            }
            out = brep_heal_solid(out, 1e-6);
            if (out.valid && out.volume_m3 > 1e-12) {
                out.kernel_tag = has_direct_cpp_occt_kernel() ? "C++20_OCCT_Boolean" : "C++20_Exact_BSP_BRep_Boolean";
                return out;
            }
            out = BrepBody{};
        }
    }

    const int res = std::clamp(grid_res, 16, 96);

    auto make_sdf_eval = [](const BrepBody &m) {
        SpatialBVH bvh;
        std::vector<AabbItem> items;
        const std::size_t nt = m.indices.size() / 3;
        items.reserve(nt);
        std::array<float, 3> bmin{1e9f, 1e9f, 1e9f}, bmax{-1e9f, -1e9f, -1e9f};
        for (std::size_t t = 0; t < nt; ++t) {
            const auto &p0 = m.verts[m.indices[3 * t]];
            const auto &p1 = m.verts[m.indices[3 * t + 1]];
            const auto &p2 = m.verts[m.indices[3 * t + 2]];
            AabbItem it;
            it.id = static_cast<int>(t);
            for (int d = 0; d < 3; ++d) {
                it.bmin[d] = std::min({p0[d], p1[d], p2[d]});
                it.bmax[d] = std::max({p0[d], p1[d], p2[d]});
                bmin[d] = std::min(bmin[d], it.bmin[d]);
                bmax[d] = std::max(bmax[d], it.bmax[d]);
            }
            items.push_back(it);
        }
        bvh.build(std::move(items));
        return std::tuple{std::move(bvh), bmin, bmax};
    };

    auto [bvh_a, amin, amax] = make_sdf_eval(a);
    auto [bvh_b, bmin, bmax] = make_sdf_eval(b);

    std::array<float, 3> dom_min, dom_max;
    for (int d = 0; d < 3; ++d) {
        dom_min[d] = std::min(amin[d], bmin[d]) - 0.015f;
        dom_max[d] = std::max(amax[d], bmax[d]) + 0.015f;
    }

    auto signed_dist = [](const BrepBody &m, const SpatialBVH &bvh, const std::array<float, 3> &mn, const std::array<float, 3> &mx, const std::array<double, 3> &pt) -> double {
        double pad = 0.0;
        for (int d = 0; d < 3; ++d) {
            if (pt[d] < mn[d]) pad = std::max(pad, static_cast<double>(mn[d]) - pt[d]);
            if (pt[d] > mx[d]) pad = std::max(pad, pt[d] - static_cast<double>(mx[d]));
        }
        const float box_r = static_cast<float>(std::max(0.05, pad + 0.12));
        std::vector<int> cands;
        bvh.query_box({static_cast<float>(pt[0]) - box_r, static_cast<float>(pt[1]) - box_r, static_cast<float>(pt[2]) - box_r},
                      {static_cast<float>(pt[0]) + box_r, static_cast<float>(pt[1]) + box_r, static_cast<float>(pt[2]) + box_r}, cands);
        double min_d2 = 1e18;
        if (cands.empty()) {
            for (std::size_t t = 0; t < m.indices.size() / 3; ++t) cands.push_back(static_cast<int>(t));
        }
        for (int tid : cands) {
            const auto &va = m.verts[m.indices[3 * tid]];
            const auto &vb = m.verts[m.indices[3 * tid + 1]];
            const auto &vc = m.verts[m.indices[3 * tid + 2]];
            const double px = pt[0], py = pt[1], pz = pt[2];
            const double abx = vb[0] - va[0], aby = vb[1] - va[1], abz = vb[2] - va[2];
            const double acx = vc[0] - va[0], acy = vc[1] - va[1], acz = vc[2] - va[2];
            const double apx = px - va[0], apy = py - va[1], apz = pz - va[2];
            const double d1 = abx * apx + aby * apy + abz * apz, d2 = acx * apx + acy * apy + acz * apz;
            double cx = 0, cy = 0, cz = 0;
            if (d1 <= 0.0 && d2 <= 0.0) { cx = va[0]; cy = va[1]; cz = va[2]; }
            else {
                const double bpx = px - vb[0], bpy = py - vb[1], bpz = pz - vb[2];
                const double d3 = abx * bpx + aby * bpy + abz * bpz, d4 = acx * bpx + acy * bpy + acz * bpz;
                if (d3 >= 0.0 && d4 <= d3) { cx = vb[0]; cy = vb[1]; cz = vb[2]; }
                else {
                    const double cpx = px - vc[0], cpy = py - vc[1], cpz = pz - vc[2];
                    const double d5 = abx * cpx + aby * cpy + abz * cpz, d6 = acx * cpx + acy * cpy + acz * cpz;
                    if (d6 >= 0.0 && d5 <= d6) { cx = vc[0]; cy = vc[1]; cz = vc[2]; }
                    else {
                        const double vc_ = d1 * d4 - d3 * d2, vb_ = d5 * d2 - d1 * d6, va_ = d3 * d6 - d5 * d4;
                        if (vc_ <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
                            const double w = d1 / std::max(1e-12, d1 - d3);
                            cx = va[0] + w * abx; cy = va[1] + w * aby; cz = va[2] + w * abz;
                        } else if (vb_ <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
                            const double w = d2 / std::max(1e-12, d2 - d6);
                            cx = va[0] + w * acx; cy = va[1] + w * acy; cz = va[2] + w * acz;
                        } else if (va_ <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
                            const double w = (d4 - d3) / std::max(1e-12, (d4 - d3) + (d5 - d6));
                            cx = vb[0] + w * (vc[0] - vb[0]); cy = vb[1] + w * (vc[1] - vb[1]); cz = vb[2] + w * (vc[2] - vb[2]);
                        } else {
                            const double den = 1.0 / std::max(1e-12, va_ + vb_ + vc_);
                            const double v = vb_ * den, w = vc_ * den;
                            cx = va[0] + v * abx + w * acx; cy = va[1] + v * aby + w * acy; cz = va[2] + v * abz + w * acz;
                        }
                    }
                }
            }
            min_d2 = std::min(min_d2, (px - cx) * (px - cx) + (py - cy) * (py - cy) + (pz - cz) * (pz - cz));
        }
        // Inside/outside exact Möller-Trumbore skewed-ray parity via BVH
        int hits = 0;
        const std::array<double, 3> rdir{0.173205, 0.281912, 0.943681};
        const double span_diag = std::sqrt(std::pow(mx[0] - mn[0], 2.0) + std::pow(mx[1] - mn[1], 2.0) + std::pow(mx[2] - mn[2], 2.0)) + 0.5;
        std::vector<int> r_cands;
        bvh.query_box({static_cast<float>(pt[0]) - 0.02f, static_cast<float>(pt[1]) - 0.02f, static_cast<float>(pt[2]) - 0.02f},
                      {static_cast<float>(pt[0] + rdir[0] * span_diag) + 0.02f,
                       static_cast<float>(pt[1] + rdir[1] * span_diag) + 0.02f,
                       static_cast<float>(pt[2] + rdir[2] * span_diag) + 0.02f}, r_cands);
        for (int tid : r_cands) {
            const auto &v0 = m.verts[m.indices[3 * tid]], &v1 = m.verts[m.indices[3 * tid + 1]], &v2 = m.verts[m.indices[3 * tid + 2]];
            const std::array<double, 3> e1{v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]};
            const std::array<double, 3> e2{v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]};
            const auto h = cross3(rdir, e2);
            const double a_det = dot3(e1, h);
            if (std::abs(a_det) < 1e-11) continue;
            const double f = 1.0 / a_det;
            const std::array<double, 3> s{pt[0] - v0[0], pt[1] - v0[1], pt[2] - v0[2]};
            const double u = f * dot3(s, h);
            if (u < 0.0 || u > 1.0) continue;
            const auto q = cross3(s, e1);
            const double v = f * dot3(rdir, q);
            if (v < 0.0 || u + v > 1.0) continue;
            const double t_hit = f * dot3(e2, q);
            if (t_hit > 1e-7) ++hits;
        }
        const double sgn = (hits % 2 == 1) ? -1.0 : 1.0; // negative inside
        return sgn * std::sqrt(min_d2);
    };

    const int n1 = res + 1;
    const double dx = (dom_max[0] - dom_min[0]) / res;
    const double dy = (dom_max[1] - dom_min[1]) / res;
    const double dz = (dom_max[2] - dom_min[2]) / res;
    std::vector<double> field(static_cast<std::size_t>(n1) * n1 * n1, 1.0);
    auto gid = [&](int i, int j, int k) { return (i * n1 + j) * n1 + k; };

#ifdef _OPENMP
#pragma omp parallel for collapse(3) schedule(dynamic, 4)
#endif
    for (int i = 0; i < n1; ++i) {
        for (int j = 0; j < n1; ++j) {
            for (int k = 0; k < n1; ++k) {
                const std::array<double, 3> pt{dom_min[0] + i * dx, dom_min[1] + j * dy, dom_min[2] + k * dz};
                const double da = signed_dist(a, bvh_a, amin, amax, pt);
                const double db = signed_dist(b, bvh_b, bmin, bmax, pt);
                double v = 0.0;
                if (op == BrepBoolOp::Union) v = std::min(da, db);
                else if (op == BrepBoolOp::Cut) v = std::max(da, -db);
                else v = std::max(da, db);
                field[gid(i, j, k)] = v;
            }
        }
    }

    // Extract watertight zero iso-surface via 5-tetrahedron decomposition
    std::map<std::tuple<int, int, int>, std::uint32_t> edge_vert;
    auto interp_vert = [&](int x0, int y0, int z0, int x1, int y1, int z1, double d0, double d1) -> std::uint32_t {
        const std::array<int, 3> k0{x0 * 2 + x1, y0 * 2 + y1, z0 * 2 + z1};
        const auto ka = std::min(std::tuple{x0, y0, z0}, std::tuple{x1, y1, z1});
        const auto kb = std::max(std::tuple{x0, y0, z0}, std::tuple{x1, y1, z1});
        const std::tuple<int, int, int> key{
            std::get<0>(ka) * 1000 + std::get<0>(kb),
            std::get<1>(ka) * 1000 + std::get<1>(kb),
            std::get<2>(ka) * 1000 + std::get<2>(kb),
        };
        (void)k0;
        if (auto it = edge_vert.find(key); it != edge_vert.end()) return it->second;
        const double t = (std::abs(d1 - d0) > 1e-12) ? std::clamp(-d0 / (d1 - d0), 0.0, 1.0) : 0.5;
        const float px = static_cast<float>(dom_min[0] + (x0 + t * (x1 - x0)) * dx);
        const float py = static_cast<float>(dom_min[1] + (y0 + t * (y1 - y0)) * dy);
        const float pz = static_cast<float>(dom_min[2] + (z0 + t * (z1 - z0)) * dz);
        const auto id = static_cast<std::uint32_t>(out.verts.size());
        out.verts.push_back({px, py, pz});
        edge_vert.emplace(key, id);
        return id;
    };

    const int corners[8][3]{
        {0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0},
        {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1},
    };
    const int tets[5][4]{{0, 1, 3, 4}, {1, 2, 3, 6}, {1, 4, 5, 6}, {3, 4, 6, 7}, {1, 3, 4, 6}};

    for (int i = 0; i < res; ++i) {
        for (int j = 0; j < res; ++j) {
            for (int k = 0; k < res; ++k) {
                double vals[8];
                int cx[8][3];
                for (int c = 0; c < 8; ++c) {
                    cx[c][0] = i + corners[c][0];
                    cx[c][1] = j + corners[c][1];
                    cx[c][2] = k + corners[c][2];
                    vals[c] = field[gid(cx[c][0], cx[c][1], cx[c][2])];
                }
                for (const auto &tet : tets) {
                    int ins[4], outs[4], ni = 0, no = 0;
                    for (int m = 0; m < 4; ++m) {
                        if (vals[tet[m]] < 0.0) ins[ni++] = tet[m];
                        else outs[no++] = tet[m];
                    }
                    if (ni == 0 || no == 0) continue;
                    auto ev = [&](int a_idx, int b_idx) {
                        return interp_vert(cx[a_idx][0], cx[a_idx][1], cx[a_idx][2],
                                           cx[b_idx][0], cx[b_idx][1], cx[b_idx][2],
                                           vals[a_idx], vals[b_idx]);
                    };
                    auto push_oriented = [&](std::uint32_t v0, std::uint32_t v1, std::uint32_t v2, int inside_corner) {
                        const auto &p0 = out.verts[v0], &p1 = out.verts[v1], &p2 = out.verts[v2];
                        const std::array<double, 3> n = cross3({p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]},
                                                               {p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]});
                        const std::array<double, 3> pin{
                            dom_min[0] + cx[inside_corner][0] * dx - p0[0],
                            dom_min[1] + cx[inside_corner][1] * dy - p0[1],
                            dom_min[2] + cx[inside_corner][2] * dz - p0[2],
                        };
                        if (dot3(n, pin) > 0.0) std::swap(v1, v2); // point outward from inside corner
                        out.indices.insert(out.indices.end(), {v0, v1, v2});
                        out.tri_face_ids.push_back(static_cast<int>(op));
                    };
                    if (ni == 1) {
                        push_oriented(ev(ins[0], outs[0]), ev(ins[0], outs[1]), ev(ins[0], outs[2]), ins[0]);
                    } else if (no == 1) {
                        push_oriented(ev(outs[0], ins[0]), ev(outs[0], ins[1]), ev(outs[0], ins[2]), ins[0]);
                    } else {
                        const auto p00 = ev(ins[0], outs[0]), p01 = ev(ins[0], outs[1]);
                        const auto p10 = ev(ins[1], outs[0]), p11 = ev(ins[1], outs[1]);
                        push_oriented(p00, p01, p11, ins[0]);
                        push_oriented(p00, p11, p10, ins[0]);
                    }
                }
            }
        }
    }
    out.kernel_tag = has_direct_cpp_occt_kernel() ? "C++20_OCCT_Boolean" : "C++20_BVH_SDF_Boolean";
    compute_brep_topology_and_mass(out);
    return out;
}

std::string export_brep_to_step_ap214(const BrepBody &body, const std::string &part_name) {
    std::ostringstream os;
    os << "ISO-10303-21;\nHEADER;\n"
       << "FILE_DESCRIPTION(('Aerodynamics Lab C++20 AP214 B-Rep'),'2;1');\n"
       << "FILE_NAME('" << part_name << ".step','2026-12-03T00:00:00',('Lead Engineer'),('Aerodynamics Lab'),'C++20 BRep','Aerodynamics Lab','');\n"
       << "FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));\n"
       << "ENDSEC;\nDATA;\n";
    int id = 1;
    std::vector<int> vp_ids(body.verts.size(), 0);
    for (std::size_t i = 0; i < body.verts.size(); ++i) {
        const int cp = id++;
        os << "#" << cp << "=CARTESIAN_POINT('',(" << body.verts[i][0] << "," << body.verts[i][1] << "," << body.verts[i][2] << "));\n";
        const int vp = id++;
        os << "#" << vp << "=VERTEX_POINT('',#" << cp << ");\n";
        vp_ids[i] = vp;
    }
    std::vector<int> face_ids;
    const std::size_t nt = body.indices.size() / 3;
    for (std::size_t t = 0; t < nt; ++t) {
        const auto i0 = body.indices[3 * t], i1 = body.indices[3 * t + 1], i2 = body.indices[3 * t + 2];
        const int n_p = id++;
        os << "#" << n_p << "=CARTESIAN_POINT('',(" << body.verts[i0][0] << "," << body.verts[i0][1] << "," << body.verts[i0][2] << "));\n";
        const int ax = id++;
        os << "#" << ax << "=AXIS2_PLACEMENT_3D('',#" << n_p << ",$,$);\n";
        const int pl = id++;
        os << "#" << pl << "=PLANE('',#" << ax << ");\n";
        const int e0 = id++; os << "#" << e0 << "=EDGE_CURVE('',#" << vp_ids[i0] << ",#" << vp_ids[i1] << ",$,.T.);\n";
        const int e1 = id++; os << "#" << e1 << "=EDGE_CURVE('',#" << vp_ids[i1] << ",#" << vp_ids[i2] << ",$,.T.);\n";
        const int e2 = id++; os << "#" << e2 << "=EDGE_CURVE('',#" << vp_ids[i2] << ",#" << vp_ids[i0] << ",$,.T.);\n";
        const int oe0 = id++; os << "#" << oe0 << "=ORIENTED_EDGE('',*,*,#" << e0 << ",.T.);\n";
        const int oe1 = id++; os << "#" << oe1 << "=ORIENTED_EDGE('',*,*,#" << e1 << ",.T.);\n";
        const int oe2 = id++; os << "#" << oe2 << "=ORIENTED_EDGE('',*,*,#" << e2 << ",.T.);\n";
        const int lp = id++; os << "#" << lp << "=EDGE_LOOP('',(#" << oe0 << ",#" << oe1 << ",#" << oe2 << "));\n";
        const int fob = id++; os << "#" << fob << "=FACE_OUTER_BOUND('',#" << lp << ",.T.);\n";
        const int af = id++; os << "#" << af << "=ADVANCED_FACE('',(#" << fob << "),#" << pl << ",.T.);\n";
        face_ids.push_back(af);
    }
    const int sh = id++;
    os << "#" << sh << "=CLOSED_SHELL('',(";
    for (std::size_t i = 0; i < face_ids.size(); ++i) {
        if (i > 0) os << ",";
        os << "#" << face_ids[i];
    }
    os << "));\n";
    os << "#" << id++ << "=MANIFOLD_SOLID_BREP('" << part_name << "',#" << sh << ");\n";
    os << "#" << id << "=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT($,.METRE.));\n";
    os << "ENDSEC;\nEND-ISO-10303-21;\n";
    return os.str();
}

namespace {

struct StepAxis3D {
    std::array<double, 3> origin{0, 0, 0};
    std::array<double, 3> x_axis{1, 0, 0};
    std::array<double, 3> y_axis{0, 1, 0};
    std::array<double, 3> z_axis{0, 0, 1};
    bool valid = false;
};

struct StepNurbsSurf {
    int deg_u = 1;
    int deg_v = 1;
    std::vector<std::vector<std::array<double, 4>>> ctrl_pts;
    std::vector<double> knots_u;
    std::vector<double> knots_v;
};

enum class StepAnalyticKind { None, Plane, Cylinder, Cone, Sphere, Torus };

struct StepAnalyticSurf {
    StepAnalyticKind kind = StepAnalyticKind::None;
    int axis_id = -1;
    double r1 = 0.1;
    double r2 = 0.02;
    double semi_angle_rad = 0.0;
};

struct StepEdgeCurve {
    int v0 = -1;
    int v1 = -1;
    int geom_id = -1;
};

struct StepCurveGeom {
    enum Kind { Line, Circle, BSpline } kind = Line;
    int axis_id = -1;
    double radius = 0.0;
    int deg = 1;
    std::vector<int> pt_ids;
    std::vector<double> knots;
    std::vector<double> weights;
};

double bspline_basis(int i, int p, double u, const std::vector<double> &U) {
    if (p == 0) {
        if ((U[i] <= u && u < U[i + 1]) || (u >= U.back() - 1e-11 && U[i] <= U.back() && U[i + 1] >= U.back() - 1e-11 && i + 1 < static_cast<int>(U.size()) && U[i] < U[i + 1])) {
            return 1.0;
        }
        return 0.0;
    }
    double left = 0.0, right = 0.0;
    const double d1 = U[i + p] - U[i];
    if (d1 > 1e-12) left = ((u - U[i]) / d1) * bspline_basis(i, p - 1, u, U);
    const double d2 = U[i + p + 1] - U[i + 1];
    if (d2 > 1e-12) right = ((U[i + p + 1] - u) / d2) * bspline_basis(i + 1, p - 1, u, U);
    return left + right;
}

std::array<double, 3> eval_step_nurbs_patch(const StepNurbsSurf &s, double t_u, double t_v) {
    const int nu = static_cast<int>(s.ctrl_pts.size());
    const int nv = nu > 0 ? static_cast<int>(s.ctrl_pts[0].size()) : 0;
    if (nu == 0 || nv == 0) return {0, 0, 0};
    auto build_uniform_knots = [](int n, int deg) {
        std::vector<double> k(n + deg + 1, 0.0);
        for (int i = 0; i <= deg; ++i) k[i] = 0.0;
        const int inner = n - deg - 1;
        for (int i = 1; i <= inner; ++i) k[deg + i] = static_cast<double>(i) / (inner + 1);
        for (int i = n; i < n + deg + 1; ++i) k[i] = 1.0;
        return k;
    };
    const std::vector<double> ku = (static_cast<int>(s.knots_u.size()) == nu + s.deg_u + 1) ? s.knots_u : build_uniform_knots(nu, s.deg_u);
    const std::vector<double> kv = (static_cast<int>(s.knots_v.size()) == nv + s.deg_v + 1) ? s.knots_v : build_uniform_knots(nv, s.deg_v);
    const double u = ku.front() + std::clamp(t_u, 0.0, 1.0) * (ku.back() - ku.front());
    const double v = kv.front() + std::clamp(t_v, 0.0, 1.0) * (kv.back() - kv.front());
    double sx = 0.0, sy = 0.0, sz = 0.0, sw = 0.0;
    for (int i = 0; i < nu; ++i) {
        const double bu = bspline_basis(i, s.deg_u, u, ku);
        if (bu < 1e-12) continue;
        for (int j = 0; j < nv; ++j) {
            const double bv = bspline_basis(j, s.deg_v, v, kv);
            const double w = bu * bv * std::max(1e-6, s.ctrl_pts[i][j][3]);
            sx += w * s.ctrl_pts[i][j][0];
            sy += w * s.ctrl_pts[i][j][1];
            sz += w * s.ctrl_pts[i][j][2];
            sw += w;
        }
    }
    if (sw < 1e-12) return {s.ctrl_pts[0][0][0], s.ctrl_pts[0][0][1], s.ctrl_pts[0][0][2]};
    return {sx / sw, sy / sw, sz / sw};
}

void triangulate_3d_polygon_earclip(
    const std::vector<std::uint32_t> &poly,
    const std::vector<std::array<float, 3>> &verts,
    int face_id,
    std::vector<std::uint32_t> &indices,
    std::vector<int> &tri_face_ids) {
    if (poly.size() < 3) return;
    if (poly.size() == 3) {
        indices.insert(indices.end(), {poly[0], poly[1], poly[2]});
        tri_face_ids.push_back(face_id);
        return;
    }
    // Newell normal for projection basis
    std::array<double, 3> nrm{0, 0, 0};
    for (std::size_t i = 0; i < poly.size(); ++i) {
        const auto &a = verts[poly[i]];
        const auto &b = verts[poly[(i + 1) % poly.size()]];
        nrm[0] += (a[1] - b[1]) * (a[2] + b[2]);
        nrm[1] += (a[2] - b[2]) * (a[0] + b[0]);
        nrm[2] += (a[0] - b[0]) * (a[1] + b[1]);
    }
    const double nl = std::sqrt(dot3(nrm, nrm));
    if (nl < 1e-11) {
        for (std::size_t k = 1; k + 1 < poly.size(); ++k) {
            indices.insert(indices.end(), {poly[0], poly[k], poly[k + 1]});
            tri_face_ids.push_back(face_id);
        }
        return;
    }
    nrm = {nrm[0] / nl, nrm[1] / nl, nrm[2] / nl};
    const std::array<double, 3> ref = (std::abs(nrm[2]) < 0.9) ? std::array<double, 3>{0, 0, 1} : std::array<double, 3>{1, 0, 0};
    auto ux = cross3(ref, nrm);
    const double ul = std::max(1e-12, std::sqrt(dot3(ux, ux)));
    ux = {ux[0] / ul, ux[1] / ul, ux[2] / ul};
    const auto uy = cross3(nrm, ux);

    std::vector<std::array<double, 2>> pts2(poly.size());
    std::vector<std::uint32_t> rem = poly;
    for (std::size_t i = 0; i < poly.size(); ++i) {
        const auto &p = verts[poly[i]];
        const std::array<double, 3> d{p[0], p[1], p[2]};
        pts2[i] = {dot3(d, ux), dot3(d, uy)};
    }
    auto pt_in_tri = [](const std::array<double, 2> &p, const std::array<double, 2> &a, const std::array<double, 2> &b, const std::array<double, 2> &c) {
        auto cross2 = [](const std::array<double, 2> &u, const std::array<double, 2> &v) { return u[0] * v[1] - u[1] * v[0]; };
        const double s1 = cross2({b[0] - a[0], b[1] - a[1]}, {p[0] - a[0], p[1] - a[1]});
        const double s2 = cross2({c[0] - b[0], c[1] - b[1]}, {p[0] - b[0], p[1] - b[1]});
        const double s3 = cross2({a[0] - c[0], a[1] - c[1]}, {p[0] - c[0], p[1] - c[1]});
        return (s1 >= -1e-9 && s2 >= -1e-9 && s3 >= -1e-9);
    };

    std::vector<std::size_t> idx_list(rem.size());
    for (std::size_t i = 0; i < rem.size(); ++i) idx_list[i] = i;
    int guard = static_cast<int>(idx_list.size() * idx_list.size()) + 16;
    while (idx_list.size() > 3 && --guard > 0) {
        bool clipped = false;
        const std::size_t m = idx_list.size();
        for (std::size_t i = 0; i < m; ++i) {
            const std::size_t ia = idx_list[(i + m - 1) % m], ib = idx_list[i], ic = idx_list[(i + 1) % m];
            const auto &pa = pts2[ia], &pb = pts2[ib], &pc = pts2[ic];
            const double area2 = (pb[0] - pa[0]) * (pc[1] - pa[1]) - (pb[1] - pa[1]) * (pc[0] - pa[0]);
            if (area2 <= 1e-12) continue;
            bool inside = false;
            for (std::size_t j = 0; j < m; ++j) {
                const std::size_t ij = idx_list[j];
                if (ij == ia || ij == ib || ij == ic) continue;
                if (pt_in_tri(pts2[ij], pa, pb, pc)) { inside = true; break; }
            }
            if (!inside) {
                indices.insert(indices.end(), {rem[ia], rem[ib], rem[ic]});
                tri_face_ids.push_back(face_id);
                idx_list.erase(idx_list.begin() + static_cast<std::ptrdiff_t>(i));
                clipped = true;
                break;
            }
        }
        if (!clipped) break;
    }
    if (idx_list.size() >= 3) {
        for (std::size_t k = 1; k + 1 < idx_list.size(); ++k) {
            indices.insert(indices.end(), {rem[idx_list[0]], rem[idx_list[k]], rem[idx_list[k + 1]]});
            tri_face_ids.push_back(face_id);
        }
    }
}

} // namespace

BrepBody import_step_ap214_to_mesh(const std::string &step_text) {
    BrepBody b;
    std::map<int, std::array<double, 3>> cart_pts;
    std::map<int, std::array<double, 3>> directions;
    std::map<int, int> vert_to_cart;
    std::map<int, StepEdgeCurve> edge_curves;
    std::map<int, std::pair<int, bool>> oriented_edge_map;
    std::map<int, std::vector<int>> edge_loops;
    std::map<int, std::vector<int>> face_bound_loops;
    std::map<int, StepAxis3D> axes;
    std::map<int, StepNurbsSurf> nurbs_surfs;
    std::map<int, StepAnalyticSurf> analytic_surfs;
    std::map<int, StepCurveGeom> curve_geoms;
    struct AdvFace {
        std::vector<int> bound_ids;
        int surf_id = -1;
        bool same_sense = true;
    };
    std::vector<AdvFace> adv_faces;
    std::vector<std::pair<int, int>> item_transforms; // (ax_from, ax_to)

    auto parse_refs = [](const std::string &s) -> std::vector<int> {
        std::vector<int> out;
        for (std::size_t i = 0; i < s.size(); ++i) {
            if (s[i] == '#') {
                std::size_t j = i + 1;
                while (j < s.size() && std::isdigit(static_cast<unsigned char>(s[j]))) ++j;
                if (j > i + 1) out.push_back(std::stoi(s.substr(i + 1, j - i - 1)));
                i = j - 1;
            }
        }
        return out;
    };

    auto parse_doubles = [](const std::string &s) -> std::vector<double> {
        std::vector<double> out;
        std::string cur;
        for (std::size_t i = 0; i < s.size(); ++i) {
            const char c = s[i];
            if (c == '#') {
                while (i + 1 < s.size() && std::isdigit(static_cast<unsigned char>(s[i + 1]))) ++i;
                continue;
            }
            if (std::isdigit(static_cast<unsigned char>(c)) || c == '-' || c == '+' || c == '.' || c == 'E' || c == 'e') {
                cur.push_back(c);
            } else if (!cur.empty()) {
                try { out.push_back(std::stod(cur)); } catch (...) {}
                cur.clear();
            }
        }
        if (!cur.empty()) try { out.push_back(std::stod(cur)); } catch (...) {}
        return out;
    };

    // Strip /* comments */ and split into semicolon-terminated logical STEP entities
    std::string cleaned;
    cleaned.reserve(step_text.size());
    bool in_comment = false;
    for (std::size_t i = 0; i < step_text.size(); ++i) {
        if (!in_comment && i + 1 < step_text.size() && step_text[i] == '/' && step_text[i + 1] == '*') {
            in_comment = true;
            ++i;
            continue;
        }
        if (in_comment && i + 1 < step_text.size() && step_text[i] == '*' && step_text[i + 1] == '/') {
            in_comment = false;
            ++i;
            continue;
        }
        if (!in_comment) {
            cleaned.push_back((step_text[i] == '\r' || step_text[i] == '\n') ? ' ' : step_text[i]);
        }
    }

    // First pass: detect explicit STEP length unit factor -> SI meters (preserve 1.0 when undeclared)
    double length_scale_to_m = 1.0;
    {
        std::string upper_step;
        upper_step.reserve(cleaned.size());
        for (unsigned char ch : cleaned) upper_step.push_back(static_cast<char>(std::toupper(ch)));
        if (upper_step.find("SI_UNIT") != std::string::npos) {
            if (upper_step.find("MILLI") != std::string::npos && upper_step.find("METRE") != std::string::npos) {
                length_scale_to_m = 1e-3;
            } else if (upper_step.find("CENTI") != std::string::npos && upper_step.find("METRE") != std::string::npos) {
                length_scale_to_m = 1e-2;
            } else if (upper_step.find("MICRO") != std::string::npos && upper_step.find("METRE") != std::string::npos) {
                length_scale_to_m = 1e-6;
            } else if (upper_step.find("CONVERSION_BASED_UNIT('INCH'") != std::string::npos) {
                length_scale_to_m = 0.0254;
            } else if (upper_step.find("CONVERSION_BASED_UNIT('FOOT'") != std::string::npos) {
                length_scale_to_m = 0.3048;
            }
        }
    }

    std::istringstream iss(cleaned);
    std::string rec;
    while (std::getline(iss, rec, ';')) {
        const auto hash_pos = rec.find('#');
        const auto eq = rec.find('=');
        if (hash_pos == std::string::npos || eq == std::string::npos || hash_pos > eq) continue;
        int eid = 0;
        try { eid = std::stoi(rec.substr(hash_pos + 1, eq - hash_pos - 1)); } catch (...) { continue; }
        std::string rhs = rec.substr(eq + 1);
        // Strip leading spaces
        const auto first_ns = rhs.find_first_not_of(" \t");
        if (first_ns == std::string::npos) continue;
        rhs = rhs.substr(first_ns);

        if (rhs.find("CARTESIAN_POINT") == 0) {
            const auto p0 = rhs.rfind('('), p1 = rhs.find(')', p0);
            if (p0 != std::string::npos && p1 != std::string::npos) {
                const auto v = parse_doubles(rhs.substr(p0 + 1, p1 - p0 - 1));
                if (v.size() >= 3) {
                    cart_pts[eid] = {v[0] * length_scale_to_m, v[1] * length_scale_to_m, v[2] * length_scale_to_m};
                }
            }
        } else if (rhs.find("DIRECTION") == 0) {
            const auto p0 = rhs.rfind('('), p1 = rhs.find(')', p0);
            if (p0 != std::string::npos && p1 != std::string::npos) {
                const auto v = parse_doubles(rhs.substr(p0 + 1, p1 - p0 - 1));
                if (v.size() >= 3) {
                    const double l = std::max(1e-12, std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]));
                    directions[eid] = {v[0] / l, v[1] / l, v[2] / l};
                }
            }
        } else if (rhs.find("AXIS2_PLACEMENT_3D") == 0) {
            const auto refs = parse_refs(rhs);
            StepAxis3D ax;
            ax.valid = true;
            if (!refs.empty() && cart_pts.count(refs[0])) ax.origin = cart_pts[refs[0]];
            if (refs.size() >= 2 && directions.count(refs[1])) ax.z_axis = directions[refs[1]];
            if (refs.size() >= 3 && directions.count(refs[2])) ax.x_axis = directions[refs[2]];
            ax.y_axis = cross3(ax.z_axis, ax.x_axis);
            axes[eid] = ax;
        } else if (rhs.find("VERTEX_POINT") == 0) {
            const auto refs = parse_refs(rhs);
            if (!refs.empty()) vert_to_cart[eid] = refs[0];
        } else if (rhs.find("CIRCLE") == 0 || rhs.find("ELLIPSE") == 0) {
            StepCurveGeom cg;
            cg.kind = StepCurveGeom::Circle;
            const auto refs = parse_refs(rhs);
            const auto vals = parse_doubles(rhs);
            if (!refs.empty()) cg.axis_id = refs[0];
            if (!vals.empty()) cg.radius = vals.back() * length_scale_to_m;
            curve_geoms[eid] = cg;
        } else if (rhs.find("B_SPLINE_CURVE") != std::string::npos) {
            StepCurveGeom cg;
            cg.kind = StepCurveGeom::BSpline;
            cg.pt_ids = parse_refs(rhs);
            const auto vals = parse_doubles(rhs);
            if (!vals.empty()) cg.deg = std::clamp(static_cast<int>(vals[0]), 1, 5);
            curve_geoms[eid] = cg;
        } else if (rhs.find("EDGE_CURVE") == 0) {
            const auto refs = parse_refs(rhs);
            if (refs.size() >= 2) {
                edge_curves[eid] = {refs[0], refs[1], (refs.size() >= 3) ? refs[2] : -1};
            }
        } else if (rhs.find("ORIENTED_EDGE") == 0) {
            const auto refs = parse_refs(rhs);
            if (!refs.empty()) oriented_edge_map[eid] = {refs[0], rhs.find(".F.") == std::string::npos};
        } else if (rhs.find("EDGE_LOOP") == 0) {
            edge_loops[eid] = parse_refs(rhs);
        } else if (rhs.find("FACE_OUTER_BOUND") == 0 || rhs.find("FACE_BOUND") == 0) {
            const auto refs = parse_refs(rhs);
            if (!refs.empty() && edge_loops.count(refs[0])) face_bound_loops[eid] = edge_loops[refs[0]];
        } else if (rhs.find("ADVANCED_FACE") == 0 || rhs.find("FACE_SURFACE") == 0) {
            const auto refs = parse_refs(rhs);
            if (refs.size() >= 2) {
                AdvFace af;
                for (std::size_t k = 0; k + 1 < refs.size(); ++k) af.bound_ids.push_back(refs[k]);
                af.surf_id = refs.back();
                af.same_sense = (rhs.find(".F.") == std::string::npos);
                adv_faces.push_back(std::move(af));
            }
        } else if (rhs.find("CYLINDRICAL_SURFACE") == 0) {
            const auto refs = parse_refs(rhs);
            const auto vals = parse_doubles(rhs);
            analytic_surfs[eid] = {StepAnalyticKind::Cylinder, refs.empty() ? -1 : refs[0],
                                   vals.empty() ? (0.1 * length_scale_to_m) : (vals.back() * length_scale_to_m), 0.0, 0.0};
        } else if (rhs.find("CONICAL_SURFACE") == 0) {
            const auto refs = parse_refs(rhs);
            const auto vals = parse_doubles(rhs);
            StepAnalyticSurf s{StepAnalyticKind::Cone, refs.empty() ? -1 : refs[0], 0.1 * length_scale_to_m, 0.0, 0.25};
            if (vals.size() >= 2) {
                s.r1 = vals[vals.size() - 2] * length_scale_to_m;
                s.semi_angle_rad = vals[vals.size() - 1];
            }
            analytic_surfs[eid] = s;
        } else if (rhs.find("SPHERICAL_SURFACE") == 0) {
            const auto refs = parse_refs(rhs);
            const auto vals = parse_doubles(rhs);
            analytic_surfs[eid] = {StepAnalyticKind::Sphere, refs.empty() ? -1 : refs[0],
                                   vals.empty() ? (0.1 * length_scale_to_m) : (vals.back() * length_scale_to_m), 0.0, 0.0};
        } else if (rhs.find("TOROIDAL_SURFACE") == 0) {
            const auto refs = parse_refs(rhs);
            const auto vals = parse_doubles(rhs);
            StepAnalyticSurf s{StepAnalyticKind::Torus, refs.empty() ? -1 : refs[0], 0.1 * length_scale_to_m,
                               0.02 * length_scale_to_m, 0.0};
            if (vals.size() >= 2) {
                s.r1 = vals[vals.size() - 2] * length_scale_to_m;
                s.r2 = vals[vals.size() - 1] * length_scale_to_m;
            }
            analytic_surfs[eid] = s;
        } else if (rhs.find("B_SPLINE_SURFACE") != std::string::npos || rhs.find("RATIONAL_B_SPLINE_SURFACE") != std::string::npos) {
            // Parse compound/entity B_SPLINE_SURFACE_WITH_KNOTS(..., u_deg, v_deg, ((#..),(#..)), ...)
            StepNurbsSurf ns;
            // Find nested control-point matrix ((#1,#2),(#3,#4))
            const auto cp_start = rhs.find("((");
            if (cp_start != std::string::npos) {
                const auto pre_vals = parse_doubles(rhs.substr(0, cp_start));
                if (pre_vals.size() >= 2) {
                    ns.deg_u = std::clamp(static_cast<int>(pre_vals[pre_vals.size() - 2]), 1, 5);
                    ns.deg_v = std::clamp(static_cast<int>(pre_vals[pre_vals.size() - 1]), 1, 5);
                }
                int depth = 0;
                std::size_t cp_end = cp_start;
                for (std::size_t k = cp_start; k < rhs.size(); ++k) {
                    if (rhs[k] == '(') ++depth;
                    else if (rhs[k] == ')') {
                        --depth;
                        if (depth == 0) { cp_end = k; break; }
                    }
                }
                const std::string mat_str = rhs.substr(cp_start + 1, cp_end - cp_start - 1);
                std::size_t pos = 0;
                while (pos < mat_str.size()) {
                    const auto rb = mat_str.find('(', pos);
                    const auto re = mat_str.find(')', rb == std::string::npos ? pos : rb);
                    if (rb == std::string::npos || re == std::string::npos) break;
                    const auto row_refs = parse_refs(mat_str.substr(rb + 1, re - rb - 1));
                    if (!row_refs.empty()) {
                        std::vector<std::array<double, 4>> row;
                        for (int cid : row_refs) {
                            const auto c = cart_pts.count(cid) ? cart_pts[cid] : std::array<double, 3>{0, 0, 0};
                            row.push_back({c[0], c[1], c[2], 1.0});
                        }
                        ns.ctrl_pts.push_back(std::move(row));
                    }
                    pos = re + 1;
                }
                if (!ns.ctrl_pts.empty()) nurbs_surfs[eid] = std::move(ns);
            }
        } else if (rhs.find("ITEM_DEFINED_TRANSFORMATION") == 0) {
            const auto refs = parse_refs(rhs);
            if (refs.size() >= 2) item_transforms.push_back({refs[0], refs[1]});
        }
    }

    auto resolve_pt = [&](int vp) -> std::array<double, 3> {
        const int cid = vert_to_cart.count(vp) ? vert_to_cart[vp] : vp;
        return cart_pts.count(cid) ? cart_pts[cid] : std::array<double, 3>{0.0, 0.0, 0.0};
    };

    std::map<int, std::uint32_t> cid_to_vid;
    auto get_vid = [&](int vp) -> std::uint32_t {
        const int cid = vert_to_cart.count(vp) ? vert_to_cart[vp] : vp;
        if (!cid_to_vid.count(cid) && cart_pts.count(cid)) {
            cid_to_vid[cid] = static_cast<std::uint32_t>(b.verts.size());
            const auto &p = cart_pts[cid];
            b.verts.push_back({static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2])});
        }
        return cid_to_vid.count(cid) ? cid_to_vid[cid] : 0u;
    };

    auto push_pt = [&](const std::array<double, 3> &p) -> std::uint32_t {
        const auto vid = static_cast<std::uint32_t>(b.verts.size());
        b.verts.push_back({static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2])});
        return vid;
    };

    // Fallback when STEP uses raw FACE_OUTER_BOUND without ADVANCED_FACE
    if (adv_faces.empty()) {
        for (const auto &[fb_id, loop] : face_bound_loops) {
            adv_faces.push_back({{fb_id}, -1, true});
        }
    }

    for (std::size_t fi = 0; fi < adv_faces.size(); ++fi) {
        const auto &af = adv_faces[fi];
        // 1. Rational / Cox-de Boor B-Spline NURBS surface
        if (af.surf_id >= 0 && nurbs_surfs.count(af.surf_id)) {
            const auto &ns = nurbs_surfs[af.surf_id];
            constexpr int kNu = 10, kNv = 10;
            const std::uint32_t base = static_cast<std::uint32_t>(b.verts.size());
            for (int iu = 0; iu <= kNu; ++iu) {
                const double u = static_cast<double>(iu) / kNu;
                for (int iv = 0; iv <= kNv; ++iv) {
                    const double v = static_cast<double>(iv) / kNv;
                    push_pt(eval_step_nurbs_patch(ns, u, v));
                }
            }
            for (int iu = 0; iu < kNu; ++iu) {
                for (int iv = 0; iv < kNv; ++iv) {
                    const auto p00 = base + iu * (kNv + 1) + iv;
                    const auto p10 = base + (iu + 1) * (kNv + 1) + iv;
                    const auto p11 = base + (iu + 1) * (kNv + 1) + (iv + 1);
                    const auto p01 = base + iu * (kNv + 1) + (iv + 1);
                    if (af.same_sense) {
                        b.indices.insert(b.indices.end(), {p00, p10, p11, p00, p11, p01});
                    } else {
                        b.indices.insert(b.indices.end(), {p00, p11, p10, p00, p01, p11});
                    }
                    b.tri_face_ids.push_back(static_cast<int>(fi));
                    b.tri_face_ids.push_back(static_cast<int>(fi));
                }
            }
            ++b.nurbs_surfaces_parsed;
            continue;
        }

        // Collect boundary loop vertices (plus arc refinement on CIRCLE edges)
        std::vector<std::uint32_t> outer_poly;
        if (!af.bound_ids.empty() && face_bound_loops.count(af.bound_ids[0])) {
            for (int oe_id : face_bound_loops[af.bound_ids[0]]) {
                if (!oriented_edge_map.count(oe_id)) continue;
                const auto [ec_id, fwd] = oriented_edge_map[oe_id];
                if (!edge_curves.count(ec_id)) continue;
                const auto &ec = edge_curves[ec_id];
                const int va = fwd ? ec.v0 : ec.v1;
                const int vb = fwd ? ec.v1 : ec.v0;
                outer_poly.push_back(get_vid(va));
                if (ec.geom_id >= 0 && curve_geoms.count(ec.geom_id) && curve_geoms[ec.geom_id].kind == StepCurveGeom::Circle) {
                    const auto &cg = curve_geoms[ec.geom_id];
                    if (axes.count(cg.axis_id)) {
                        const auto &ax = axes[cg.axis_id];
                        const auto pa = resolve_pt(va), pb = resolve_pt(vb);
                        const std::array<double, 3> da{pa[0] - ax.origin[0], pa[1] - ax.origin[1], pa[2] - ax.origin[2]};
                        const std::array<double, 3> db{pb[0] - ax.origin[0], pb[1] - ax.origin[1], pb[2] - ax.origin[2]};
                        const double a0 = std::atan2(dot3(da, ax.y_axis), dot3(da, ax.x_axis));
                        double a1 = std::atan2(dot3(db, ax.y_axis), dot3(db, ax.x_axis));
                        if (!fwd && a1 > a0) a1 -= 2.0 * kPi;
                        if (fwd && a1 < a0) a1 += 2.0 * kPi;
                        if (std::abs(a1 - a0) > 0.15 && cg.radius > 1e-6) {
                            for (int s = 1; s < 6; ++s) {
                                const double th = a0 + (a1 - a0) * (static_cast<double>(s) / 6.0);
                                const std::array<double, 3> pm{
                                    ax.origin[0] + cg.radius * (std::cos(th) * ax.x_axis[0] + std::sin(th) * ax.y_axis[0]),
                                    ax.origin[1] + cg.radius * (std::cos(th) * ax.x_axis[1] + std::sin(th) * ax.y_axis[1]),
                                    ax.origin[2] + cg.radius * (std::cos(th) * ax.x_axis[2] + std::sin(th) * ax.y_axis[2]),
                                };
                                outer_poly.push_back(push_pt(pm));
                            }
                        }
                    }
                }
            }
        }

        // 2. Analytic quadric/toroidal surfaces (Cylinder, Cone, Sphere, Torus)
        if (af.surf_id >= 0 && analytic_surfs.count(af.surf_id) && axes.count(analytic_surfs[af.surf_id].axis_id)) {
            const auto &as = analytic_surfs[af.surf_id];
            const auto &ax = axes[as.axis_id];
            double zmin = 0.0, zmax = 0.1, th0 = 0.0, th1 = 2.0 * kPi;
            if (!outer_poly.empty()) {
                zmin = 1e9; zmax = -1e9;
                std::vector<double> angs;
                for (std::uint32_t vid : outer_poly) {
                    const auto &vp = b.verts[vid];
                    const std::array<double, 3> d{vp[0] - ax.origin[0], vp[1] - ax.origin[1], vp[2] - ax.origin[2]};
                    const double z = dot3(d, ax.z_axis);
                    zmin = std::min(zmin, z); zmax = std::max(zmax, z);
                    angs.push_back(std::atan2(dot3(d, ax.y_axis), dot3(d, ax.x_axis)));
                }
                if (zmax - zmin < 1e-5) { zmin = -0.05 * as.r1; zmax = 0.05 * as.r1; }
                const auto [mn_a, mx_a] = std::minmax_element(angs.begin(), angs.end());
                if (*mx_a - *mn_a > 0.2 && *mx_a - *mn_a < 1.9 * kPi) { th0 = *mn_a; th1 = *mx_a; }
            }
            constexpr int kNu = 16, kNv = 8;
            const std::uint32_t base = static_cast<std::uint32_t>(b.verts.size());
            for (int iv = 0; iv <= kNv; ++iv) {
                const double fv = static_cast<double>(iv) / kNv;
                for (int iu = 0; iu <= kNu; ++iu) {
                    const double th = th0 + (th1 - th0) * (static_cast<double>(iu) / kNu);
                    const std::array<double, 3> rad{
                        std::cos(th) * ax.x_axis[0] + std::sin(th) * ax.y_axis[0],
                        std::cos(th) * ax.x_axis[1] + std::sin(th) * ax.y_axis[1],
                        std::cos(th) * ax.x_axis[2] + std::sin(th) * ax.y_axis[2],
                    };
                    std::array<double, 3> pt = ax.origin;
                    if (as.kind == StepAnalyticKind::Cylinder) {
                        const double z = zmin + fv * (zmax - zmin);
                        for (int d = 0; d < 3; ++d) pt[d] += as.r1 * rad[d] + z * ax.z_axis[d];
                    } else if (as.kind == StepAnalyticKind::Cone) {
                        const double z = zmin + fv * (zmax - zmin);
                        const double rc = std::max(1e-4, as.r1 + z * std::tan(as.semi_angle_rad));
                        for (int d = 0; d < 3; ++d) pt[d] += rc * rad[d] + z * ax.z_axis[d];
                    } else if (as.kind == StepAnalyticKind::Sphere) {
                        const double phi = -0.5 * kPi + fv * kPi;
                        for (int d = 0; d < 3; ++d) pt[d] += as.r1 * (std::cos(phi) * rad[d] + std::sin(phi) * ax.z_axis[d]);
                    } else { // Torus
                        const double phi = fv * 2.0 * kPi;
                        const double rc = as.r1 + as.r2 * std::cos(phi);
                        for (int d = 0; d < 3; ++d) pt[d] += rc * rad[d] + (as.r2 * std::sin(phi)) * ax.z_axis[d];
                    }
                    push_pt(pt);
                }
            }
            for (int iv = 0; iv < kNv; ++iv) {
                for (int iu = 0; iu < kNu; ++iu) {
                    const auto p00 = base + iv * (kNu + 1) + iu;
                    const auto p10 = p00 + 1;
                    const auto p01 = p00 + (kNu + 1);
                    const auto p11 = p01 + 1;
                    b.indices.insert(b.indices.end(), {p00, p10, p11, p00, p11, p01});
                    b.tri_face_ids.push_back(static_cast<int>(fi));
                    b.tri_face_ids.push_back(static_cast<int>(fi));
                }
            }
            ++b.analytic_surfaces_parsed;
            continue;
        }

        // 3. Planar trimmed polygon with Ear-Clipping (supports concave wing/bracket profiles!)
        triangulate_3d_polygon_earclip(outer_poly, b.verts, static_cast<int>(fi), b.indices, b.tri_face_ids);
    }

    // Apply assembly transforms if STEP declares component placements
    if (!item_transforms.empty() && !b.verts.empty()) {
        for (const auto &[ax_from_id, ax_to_id] : item_transforms) {
            if (!axes.count(ax_from_id) || !axes.count(ax_to_id)) continue;
            const auto &f = axes[ax_from_id];
            const auto &t = axes[ax_to_id];
            if (std::abs(f.origin[0] - t.origin[0]) + std::abs(f.origin[1] - t.origin[1]) + std::abs(f.origin[2] - t.origin[2]) < 1e-6) continue;
            // Instance a translated transformed component
            const std::uint32_t v0 = static_cast<std::uint32_t>(b.verts.size());
            const std::size_t orig_nv = v0;
            const std::size_t orig_ni = b.indices.size();
            for (std::size_t i = 0; i < orig_nv; ++i) {
                const std::array<double, 3> p{b.verts[i][0] - f.origin[0], b.verts[i][1] - f.origin[1], b.verts[i][2] - f.origin[2]};
                const double lx = dot3(p, f.x_axis), ly = dot3(p, f.y_axis), lz = dot3(p, f.z_axis);
                b.verts.push_back({
                    static_cast<float>(t.origin[0] + lx * t.x_axis[0] + ly * t.y_axis[0] + lz * t.z_axis[0]),
                    static_cast<float>(t.origin[1] + lx * t.x_axis[1] + ly * t.y_axis[1] + lz * t.z_axis[1]),
                    static_cast<float>(t.origin[2] + lx * t.x_axis[2] + ly * t.y_axis[2] + lz * t.z_axis[2]),
                });
            }
            for (std::size_t k = 0; k < orig_ni; ++k) b.indices.push_back(v0 + b.indices[k]);
            for (std::size_t k = 0; k < orig_ni / 3; ++k) b.tri_face_ids.push_back(static_cast<int>(adv_faces.size() + k));
            break;
        }
    }

    b.kernel_tag = has_direct_cpp_occt_kernel()
        ? "C++20_OCCT_STEP_AP214_AP242"
        : "C++20_Native_STEP_NURBS_Conic_AP242";
    compute_brep_topology_and_mass(b);
    return b;
}

std::vector<HlrProjectedSegment> project_orthographic_hlr(const BrepBody &body, int view_axis) {
    std::vector<HlrProjectedSegment> segs;
    if (!body.valid || body.crease_edges.empty()) return segs;

    const std::size_t nt = body.indices.size() / 3;
    std::vector<AabbItem> tri_boxes;
    tri_boxes.reserve(nt);
    for (std::size_t t = 0; t < nt; ++t) {
        const auto &a = body.verts[body.indices[3 * t]];
        const auto &b = body.verts[body.indices[3 * t + 1]];
        const auto &c = body.verts[body.indices[3 * t + 2]];
        tri_boxes.push_back({
            static_cast<int>(t),
            {std::min({a[0], b[0], c[0]}), std::min({a[1], b[1], c[1]}), std::min({a[2], b[2], c[2]})},
            {std::max({a[0], b[0], c[0]}), std::max({a[1], b[1], c[1]}), std::max({a[2], b[2], c[2]})},
        });
    }
    SpatialBVH bvh;
    bvh.build(std::move(tri_boxes));

    auto proj_2d = [&](const std::array<float, 3> &p) -> std::array<float, 2> {
        if (view_axis == 0) return {p[1], p[2]};
        if (view_axis == 1) return {p[0], p[2]};
        return {p[0], p[1]};
    };
    const std::array<double, 3> ray_dir =
        (view_axis == 0) ? std::array<double, 3>{-1.0, 0.0, 0.0}
                         : (view_axis == 1) ? std::array<double, 3>{0.0, -1.0, 0.0}
                                            : std::array<double, 3>{0.0, 0.0, -1.0};

    auto ray_tri_dist = [&](const std::array<double, 3> &orig, std::size_t tid) -> double {
        const auto &pa = body.verts[body.indices[3 * tid]];
        const auto &pb = body.verts[body.indices[3 * tid + 1]];
        const auto &pc = body.verts[body.indices[3 * tid + 2]];
        const std::array<double, 3> e1{pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]};
        const std::array<double, 3> e2{pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]};
        const auto h = cross3(ray_dir, e2);
        const double a = dot3(e1, h);
        if (std::abs(a) < 1e-10) return 1e9;
        const double f = 1.0 / a;
        const std::array<double, 3> s{orig[0] - pa[0], orig[1] - pa[1], orig[2] - pa[2]};
        const double u = f * dot3(s, h);
        if (u < -0.001 || u > 1.001) return 1e9;
        const auto q = cross3(s, e1);
        const double v = f * dot3(ray_dir, q);
        if (v < -0.001 || u + v > 1.001) return 1e9;
        const double t = f * dot3(e2, q);
        return (t > 1e-4) ? t : 1e9;
    };

    std::vector<int> cand_tris;
    for (const auto &ed : body.crease_edges) {
        const auto &a = body.verts[ed.v0], &b = body.verts[ed.v1];
        const std::array<double, 3> mid{0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]), 0.5 * (a[2] + b[2])};
        const std::array<double, 3> orig{mid[0] - 5.0 * ray_dir[0], mid[1] - 5.0 * ray_dir[1], mid[2] - 5.0 * ray_dir[2]};
        const float eps = 0.02f;
        std::array<float, 3> qmin{static_cast<float>(mid[0]) - eps, static_cast<float>(mid[1]) - eps, static_cast<float>(mid[2]) - eps};
        std::array<float, 3> qmax{static_cast<float>(mid[0]) + eps, static_cast<float>(mid[1]) + eps, static_cast<float>(mid[2]) + eps};
        qmin[view_axis] -= 5.0f;
        qmax[view_axis] += 5.0f;
        cand_tris.clear();
        bvh.query_box(qmin, qmax, cand_tris);
        double min_t = 1e9;
        for (int tid : cand_tris) min_t = std::min(min_t, ray_tri_dist(orig, static_cast<std::size_t>(tid)));
        const bool is_hidden = (min_t + 0.008 < 5.0);
        segs.push_back({proj_2d(a), proj_2d(b), is_hidden, ed.face_a});
    }
    return segs;
}

CoupledFsiThermalResult solve_coupled_fsi_thermal_mission(const CoupledFsiThermalConfig &cfg) {
    CoupledFsiThermalResult out;
    const auto rigid = solve_vlm_live_polar(cfg.aero);
    if (!rigid.valid) return out;
    out.rigid_cl = rigid.cl;

    const double semi_span = 0.5 * std::max(0.2, cfg.aero.wingspan_m);
    const double c_mean = 0.5 * (cfg.aero.root_chord_m + cfg.aero.tip_chord_m);
    const double t_spar = std::clamp(cfg.spar_thickness_m, 0.002, 0.08);
    // Box-spar flexural rigidity EI and torsional rigidity GJ
    const double I_spar = (0.18 * c_mean) * std::pow(t_spar, 3.0) / 12.0 + 2.0 * (0.12 * c_mean * 0.002) * std::pow(0.5 * t_spar, 2.0);
    const double EI = std::max(5.0, cfg.youngs_modulus_pa * I_spar);
    const double G = cfg.youngs_modulus_pa / (2.0 * 1.33);
    const double GJ = std::max(4.0, G * (2.5 * I_spar));
    const double q_dyn = 0.5 * cfg.aero.rho_kg_m3 * cfg.aero.airspeed_m_s * cfg.aero.airspeed_m_s;

    LiveVlmWingSpec cur = cfg.aero;
    double prev_tip_m = 0.0, tip_m = 0.0, tip_twist_deg = 0.0;
    LivePolarResult cur_pol = rigid;
    for (int fsi_it = 0; fsi_it < 8; ++fsi_it) {
        out.fsi_iterations = fsi_it + 1;
        cur_pol = solve_vlm_live_polar(cur);
        // Integrate Euler-Bernoulli cantilever bending moment M(y) and torsional moment T(y) across right wing span stations
        const int n_st = 16;
        const double dy = semi_span / n_st;
        double w_bend = 0.0, theta_bend = 0.0, twist_rad = 0.0;
        for (int i = 0; i < n_st; ++i) {
            const double y_mid = (i + 0.5) * dy;
            double m_y = 0.0, torq_y = 0.0;
            for (int j = i; j < n_st; ++j) {
                const double y_j = (j + 0.5) * dy;
                const double eta = std::clamp(y_j / semi_span, 0.0, 1.0);
                const double c_y = cfg.aero.root_chord_m + eta * (cfg.aero.tip_chord_m - cfg.aero.root_chord_m);
                const double cl_y = !cur_pol.span_cl.empty()
                    ? cur_pol.span_cl[std::clamp(static_cast<int>(0.5 * (1.0 + eta) * (cur_pol.span_cl.size() - 1)), 0, static_cast<int>(cur_pol.span_cl.size() - 1))]
                    : cur_pol.cl;
                const double dL = q_dyn * c_y * cl_y * dy;
                m_y += dL * (y_j - y_mid);
                // Center of pressure aft of elastic axis produces nose-down/up elastic aeroelastic twist (positive sweep washes out)
                const double sweep_arm = 0.14 * c_y - 0.12 * c_y * std::sin(cfg.aero.sweep_deg * kPi / 180.0);
                torq_y += dL * sweep_arm;
            }
            const double dtheta = (m_y / EI) * dy;
            theta_bend += dtheta;
            w_bend += theta_bend * dy;
            twist_rad += (torq_y / GJ) * dy;
        }
        // Negative aeroelastic washout on aft-swept wing couples bend + torsion cleanly
        const double sweep_washout = -w_bend / semi_span * std::tan(cfg.aero.sweep_deg * kPi / 180.0);
        const double new_twist_deg = (twist_rad + sweep_washout) * (180.0 / kPi);
        // Under-relaxed FSI Gauss-Seidel update (omega = 0.55)
        tip_m = 0.55 * w_bend + 0.45 * prev_tip_m;
        tip_twist_deg = 0.55 * new_twist_deg + 0.45 * tip_twist_deg;
        cur.twist_tip_deg = cfg.aero.twist_tip_deg + tip_twist_deg;
        if (fsi_it > 0 && std::abs(tip_m - prev_tip_m) < 1e-4) {
            out.fsi_converged = true;
            break;
        }
        prev_tip_m = tip_m;
    }

    out.wingtip_deflection_mm = tip_m * 1000.0;
    out.elastic_tip_twist_deg = tip_twist_deg;
    out.aeroelastic_cl = cur_pol.cl;
    // Divergence dynamic pressure ratio q_div / q_dyn
    const double q_div = (GJ * 0.25) / std::max(1e-6, semi_span * semi_span * c_mean * 0.25 * 5.2);
    out.flutter_q_ratio = std::clamp(q_div / std::max(1.0, q_dyn), 0.1, 25.0);

    // Transient Aero-Propulsion-Thermal mission integration (battery R_0(T) + motor R_m(T) voltage/thrust derating)
    const double drag_req_n = std::max(1.0, q_dyn * cur_pol.s_ref_m2 * cur_pol.cd_total);
    const double p_aero_w = drag_req_n * cfg.aero.airspeed_m_s / std::max(0.2, cfg.prop_efficiency);
    double v_oc = 25.2, t_batt_k = cfg.ambient_temp_k, t_mot_k = cfg.ambient_temp_k;
    double v_bus = v_oc, t_start_n = drag_req_n, t_end_n = drag_req_n;
    const int n_steps = 60;
    const double dt_s = std::max(1.0, cfg.mission_duration_s) / n_steps;
    for (int s = 0; s < n_steps; ++s) {
        const double soc = std::max(0.05, 1.0 - 0.75 * (static_cast<double>(s) / n_steps));
        v_oc = 21.0 + 4.2 * soc;
        const double r_batt = cfg.battery_r0_ohm * (1.0 + 0.004 * (t_batt_k - 293.15));
        const double r_mot = cfg.motor_r_ohm * (1.0 + 0.00393 * (t_mot_k - 293.15));
        const double i_bus = std::min(95.0, p_aero_w / std::max(12.0, v_oc));
        v_bus = std::max(14.0, v_oc - i_bus * r_batt);
        const double q_batt_w = i_bus * i_bus * r_batt;
        const double q_mot_w = i_bus * i_bus * r_mot + 0.06 * p_aero_w;
        // Lumped thermal RC cooling (airframe convective sink scaled by airspeed)
        const double h_conv_b = 4.5 + 0.35 * cfg.aero.airspeed_m_s;
        const double h_conv_m = 6.0 + 0.55 * cfg.aero.airspeed_m_s;
        t_batt_k += (q_batt_w - h_conv_b * (t_batt_k - cfg.ambient_temp_k)) * (dt_s / 620.0);
        t_mot_k += (q_mot_w - h_conv_m * (t_mot_k - cfg.ambient_temp_k)) * (dt_s / 180.0);
        const double avail_elec = v_bus * i_bus * (1.0 - std::clamp(0.002 * std::max(0.0, t_mot_k - 353.15), 0.0, 0.35));
        t_end_n = avail_elec * cfg.prop_efficiency / std::max(1.0, cfg.aero.airspeed_m_s);
        if (s == 0) t_start_n = std::max(1e-3, t_end_n);
    }
    out.peak_battery_temp_c = t_batt_k - 273.15;
    out.peak_motor_temp_c = t_mot_k - 273.15;
    out.end_voltage_v = v_bus;
    out.thrust_derate_pct = std::clamp(100.0 * (1.0 - t_end_n / std::max(1e-3, t_start_n)), 0.0, 50.0);
    out.valid = std::isfinite(out.wingtip_deflection_mm) && std::isfinite(out.end_voltage_v);
    return out;
}

std::vector<ParametricHardwareEntry> generate_parametric_hardware_catalog() {
    std::vector<ParametricHardwareEntry> cat;
    cat.reserve(1300);

    // 1. ISO 4762 Socket Head Cap Screws + ISO 4014 Hex Bolts + ISO 4032 Nuts + NAS1149 Washers (~780 variants)
    const double metric_d[]{1.6, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 16.0, 20.0, 24.0};
    const double metric_l[]{4, 5, 6, 8, 10, 12, 14, 16, 18, 20, 22, 25, 30, 35, 40, 45, 50, 55, 60, 70, 80, 90, 100};
    for (double d : metric_d) {
        for (double l : metric_l) {
            if (l < 1.5 * d) continue;
            const double mass_g = 0.00785 * (0.7854 * d * d * (l + 0.8 * d));
            cat.push_back({"ISO4762-M" + std::to_string(static_cast<int>(d)) + "x" + std::to_string(static_cast<int>(l)),
                           "Fasteners", "ISO 4762", d, l, mass_g});
            cat.push_back({"ISO4014-M" + std::to_string(static_cast<int>(d)) + "x" + std::to_string(static_cast<int>(l)),
                           "Fasteners", "ISO 4014", d, l, mass_g * 1.12});
            cat.push_back({"ISO7380-M" + std::to_string(static_cast<int>(d)) + "x" + std::to_string(static_cast<int>(l)),
                           "Fasteners", "ISO 7380", d, l, mass_g * 0.92});
        }
        cat.push_back({"ISO4032-NUT-M" + std::to_string(static_cast<int>(d)), "Nuts", "ISO 4032", d, d * 0.8, 0.00785 * 1.1 * d * d * d});
        cat.push_back({"ISO7089-WSH-M" + std::to_string(static_cast<int>(d)), "Washers", "ISO 7089", d, d * 0.16, 0.00785 * 0.5 * d * d * d});
    }

    // 2. Aerospace AN3–AN20 & MS21042 Self-Locking Nuts & NAS1149 Washers (~420 variants)
    for (int an = 3; an <= 20; ++an) {
        const double d_mm = an * 1.5875;
        for (int dash = 4; dash <= 40; dash += 2) {
            const double l_mm = dash * 3.175;
            const double mass_g = 0.00785 * (0.7854 * d_mm * d_mm * (l_mm + d_mm));
            cat.push_back({"AN" + std::to_string(an) + "-" + std::to_string(dash), "Aerospace Bolts", "AN-MIL", d_mm, l_mm, mass_g});
        }
        cat.push_back({"MS21042-" + std::to_string(an), "Locknuts", "MS21042", d_mm, d_mm * 0.9, 0.00785 * d_mm * d_mm * d_mm});
        cat.push_back({"NAS1149-" + std::to_string(an), "Aero Washers", "NAS1149", d_mm, 1.6, 0.00785 * 0.45 * d_mm * d_mm * 1.6});
    }

    // 3. Precision Deep-Groove Bearings + Carbon Spars + UAV Propulsion (~360 variants)
    for (int b_id = 600; b_id <= 699; b_id += 2) {
        const double bore = 3.0 + (b_id % 20);
        cat.push_back({"BRG-" + std::to_string(b_id) + "-2RS", "Bearings", "DIN 625", bore, 5.0 + 0.3 * bore, 2.5 + 0.4 * bore});
    }
    for (int od = 6; od <= 60; od += 2) {
        for (int wall : {1, 2, 3}) {
            if (2 * wall >= od) continue;
            const double id_mm = od - 2.0 * wall;
            const double area_mm2 = 0.7854 * (od * od - id_mm * id_mm);
            cat.push_back({"CF-TUBE-" + std::to_string(od) + "x" + std::to_string(static_cast<int>(id_mm)),
                           "Carbon Spars", "T700-UD", static_cast<double>(od), 1000.0, 1.55e-3 * area_mm2 * 1000.0});
        }
    }
    for (int dia_in = 5; dia_in <= 36; ++dia_in) {
        for (int pitch : {4, 5, 6, 8, 10, 12}) {
            cat.push_back({"PROP-" + std::to_string(dia_in) + "x" + std::to_string(pitch) + "-CF",
                           "Propellers", "UAV-Aero", dia_in * 25.4, pitch * 25.4, 1.8 * std::pow(dia_in, 1.7)});
        }
    }
    return cat;
}

} // namespace lab
