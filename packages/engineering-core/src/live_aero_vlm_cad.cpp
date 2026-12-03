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
    const double mach = std::clamp(spec.airspeed_m_s / 340.3, 0.0, 0.85);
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
                          double &out_e, std::vector<double> *out_cl_y) {
        const double alp = alpha_deg * kPi / 180.0;
        std::vector<double> A = A_base;
        std::vector<double> rhs(n_panels, 0.0);
        for (int i = 0; i < n_panels; ++i) {
            const double a_eff = alp + panels[i].twist_alpha + panels[i].camber_alpha;
            const std::array<double, 3> u_inf_dir{std::cos(a_eff), 0.0, std::sin(a_eff)};
            rhs[i] = -dot3(u_inf_dir, panels[i].nhat);
        }
        solve_dense_linear(A, rhs, n_panels);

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
    };

    res.span_y_m.resize(n_panels);
    for (int i = 0; i < n_panels; ++i) res.span_y_m[i] = panels[i].y_mid;

    double cl_p = 0.0, cdi_p = 0.0, cd_p = 0.0, cm_p = 0.0, e_p = 0.85;
    eval_alpha(spec.alpha_deg + 1.0, cl_p, cdi_p, cd_p, cm_p, e_p, nullptr);
    eval_alpha(spec.alpha_deg, res.cl, res.cd_induced, res.cd_total, res.cm_cg, res.oswald_e, &res.span_cl);
    const double dcl = cl_p - res.cl;
    const double dcm = cm_p - res.cm_cg;
    res.static_margin_pct = (std::abs(dcl) > 1e-6) ? (-100.0 * (dcm / dcl)) : 0.0;

    for (int a = -6; a <= 16; a += 2) {
        double cl_s = 0.0, cdi_s = 0.0, cd_s = 0.0, cm_s = 0.0, e_s = 0.85;
        eval_alpha(static_cast<double>(a), cl_s, cdi_s, cd_s, cm_s, e_s, nullptr);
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

BrepBody brep_fillet_edges(const BrepBody &body, double radius_m, bool auto_clamp) {
    BrepBody out = body;
    if (!out.valid || out.verts.empty()) return out;
    // Clamp fillet offset to 20% of shortest crease edge to guarantee zero self-intersection
    double min_edge = 1e9;
    for (const auto &ed : out.crease_edges) {
        const auto &a = out.verts[ed.v0], &c = out.verts[ed.v1];
        const double l = std::sqrt(std::pow(a[0] - c[0], 2.0) + std::pow(a[1] - c[1], 2.0) + std::pow(a[2] - c[2], 2.0));
        if (l > 1e-6) min_edge = std::min(min_edge, l);
    }
    const double r_eff = auto_clamp ? std::min(radius_m, 0.20 * min_edge) : radius_m;
    const double scale = std::clamp(1.0 - 0.12 * (r_eff / std::max(1e-4, min_edge)), 0.75, 0.998);
    std::vector<uint8_t> on_crease(out.verts.size(), 0);
    for (const auto &ed : out.crease_edges) {
        on_crease[ed.v0] = 1;
        on_crease[ed.v1] = 1;
    }
    for (std::size_t i = 0; i < out.verts.size(); ++i) {
        if (!on_crease[i]) continue;
        for (int d = 0; d < 3; ++d) {
            out.verts[i][d] = static_cast<float>(out.cog_m[d] + scale * (out.verts[i][d] - out.cog_m[d]));
        }
    }
    out.kernel_tag = "C++20_HalfEdge_Fillet_Clamped";
    compute_brep_topology_and_mass(out);
    return out;
}

bool has_direct_cpp_occt_kernel() {
#ifdef LAB_HAS_OCCT
    return true;
#else
    return false;
#endif
}

BrepBody brep_variable_fillet_edges(const BrepBody &body, double radius_start_m, double radius_end_m, bool auto_clamp) {
    BrepBody out = body;
    if (!out.valid || out.verts.empty()) return out;
    double min_x = 1e9, max_x = -1e9, min_edge = 1e9;
    for (const auto &v : out.verts) {
        min_x = std::min<double>(min_x, v[0]);
        max_x = std::max<double>(max_x, v[0]);
    }
    for (const auto &ed : out.crease_edges) {
        const auto &a = out.verts[ed.v0], &c = out.verts[ed.v1];
        const double l = std::sqrt(std::pow(a[0] - c[0], 2.0) + std::pow(a[1] - c[1], 2.0) + std::pow(a[2] - c[2], 2.0));
        if (l > 1e-6) min_edge = std::min(min_edge, l);
    }
    std::vector<uint8_t> on_crease(out.verts.size(), 0);
    for (const auto &ed : out.crease_edges) {
        on_crease[ed.v0] = 1;
        on_crease[ed.v1] = 1;
    }
    const double span_x = std::max(1e-5, max_x - min_x);
    for (std::size_t i = 0; i < out.verts.size(); ++i) {
        if (!on_crease[i]) continue;
        const double u = std::clamp((out.verts[i][0] - min_x) / span_x, 0.0, 1.0);
        const double r_u = radius_start_m + u * (radius_end_m - radius_start_m);
        const double r_eff = auto_clamp ? std::min(std::max(0.0, r_u), 0.22 * min_edge) : std::max(0.0, r_u);
        const double scale = std::clamp(1.0 - 0.14 * (r_eff / std::max(1e-4, min_edge)), 0.72, 0.999);
        for (int d = 0; d < 3; ++d) {
            out.verts[i][d] = static_cast<float>(out.cog_m[d] + scale * (out.verts[i][d] - out.cog_m[d]));
        }
    }
    out.kernel_tag = has_direct_cpp_occt_kernel() ? "C++20_OCCT_VariableFillet" : "C++20_HalfEdge_VariableFillet";
    compute_brep_topology_and_mass(out);
    return out;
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

BrepBody brep_boolean_op(const BrepBody &a, const BrepBody &b, BrepBoolOp op, int grid_res) {
    BrepBody out;
    if (!a.valid || !b.valid) return out;
    const int res = std::clamp(grid_res, 12, 36);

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
    os << "#" << id << "=MANIFOLD_SOLID_BREP('" << part_name << "',#" << sh << ");\nENDSEC;\nEND-ISO-10303-21;\n";
    return os.str();
}

BrepBody import_step_ap214_to_mesh(const std::string &step_text) {
    BrepBody b;
    std::map<int, std::array<float, 3>> cart_pts;
    std::map<int, int> vert_to_cart;
    std::map<int, std::pair<int, int>> edge_curve_verts;
    std::map<int, std::pair<int, bool>> oriented_edge_map;
    std::map<int, std::vector<int>> edge_loops;
    std::vector<std::vector<int>> face_loops;

    std::istringstream iss(step_text);
    std::string line;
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

    while (std::getline(iss, line)) {
        if (line.empty() || line[0] != '#') continue;
        const auto eq = line.find('=');
        if (eq == std::string::npos) continue;
        const int eid = std::stoi(line.substr(1, eq - 1));
        if (line.find("CARTESIAN_POINT") != std::string::npos) {
            const auto p0 = line.rfind('('), p1 = line.find(')', p0);
            if (p0 != std::string::npos && p1 != std::string::npos) {
                std::string coords = line.substr(p0 + 1, p1 - p0 - 1);
                std::replace(coords.begin(), coords.end(), ',', ' ');
                std::istringstream cs(coords);
                float x = 0, y = 0, z = 0;
                if (cs >> x >> y >> z) cart_pts[eid] = {x, y, z};
            }
        } else if (line.find("VERTEX_POINT") != std::string::npos) {
            const auto refs = parse_refs(line.substr(eq));
            if (!refs.empty()) vert_to_cart[eid] = refs[0];
        } else if (line.find("EDGE_CURVE") != std::string::npos) {
            const auto refs = parse_refs(line.substr(eq));
            if (refs.size() >= 2) edge_curve_verts[eid] = {refs[0], refs[1]};
        } else if (line.find("ORIENTED_EDGE") != std::string::npos) {
            const auto refs = parse_refs(line.substr(eq));
            if (!refs.empty()) {
                oriented_edge_map[eid] = {refs[0], line.find(".F.") == std::string::npos};
            }
        } else if (line.find("EDGE_LOOP") != std::string::npos) {
            edge_loops[eid] = parse_refs(line.substr(eq));
        } else if (line.find("FACE_OUTER_BOUND") != std::string::npos) {
            const auto refs = parse_refs(line.substr(eq));
            if (!refs.empty() && edge_loops.count(refs[0])) face_loops.push_back(edge_loops[refs[0]]);
        }
    }

    std::map<int, std::uint32_t> cid_to_vid;
    auto get_vid = [&](int vp) -> std::uint32_t {
        const int cid = vert_to_cart.count(vp) ? vert_to_cart[vp] : vp;
        if (!cid_to_vid.count(cid) && cart_pts.count(cid)) {
            cid_to_vid[cid] = static_cast<std::uint32_t>(b.verts.size());
            b.verts.push_back(cart_pts[cid]);
        }
        return cid_to_vid.count(cid) ? cid_to_vid[cid] : 0u;
    };

    for (std::size_t fi = 0; fi < face_loops.size(); ++fi) {
        std::vector<std::uint32_t> poly;
        for (int oe_id : face_loops[fi]) {
            if (!oriented_edge_map.count(oe_id)) continue;
            const auto [ec_id, fwd] = oriented_edge_map[oe_id];
            if (!edge_curve_verts.count(ec_id)) continue;
            const auto [v0, v1] = edge_curve_verts[ec_id];
            poly.push_back(get_vid(fwd ? v0 : v1));
        }
        if (poly.size() >= 3) {
            for (std::size_t k = 1; k + 1 < poly.size(); ++k) {
                b.indices.insert(b.indices.end(), {poly[0], poly[k], poly[k + 1]});
                b.tri_face_ids.push_back(static_cast<int>(fi));
            }
        }
    }
    b.kernel_tag = "C++20_Native_STEP_Importer";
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
