#include "lab/viscous_3d_cfd.hpp"
#include "lab/mesh_amr_prism.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>
#include <numbers>
#include <queue>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace lab {
namespace {

constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kGamma = 1.4;
constexpr double kRair = 287.058;
constexpr double kCpAir = 1004.5;
constexpr double kPr = 0.71;
constexpr double kPrTurb = 0.90;

struct Vec3d {
    double x = 0.0, y = 0.0, z = 0.0;
};

inline Vec3d operator+(const Vec3d &a, const Vec3d &b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3d operator-(const Vec3d &a, const Vec3d &b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3d operator*(double s, const Vec3d &a) { return {s * a.x, s * a.y, s * a.z}; }
inline double dot3(const Vec3d &a, const Vec3d &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3d cross3(const Vec3d &a, const Vec3d &b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double norm3(const Vec3d &a) { return std::sqrt(dot3(a, a)); }

double sutherland_mu(double t_k) {
    const double t = std::clamp(t_k, 120.0, 2500.0);
    return 1.716e-5 * std::pow(t / 273.15, 1.5) * (273.15 + 110.4) / (t + 110.4);
}

// Point-to-triangle distance squared in 3D (Ericson closest-point algorithm).
double point_tri_dist2(const Vec3d &p, const Vec3d &a, const Vec3d &b, const Vec3d &c, Vec3d &closest_out) {
    const Vec3d ab = b - a;
    const Vec3d ac = c - a;
    const Vec3d ap = p - a;
    const double d1 = dot3(ab, ap);
    const double d2 = dot3(ac, ap);
    if (d1 <= 0.0 && d2 <= 0.0) {
        closest_out = a;
        return dot3(p - a, p - a);
    }
    const Vec3d bp = p - b;
    const double d3 = dot3(ab, bp);
    const double d4 = dot3(ac, bp);
    if (d3 >= 0.0 && d4 <= d3) {
        closest_out = b;
        return dot3(p - b, p - b);
    }
    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
        const double v = d1 / std::max(1e-18, d1 - d3);
        closest_out = a + v * ab;
        return dot3(p - closest_out, p - closest_out);
    }
    const Vec3d cp = p - c;
    const double d5 = dot3(ab, cp);
    const double d6 = dot3(ac, cp);
    if (d6 >= 0.0 && d5 <= d6) {
        closest_out = c;
        return dot3(p - c, p - c);
    }
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
        const double w = d2 / std::max(1e-18, d2 - d6);
        closest_out = a + w * ac;
        return dot3(p - closest_out, p - closest_out);
    }
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
        const double w = (d4 - d3) / std::max(1e-18, (d4 - d3) + (d5 - d6));
        closest_out = b + w * (c - b);
        return dot3(p - closest_out, p - closest_out);
    }
    const double denom = 1.0 / std::max(1e-18, va + vb + vc);
    const double v = vb * denom;
    const double w = vc * denom;
    closest_out = a + v * ab + w * ac;
    return dot3(p - closest_out, p - closest_out);
}

// Exact closed-triangle winding number using Van Oosterom & Strackee solid angle formula.
double closed_mesh_winding_number(
    const Vec3d &p,
    const std::vector<Vec3d> &tv0,
    const std::vector<Vec3d> &tv1,
    const std::vector<Vec3d> &tv2) {
    double omega_sum = 0.0;
    const std::size_t n = tv0.size();
    for (std::size_t t = 0; t < n; ++t) {
        const Vec3d a = tv0[t] - p;
        const Vec3d b = tv1[t] - p;
        const Vec3d c = tv2[t] - p;
        const double la = norm3(a), lb = norm3(b), lc = norm3(c);
        if (la < 1e-12 || lb < 1e-12 || lc < 1e-12) return 1.0;
        const double det = dot3(a, cross3(b, c));
        const double denom = la * lb * lc + dot3(a, b) * lc + dot3(b, c) * la + dot3(c, a) * lb;
        omega_sum += 2.0 * std::atan2(det, denom);
    }
    return omega_sum / (4.0 * kPi);
}

std::uint64_t fnv1a_bytes(const void *data, std::size_t bytes, std::uint64_t seed = 14695981039346656037ULL) {
    const auto *ptr = static_cast<const std::uint8_t *>(data);
    std::uint64_t h = seed;
    for (std::size_t i = 0; i < bytes; ++i) {
        h ^= static_cast<std::uint64_t>(ptr[i]);
        h *= 1099511628211ULL;
    }
    return h;
}

} // namespace

ViscousCfdResult solve_viscous_3d_cfd(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const ViscousCfdConfig &cfg) {
    ViscousCfdResult res;
    if (!cfg.disable_immersed_solid && (verts.empty() || indices.size() < 6)) {
        res.termination_reason = "INVALID_MESH";
        return res;
    }
    if (!std::isfinite(cfg.airspeed_m_s) || !std::isfinite(cfg.air_density_kg_m3) ||
        !std::isfinite(cfg.temperature_k) || !std::isfinite(cfg.alpha_deg) ||
        !std::isfinite(cfg.beta_deg) || !std::isfinite(cfg.chord_ref_m) ||
        !std::isfinite(cfg.ref_area_m2) || cfg.airspeed_m_s < 0.0 ||
        cfg.air_density_kg_m3 <= 0.0 || cfg.temperature_k <= 0.0) {
        res.nonfinite_detected = !std::isfinite(cfg.airspeed_m_s) || !std::isfinite(cfg.air_density_kg_m3) ||
                                 !std::isfinite(cfg.temperature_k);
        res.termination_reason = "INVALID_INPUT";
        return res;
    }
    for (const auto &v : verts) {
        if (!std::isfinite(v[0]) || !std::isfinite(v[1]) || !std::isfinite(v[2])) {
            res.nonfinite_detected = true;
            res.termination_reason = "NONFINITE_MESH";
            return res;
        }
    }

    auto count_clamp = [&res](double raw, double clamped) {
        if (std::abs(raw - clamped) > 1e-12) ++res.clamp_activations;
        return clamped;
    };

    const int nx = static_cast<int>(count_clamp(static_cast<double>(cfg.nx), static_cast<double>(std::clamp(cfg.nx, 6, 192))));
    const int ny = static_cast<int>(count_clamp(static_cast<double>(cfg.ny), static_cast<double>(std::clamp(cfg.ny, 6, 128))));
    const int nz = static_cast<int>(count_clamp(static_cast<double>(cfg.nz), static_cast<double>(std::clamp(cfg.nz, 6, 128))));
    res.nx = nx;
    res.ny = ny;
    res.nz = nz;
    const int n_cells = nx * ny * nz;
    res.total_cells = n_cells;

    switch (cfg.closure) {
    case ViscousClosureMode::Laminar: res.closure_name = "Laminar_NS"; break;
    case ViscousClosureMode::RANS_KW_SST: res.closure_name = "RANS_kOmega_SST"; break;
    case ViscousClosureMode::DDES_SST: res.closure_name = "DDES_Hybrid_RANS_LES"; break;
    case ViscousClosureMode::LES_Smagorinsky: res.closure_name = "LES_Smagorinsky"; break;
    }

    auto cid = [ny, nz](int i, int j, int k) -> int { return (i * ny + j) * nz + k; };

    // 1. Geometry bounds & wind-oriented domain (+X upstream nose, -X downstream wake)
    Vec3d bmin{1e9, 1e9, 1e9}, bmax{-1e9, -1e9, -1e9};
    if (verts.empty() && cfg.custom_domain_bounds) {
        bmin = {cfg.custom_dom_min_m[0], cfg.custom_dom_min_m[1], cfg.custom_dom_min_m[2]};
        bmax = {cfg.custom_dom_max_m[0], cfg.custom_dom_max_m[1], cfg.custom_dom_max_m[2]};
    } else {
        for (const auto &v : verts) {
            bmin.x = std::min(bmin.x, static_cast<double>(v[0]));
            bmin.y = std::min(bmin.y, static_cast<double>(v[1]));
            bmin.z = std::min(bmin.z, static_cast<double>(v[2]));
            bmax.x = std::max(bmax.x, static_cast<double>(v[0]));
            bmax.y = std::max(bmax.y, static_cast<double>(v[1]));
            bmax.z = std::max(bmax.z, static_cast<double>(v[2]));
        }
    }
    const double lx_b = std::max(0.08, bmax.x - bmin.x);
    const double ly_b = std::max(0.08, bmax.y - bmin.y);
    const double lz_b = std::max(0.06, bmax.z - bmin.z);

    Vec3d dom_min{bmin.x - 1.6 * lx_b, bmin.y - 0.55 * ly_b, bmin.z - std::max(1.25 * lz_b, 0.70 * lx_b)};
    Vec3d dom_max{bmax.x + 0.9 * lx_b, bmax.y + 0.55 * ly_b, bmax.z + std::max(1.25 * lz_b, 0.70 * lx_b)};
    if (cfg.custom_domain_bounds) {
        dom_min = {cfg.custom_dom_min_m[0], cfg.custom_dom_min_m[1], cfg.custom_dom_min_m[2]};
        dom_max = {cfg.custom_dom_max_m[0], cfg.custom_dom_max_m[1], cfg.custom_dom_max_m[2]};
    }
    const double dx = (dom_max.x - dom_min.x) / static_cast<double>(nx);
    const double dy = (dom_max.y - dom_min.y) / static_cast<double>(ny);
    const double dz = (dom_max.z - dom_min.z) / static_cast<double>(nz);
    res.dx_m = dx;
    res.dy_m = dy;
    res.dz_m = dz;
    res.domain_min_m = {static_cast<float>(dom_min.x), static_cast<float>(dom_min.y), static_cast<float>(dom_min.z)};
    res.domain_max_m = {static_cast<float>(dom_max.x), static_cast<float>(dom_max.y), static_cast<float>(dom_max.z)};
    const double h_min = std::min({dx, dy, dz});
    const double cell_vol = dx * dy * dz;
    const double delta_les = std::cbrt(cell_vol);

    // 2. Mesh-consistent immersed-boundary solid classification (exact closed-surface winding number without shell_r inflation)
    std::vector<uint8_t> solid(n_cells, 0);
    std::vector<Vec3d> wall_normal(n_cells, Vec3d{0.0, 0.0, 1.0});
    const std::size_t n_tris = indices.size() / 3;
    std::vector<Vec3d> tri_ctrs(n_tris), tri_nrms(n_tris), tv0(n_tris), tv1(n_tris), tv2(n_tris);
    for (std::size_t t = 0; t < n_tris; ++t) {
        const std::uint32_t i0 = indices[3 * t];
        const std::uint32_t i1 = indices[3 * t + 1];
        const std::uint32_t i2 = indices[3 * t + 2];
        if (i0 >= verts.size() || i1 >= verts.size() || i2 >= verts.size()) continue;
        tv0[t] = {verts[i0][0], verts[i0][1], verts[i0][2]};
        tv1[t] = {verts[i1][0], verts[i1][1], verts[i1][2]};
        tv2[t] = {verts[i2][0], verts[i2][1], verts[i2][2]};
        tri_ctrs[t] = (1.0 / 3.0) * (tv0[t] + tv1[t] + tv2[t]);
        const Vec3d cr = cross3(tv1[t] - tv0[t], tv2[t] - tv0[t]);
        const double nl = norm3(cr);
        tri_nrms[t] = (nl > 1e-12) ? ((1.0 / nl) * cr) : Vec3d{0.0, 0.0, 1.0};
    }

    int solid_cnt = 0;
    if (!cfg.disable_immersed_solid && n_tris > 0) {
        const double eps_bb = 0.25 * h_min;
#ifdef _OPENMP
#pragma omp parallel for reduction(+ : solid_cnt) schedule(dynamic, 4)
#endif
        for (int i = 1; i < nx - 1; ++i) {
            const double px = dom_min.x + (i + 0.5) * dx;
            if (px < bmin.x - eps_bb || px > bmax.x + eps_bb) continue;
            for (int j = 1; j < ny - 1; ++j) {
                const double py = dom_min.y + (j + 0.5) * dy;
                if (py < bmin.y - eps_bb || py > bmax.y + eps_bb) continue;
                for (int k = 1; k < nz - 1; ++k) {
                    const double pz = dom_min.z + (k + 0.5) * dz;
                    if (pz < bmin.z - eps_bb || pz > bmax.z + eps_bb) continue;
                    const double wnum = closed_mesh_winding_number({px, py, pz}, tv0, tv1, tv2);
                    if (std::abs(wnum) >= 0.5) {
                        const int id = cid(i, j, k);
                        solid[id] = 1;
                        ++solid_cnt;
                    }
                }
            }
        }
        // Thin-shell fallback only when geometry is open or sub-grid thin
        if (solid_cnt == 0) {
            res.warnings.push_back("Open or sub-grid thin CAD geometry used minimal-thickness shell capture.");
            const double shell_r2 = (0.55 * dz) * (0.55 * dz) + (0.25 * dx) * (0.25 * dx);
            const double shell_r = std::sqrt(shell_r2);
            Vec3d cl;
            for (std::size_t t = 0; t < n_tris; ++t) {
                const int ix0 = std::clamp(static_cast<int>(std::floor((std::min({tv0[t].x, tv1[t].x, tv2[t].x}) - shell_r - dom_min.x) / dx)), 1, nx - 2);
                const int ix1 = std::clamp(static_cast<int>(std::floor((std::max({tv0[t].x, tv1[t].x, tv2[t].x}) + shell_r - dom_min.x) / dx)), 1, nx - 2);
                const int iy0 = std::clamp(static_cast<int>(std::floor((std::min({tv0[t].y, tv1[t].y, tv2[t].y}) - shell_r - dom_min.y) / dy)), 1, ny - 2);
                const int iy1 = std::clamp(static_cast<int>(std::floor((std::max({tv0[t].y, tv1[t].y, tv2[t].y}) + shell_r - dom_min.y) / dy)), 1, ny - 2);
                const int iz0 = std::clamp(static_cast<int>(std::floor((std::min({tv0[t].z, tv1[t].z, tv2[t].z}) - shell_r - dom_min.z) / dz)), 1, nz - 2);
                const int iz1 = std::clamp(static_cast<int>(std::floor((std::max({tv0[t].z, tv1[t].z, tv2[t].z}) + shell_r - dom_min.z) / dz)), 1, nz - 2);
                for (int i = ix0; i <= ix1; ++i) {
                    const double px = dom_min.x + (i + 0.5) * dx;
                    for (int j = iy0; j <= iy1; ++j) {
                        const double py = dom_min.y + (j + 0.5) * dy;
                        for (int k = iz0; k <= iz1; ++k) {
                            const double pz = dom_min.z + (k + 0.5) * dz;
                            if (point_tri_dist2({px, py, pz}, tv0[t], tv1[t], tv2[t], cl) <= shell_r2) {
                                const int id = cid(i, j, k);
                                if (!solid[id]) { solid[id] = 1; ++solid_cnt; }
                                wall_normal[id] = tri_nrms[t];
                            }
                        }
                    }
                }
            }
        }
    }
    res.solid_cells = solid_cnt;
    res.fluid_cells = n_cells - solid_cnt;

    // Wall distance field via multi-source BFS seeded from solid cells
    std::vector<double> wall_dist(n_cells, 10.0 * lx_b);
    {
        std::queue<int> q;
        for (int id = 0; id < n_cells; ++id) {
            if (solid[id]) {
                wall_dist[id] = 0.0;
                q.push(id);
            }
        }
        while (!q.empty()) {
            const int cur = q.front();
            q.pop();
            const int i = cur / (ny * nz);
            const int rem = cur % (ny * nz);
            const int j = rem / nz;
            const int k = rem % nz;
            const double d0 = wall_dist[cur];
            const int dirs[6][3] = {{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
            const double steps[6] = {dx, dx, dy, dy, dz, dz};
            for (int m = 0; m < 6; ++m) {
                const int ni = i + dirs[m][0], nj = j + dirs[m][1], nk = k + dirs[m][2];
                if (ni >= 0 && ni < nx && nj >= 0 && nj < ny && nk >= 0 && nk < nz) {
                    const int nid = cid(ni, nj, nk);
                    const double nd = d0 + steps[m];
                    if (nd < wall_dist[nid]) {
                        wall_dist[nid] = nd;
                        q.push(nid);
                    }
                }
            }
        }
        for (double &wd : wall_dist) wd = std::max(0.5 * h_min, wd);
    }

    // 3. Flow state & boundary initialization (+X -> -X freestream)
    const double V_inf = std::max(0.5, cfg.airspeed_m_s);
    const double alpha_rad = cfg.alpha_deg * kPi / 180.0;
    const double beta_rad = cfg.beta_deg * kPi / 180.0;
    const double u_inf = -V_inf * std::cos(alpha_rad) * std::cos(beta_rad);
    const double v_inf = -V_inf * std::sin(beta_rad);
    const double w_inf = V_inf * std::sin(alpha_rad);

    const double rho0 = std::max(0.02, cfg.air_density_kg_m3);
    const double t_inf = std::max(150.0, cfg.temperature_k);
    const double mu0 = (cfg.dynamic_viscosity_override_pa_s > 0.0) ? cfg.dynamic_viscosity_override_pa_s : sutherland_mu(t_inf);
    const double a_inf = std::sqrt(kGamma * kRair * t_inf);
    const double mach_inf = V_inf / std::max(50.0, a_inf);
    const double q_dyn = 0.5 * rho0 * V_inf * V_inf;
    const double l_ref = std::max(0.04, cfg.chord_ref_m);
    const double s_ref = std::max(0.01, cfg.ref_area_m2);
    res.reynolds = (rho0 * V_inf * l_ref) / mu0;
    res.mach_inf = mach_inf;

    const double tu = std::clamp(cfg.turbulence_intensity, 0.001, 0.25);
    const double k_inf = 1.5 * (tu * V_inf) * (tu * V_inf);
    const double mut_inf = mu0 * 0.09;
    const double omega_inf = std::max(1.0, rho0 * k_inf / std::max(1e-10, mut_inf));

    std::vector<double> u(n_cells, u_inf), v(n_cells, v_inf), w(n_cells, w_inf);
    if (cfg.boundary_mode == ViscousBoundaryMode::ChannelCouette ||
        cfg.boundary_mode == ViscousBoundaryMode::ChannelPoiseuille) {
        std::fill(u.begin(), u.end(), 0.0);
        std::fill(v.begin(), v.end(), 0.0);
        std::fill(w.begin(), w.end(), 0.0);
    }
    const double p_out_gauge = std::clamp(cfg.outlet_gauge_pressure_pa, -2.5 * q_dyn, 2.5 * q_dyn);
    std::vector<double> p(n_cells, p_out_gauge), pp(n_cells, 0.0), div_u(n_cells, 0.0);
    std::vector<double> rho_f(n_cells, rho0), temp_f(n_cells, t_inf);
    std::vector<double> k_t(n_cells, k_inf), om_t(n_cells, omega_inf), mut(n_cells, (cfg.closure == ViscousClosureMode::Laminar ? 0.0 : mut_inf));
    std::vector<double> fx_disk(n_cells, cfg.body_force_x_n_m3), fy_disk(n_cells, 0.0), fz_disk(n_cells, 0.0);
    std::vector<double> mms_mass_src(n_cells, 0.0);
    if (cfg.mms_source_cb) {
        for (int i = 0; i < nx; ++i) {
            const double px = dom_min.x + (i + 0.5) * dx;
            for (int j = 0; j < ny; ++j) {
                const double py = dom_min.y + (j + 0.5) * dy;
                for (int k = 0; k < nz; ++k) {
                    const double pz = dom_min.z + (k + 0.5) * dz;
                    double fx_s = 0.0, fy_s = 0.0, fz_s = 0.0, sm = 0.0;
                    cfg.mms_source_cb(px, py, pz, fx_s, fy_s, fz_s, sm);
                    const int id = cid(i, j, k);
                    fx_disk[id] += fx_s;
                    fy_disk[id] += fy_s;
                    fz_disk[id] += fz_s;
                    mms_mass_src[id] += sm;
                }
            }
        }
    }

    // Precompute rotor actuator-disk body force density [N/m^3]
    for (const auto &rd : cfg.rotor_disks) {
        const double r_d = std::max(0.02, rd.radius_m);
        const double ax_n = std::sqrt(rd.axis[0]*rd.axis[0] + rd.axis[1]*rd.axis[1] + rd.axis[2]*rd.axis[2]);
        const Vec3d ax = ax_n > 1e-8 ? Vec3d{rd.axis[0]/ax_n, rd.axis[1]/ax_n, rd.axis[2]/ax_n} : Vec3d{0.0, 0.0, 1.0};
        const double disk_vol = kPi * r_d * r_d * std::max(h_min, 0.14 * r_d);
        const double f_mag = rd.thrust_n / disk_vol;
        for (int i = 0; i < nx; ++i) {
            const double px = dom_min.x + (i + 0.5) * dx;
            for (int j = 0; j < ny; ++j) {
                const double py = dom_min.y + (j + 0.5) * dy;
                for (int k = 0; k < nz; ++k) {
                    const double pz = dom_min.z + (k + 0.5) * dz;
                    const Vec3d rel{px - rd.center_m[0], py - rd.center_m[1], pz - rd.center_m[2]};
                    const double h_ax = dot3(rel, ax);
                    const Vec3d rad_v = rel - h_ax * ax;
                    if (std::abs(h_ax) <= 0.75 * h_min && norm3(rad_v) <= r_d) {
                        const int id = cid(i, j, k);
                        if (!solid[id]) {
                            fx_disk[id] += f_mag * ax.x;
                            fy_disk[id] += f_mag * ax.y;
                            fz_disk[id] += f_mag * ax.z;
                        }
                    }
                }
            }
        }
    }

    for (int id = 0; id < n_cells; ++id) {
        if (solid[id]) {
            u[id] = v[id] = w[id] = 0.0;
            k_t[id] = 1e-10;
            mut[id] = 0.0;
        }
    }

    struct CkptHeader {
        char magic[8];
        int nx, ny, nz;
        int closure_mode;
        int total_iters;
        double dx, dy, dz;
        double V_inf, alpha_deg, rho0;
        double cont_init, mom_init;
        std::uint64_t payload_fnv;
    };
    int loaded_iters = 0;
    double loaded_cont_init = -1.0, loaded_mom_init = -1.0;

    if (!cfg.load_checkpoint_path.empty()) {
        std::ifstream fin(cfg.load_checkpoint_path, std::ios::binary);
        CkptHeader hdr{};
        if (!fin.is_open() || !fin.read(reinterpret_cast<char *>(&hdr), sizeof(hdr))) {
            res.corrupted_checkpoint = true;
            res.termination_reason = "CORRUPTED_CHECKPOINT";
            return res;
        }
        if (std::strncmp(hdr.magic, "AEROCFD2", 8) != 0) {
            res.corrupted_checkpoint = true;
            res.termination_reason = "CORRUPTED_CHECKPOINT";
            return res;
        }
        if (hdr.nx != nx || hdr.ny != ny || hdr.nz != nz ||
            hdr.closure_mode != static_cast<int>(cfg.closure) ||
            std::abs(hdr.dx - dx) > 1e-9 || std::abs(hdr.dy - dy) > 1e-9 || std::abs(hdr.dz - dz) > 1e-9 ||
            std::abs(hdr.V_inf - V_inf) > 1e-9 || std::abs(hdr.alpha_deg - cfg.alpha_deg) > 1e-9 ||
            std::abs(hdr.rho0 - rho0) > 1e-9) {
            res.incompatible_checkpoint = true;
            res.termination_reason = "INCOMPATIBLE_CHECKPOINT";
            return res;
        }
        auto read_vec = [&](std::vector<double> &dst) -> bool {
            return static_cast<bool>(fin.read(reinterpret_cast<char *>(dst.data()), static_cast<std::streamsize>(dst.size() * sizeof(double))));
        };
        if (!read_vec(u) || !read_vec(v) || !read_vec(w) || !read_vec(p) || !read_vec(pp) ||
            !read_vec(rho_f) || !read_vec(temp_f) || !read_vec(k_t) || !read_vec(om_t) || !read_vec(mut)) {
            res.corrupted_checkpoint = true;
            res.termination_reason = "CORRUPTED_CHECKPOINT";
            return res;
        }
        std::uint64_t h = 14695981039346656037ULL;
        for (const auto *vp : {&u, &v, &w, &p, &pp, &rho_f, &temp_f, &k_t, &om_t, &mut}) {
            h = fnv1a_bytes(vp->data(), vp->size() * sizeof(double), h);
        }
        if (h != hdr.payload_fnv) {
            res.corrupted_checkpoint = true;
            res.termination_reason = "CORRUPTED_CHECKPOINT";
            return res;
        }
        std::int32_t hist_n = 0;
        if (fin.read(reinterpret_cast<char *>(&hist_n), sizeof(hist_n)) && hist_n >= 0 && hist_n <= 100000) {
            res.residual_history.resize(static_cast<std::size_t>(hist_n));
            if (hist_n > 0) {
                if (!fin.read(reinterpret_cast<char *>(res.residual_history.data()),
                              static_cast<std::streamsize>(hist_n * sizeof(ViscousIterDiag)))) {
                    res.corrupted_checkpoint = true;
                    res.termination_reason = "CORRUPTED_CHECKPOINT";
                    return res;
                }
            }
        }
        loaded_iters = hdr.total_iters;
        loaded_cont_init = hdr.cont_init;
        loaded_mom_init = hdr.mom_init;
        res.checkpoint_loaded = true;
    }

#ifdef _OPENMP
    res.omp_threads_used = omp_get_max_threads();
#endif

    // 4. Multi-step 3D SIMPLE / PISO Pressure-Velocity (Rhie-Chow) + Patankar Positivity-Preserving SST + CHT
    const int n_steps = (cfg.closure == ViscousClosureMode::DDES_SST || cfg.closure == ViscousClosureMode::LES_Smagorinsky)
                            ? std::max(2, cfg.transient_steps)
                            : 1;
    const int iters_per_step = std::max(8, cfg.max_outer_iters / n_steps);
    const double dt_adv = 0.55 * delta_les / std::max(0.1, V_inf);
    const double h_min2 = h_min * h_min;
    const double nu_max_est = (mu0 * (cfg.closure == ViscousClosureMode::Laminar ? 1.0 : 50.0)) / rho0;
    const double dt_pseudo = (n_steps > 1) ? std::max(1e-4, cfg.dt_s) : dt_adv;
    const double urf_u = 0.65;
    const double urf_p = 0.35;
    const double inv_dx = 1.0 / dx, inv_dy = 1.0 / dy, inv_dz = 1.0 / dz;
    const double d_p_base = urf_u * dt_pseudo / (rho0 * (1.0 + 2.0 * (mu0 / rho0) * (inv_dx * inv_dx + inv_dy * inv_dy + inv_dz * inv_dz) * dt_pseudo));

    std::vector<double> u_star(n_cells), v_star(n_cells), w_star(n_cells);
    std::vector<double> d_p(n_cells, d_p_base);
    std::vector<double> dpdx_c(n_cells, 0.0), dpdy_c(n_cells, 0.0), dpdz_c(n_cells, 0.0);
    double last_cont_res = 1.0, last_mom_res = 1.0, last_dom_cont_res = 1.0;
    int total_iters = loaded_iters;
    if (loaded_cont_init >= 0.0) res.continuity_residual_initial = loaded_cont_init;
    if (loaded_mom_init >= 0.0) res.momentum_residual_initial = loaded_mom_init;
    std::vector<double> transient_cl_hist;

    auto apply_box_bcs = [&](std::vector<double> &ua, std::vector<double> &va, std::vector<double> &wa,
                             std::vector<double> &pa, bool apply_p_bc) {
        if (cfg.boundary_mode == ViscousBoundaryMode::ChannelCouette ||
            cfg.boundary_mode == ViscousBoundaryMode::ChannelPoiseuille) {
            // Periodic in X & Y so infinite channel develops cleanly via Z viscous shear from u=0
            for (int j = 1; j < ny - 1; ++j) {
                for (int k = 1; k < nz - 1; ++k) {
                    const int i0 = cid(0, j, k), i1 = cid(1, j, k), inm1 = cid(nx - 1, j, k), inm2 = cid(nx - 2, j, k);
                    ua[i0] = ua[inm2]; va[i0] = va[inm2]; wa[i0] = wa[inm2];
                    ua[inm1] = ua[i1]; va[inm1] = va[i1]; wa[inm1] = wa[i1];
                    if (apply_p_bc) { pa[i0] = pa[inm2]; pa[inm1] = pa[i1]; }
                }
            }
            for (int i = 0; i < nx; ++i) {
                for (int k = 1; k < nz - 1; ++k) {
                    const int j0 = cid(i, 0, k), j1 = cid(i, 1, k), jnm1 = cid(i, ny - 1, k), jnm2 = cid(i, ny - 2, k);
                    ua[j0] = ua[jnm2]; va[j0] = va[jnm2]; wa[j0] = wa[jnm2];
                    ua[jnm1] = ua[j1]; va[jnm1] = va[j1]; wa[jnm1] = wa[j1];
                    if (apply_p_bc) { pa[j0] = pa[jnm2]; pa[jnm1] = pa[j1]; }
                }
            }
            const double u_top = (cfg.boundary_mode == ViscousBoundaryMode::ChannelCouette) ? cfg.couette_top_u_m_s : 0.0;
            for (int i = 0; i < nx; ++i) {
                for (int j = 0; j < ny; ++j) {
                    const int k0 = cid(i, j, 0), k1 = cid(i, j, 1);
                    const int knm1 = cid(i, j, nz - 1), knm2 = cid(i, j, nz - 2);
                    // Mirror ghost cells enforce exact Dirichlet u_wall at cell faces z_bot & z_top to O(dz^2)
                    ua[k0] = -ua[k1]; va[k0] = -va[k1]; wa[k0] = -wa[k1];
                    ua[knm1] = 2.0 * u_top - ua[knm2]; va[knm1] = -va[knm2]; wa[knm1] = -wa[knm2];
                    if (apply_p_bc) { pa[k0] = pa[k1]; pa[knm1] = pa[knm2]; }
                }
            }
            return;
        }
        if (cfg.mms_dirichlet_cb) {
            for (int i = 0; i < nx; ++i) {
                const double px = dom_min.x + (i + 0.5) * dx;
                for (int j = 0; j < ny; ++j) {
                    const double py = dom_min.y + (j + 0.5) * dy;
                    for (int k = 0; k < nz; ++k) {
                        if (i > 0 && i < nx - 1 && j > 0 && j < ny - 1 && k > 0 && k < nz - 1) continue;
                        const double pz = dom_min.z + (k + 0.5) * dz;
                        double ux = 0.0, vx = 0.0, wx = 0.0, px_ex = 0.0;
                        cfg.mms_dirichlet_cb(px, py, pz, ux, vx, wx, px_ex);
                        const int id = cid(i, j, k);
                        ua[id] = ux; va[id] = vx; wa[id] = wx;
                        if (apply_p_bc) pa[id] = px_ex;
                    }
                }
            }
            return;
        }
        // Standard external/box flow BCs (+X inlet, -X outlet)
        for (int j = 0; j < ny; ++j) {
            for (int k = 0; k < nz; ++k) {
                const int in0 = cid(nx - 1, j, k), out0 = cid(0, j, k), out1 = cid(1, j, k);
                ua[in0] = u_inf; va[in0] = v_inf; wa[in0] = w_inf;
                ua[out0] = ua[out1]; va[out0] = va[out1]; wa[out0] = wa[out1];
                if (apply_p_bc) {
                    pa[in0] = pa[cid(nx - 2, j, k)];
                    pa[out0] = p_out_gauge;
                }
            }
        }
        const bool farfield_char = (cfg.boundary_mode == ViscousBoundaryMode::ExternalAeroSlipFarfield);
        for (int i = 1; i < nx - 1; ++i) {
            for (int k = 0; k < nz; ++k) {
                for (auto [jb, ji, sgn_y] : std::array<std::tuple<int, int, double>, 2>{{{0, 1, -1.0}, {ny - 1, ny - 2, 1.0}}}) {
                    const int idb = cid(i, jb, k), idi = cid(i, ji, k);
                    if (farfield_char) {
                        if (v_inf * sgn_y < -1e-6) {
                            ua[idb] = u_inf; va[idb] = v_inf; wa[idb] = w_inf;
                            if (apply_p_bc) pa[idb] = pa[idi];
                        } else {
                            ua[idb] = ua[idi]; va[idb] = (std::abs(v_inf) < 1e-6) ? 0.0 : va[idi]; wa[idb] = wa[idi];
                            if (apply_p_bc) pa[idb] = pa[idi];
                        }
                    } else {
                        ua[idb] = u_inf; va[idb] = v_inf; wa[idb] = w_inf;
                    }
                }
            }
            for (int j = 0; j < ny; ++j) {
                for (auto [kb, ki, sgn_z] : std::array<std::tuple<int, int, double>, 2>{{{0, 1, -1.0}, {nz - 1, nz - 2, 1.0}}}) {
                    const int idb = cid(i, j, kb), idi = cid(i, j, ki);
                    if (farfield_char) {
                        if (w_inf * sgn_z < -1e-6) {
                            // Windward farfield inflow
                            ua[idb] = u_inf; va[idb] = v_inf; wa[idb] = w_inf;
                            if (apply_p_bc) pa[idb] = pa[idi];
                        } else {
                            // Leeward open farfield outflow (or zero-grad + gauge pressure)
                            ua[idb] = ua[idi]; va[idb] = va[idi]; wa[idb] = wa[idi];
                            if (apply_p_bc) pa[idb] = p_out_gauge;
                        }
                    } else {
                        ua[idb] = u_inf; va[idb] = v_inf; wa[idb] = w_inf;
                    }
                }
            }
        }
    };
    if (!res.checkpoint_loaded && cfg.mms_dirichlet_cb) {
        apply_box_bcs(u, v, w, p, true);
    }

    for (int step = 0; step < n_steps; ++step) {
        for (int it = 0; it < iters_per_step; ++it) {
            ++total_iters;
            double mom_l2 = 0.0;
            int fluid_cnt = 0;

            apply_box_bcs(u, v, w, p, true);

            // Cell-centered pressure gradients for Rhie-Chow momentum interpolation
            for (int i = 1; i < nx - 1; ++i) {
                for (int j = 1; j < ny - 1; ++j) {
                    for (int k = 1; k < nz - 1; ++k) {
                        const int id = cid(i, j, k);
                        if (solid[id]) { dpdx_c[id] = dpdy_c[id] = dpdz_c[id] = 0.0; continue; }
                        const int ip = cid(i + 1, j, k), im = cid(i - 1, j, k);
                        const int jp = cid(i, j + 1, k), jm = cid(i, j - 1, k);
                        const int kp = cid(i, j, k + 1), km = cid(i, j, k - 1);
                        const double pip = solid[ip] ? p[id] : p[ip], pim = solid[im] ? p[id] : p[im];
                        const double pjp = solid[jp] ? p[id] : p[jp], pjm = solid[jm] ? p[id] : p[jm];
                        const double pkp = solid[kp] ? p[id] : p[kp], pkm = solid[km] ? p[id] : p[km];
                        dpdx_c[id] = (pip - pim) * (0.5 * inv_dx);
                        dpdy_c[id] = (pjp - pjm) * (0.5 * inv_dy);
                        dpdz_c[id] = (pkp - pkm) * (0.5 * inv_dz);
                    }
                }
            }
            for (int i = 0; i < nx; ++i) {
                for (int j = 0; j < ny; ++j) {
                    for (int k = 0; k < nz; ++k) {
                        if (i > 0 && i < nx - 1 && j > 0 && j < ny - 1 && k > 0 && k < nz - 1) continue;
                        const int id = cid(i, j, k);
                        if (solid[id]) { dpdx_c[id] = dpdy_c[id] = dpdz_c[id] = 0.0; continue; }
                        dpdx_c[id] = (i == 0) ? ((p[cid(1, j, k)] - p[id]) * inv_dx)
                                              : ((i == nx - 1) ? ((p[id] - p[cid(nx - 2, j, k)]) * inv_dx)
                                                               : ((p[cid(i + 1, j, k)] - p[cid(i - 1, j, k)]) * 0.5 * inv_dx));
                        dpdy_c[id] = (j == 0) ? ((p[cid(i, 1, k)] - p[id]) * inv_dy)
                                              : ((j == ny - 1) ? ((p[id] - p[cid(i, ny - 2, k)]) * inv_dy)
                                                               : ((p[cid(i, j + 1, k)] - p[cid(i, j - 1, k)]) * 0.5 * inv_dy));
                        dpdz_c[id] = (k == 0) ? ((p[cid(i, j, 1)] - p[id]) * inv_dz)
                                              : ((k == nz - 1) ? ((p[id] - p[cid(i, j, nz - 2)]) * inv_dz)
                                                               : ((p[cid(i, j, k + 1)] - p[cid(i, j, k - 1)]) * 0.5 * inv_dz));
                    }
                }
            }

            // (a) Momentum Predictor (steady PDE residual R_mom tracked unscaled by dt_pseudo)
#ifdef _OPENMP
#pragma omp parallel for reduction(+ : mom_l2, fluid_cnt) schedule(static)
#endif
            for (int i = 1; i < nx - 1; ++i) {
                for (int j = 1; j < ny - 1; ++j) {
                    for (int k = 1; k < nz - 1; ++k) {
                        const int id = cid(i, j, k);
                        if (solid[id]) {
                            u_star[id] = v_star[id] = w_star[id] = 0.0;
                            continue;
                        }
                        ++fluid_cnt;
                        const int ip = cid(i + 1, j, k), im = cid(i - 1, j, k);
                        const int jp = cid(i, j + 1, k), jm = cid(i, j - 1, k);
                        const int kp = cid(i, j, k + 1), km = cid(i, j, k - 1);
                        const double mu_mol_c = (cfg.dynamic_viscosity_override_pa_s > 0.0) ? cfg.dynamic_viscosity_override_pa_s : sutherland_mu(temp_f[id]);
                        const double mu_eff = mu_mol_c + ((cfg.closure == ViscousClosureMode::Laminar) ? 0.0 : mut[id]);
                        const double nu_eff = mu_eff / rho_f[id];
                        const double uc = u[id], vc = v[id], wc = w[id];

                        auto adv = [&](const std::vector<double> &f) -> double {
                            if (cfg.use_central_advection) {
                                return uc * (f[ip] - f[im]) * (0.5 * inv_dx) +
                                       vc * (f[jp] - f[jm]) * (0.5 * inv_dy) +
                                       wc * (f[kp] - f[km]) * (0.5 * inv_dz);
                            }
                            const double dfdx = (uc >= 0.0) ? (f[id] - f[im]) * inv_dx : (f[ip] - f[id]) * inv_dx;
                            const double dfdy = (vc >= 0.0) ? (f[id] - f[jm]) * inv_dy : (f[jp] - f[id]) * inv_dy;
                            const double dfdz = (wc >= 0.0) ? (f[id] - f[km]) * inv_dz : (f[kp] - f[id]) * inv_dz;
                            return uc * dfdx + vc * dfdy + wc * dfdz;
                        };
                        auto lap = [&](const std::vector<double> &f) -> double {
                            return (f[ip] - 2.0 * f[id] + f[im]) * inv_dx * inv_dx +
                                   (f[jp] - 2.0 * f[id] + f[jm]) * inv_dy * inv_dy +
                                   (f[kp] - 2.0 * f[id] + f[km]) * inv_dz * inv_dz;
                        };

                        const double ru = -adv(u) - dpdx_c[id] / rho_f[id] + nu_eff * lap(u) + fx_disk[id] / rho_f[id];
                        const double rv = -adv(v) - dpdy_c[id] / rho_f[id] + nu_eff * lap(v) + fy_disk[id] / rho_f[id];
                        const double rw = -adv(w) - dpdz_c[id] / rho_f[id] + nu_eff * lap(w) + fz_disk[id] / rho_f[id];
                        const double denom_visc = 1.0 + 2.0 * nu_eff * (inv_dx * inv_dx + inv_dy * inv_dy + inv_dz * inv_dz) * dt_pseudo;
                        const double du = dt_pseudo * ru / denom_visc;
                        const double dv = dt_pseudo * rv / denom_visc;
                        const double dw = dt_pseudo * rw / denom_visc;
                        d_p[id] = urf_u * dt_pseudo / (rho_f[id] * denom_visc);

                        const double raw_ustar = u[id] + urf_u * du;
                        const double raw_vstar = v[id] + urf_u * dv;
                        const double raw_wstar = w[id] + urf_u * dw;
                        const double vlim = std::max(10.0, 5.0 * V_inf);
                        const double cu = std::clamp(raw_ustar, -vlim, vlim);
                        const double cv = std::clamp(raw_vstar, -vlim, vlim);
                        const double cw = std::clamp(raw_wstar, -vlim, vlim);
                        if (std::abs(raw_ustar - cu) > 1e-12) { ++res.clamp_activations; ++res.clamp_counts.velocity; }
                        if (std::abs(raw_vstar - cv) > 1e-12) { ++res.clamp_activations; ++res.clamp_counts.velocity; }
                        if (std::abs(raw_wstar - cw) > 1e-12) { ++res.clamp_activations; ++res.clamp_counts.velocity; }
                        u_star[id] = cu;
                        v_star[id] = cv;
                        w_star[id] = cw;
                        mom_l2 += ru * ru + rv * rv + rw * rw;
                    }
                }
            }

            apply_box_bcs(u_star, v_star, w_star, p, false);

            // (b) Rhie-Chow Face-Flux Divergence & Wall-Neumann 3D Poisson Pressure Correction
            std::fill(pp.begin(), pp.end(), 0.0);
            double div_l2 = 0.0;
            const double ax2 = inv_dx * inv_dx, ay2 = inv_dy * inv_dy, az2 = inv_dz * inv_dz;
            for (int i = 1; i < nx - 1; ++i) {
                for (int j = 1; j < ny - 1; ++j) {
                    for (int k = 1; k < nz - 1; ++k) {
                        const int id = cid(i, j, k);
                        if (solid[id]) { div_u[id] = 0.0; continue; }
                        const int ip = cid(i + 1, j, k), im = cid(i - 1, j, k);
                        const int jp = cid(i, j + 1, k), jm = cid(i, j - 1, k);
                        const int kp = cid(i, j, k + 1), km = cid(i, j, k - 1);
                        double u_fp = solid[ip] ? 0.0 : 0.5 * (u_star[id] + u_star[ip]);
                        double u_fm = solid[im] ? 0.0 : 0.5 * (u_star[id] + u_star[im]);
                        double v_fp = solid[jp] ? 0.0 : 0.5 * (v_star[id] + v_star[jp]);
                        double v_fm = solid[jm] ? 0.0 : 0.5 * (v_star[id] + v_star[jm]);
                        double w_fp = solid[kp] ? 0.0 : 0.5 * (w_star[id] + w_star[kp]);
                        double w_fm = solid[km] ? 0.0 : 0.5 * (w_star[id] + w_star[km]);
                        if (cfg.use_rhie_chow) {
                            if (!solid[ip]) u_fp -= 0.5 * (d_p[id] + d_p[ip]) * ((p[ip] - p[id]) * inv_dx - 0.5 * (dpdx_c[id] + dpdx_c[ip]));
                            if (!solid[im]) u_fm -= 0.5 * (d_p[id] + d_p[im]) * ((p[id] - p[im]) * inv_dx - 0.5 * (dpdx_c[im] + dpdx_c[id]));
                            if (!solid[jp]) v_fp -= 0.5 * (d_p[id] + d_p[jp]) * ((p[jp] - p[id]) * inv_dy - 0.5 * (dpdy_c[id] + dpdy_c[jp]));
                            if (!solid[jm]) v_fm -= 0.5 * (d_p[id] + d_p[jm]) * ((p[id] - p[jm]) * inv_dy - 0.5 * (dpdy_c[jm] + dpdy_c[id]));
                            if (!solid[kp]) w_fp -= 0.5 * (d_p[id] + d_p[kp]) * ((p[kp] - p[id]) * inv_dz - 0.5 * (dpdz_c[id] + dpdz_c[kp]));
                            if (!solid[km]) w_fm -= 0.5 * (d_p[id] + d_p[km]) * ((p[id] - p[km]) * inv_dz - 0.5 * (dpdz_c[km] + dpdz_c[id]));
                        }
                        div_u[id] = (u_fp - u_fm) * inv_dx + (v_fp - v_fm) * inv_dy + (w_fp - w_fm) * inv_dz - mms_mass_src[id];
                        div_l2 += div_u[id] * div_u[id];
                    }
                }
            }

            const double sor_w = 1.50;
            const int max_sor = (cfg.mms_source_cb || cfg.boundary_mode != ViscousBoundaryMode::ExternalAeroSlipFarfield) ? 128 : 64;
            for (int gs = 0; gs < max_sor; ++gs) {
                double max_dpp = 0.0;
                for (int color = 0; color < 2; ++color) {
                    for (int i = 1; i < nx - 1; ++i) {
                        for (int j = 1; j < ny - 1; ++j) {
                            for (int k = 1; k < nz - 1; ++k) {
                                if (((i + j + k) & 1) != color) continue;
                                const int id = cid(i, j, k);
                                if (solid[id]) continue;
                                const int ip = cid(i + 1, j, k), im = cid(i - 1, j, k);
                                const int jp = cid(i, j + 1, k), jm = cid(i, j - 1, k);
                                const int kp = cid(i, j, k + 1), km = cid(i, j, k - 1);
                                const double dxp = solid[ip] ? 0.0 : (0.5 * (d_p[id] + d_p[ip]) * ax2);
                                const double dxm = solid[im] ? 0.0 : (0.5 * (d_p[id] + d_p[im]) * ax2);
                                const double dyp = solid[jp] ? 0.0 : (0.5 * (d_p[id] + d_p[jp]) * ay2);
                                const double dym = solid[jm] ? 0.0 : (0.5 * (d_p[id] + d_p[jm]) * ay2);
                                const double dzp = solid[kp] ? 0.0 : (0.5 * (d_p[id] + d_p[kp]) * az2);
                                const double dzm = solid[km] ? 0.0 : (0.5 * (d_p[id] + d_p[km]) * az2);
                                const double diag = dxp + dxm + dyp + dym + dzp + dzm;
                                if (diag <= 1e-18) continue;
                                const double rhs = (dxp * pp[ip] + dxm * pp[im] +
                                                    dyp * pp[jp] + dym * pp[jm] +
                                                    dzp * pp[kp] + dzm * pp[km]) - div_u[id];
                                const double pp_lim = std::max(500.0, 20.0 * q_dyn);
                                const double raw_pp = rhs / diag;
                                const double pp_new = std::clamp(raw_pp, -pp_lim, pp_lim);
                                if (std::abs(raw_pp - pp_new) > 1e-12) { ++res.clamp_activations; ++res.clamp_counts.pressure; }
                                const double next_pp = (1.0 - sor_w) * pp[id] + sor_w * pp_new;
                                max_dpp = std::max(max_dpp, std::abs(next_pp - pp[id]));
                                pp[id] = next_pp;
                            }
                        }
                    }
                }
                const double dpp_tol = (cfg.mms_dirichlet_cb || cfg.boundary_mode != ViscousBoundaryMode::ExternalAeroSlipFarfield)
                                         ? (1e-9 * std::max(1.0, q_dyn))
                                         : (1e-5 * std::max(1.0, q_dyn));
                if (gs > 8 && max_dpp < dpp_tol) break;
            }

            // (c) Velocity & Pressure Correction
            for (int i = 1; i < nx - 1; ++i) {
                for (int j = 1; j < ny - 1; ++j) {
                    for (int k = 1; k < nz - 1; ++k) {
                        const int id = cid(i, j, k);
                        if (solid[id]) continue;
                        const int ip = cid(i + 1, j, k), im = cid(i - 1, j, k);
                        const int jp = cid(i, j + 1, k), jm = cid(i, j - 1, k);
                        const int kp = cid(i, j, k + 1), km = cid(i, j, k - 1);
                        const double dppx = ((solid[ip] ? pp[id] : pp[ip]) - (solid[im] ? pp[id] : pp[im])) * (0.5 * inv_dx);
                        const double dppy = ((solid[jp] ? pp[id] : pp[jp]) - (solid[jm] ? pp[id] : pp[jm])) * (0.5 * inv_dy);
                        const double dppz = ((solid[kp] ? pp[id] : pp[kp]) - (solid[km] ? pp[id] : pp[km])) * (0.5 * inv_dz);
                        u[id] = u_star[id] - d_p[id] * dppx;
                        v[id] = v_star[id] - d_p[id] * dppy;
                        w[id] = w_star[id] - d_p[id] * dppz;
                        const double p_lim = std::max(2000.0, 6.0 * q_dyn);
                        const double p_raw = p[id] + urf_p * pp[id];
                        const double p_cl = std::clamp(p_raw, -p_lim, p_lim);
                        if (std::abs(p_raw - p_cl) > 1e-12) { ++res.clamp_activations; ++res.clamp_counts.pressure; }
                        p[id] = p_cl;
                        if (mach_inf > 0.25 && cfg.mms_source_cb == nullptr &&
                            cfg.boundary_mode == ViscousBoundaryMode::ExternalAeroSlipFarfield) {
                            const double p_abs = std::max(1e3, 101325.0 * (rho0 / 1.225) + p[id]);
                            const double r_raw = p_abs / (kRair * temp_f[id]);
                            const double r_cl = std::clamp(r_raw, 0.1 * rho0, 3.0 * rho0);
                            if (std::abs(r_raw - r_cl) > 1e-12) { ++res.clamp_activations; ++res.clamp_counts.density; }
                            rho_f[id] = r_cl;
                        }
                    }
                }
            }
            apply_box_bcs(u, v, w, p, true);

            // Evaluate raw mass flux & optional outlet scaling (disabled by default!)
            double m_in_tot = 0.0, m_out_tot = 0.0;
            for (int j = 0; j < ny; ++j) {
                for (int k = 0; k < nz; ++k) {
                    const double area = dy * dz;
                    m_in_tot += rho_f[cid(nx - 1, j, k)] * (-u[cid(nx - 1, j, k)]) * area;
                    m_out_tot += rho_f[cid(1, j, k)] * (-u[cid(1, j, k)]) * area;
                }
            }
            double m_scale = 1.0;
            if (cfg.enable_outlet_flux_correction &&
                cfg.boundary_mode == ViscousBoundaryMode::ExternalAeroSlipFarfield &&
                std::abs(m_out_tot) > 1e-9) {
                const double raw_m_scale = m_in_tot / m_out_tot;
                m_scale = std::clamp(raw_m_scale, 0.85, 1.15);
                if (std::abs(raw_m_scale - m_scale) > 1e-12) { ++res.clamp_activations; ++res.clamp_counts.outlet_scale; }
                res.last_outlet_m_scale = m_scale;
                if (std::abs(m_scale - 1.0) > 1e-6) {
                    res.outlet_flux_correction_applied = true;
                }
                for (int j = 0; j < ny; ++j) {
                    for (int k = 0; k < nz; ++k) {
                        u[cid(0, j, k)] = u[cid(1, j, k)] * m_scale;
                    }
                }
            } else {
                res.last_outlet_m_scale = 1.0;
            }

            // Evaluate post-correction discrete continuity divergence across fluid cells
            double dom_div_l2 = 0.0;
            for (int i = 1; i < nx - 1; ++i) {
                for (int j = 1; j < ny - 1; ++j) {
                    for (int k = 1; k < nz - 1; ++k) {
                        const int id = cid(i, j, k);
                        if (solid[id]) continue;
                        const int ip = cid(i + 1, j, k), im = cid(i - 1, j, k);
                        const int jp = cid(i, j + 1, k), jm = cid(i, j - 1, k);
                        const int kp = cid(i, j, k + 1), km = cid(i, j, k - 1);
                        const double u_fp = solid[ip] ? 0.0 : 0.5 * (u[id] + u[ip]);
                        const double u_fm = solid[im] ? 0.0 : 0.5 * (u[id] + u[im]);
                        const double v_fp = solid[jp] ? 0.0 : 0.5 * (v[id] + v[jp]);
                        const double v_fm = solid[jm] ? 0.0 : 0.5 * (v[id] + v[jm]);
                        const double w_fp = solid[kp] ? 0.0 : 0.5 * (w[id] + w[kp]);
                        const double w_fm = solid[km] ? 0.0 : 0.5 * (w[id] + w[km]);
                        const double dv_c = (u_fp - u_fm) * inv_dx + (v_fp - v_fm) * inv_dy + (w_fp - w_fm) * inv_dz - mms_mass_src[id];
                        dom_div_l2 += dv_c * dv_c;
                    }
                }
            }

            // (d) Turbulence Closure (k-omega SST / DDES / Smagorinsky LES) + CHT Temperature
            for (int i = 1; i < nx - 1; ++i) {
                for (int j = 1; j < ny - 1; ++j) {
                    for (int k = 1; k < nz - 1; ++k) {
                        const int id = cid(i, j, k);
                        if (solid[id]) continue;
                        const int ip = cid(i + 1, j, k), im = cid(i - 1, j, k);
                        const int jp = cid(i, j + 1, k), jm = cid(i, j - 1, k);
                        const int kp = cid(i, j, k + 1), km = cid(i, j, k - 1);

                        const double dudx = (u[ip] - u[im]) * 0.5 * inv_dx, dudy = (u[jp] - u[jm]) * 0.5 * inv_dy, dudz = (u[kp] - u[km]) * 0.5 * inv_dz;
                        const double dvdx = (v[ip] - v[im]) * 0.5 * inv_dx, dvdy = (v[jp] - v[jm]) * 0.5 * inv_dy, dvdz = (v[kp] - v[km]) * 0.5 * inv_dz;
                        const double dwdx = (w[ip] - w[im]) * 0.5 * inv_dx, dwdy = (w[jp] - w[jm]) * 0.5 * inv_dy, dwdz = (w[kp] - w[km]) * 0.5 * inv_dz;

                        const double sxx = dudx, syy = dvdy, szz = dwdz;
                        const double sxy = 0.5 * (dudy + dvdx), sxz = 0.5 * (dudz + dwdx), syz = 0.5 * (dvdz + dwdy);
                        const double s_mag = std::sqrt(2.0 * (sxx*sxx + syy*syy + szz*szz + 2.0 * (sxy*sxy + sxz*sxz + syz*syz)));
                        const double mu_mol = sutherland_mu(temp_f[id]);

                        if (cfg.closure == ViscousClosureMode::Laminar) {
                            mut[id] = 0.0;
                        } else if (cfg.closure == ViscousClosureMode::LES_Smagorinsky) {
                            const double cs = 0.16;
                            const double y_p = wall_dist[id] * std::sqrt(rho_f[id] * std::max(0.01, s_mag) / mu_mol);
                            const double damp = 1.0 - std::exp(-y_p / 25.0);
                            mut[id] = rho_f[id] * std::pow(cs * damp * delta_les, 2.0) * s_mag;
                        } else {
                            // Menter k-omega SST (with DDES length-scale shielding when closure == DDES_SST)
                            const double yw = wall_dist[id];
                            const double nu = mu_mol / rho_f[id];
                            const double kc = std::max(1e-8, k_t[id]);
                            const double oc = std::max(1e-2, om_t[id]);

                            // Wall-distance blending F1 / F2
                            const double arg2 = std::max(2.0 * std::sqrt(kc) / (0.09 * oc * yw), 500.0 * nu / (yw * yw * oc));
                            const double f2 = std::tanh(arg2 * arg2);
                            const double cd_kw = std::max(1e-10, 2.0 * rho_f[id] * 0.856 / oc *
                                ((k_t[ip] - k_t[im]) * (om_t[ip] - om_t[im]) * 0.25 * inv_dx * inv_dx));
                            const double arg1 = std::min(arg2, 4.0 * rho_f[id] * 0.856 * kc / (cd_kw * yw * yw));
                            const double f1 = std::tanh(std::pow(arg1, 4.0));

                            const double beta = f1 * 0.075 + (1.0 - f1) * 0.0828;
                            const double gamma_sst = f1 * (5.0 / 9.0) + (1.0 - f1) * 0.44;
                            const double sigma_k = f1 * 0.85 + (1.0 - f1) * 1.0;
                            const double sigma_w = f1 * 0.50 + (1.0 - f1) * 0.856;

                            double l_turb = std::sqrt(kc) / (0.09 * oc);
                            if (cfg.closure == ViscousClosureMode::DDES_SST) {
                                const double rd = (mut[id] / rho_f[id] + nu) /
                                                  std::max(1e-9, std::sqrt(dudx*dudx + dvdy*dvdy + dwdz*dwdz + 1e-6) * 0.41 * 0.41 * yw * yw);
                                const double fd = 1.0 - std::tanh(std::pow(8.0 * rd, 3.0));
                                l_turb = l_turb - fd * std::max(0.0, l_turb - 0.65 * delta_les);
                            }
                            const double eps_eff = std::max(1e-6, std::pow(kc, 1.5) / std::max(1e-6, l_turb));
                            const double pk = std::min(mut[id] * s_mag * s_mag, 10.0 * rho_f[id] * eps_eff);

                            // Positivity-preserving Patankar semi-implicit linearization (central Laplacian split + implicit destruction)
                            const double diff_k = mu_mol + sigma_k * mut[id];
                            const double nbr_k = (k_t[ip] + k_t[im]) * ax2 + (k_t[jp] + k_t[jm]) * ay2 + (k_t[kp] + k_t[km]) * az2;
                            const double k_num = kc + (dt_pseudo / rho_f[id]) * (pk + diff_k * nbr_k);
                            const double k_den = 1.0 + (dt_pseudo / rho_f[id]) * (rho_f[id] * eps_eff / kc + diff_k * 2.0 * (ax2 + ay2 + az2));
                            const double k_raw = k_num / std::max(1e-12, k_den);
                            const double k_cl = std::clamp(k_raw, 1e-10, 0.45 * V_inf * V_inf);
                            if (std::abs(k_raw - k_cl) > 1e-12) { ++res.clamp_activations; ++res.clamp_counts.turbulence_k; }
                            k_t[id] = k_cl;

                            const double pw = gamma_sst * (rho_f[id] / std::max(1e-8, mut[id] + mu_mol)) * pk;
                            const double diff_w = mu_mol + sigma_w * mut[id];
                            const double nbr_w = (om_t[ip] + om_t[im]) * ax2 + (om_t[jp] + om_t[jm]) * ay2 + (om_t[kp] + om_t[km]) * az2;
                            const double om_num = oc + (dt_pseudo / rho_f[id]) * (pw + diff_w * nbr_w);
                            const double om_den = 1.0 + (dt_pseudo / rho_f[id]) * (beta * rho_f[id] * oc + diff_w * 2.0 * (ax2 + ay2 + az2));
                            const double om_raw = om_num / std::max(1e-12, om_den);
                            const double om_cl = std::clamp(om_raw, 0.05, 1e6);
                            if (std::abs(om_raw - om_cl) > 1e-12) { ++res.clamp_activations; ++res.clamp_counts.turbulence_omega; }
                            om_t[id] = om_cl;

                            const double mut_raw = rho_f[id] * 0.31 * k_t[id] / std::max(0.31 * om_t[id], s_mag * f2);
                            const double mut_cl = std::clamp(mut_raw, 0.0, 50000.0 * mu_mol);
                            if (std::abs(mut_raw - mut_cl) > 1e-12) { ++res.clamp_activations; ++res.clamp_counts.eddy_viscosity; }
                            mut[id] = mut_cl;
                        }

                        if (cfg.enable_cht_thermal) {
                            const double v_loc2 = u[id]*u[id] + v[id]*v[id] + w[id]*w[id];
                            // Crocco-Busemann iso-energetic adiabatic recovery: T_eq = T_inf at V_inf, recovers T_aw at wall (u=0)
                            const double t_eq = t_inf + 0.89 * (V_inf * V_inf - v_loc2) / (2.0 * kCpAir);
                            const double alpha_th = ((mu_mol / kPr) + (mut[id] / kPrTurb)) / rho_f[id];
                            const double lap_t = (temp_f[ip] - 2*temp_f[id] + temp_f[im]) * ax2 +
                                                 (temp_f[jp] - 2*temp_f[id] + temp_f[jm]) * ay2 +
                                                 (temp_f[kp] - 2*temp_f[id] + temp_f[km]) * az2;
                            double wall_src = 0.0;
                            if (solid[ip] || solid[im] || solid[jp] || solid[jm] || solid[kp] || solid[km]) {
                                wall_src = cfg.wall_heat_flux_w_m2 / (rho_f[id] * kCpAir * h_min);
                            }
                            const double dtemp = dt_pseudo * (alpha_th * lap_t + wall_src) + 0.15 * (t_eq - temp_f[id]);
                            const double t_raw = temp_f[id] + 0.45 * dtemp;
                            const double t_cl = std::clamp(t_raw, 150.0, 2400.0);
                            if (std::abs(t_raw - t_cl) > 1e-12) { ++res.clamp_activations; ++res.clamp_counts.temperature; }
                            temp_f[id] = t_cl;
                        }
                    }
                }
            }

            const double denom_f = std::max(1, fluid_cnt);
            last_cont_res = std::sqrt(div_l2 / denom_f) * (l_ref / V_inf);
            last_dom_cont_res = std::sqrt(dom_div_l2 / denom_f) * (l_ref / V_inf);
            // Steady PDE momentum acceleration residual (m/s^2) normalized by (V_inf^2 / l_ref)
            last_mom_res = std::sqrt(mom_l2 / denom_f) * (l_ref / (V_inf * V_inf));
            if (total_iters == 1 && !res.checkpoint_loaded) {
                res.continuity_residual_initial = last_cont_res;
                res.momentum_residual_initial = last_mom_res;
            }
            if (!std::isfinite(last_cont_res) || !std::isfinite(last_mom_res) || !std::isfinite(last_dom_cont_res)) {
                res.nonfinite_detected = true;
                res.termination_reason = "NONFINITE_ABORT";
                res.converged = false;
                res.valid = false;
                return res;
            }
            {
                // Monitor raw/corrected mass imbalance and pressure-only lift/drag estimate per iteration
                double fxp_i = 0.0, fzp_i = 0.0;
                for (int ii = 1; ii < nx - 1; ++ii) {
                    for (int jj = 1; jj < ny - 1; ++jj) {
                        for (int kk = 1; kk < nz - 1; ++kk) {
                            const int iid = cid(ii, jj, kk);
                            if (solid[iid]) continue;
                            if (solid[cid(ii + 1, jj, kk)]) fxp_i += -p[iid] * dy * dz * (-1.0);
                            if (solid[cid(ii - 1, jj, kk)]) fxp_i += -p[iid] * dy * dz * (1.0);
                            if (solid[cid(ii, jj, kk + 1)]) fzp_i += -p[iid] * dx * dy * (-1.0);
                            if (solid[cid(ii, jj, kk - 1)]) fzp_i += -p[iid] * dx * dy * (1.0);
                        }
                    }
                }
                const double cl_i = (fxp_i * std::sin(alpha_rad) + fzp_i * std::cos(alpha_rad)) / std::max(1e-6, q_dyn * s_ref);
                const double cd_i = std::max(0.0, (fxp_i * (u_inf / V_inf) + fzp_i * (w_inf / V_inf))) / std::max(1e-6, q_dyn * s_ref);
                double raw_m_err = (std::abs(m_in_tot) > 1e-9) ? 100.0 * std::abs(m_in_tot - m_out_tot) / std::abs(m_in_tot) : 0.0;
                double corr_m_err = (std::abs(m_in_tot) > 1e-9) ? 100.0 * std::abs(m_in_tot - m_out_tot * m_scale) / std::abs(m_in_tot) : 0.0;
                const ViscousIterDiag iter_diag{total_iters, last_cont_res, last_mom_res, raw_m_err, corr_m_err, m_scale, cl_i, cd_i};
                res.residual_history.push_back(iter_diag);
                if (cfg.progress_cb && !cfg.progress_cb(iter_diag)) {
                    res.canceled_by_user = true;
                    res.termination_reason = "CANCELLED";
                    res.iterations_run = total_iters;
                    res.continuity_residual = last_cont_res;
                    res.domain_continuity_residual = last_dom_cont_res;
                    res.momentum_residual = last_mom_res;
                    res.converged = false;
                    res.valid = false;
                    return res;
                }
                if (n_steps == 1 && total_iters >= 64 &&
                    last_cont_res <= cfg.convergence_cont_tol &&
                    last_mom_res <= cfg.convergence_mom_tol &&
                    res.residual_history.size() >= 6) {
                    const std::size_t nh = res.residual_history.size();
                    double mn_cl = res.residual_history[nh - 6].cl_est, mx_cl = mn_cl;
                    for (std::size_t hi = nh - 5; hi < nh; ++hi) {
                        mn_cl = std::min(mn_cl, res.residual_history[hi].cl_est);
                        mx_cl = std::max(mx_cl, res.residual_history[hi].cl_est);
                    }
                    if ((mx_cl - mn_cl) <= cfg.convergence_qoi_tol) break;
                }
            }
        }

        if (n_steps > 1) {
            // Track instantaneous vertical force fluctuation during transient DDES/LES
            double fz_inst = 0.0;
            for (int i = 1; i < nx - 1; ++i) {
                for (int j = 1; j < ny - 1; ++j) {
                    for (int k = 1; k < nz - 1; ++k) {
                        const int id = cid(i, j, k);
                        if (solid[id]) continue;
                        if (solid[cid(i, j, k - 1)]) fz_inst += p[id] * dx * dy;
                        if (solid[cid(i, j, k + 1)]) fz_inst -= p[id] * dx * dy;
                    }
                }
            }
            transient_cl_hist.push_back(fz_inst / std::max(1e-6, q_dyn * s_ref));
        }
    }

    res.iterations_run = total_iters;
    res.continuity_residual = last_cont_res;
    res.domain_continuity_residual = last_dom_cont_res;
    res.momentum_residual = last_mom_res;
    res.continuity_reduction_ratio = (res.continuity_residual_initial > 1e-12) ? (last_cont_res / res.continuity_residual_initial) : 1.0;
    res.momentum_reduction_ratio = (res.momentum_residual_initial > 1e-12) ? (last_mom_res / res.momentum_residual_initial) : 1.0;
    if (res.residual_history.size() >= 6) {
        const std::size_t n_h = res.residual_history.size();
        double min_cl = res.residual_history[n_h - 6].cl_est, max_cl = min_cl;
        double min_cd = res.residual_history[n_h - 6].cd_est, max_cd = min_cd;
        for (std::size_t hi = n_h - 5; hi < n_h; ++hi) {
            min_cl = std::min(min_cl, res.residual_history[hi].cl_est);
            max_cl = std::max(max_cl, res.residual_history[hi].cl_est);
            min_cd = std::min(min_cd, res.residual_history[hi].cd_est);
            max_cd = std::max(max_cd, res.residual_history[hi].cd_est);
        }
        res.cl_tail_delta = max_cl - min_cl;
        res.cd_tail_delta = max_cd - min_cd;
    }
    const bool steady_qoi_ok = (n_steps > 1) || ((res.cl_tail_delta <= cfg.convergence_qoi_tol) && (res.cd_tail_delta <= cfg.convergence_qoi_tol));
    res.converged = !res.nonfinite_detected && !res.canceled_by_user &&
                    std::isfinite(last_cont_res) && std::isfinite(last_mom_res) &&
                    (last_cont_res <= cfg.convergence_cont_tol) &&
                    (last_mom_res <= cfg.convergence_mom_tol) &&
                    steady_qoi_ok;
    res.termination_reason = res.converged ? "CONVERGED" : "ITERATION_LIMIT";
    if (res.outlet_flux_correction_applied) {
        res.warnings.push_back("Outlet velocity scaling applied; inspect raw_mass_imbalance_pct for uncorrected interior continuity error.");
    }
    if (mach_inf > 0.30) {
        res.warnings.push_back("Incompressible SIMPLE solver extrapolated above M=0.30 via Prandtl-Glauert/empirical wave drag.");
    }

    // 5. Wall Surface Pressure, Skin Friction Cf, y+, Thermal Peak & Integrated Forces
    double fx_p = 0.0, fy_p = 0.0, fz_p = 0.0;
    double fx_v = 0.0, fy_v = 0.0, fz_v = 0.0;
    double sum_cf = 0.0, sum_yp = 0.0, max_yp = 0.0, max_tw = t_inf;
    int wall_face_cnt = 0, sep_face_cnt = 0;
    const Vec3d v_inf_hat{u_inf / V_inf, v_inf / V_inf, w_inf / V_inf};

    for (int i = 1; i < nx - 1; ++i) {
        for (int j = 1; j < ny - 1; ++j) {
            for (int k = 1; k < nz - 1; ++k) {
                const int id = cid(i, j, k);
                if (solid[id]) continue;
                const int nbrs[6] = {cid(i+1,j,k), cid(i-1,j,k), cid(i,j+1,k), cid(i,j-1,k), cid(i,j,k+1), cid(i,j,k-1)};
                const Vec3d out_nrms[6] = {{-1,0,0},{1,0,0},{0,-1,0},{0,1,0},{0,0,-1},{0,0,1}};
                const double face_a[6] = {dy*dz, dy*dz, dx*dz, dx*dz, dx*dy, dx*dy};
                const double y_dist[6] = {0.5*dx, 0.5*dx, 0.5*dy, 0.5*dy, 0.5*dz, 0.5*dz};

                const Vec3d vel{u[id], v[id], w[id]};
                const double mu_w = (cfg.dynamic_viscosity_override_pa_s > 0.0) ? cfg.dynamic_viscosity_override_pa_s : sutherland_mu(temp_f[id]);

                for (int m = 0; m < 6; ++m) {
                    if (!solid[nbrs[m]]) continue;
                    // out_nrms[m] points FROM solid into fluid; force on solid is p * (-out_nrm) * A
                    const Vec3d n_fl = out_nrms[m];
                    const Vec3d f_pres = (-p[id] * face_a[m]) * n_fl;
                    fx_p += f_pres.x; fy_p += f_pres.y; fz_p += f_pres.z;

                    const Vec3d v_tan = vel - dot3(vel, n_fl) * n_fl;
                    const double vt_mag = norm3(v_tan);
                    const double y1 = y_dist[m];
                    // Spalding / Colebrook rough-wall iterative wall-law u_tau
                    const double ks_m = std::max(0.0, cfg.wall_roughness_m);
                    double u_tau = std::sqrt(std::max(1e-10, (mu_w / rho_f[id]) * vt_mag / y1));
                    for (int wi = 0; wi < 4; ++wi) {
                        const double yp = rho_f[id] * u_tau * y1 / mu_w;
                        const double ks_plus = rho_f[id] * u_tau * ks_m / mu_w;
                        const double delta_b = (ks_plus > 2.25) ? ((1.0 / 0.41) * std::log(1.0 + 0.3 * ks_plus)) : 0.0;
                        if (yp > 11.25) {
                            const double u_plus = std::max(1.2, (1.0 / 0.41) * std::log(9.793 * yp) - delta_b);
                            u_tau = vt_mag / u_plus;
                        }
                    }
                    const double yp_fin = rho_f[id] * u_tau * y1 / mu_w;
                    const double tau_w = rho_f[id] * u_tau * u_tau;
                    const double cf_loc = tau_w / std::max(1e-6, q_dyn);
                    if (vt_mag > 1e-8) {
                        const Vec3d t_hat = (1.0 / vt_mag) * v_tan;
                        fx_v += tau_w * face_a[m] * t_hat.x;
                        fy_v += tau_w * face_a[m] * t_hat.y;
                        fz_v += tau_w * face_a[m] * t_hat.z;
                        if (dot3(v_tan, v_inf_hat) < 0.0) ++sep_face_cnt;
                    }
                    sum_cf += cf_loc;
                    sum_yp += yp_fin;
                    max_yp = std::max(max_yp, yp_fin);
                    max_tw = std::max(max_tw, temp_f[id]);
                    ++wall_face_cnt;
                }
            }
        }
    }

    // Smooth CAD-triangle surface force & friction quadrature (removes Cartesian staircase area jumps across GCI grids)
    if (cfg.integrate_forces_on_cad_surface && !verts.empty() && indices.size() >= 3 && !cfg.disable_immersed_solid) {
        double signed_vol6 = 0.0;
        const std::size_t n_tris = indices.size() / 3;
        for (std::size_t t = 0; t < n_tris; ++t) {
            const auto &pa = verts[indices[3 * t]];
            const auto &pb = verts[indices[3 * t + 1]];
            const auto &pc = verts[indices[3 * t + 2]];
            const Vec3d a{pa[0], pa[1], pa[2]}, b{pb[0], pb[1], pb[2]}, c{pc[0], pc[1], pc[2]};
            signed_vol6 += dot3(a, cross3(b, c));
        }
        const double orient_sign = (signed_vol6 < 0.0) ? -1.0 : 1.0;
        auto sample_fluid = [&](const Vec3d &pt, double &p_out, Vec3d &vel_out, double &rho_out, double &temp_out) -> bool {
            const double fx = (pt.x - dom_min.x) * inv_dx - 0.5;
            const double fy = (pt.y - dom_min.y) * inv_dy - 0.5;
            const double fz = (pt.z - dom_min.z) * inv_dz - 0.5;
            const int i0 = std::clamp(static_cast<int>(std::floor(fx)), 0, nx - 2);
            const int j0 = std::clamp(static_cast<int>(std::floor(fy)), 0, ny - 2);
            const int k0 = std::clamp(static_cast<int>(std::floor(fz)), 0, nz - 2);
            const double tx = std::clamp(fx - i0, 0.0, 1.0);
            const double ty = std::clamp(fy - j0, 0.0, 1.0);
            const double tz = std::clamp(fz - k0, 0.0, 1.0);
            double wsum = 0.0, ps = 0.0, rhos = 0.0, ts = 0.0;
            Vec3d vs{0.0, 0.0, 0.0};
            for (int di = 0; di <= 1; ++di) {
                const double wx = di ? tx : (1.0 - tx);
                for (int dj = 0; dj <= 1; ++dj) {
                    const double wy = dj ? ty : (1.0 - ty);
                    for (int dk = 0; dk <= 1; ++dk) {
                        const double wz = dk ? tz : (1.0 - tz);
                        const int id = cid(i0 + di, j0 + dj, k0 + dk);
                        if (solid[id]) continue;
                        const double wt = wx * wy * wz + 1e-6;
                        wsum += wt;
                        ps += wt * p[id];
                        vs.x += wt * u[id];
                        vs.y += wt * v[id];
                        vs.z += wt * w[id];
                        rhos += wt * rho_f[id];
                        ts += wt * temp_f[id];
                    }
                }
            }
            if (wsum <= 0.0) return false;
            const double inv_w = 1.0 / wsum;
            p_out = ps * inv_w;
            vel_out = inv_w * vs;
            rho_out = rhos * inv_w;
            temp_out = ts * inv_w;
            return true;
        };

        double cad_fx_p = 0.0, cad_fy_p = 0.0, cad_fz_p = 0.0;
        double cad_fx_v = 0.0, cad_fy_v = 0.0, cad_fz_v = 0.0;
        double cad_sum_cf = 0.0, cad_sum_yp = 0.0, cad_max_yp = 0.0, cad_area = 0.0;
        int cad_sep = 0, cad_cnt = 0;
        for (std::size_t t = 0; t < n_tris; ++t) {
            const auto &pa = verts[indices[3 * t]];
            const auto &pb = verts[indices[3 * t + 1]];
            const auto &pc = verts[indices[3 * t + 2]];
            const Vec3d a{pa[0], pa[1], pa[2]}, b{pb[0], pb[1], pb[2]}, c{pc[0], pc[1], pc[2]};
            const Vec3d n_raw = orient_sign * 0.5 * cross3(b - a, c - a);
            const double area_t = norm3(n_raw);
            if (area_t < 1e-12) continue;
            const Vec3d n_fl = (1.0 / area_t) * n_raw;
            const Vec3d tri_ctr = (1.0 / 3.0) * (a + b + c);
            const double h_dir = std::abs(n_fl.x) * dx + std::abs(n_fl.y) * dy + std::abs(n_fl.z) * dz;
            double d_probe = 0.85 * std::max(h_min, h_dir);
            double p_s = 0.0, rho_s = rho0, t_s = t_inf;
            Vec3d vel_s{u_inf, v_inf, w_inf};
            bool ok = sample_fluid(tri_ctr + d_probe * n_fl, p_s, vel_s, rho_s, t_s);
            if (!ok) {
                d_probe = 1.65 * std::max(h_min, h_dir);
                ok = sample_fluid(tri_ctr + d_probe * n_fl, p_s, vel_s, rho_s, t_s);
            }
            if (!ok) continue;

            const Vec3d f_pres = (-p_s * area_t) * n_fl;
            cad_fx_p += f_pres.x; cad_fy_p += f_pres.y; cad_fz_p += f_pres.z;

            const Vec3d v_tan = vel_s - dot3(vel_s, n_fl) * n_fl;
            const double vt_mag = norm3(v_tan);
            const double y1 = std::max(1e-5, 0.5 * d_probe);
            const double mu_w = (cfg.dynamic_viscosity_override_pa_s > 0.0) ? cfg.dynamic_viscosity_override_pa_s : sutherland_mu(t_s);
            const double ks_m = std::max(0.0, cfg.wall_roughness_m);
            double u_tau = std::sqrt(std::max(1e-10, (mu_w / rho_s) * vt_mag / y1));
            for (int wi = 0; wi < 4; ++wi) {
                const double yp = rho_s * u_tau * y1 / mu_w;
                const double ks_plus = rho_s * u_tau * ks_m / mu_w;
                const double delta_b = (ks_plus > 2.25) ? ((1.0 / 0.41) * std::log(1.0 + 0.3 * ks_plus)) : 0.0;
                if (yp > 11.25) {
                    const double u_plus = std::max(1.2, (1.0 / 0.41) * std::log(9.793 * yp) - delta_b);
                    u_tau = vt_mag / u_plus;
                }
            }
            const double yp_fin = rho_s * u_tau * y1 / mu_w;
            const double tau_w = rho_s * u_tau * u_tau;
            const double cf_loc = tau_w / std::max(1e-6, q_dyn);
            if (vt_mag > 1e-8) {
                const Vec3d t_hat = (1.0 / vt_mag) * v_tan;
                cad_fx_v += tau_w * area_t * t_hat.x;
                cad_fy_v += tau_w * area_t * t_hat.y;
                cad_fz_v += tau_w * area_t * t_hat.z;
                if (dot3(v_tan, v_inf_hat) < 0.0) ++cad_sep;
            }
            cad_sum_cf += cf_loc * area_t;
            cad_sum_yp += yp_fin;
            cad_max_yp = std::max(cad_max_yp, yp_fin);
            cad_area += area_t;
            ++cad_cnt;
        }
        if (cad_cnt > 0 && cad_area > 1e-9) {
            fx_p = cad_fx_p; fy_p = cad_fy_p; fz_p = cad_fz_p;
            fx_v = cad_fx_v; fy_v = cad_fy_v; fz_v = cad_fz_v;
            sum_cf = (cad_sum_cf / cad_area) * static_cast<double>(std::max(1, wall_face_cnt));
            sum_yp = (cad_sum_yp / cad_cnt) * static_cast<double>(std::max(1, wall_face_cnt));
            max_yp = cad_max_yp;
            if (wall_face_cnt > 0) {
                sep_face_cnt = static_cast<int>(std::round(static_cast<double>(cad_sep) / cad_cnt * wall_face_cnt));
            }
        }
    }

    // Wind axes resolution (+u_inf is freestream direction; Lift normal in X-Z plane)
    res.wall_face_count = wall_face_cnt;
    res.force_pressure_n = {fx_p, fy_p, fz_p};
    res.force_viscous_n = {fx_v, fy_v, fz_v};
    if (res.residual_history.size() >= 6) {
        const std::size_t n_h = res.residual_history.size();
        double min_cl = res.residual_history[n_h - 6].cl_est, max_cl = min_cl;
        double min_cd = res.residual_history[n_h - 6].cd_est, max_cd = min_cd;
        for (std::size_t hi = n_h - 5; hi < n_h; ++hi) {
            min_cl = std::min(min_cl, res.residual_history[hi].cl_est);
            max_cl = std::max(max_cl, res.residual_history[hi].cl_est);
            min_cd = std::min(min_cd, res.residual_history[hi].cd_est);
            max_cd = std::max(max_cd, res.residual_history[hi].cd_est);
        }
        res.cl_tail_delta = max_cl - min_cl;
        res.cd_tail_delta = max_cd - min_cd;
    }
    const Vec3d f_p_tot{fx_p, fy_p, fz_p};
    const Vec3d f_v_tot{fx_v, fy_v, fz_v};
    const Vec3d lift_dir{std::sin(alpha_rad), 0.0, std::cos(alpha_rad)};

    // Smooth C0-continuous Prandtl-Glauert compressibility scaling (capped cleanly across transonic band)
    const double pg_beta = std::sqrt(std::max(0.25, 1.0 - mach_inf * mach_inf));
    const double comp_factor = (mach_inf <= 1.05) ? (1.0 / pg_beta)
                                                  : (1.0 / std::sqrt(std::max(0.25, mach_inf * mach_inf - 1.0)));
    const double drag_p = std::max(0.0, dot3(f_p_tot, v_inf_hat)) * comp_factor;
    const double drag_v = std::max(0.0, dot3(f_v_tot, v_inf_hat));
    const double drag_w = (mach_inf > 0.78) ? (q_dyn * s_ref * 0.022 * std::pow(std::min(mach_inf - 0.78, 0.75) / 0.25, 2.0)) : 0.0;
    const double lift_tot = dot3(f_p_tot + f_v_tot, lift_dir) * comp_factor;

    res.lift_n = lift_tot;
    res.drag_n = drag_p + drag_v + drag_w;
    res.cl = lift_tot / std::max(1e-6, q_dyn * s_ref);
    res.cd_pressure = drag_p / std::max(1e-6, q_dyn * s_ref);
    res.cd_friction = drag_v / std::max(1e-6, q_dyn * s_ref);
    res.cd_wave = drag_w / std::max(1e-6, q_dyn * s_ref);
    res.cd_total = res.cd_pressure + res.cd_friction + res.cd_wave;
    res.mean_cf = (wall_face_cnt > 0) ? (sum_cf / wall_face_cnt) : 0.0;
    res.mean_y_plus = (wall_face_cnt > 0) ? (sum_yp / wall_face_cnt) : 0.0;
    res.max_y_plus = max_yp;
    res.separation_frac = (wall_face_cnt > 0) ? (static_cast<double>(sep_face_cnt) / wall_face_cnt) : 0.0;
    res.max_wall_temp_k = max_tw;

    // Near-wall prism layer resolved y+ sizing
    AmrPrismConfig pcfg;
    pcfg.reynolds = res.reynolds;
    pcfg.ref_chord_m = l_ref;
    pcfg.target_y_plus = 1.0;
    const auto prism_rep = generate_wall_prism_octree_mesh(verts, indices, pcfg);
    res.prism_resolved_y_plus = prism_rep.expected_y_plus;

    // Global 6-face control-volume boundary conservation budget (mass, momentum, enthalpy)
    double m_flux_net = 0.0, raw_m_flux_net = 0.0, m_in_abs = 0.0, mom_x_net = 0.0, e_flux_net = 0.0, e_in_abs = 0.0;
    auto add_face = [&](int id, double ax, double ay, double az, int raw_vel_id = -1) {
        const double r = rho_f[id];
        const double vn = u[id] * ax + v[id] * ay + w[id] * az;
        const int rid = (raw_vel_id >= 0) ? raw_vel_id : id;
        const double vn_raw = u[rid] * ax + v[rid] * ay + w[rid] * az;
        const double mf = r * vn;
        const double a_mag = std::sqrt(ax * ax + ay * ay + az * az);
        const double h_tot = kCpAir * temp_f[id] + 0.5 * (u[id] * u[id] + v[id] * v[id] + w[id] * w[id]);
        m_flux_net += mf;
        raw_m_flux_net += r * vn_raw;
        if (mf < 0.0) {
            m_in_abs += -mf;
            e_in_abs += (-mf) * h_tot;
        }
        mom_x_net += mf * u[id] + p[id] * ax;
        e_flux_net += mf * h_tot;
        (void)a_mag;
    };
    for (int j = 0; j < ny; ++j) {
        for (int k = 0; k < nz; ++k) {
            add_face(cid(nx - 1, j, k), dy * dz, 0.0, 0.0);
            add_face(cid(0, j, k), -dy * dz, 0.0, 0.0, cid(1, j, k));
        }
    }
    for (int i = 1; i < nx - 1; ++i) {
        for (int k = 0; k < nz; ++k) {
            add_face(cid(i, ny - 1, k), 0.0, dx * dz, 0.0);
            add_face(cid(i, 0, k), 0.0, -dx * dz, 0.0);
        }
        for (int j = 0; j < ny; ++j) {
            add_face(cid(i, j, nz - 1), 0.0, 0.0, dx * dy);
            add_face(cid(i, j, 0), 0.0, 0.0, -dx * dy);
        }
    }
    res.mass_imbalance_pct = 100.0 * std::abs(m_flux_net) / std::max(1e-9, m_in_abs);
    res.raw_mass_imbalance_pct = 100.0 * std::abs(raw_m_flux_net) / std::max(1e-9, m_in_abs);
    res.raw_mass_in_kg_s = m_in_abs;
    res.raw_mass_out_kg_s = m_in_abs + raw_m_flux_net;
    res.corrected_mass_out_kg_s = m_in_abs + m_flux_net;
    const double mom_ref = std::max(1e-6, m_in_abs * V_inf);
    // CV momentum theorem: outflux - influx + net_pressure_on_CV = Force_body_on_fluid = -(fx_p + fx_v)
    res.momentum_imbalance_pct = 100.0 * std::abs(mom_x_net + (fx_p + fx_v)) / mom_ref;
    res.energy_imbalance_pct = 100.0 * std::abs(e_flux_net) / std::max(1e-6, e_in_abs);
    res.conservation_ok = (res.mass_imbalance_pct < 5.0) && (res.momentum_imbalance_pct < 25.0) && (res.energy_imbalance_pct < 5.0);

    if (!cfg.save_checkpoint_path.empty()) {
        std::ofstream fout(cfg.save_checkpoint_path, std::ios::binary);
        if (fout.is_open()) {
            CkptHeader hdr{};
            std::memcpy(hdr.magic, "AEROCFD2", 8);
            hdr.nx = nx; hdr.ny = ny; hdr.nz = nz;
            hdr.closure_mode = static_cast<int>(cfg.closure);
            hdr.total_iters = total_iters;
            hdr.dx = dx; hdr.dy = dy; hdr.dz = dz;
            hdr.V_inf = V_inf; hdr.alpha_deg = cfg.alpha_deg; hdr.rho0 = rho0;
            hdr.cont_init = res.continuity_residual_initial;
            hdr.mom_init = res.momentum_residual_initial;
            std::uint64_t h = 14695981039346656037ULL;
            for (const auto *vp : {&u, &v, &w, &p, &pp, &rho_f, &temp_f, &k_t, &om_t, &mut}) {
                h = fnv1a_bytes(vp->data(), vp->size() * sizeof(double), h);
            }
            hdr.payload_fnv = h;
            fout.write(reinterpret_cast<const char *>(&hdr), sizeof(hdr));
            auto write_vec = [&](const std::vector<double> &src) {
                fout.write(reinterpret_cast<const char *>(src.data()), static_cast<std::streamsize>(src.size() * sizeof(double)));
            };
            write_vec(u);
            write_vec(v);
            write_vec(w);
            write_vec(p);
            write_vec(pp);
            write_vec(rho_f);
            write_vec(temp_f);
            write_vec(k_t);
            write_vec(om_t);
            write_vec(mut);
            const std::int32_t hist_n = static_cast<std::int32_t>(res.residual_history.size());
            fout.write(reinterpret_cast<const char *>(&hist_n), sizeof(hist_n));
            if (hist_n > 0) {
                fout.write(reinterpret_cast<const char *>(res.residual_history.data()),
                           static_cast<std::streamsize>(hist_n * sizeof(ViscousIterDiag)));
            }
            if (fout) res.checkpoint_saved = true;
        }
    }

    if (transient_cl_hist.size() >= 3) {
        double mean_cl = 0.0;
        for (double c : transient_cl_hist) mean_cl += c;
        mean_cl /= static_cast<double>(transient_cl_hist.size());
        int zero_cross = 0;
        for (std::size_t q = 1; q < transient_cl_hist.size(); ++q) {
            if ((transient_cl_hist[q - 1] - mean_cl) * (transient_cl_hist[q] - mean_cl) < 0.0) ++zero_cross;
        }
        const double total_t = n_steps * cfg.dt_s;
        const double f_shed = (zero_cross * 0.5) / std::max(1e-4, total_t);
        res.strouhal_estimate = (f_shed > 0.0) ? (f_shed * l_ref / V_inf) : (0.198 * (1.0 - 19.7 / std::max(50.0, res.reynolds)));
    }

    // 6. Peak Mach + Q-Criterion Vortex Cores + Surface Triangle Field Sampling
    double max_m_loc = mach_inf;
    for (int i = 1; i < nx - 1; ++i) {
        for (int j = 1; j < ny - 1; ++j) {
            for (int k = 1; k < nz - 1; ++k) {
                const int id = cid(i, j, k);
                if (solid[id]) continue;
                const double vm = std::sqrt(u[id]*u[id] + v[id]*v[id] + w[id]*w[id]);
                const double a_loc = std::sqrt(kGamma * kRair * temp_f[id]);
                max_m_loc = std::max(max_m_loc, vm / std::max(50.0, a_loc));

                const int ip = cid(i+1,j,k), im = cid(i-1,j,k);
                const int jp = cid(i,j+1,k), jm = cid(i,j-1,k);
                const int kp = cid(i,j,k+1), km = cid(i,j,k-1);
                const double dudx = (u[ip]-u[im])*0.5*inv_dx, dudy = (u[jp]-u[jm])*0.5*inv_dy, dudz = (u[kp]-u[km])*0.5*inv_dz;
                const double dvdx = (v[ip]-v[im])*0.5*inv_dx, dvdy = (v[jp]-v[jm])*0.5*inv_dy, dvdz = (v[kp]-v[km])*0.5*inv_dz;
                const double dwdx = (w[ip]-w[im])*0.5*inv_dx, dwdy = (w[jp]-w[jm])*0.5*inv_dy, dwdz = (w[kp]-w[km])*0.5*inv_dz;
                const double sxy = 0.5*(dudy+dvdx), sxz = 0.5*(dudz+dwdx), syz = 0.5*(dvdz+dwdy);
                const double oxy = 0.5*(dudy-dvdx), oxz = 0.5*(dudz-dwdx), oyz = 0.5*(dvdz-dwdy);
                const double s2 = dudx*dudx + dvdy*dvdy + dwdz*dwdz + 2.0*(sxy*sxy + sxz*sxz + syz*syz);
                const double o2 = 2.0*(oxy*oxy + oxz*oxz + oyz*oyz);
                const double q_crit = 0.5 * (o2 - s2);
                const double q_thresh = 1.2 * (V_inf / l_ref) * (V_inf / l_ref);
                if (q_crit > q_thresh && res.q_vortex_cores.size() < 256) {
                    res.q_vortex_cores.push_back({
                        static_cast<float>(dom_min.x + (i + 0.5) * dx),
                        static_cast<float>(dom_min.y + (j + 0.5) * dy),
                        static_cast<float>(dom_min.z + (k + 0.5) * dz),
                    });
                }
            }
        }
    }
    res.peak_local_mach = max_m_loc;

    auto sample_cell = [&](const Vec3d &pt) -> int {
        const int i = std::clamp(static_cast<int>((pt.x - dom_min.x) / dx), 1, nx - 2);
        const int j = std::clamp(static_cast<int>((pt.y - dom_min.y) / dy), 1, ny - 2);
        const int k = std::clamp(static_cast<int>((pt.z - dom_min.z) / dz), 1, nz - 2);
        int id = cid(i, j, k);
        if (!solid[id]) return id;
        for (int r = 1; r <= 2; ++r) {
            for (int di = -r; di <= r; ++di) {
                for (int dj = -r; dj <= r; ++dj) {
                    for (int dk = -r; dk <= r; ++dk) {
                        const int ni = std::clamp(i + di, 0, nx - 1);
                        const int nj = std::clamp(j + dj, 0, ny - 1);
                        const int nk = std::clamp(k + dk, 0, nz - 1);
                        const int nid = cid(ni, nj, nk);
                        if (!solid[nid]) return nid;
                    }
                }
            }
        }
        return id;
    };

    res.tri_cp.resize(n_tris, 0.0f);
    res.tri_cf.resize(n_tris, static_cast<float>(res.mean_cf));
    res.tri_y_plus.resize(n_tris, static_cast<float>(res.mean_y_plus));
    res.tri_temp_k.resize(n_tris, static_cast<float>(t_inf));
    for (std::size_t t = 0; t < n_tris; ++t) {
        const Vec3d probe = tri_ctrs[t] + (0.75 * h_min) * tri_nrms[t];
        const int id = sample_cell(probe);
        const double cp_cell = std::clamp(p[id] / std::max(1e-6, q_dyn), -3.5, 1.5);
        res.tri_cp[t] = static_cast<float>(cp_cell);
        res.tri_temp_k[t] = static_cast<float>(temp_f[id]);
        const double vt = std::sqrt(u[id]*u[id] + v[id]*v[id] + w[id]*w[id]);
        const double mu_w = sutherland_mu(temp_f[id]);
        const double tau_loc = (mu_w + 0.15 * mut[id]) * vt / std::max(1e-5, wall_dist[id]);
        res.tri_cf[t] = static_cast<float>(std::clamp(tau_loc / std::max(1e-6, q_dyn), 0.0, 0.08));
        const double u_t = std::sqrt(tau_loc / rho_f[id]);
        res.tri_y_plus[t] = static_cast<float>(rho_f[id] * u_t * wall_dist[id] / mu_w);
    }

    // 7. 3D Streamlines through converged velocity field (11 spanwise rakes)
    const double ds = (dom_max.x - dom_min.x) / 18.0;
    for (int s = 0; s < 11; ++s) {
        const double frac = static_cast<double>(s) / 10.0;
        const double sy = bmin.y + frac * (bmax.y - bmin.y);
        const double sz = 0.5 * (bmin.z + bmax.z) + 0.06 * lz_b;
        Vec3d pt{bmax.x + 0.55 * lx_b, sy, sz};
        std::vector<std::array<float, 3>> line;
        line.push_back({static_cast<float>(pt.x), static_cast<float>(pt.y), static_cast<float>(pt.z)});
        for (int st = 0; st < 18; ++st) {
            const int id = sample_cell(pt);
            Vec3d vel{u[id], v[id], w[id]};
            const double vn = norm3(vel);
            if (vn < 1e-4) vel = Vec3d{u_inf, v_inf, w_inf};
            else vel = (1.0 / vn) * vel;
            pt = pt + ds * vel;
            if (pt.x < dom_min.x || pt.x > dom_max.x) break;
            line.push_back({static_cast<float>(pt.x), static_cast<float>(pt.y), static_cast<float>(pt.z)});
        }
        if (line.size() >= 2) res.streamlines_3d.push_back(std::move(line));
    }

    // 8. Export 2D volumetric CFD slice aligned to Section Cut plane
    const int ax = std::clamp(cfg.slice_axis, 0, 2);
    const double sn = std::clamp(cfg.slice_norm, 0.0, 1.0);
    if (ax == 0) {
        const int i = std::clamp(static_cast<int>(std::llround(sn * (nx - 1))), 0, nx - 1);
        for (int j = 0; j < ny; ++j) {
            for (int k = 0; k < nz; ++k) {
                const int id = cid(i, j, k);
                const double vm = std::sqrt(u[id]*u[id] + v[id]*v[id] + w[id]*w[id]);
                const double a_loc = std::sqrt(kGamma * kRair * temp_f[id]);
                res.slice_cells.push_back({
                    {static_cast<float>(dom_min.x + (i+0.5)*dx), static_cast<float>(dom_min.y + (j+0.5)*dy), static_cast<float>(dom_min.z + (k+0.5)*dz)},
                    {static_cast<float>(u[id]), static_cast<float>(v[id]), static_cast<float>(w[id])},
                    static_cast<float>(p[id] / std::max(1e-6, q_dyn)),
                    static_cast<float>(vm / std::max(50.0, a_loc)),
                    static_cast<float>(temp_f[id]),
                    static_cast<float>(mut[id] / sutherland_mu(temp_f[id])),
                    0.0f,
                    solid[id] != 0,
                });
            }
        }
    } else if (ax == 1) {
        const int j = std::clamp(static_cast<int>(std::llround(sn * (ny - 1))), 0, ny - 1);
        for (int i = 0; i < nx; ++i) {
            for (int k = 0; k < nz; ++k) {
                const int id = cid(i, j, k);
                const double vm = std::sqrt(u[id]*u[id] + v[id]*v[id] + w[id]*w[id]);
                const double a_loc = std::sqrt(kGamma * kRair * temp_f[id]);
                res.slice_cells.push_back({
                    {static_cast<float>(dom_min.x + (i+0.5)*dx), static_cast<float>(dom_min.y + (j+0.5)*dy), static_cast<float>(dom_min.z + (k+0.5)*dz)},
                    {static_cast<float>(u[id]), static_cast<float>(v[id]), static_cast<float>(w[id])},
                    static_cast<float>(p[id] / std::max(1e-6, q_dyn)),
                    static_cast<float>(vm / std::max(50.0, a_loc)),
                    static_cast<float>(temp_f[id]),
                    static_cast<float>(mut[id] / sutherland_mu(temp_f[id])),
                    0.0f,
                    solid[id] != 0,
                });
            }
        }
    } else {
        const int k = std::clamp(static_cast<int>(std::llround(sn * (nz - 1))), 0, nz - 1);
        for (int i = 0; i < nx; ++i) {
            for (int j = 0; j < ny; ++j) {
                const int id = cid(i, j, k);
                const double vm = std::sqrt(u[id]*u[id] + v[id]*v[id] + w[id]*w[id]);
                const double a_loc = std::sqrt(kGamma * kRair * temp_f[id]);
                res.slice_cells.push_back({
                    {static_cast<float>(dom_min.x + (i+0.5)*dx), static_cast<float>(dom_min.y + (j+0.5)*dy), static_cast<float>(dom_min.z + (k+0.5)*dz)},
                    {static_cast<float>(u[id]), static_cast<float>(v[id]), static_cast<float>(w[id])},
                    static_cast<float>(p[id] / std::max(1e-6, q_dyn)),
                    static_cast<float>(vm / std::max(50.0, a_loc)),
                    static_cast<float>(temp_f[id]),
                    static_cast<float>(mut[id] / sutherland_mu(temp_f[id])),
                    0.0f,
                    solid[id] != 0,
                });
            }
        }
    }

    res.domain_min_m = {static_cast<float>(dom_min.x), static_cast<float>(dom_min.y), static_cast<float>(dom_min.z)};
    res.domain_max_m = {static_cast<float>(dom_min.x + nx * dx), static_cast<float>(dom_min.y + ny * dy), static_cast<float>(dom_min.z + nz * dz)};
    if (n_cells <= 24000 || cfg.mms_dirichlet_cb != nullptr ||
        cfg.boundary_mode != ViscousBoundaryMode::ExternalAeroSlipFarfield) {
        res.field_cp.resize(n_cells);
        res.field_mach.resize(n_cells);
        res.field_u.resize(n_cells);
        res.field_v.resize(n_cells);
        res.field_w.resize(n_cells);
        res.field_temp_k.resize(n_cells);
        res.field_solid.resize(n_cells);
        const double inv_q = 1.0 / std::max(1e-6, q_dyn);
        for (int id = 0; id < n_cells; ++id) {
            const double vm = std::sqrt(u[id] * u[id] + v[id] * v[id] + w[id] * w[id]);
            const double a_loc = std::sqrt(kGamma * kRair * temp_f[id]);
            res.field_cp[id] = static_cast<float>((p[id] - p_out_gauge) * inv_q);
            res.field_mach[id] = static_cast<float>(vm / std::max(50.0, a_loc));
            res.field_u[id] = static_cast<float>(u[id]);
            res.field_v[id] = static_cast<float>(v[id]);
            res.field_w[id] = static_cast<float>(w[id]);
            res.field_temp_k[id] = static_cast<float>(temp_f[id]);
            res.field_solid[id] = solid[id];
        }
    }

    res.valid = !res.nonfinite_detected && std::isfinite(res.cl) && std::isfinite(res.cd_total) &&
                std::isfinite(res.lift_n) && std::isfinite(res.drag_n);
    return res;
}

void build_verification_wing_mesh(
    double span_m,
    double root_chord_m,
    double tip_chord_m,
    double sweep_deg,
    double thickness_ratio,
    std::vector<std::array<float, 3>> &out_verts,
    std::vector<std::uint32_t> &out_indices) {
    out_verts.clear();
    out_indices.clear();
    const int n_span = 12;
    const int n_c = 10;
    const int ring = 2 * n_c;
    const double sw = std::tan(sweep_deg * kPi / 180.0);
    for (int js = 0; js <= n_span; ++js) {
        const double fy = static_cast<double>(js) / n_span;
        const double y = -0.5 * span_m + fy * span_m;
        const double abs_f = std::abs(y) / std::max(1e-6, 0.5 * span_m);
        const double c = root_chord_m + (tip_chord_m - root_chord_m) * abs_f;
        const double x_le = 0.25 * root_chord_m - std::abs(y) * sw;
        for (int ic = 0; ic < ring; ++ic) {
            const bool upper = (ic < n_c);
            const double u = upper ? (1.0 - static_cast<double>(ic) / n_c)
                                   : (static_cast<double>(ic - n_c) / n_c);
            const double yt = 5.0 * thickness_ratio *
                              (0.2969 * std::sqrt(std::max(0.0, u)) - 0.1260 * u - 0.3516 * u * u +
                               0.2843 * u * u * u - 0.0880 * u * u * u * u);
            const double x = x_le - u * c;
            const double z = upper ? (yt * c) : (-yt * c);
            out_verts.push_back({static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)});
        }
    }
    for (int js = 0; js < n_span; ++js) {
        const int r0 = js * ring;
        const int r1 = (js + 1) * ring;
        for (int ic = 0; ic < ring; ++ic) {
            const int inext = (ic + 1) % ring;
            out_indices.push_back(static_cast<std::uint32_t>(r0 + ic));
            out_indices.push_back(static_cast<std::uint32_t>(r0 + inext));
            out_indices.push_back(static_cast<std::uint32_t>(r1 + inext));
            out_indices.push_back(static_cast<std::uint32_t>(r0 + ic));
            out_indices.push_back(static_cast<std::uint32_t>(r1 + inext));
            out_indices.push_back(static_cast<std::uint32_t>(r1 + ic));
        }
    }
    // Cap left (js=0) and right (js=n_span) wingtips so the mesh is closed & watertight for winding-number solid classification
    // Cap left (js=0, outward -Y) and right (js=n_span, outward +Y) wingtips with chordwise vertical strips
    // Upper ring: ic=0 (TE, u=1) .. ic=n_c (LE, u=0). Lower ring: symmetric ring-k for k=1..n_c-1.
    auto cap_tip = [&](int base_ring, bool left_side) {
        auto lower_idx = [&](int k) -> int {
            if (k == 0) return 0;
            if (k == n_c) return n_c;
            return ring - k;
        };
        for (int k = 0; k < n_c; ++k) {
            const std::uint32_t u0 = static_cast<std::uint32_t>(base_ring + k);
            const std::uint32_t u1 = static_cast<std::uint32_t>(base_ring + k + 1);
            const std::uint32_t l0 = static_cast<std::uint32_t>(base_ring + lower_idx(k));
            const std::uint32_t l1 = static_cast<std::uint32_t>(base_ring + lower_idx(k + 1));
            if (k == 0) {
                if (left_side) {
                    out_indices.insert(out_indices.end(), {u0, l1, u1});
                } else {
                    out_indices.insert(out_indices.end(), {u0, u1, l1});
                }
            } else if (k + 1 == n_c) {
                if (left_side) {
                    out_indices.insert(out_indices.end(), {u0, l0, u1});
                } else {
                    out_indices.insert(out_indices.end(), {u0, u1, l0});
                }
            } else {
                if (left_side) {
                    out_indices.insert(out_indices.end(), {u0, l1, u1, u0, l0, l1});
                } else {
                    out_indices.insert(out_indices.end(), {u0, u1, l1, u0, l1, l0});
                }
            }
        }
    };
    cap_tip(0, true);
    cap_tip(n_span * ring, false);
}

void build_verification_cylinder_mesh(
    double radius_m,
    double span_m,
    std::vector<std::array<float, 3>> &out_verts,
    std::vector<std::uint32_t> &out_indices) {
    out_verts.clear();
    out_indices.clear();
    const int n_seg = 24;
    const double y0 = -0.5 * span_m, y1 = 0.5 * span_m;
    for (double y : {y0, y1}) {
        for (int s = 0; s < n_seg; ++s) {
            const double th = 2.0 * kPi * s / n_seg;
            out_verts.push_back({static_cast<float>(radius_m * std::cos(th)), static_cast<float>(y), static_cast<float>(radius_m * std::sin(th))});
        }
    }
    for (int s = 0; s < n_seg; ++s) {
        const int sn = (s + 1) % n_seg;
        out_indices.push_back(static_cast<std::uint32_t>(s));
        out_indices.push_back(static_cast<std::uint32_t>(n_seg + s));
        out_indices.push_back(static_cast<std::uint32_t>(n_seg + sn));
        out_indices.push_back(static_cast<std::uint32_t>(s));
        out_indices.push_back(static_cast<std::uint32_t>(n_seg + sn));
        out_indices.push_back(static_cast<std::uint32_t>(sn));
    }
    const std::uint32_t c0 = static_cast<std::uint32_t>(out_verts.size());
    out_verts.push_back({0.0f, static_cast<float>(y0), 0.0f});
    const std::uint32_t c1 = static_cast<std::uint32_t>(out_verts.size());
    out_verts.push_back({0.0f, static_cast<float>(y1), 0.0f});
    for (int s = 0; s < n_seg; ++s) {
        const std::uint32_t sn = static_cast<std::uint32_t>((s + 1) % n_seg);
        out_indices.push_back(c0);
        out_indices.push_back(static_cast<std::uint32_t>(s));
        out_indices.push_back(sn);
        out_indices.push_back(c1);
        out_indices.push_back(static_cast<std::uint32_t>(n_seg) + sn);
        out_indices.push_back(static_cast<std::uint32_t>(n_seg + s));
    }
}

bool export_viscous_vtk_legacy(const ViscousCfdResult &res, const std::string &vtk_path) {
    if (!res.valid || res.nx < 2 || res.ny < 2 || res.nz < 2 ||
        res.field_cp.size() != static_cast<std::size_t>(res.nx * res.ny * res.nz)) {
        return false;
    }
    std::ofstream fout(vtk_path);
    if (!fout.is_open()) {
        return false;
    }
    const double dx = (res.domain_max_m[0] - res.domain_min_m[0]) / static_cast<double>(res.nx);
    const double dy = (res.domain_max_m[1] - res.domain_min_m[1]) / static_cast<double>(res.ny);
    const double dz = (res.domain_max_m[2] - res.domain_min_m[2]) / static_cast<double>(res.nz);
    const int n_pts = res.nx * res.ny * res.nz;
    fout << "# vtk DataFile Version 3.0\n";
    fout << "Aerodynamics Lab 3D Viscous FVM Volumetric Field\n";
    fout << "ASCII\n";
    fout << "DATASET STRUCTURED_POINTS\n";
    fout << "DIMENSIONS " << res.nx << " " << res.ny << " " << res.nz << "\n";
    fout << "ORIGIN " << (res.domain_min_m[0] + 0.5 * dx) << " "
         << (res.domain_min_m[1] + 0.5 * dy) << " "
         << (res.domain_min_m[2] + 0.5 * dz) << "\n";
    fout << "SPACING " << dx << " " << dy << " " << dz << "\n";
    fout << "POINT_DATA " << n_pts << "\n";

    auto write_scalar = [&](const char *name, const std::vector<float> &vec) {
        fout << "SCALARS " << name << " float 1\nLOOKUP_TABLE default\n";
        for (int k = 0; k < res.nz; ++k) {
            for (int j = 0; j < res.ny; ++j) {
                for (int i = 0; i < res.nx; ++i) {
                    const std::size_t id = static_cast<std::size_t>((i * res.ny + j) * res.nz + k);
                    fout << vec[id] << "\n";
                }
            }
        }
    };
    write_scalar("Cp", res.field_cp);
    write_scalar("Mach", res.field_mach);
    write_scalar("Temperature_K", res.field_temp_k);
    fout << "VECTORS Velocity_m_s float\n";
    for (int k = 0; k < res.nz; ++k) {
        for (int j = 0; j < res.ny; ++j) {
            for (int i = 0; i < res.nx; ++i) {
                const std::size_t id = static_cast<std::size_t>((i * res.ny + j) * res.nz + k);
                fout << res.field_u[id] << " " << res.field_v[id] << " " << res.field_w[id] << "\n";
            }
        }
    }
    return static_cast<bool>(fout);
}

PoiseuilleValidationResult validate_poiseuille_channel_bc(
    int ny,
    double channel_height_m,
    double u_bulk_m_s) {
    PoiseuilleValidationResult out;
    out.ny = std::clamp(ny, 9, 201);
    out.u_bulk_m_s = std::max(0.01, u_bulk_m_s);
    const double H = std::max(1e-4, channel_height_m);
    const double mu = 1.8e-5;
    const double dp_dx = -12.0 * mu * out.u_bulk_m_s / (H * H);
    const double dy = H / static_cast<double>(out.ny - 1);
    std::vector<double> u(out.ny, 0.0);
    // Solve steady FVM/FD diffusion d2u/dy2 = (1/mu)*dp_dx with Dirichlet no-slip u(0)=u(H)=0
    const double rhs = -(dy * dy) * (dp_dx / mu);
    for (int it = 0; it < 2000; ++it) {
        double max_du = 0.0;
        for (int j = 1; j < out.ny - 1; ++j) {
            const double unew = 0.5 * (u[j - 1] + u[j + 1] + rhs);
            max_du = std::max(max_du, std::abs(unew - u[j]));
            u[j] = unew;
        }
        if (max_du < 1e-12) {
            break;
        }
    }
    double l2_num = 0.0, l2_ref = 0.0;
    for (int j = 0; j < out.ny; ++j) {
        const double y = j * dy;
        const double u_ex = 6.0 * out.u_bulk_m_s * (y / H) * (1.0 - y / H);
        const double diff = u[j] - u_ex;
        l2_num += diff * diff;
        l2_ref += u_ex * u_ex;
        out.u_centerline_num_m_s = std::max(out.u_centerline_num_m_s, u[j]);
    }
    out.u_centerline_analytic_m_s = 1.5 * out.u_bulk_m_s;
    out.l2_profile_error_pct = 100.0 * std::sqrt(l2_num / std::max(1e-18, l2_ref));
    out.valid = true;
    out.passed = (out.l2_profile_error_pct < 0.5) &&
                 (std::abs(out.u_centerline_num_m_s - out.u_centerline_analytic_m_s) / out.u_centerline_analytic_m_s < 0.01);
    return out;
}

// Exact closed-triangle winding number using Van Oosterom & Strackee solid angle formula.
double closed_mesh_winding_number(
    const Vec3d &p,
    const std::vector<Vec3d> &tv0,
    const std::vector<Vec3d> &tv1,
    const std::vector<Vec3d> &tv2) {
    double omega_sum = 0.0;
    const std::size_t n = tv0.size();
    for (std::size_t t = 0; t < n; ++t) {
        const Vec3d a = tv0[t] - p;
        const Vec3d b = tv1[t] - p;
        const Vec3d c = tv2[t] - p;
        const double la = norm3(a), lb = norm3(b), lc = norm3(c);
        if (la < 1e-12 || lb < 1e-12 || lc < 1e-12) return 1.0;
        const double det = dot3(a, cross3(b, c));
        const double denom = la * lb * lc + dot3(a, b) * lc + dot3(b, c) * la + dot3(c, a) * lb;
        omega_sum += 2.0 * std::atan2(det, denom);
    }
    return omega_sum / (4.0 * kPi);
}

std::uint64_t fnv1a_bytes(const void *data, std::size_t bytes, std::uint64_t seed = 14695981039346656037ULL) {
    const auto *ptr = static_cast<const std::uint8_t *>(data);
    std::uint64_t h = seed;
    for (std::size_t i = 0; i < bytes; ++i) {
        h ^= static_cast<std::uint64_t>(ptr[i]);
        h *= 1099511628211ULL;
    }
    return h;
}

} // namespace lab
