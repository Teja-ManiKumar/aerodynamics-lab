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

} // namespace

ViscousCfdResult solve_viscous_3d_cfd(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const ViscousCfdConfig &cfg) {
    ViscousCfdResult res;
    if (verts.empty() || indices.size() < 6) {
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

    const int nx = static_cast<int>(count_clamp(static_cast<double>(cfg.nx), static_cast<double>(std::clamp(cfg.nx, 16, 192))));
    const int ny = static_cast<int>(count_clamp(static_cast<double>(cfg.ny), static_cast<double>(std::clamp(cfg.ny, 12, 128))));
    const int nz = static_cast<int>(count_clamp(static_cast<double>(cfg.nz), static_cast<double>(std::clamp(cfg.nz, 12, 128))));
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
    for (const auto &v : verts) {
        bmin.x = std::min(bmin.x, static_cast<double>(v[0]));
        bmin.y = std::min(bmin.y, static_cast<double>(v[1]));
        bmin.z = std::min(bmin.z, static_cast<double>(v[2]));
        bmax.x = std::max(bmax.x, static_cast<double>(v[0]));
        bmax.y = std::max(bmax.y, static_cast<double>(v[1]));
        bmax.z = std::max(bmax.z, static_cast<double>(v[2]));
    }
    const double lx_b = std::max(0.08, bmax.x - bmin.x);
    const double ly_b = std::max(0.08, bmax.y - bmin.y);
    const double lz_b = std::max(0.06, bmax.z - bmin.z);

    const Vec3d dom_min{bmin.x - 1.6 * lx_b, bmin.y - 0.55 * ly_b, bmin.z - 0.65 * std::max(lz_b, 0.35 * lx_b)};
    const Vec3d dom_max{bmax.x + 0.9 * lx_b, bmax.y + 0.55 * ly_b, bmax.z + 0.65 * std::max(lz_b, 0.35 * lx_b)};
    const double dx = (dom_max.x - dom_min.x) / static_cast<double>(nx);
    const double dy = (dom_max.y - dom_min.y) / static_cast<double>(ny);
    const double dz = (dom_max.z - dom_min.z) / static_cast<double>(nz);
    const double h_min = std::min({dx, dy, dz});
    const double cell_vol = dx * dy * dz;
    const double delta_les = std::cbrt(cell_vol);

    // 2. Immersed-boundary triangle shell marking + interior parity flood-fill
    std::vector<uint8_t> solid(n_cells, 0);
    std::vector<Vec3d> wall_normal(n_cells, Vec3d{0.0, 0.0, 1.0});
    const double shell_r = 0.56 * std::sqrt(dx * dx + dy * dy + dz * dz) * 0.577;
    const double shell_r2 = shell_r * shell_r;

    const std::size_t n_tris = indices.size() / 3;
    std::vector<Vec3d> tri_ctrs(n_tris);
    std::vector<Vec3d> tri_nrms(n_tris);
    for (std::size_t t = 0; t < n_tris; ++t) {
        const std::uint32_t i0 = indices[3 * t];
        const std::uint32_t i1 = indices[3 * t + 1];
        const std::uint32_t i2 = indices[3 * t + 2];
        if (i0 >= verts.size() || i1 >= verts.size() || i2 >= verts.size()) continue;
        const Vec3d a{verts[i0][0], verts[i0][1], verts[i0][2]};
        const Vec3d b{verts[i1][0], verts[i1][1], verts[i1][2]};
        const Vec3d c{verts[i2][0], verts[i2][1], verts[i2][2]};
        tri_ctrs[t] = (1.0 / 3.0) * (a + b + c);
        const Vec3d cr = cross3(b - a, c - a);
        const double nl = norm3(cr);
        tri_nrms[t] = (nl > 1e-12) ? ((1.0 / nl) * cr) : Vec3d{0.0, 0.0, 1.0};

        const int ix0 = std::clamp(static_cast<int>(std::floor((std::min({a.x, b.x, c.x}) - shell_r - dom_min.x) / dx)), 0, nx - 1);
        const int ix1 = std::clamp(static_cast<int>(std::floor((std::max({a.x, b.x, c.x}) + shell_r - dom_min.x) / dx)), 0, nx - 1);
        const int iy0 = std::clamp(static_cast<int>(std::floor((std::min({a.y, b.y, c.y}) - shell_r - dom_min.y) / dy)), 0, ny - 1);
        const int iy1 = std::clamp(static_cast<int>(std::floor((std::max({a.y, b.y, c.y}) + shell_r - dom_min.y) / dy)), 0, ny - 1);
        const int iz0 = std::clamp(static_cast<int>(std::floor((std::min({a.z, b.z, c.z}) - shell_r - dom_min.z) / dz)), 0, nz - 1);
        const int iz1 = std::clamp(static_cast<int>(std::floor((std::max({a.z, b.z, c.z}) + shell_r - dom_min.z) / dz)), 0, nz - 1);

        Vec3d cl;
        for (int i = ix0; i <= ix1; ++i) {
            const double px = dom_min.x + (i + 0.5) * dx;
            for (int j = iy0; j <= iy1; ++j) {
                const double py = dom_min.y + (j + 0.5) * dy;
                for (int k = iz0; k <= iz1; ++k) {
                    const double pz = dom_min.z + (k + 0.5) * dz;
                    if (point_tri_dist2({px, py, pz}, a, b, c, cl) <= shell_r2) {
                        const int id = cid(i, j, k);
                        solid[id] = 1;
                        wall_normal[id] = tri_nrms[t];
                    }
                }
            }
        }
    }

    // Exterior BFS flood fill from domain corners to seal closed interiors as solid
    std::vector<uint8_t> exterior(n_cells, 0);
    {
        std::queue<int> q;
        for (int i = 0; i < nx; ++i) {
            for (int j = 0; j < ny; ++j) {
                for (int k : {0, nz - 1}) {
                    const int id = cid(i, j, k);
                    if (!solid[id] && !exterior[id]) { exterior[id] = 1; q.push(id); }
                }
            }
        }
        while (!q.empty()) {
            const int cur = q.front();
            q.pop();
            const int i = cur / (ny * nz);
            const int rem = cur % (ny * nz);
            const int j = rem / nz;
            const int k = rem % nz;
            const int dirs[6][3] = {{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
            for (const auto &d : dirs) {
                const int ni = i + d[0], nj = j + d[1], nk = k + d[2];
                if (ni >= 0 && ni < nx && nj >= 0 && nj < ny && nk >= 0 && nk < nz) {
                    const int nid = cid(ni, nj, nk);
                    if (!solid[nid] && !exterior[nid]) {
                        exterior[nid] = 1;
                        q.push(nid);
                    }
                }
            }
        }
    }
    int solid_cnt = 0;
    for (int id = 0; id < n_cells; ++id) {
        if (!exterior[id]) solid[id] = 1;
        if (solid[id]) ++solid_cnt;
    }
    res.solid_cells = solid_cnt;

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
    const double mu0 = sutherland_mu(t_inf);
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
    const double p_out_gauge = std::clamp(cfg.outlet_gauge_pressure_pa, -2.5 * q_dyn, 2.5 * q_dyn);
    std::vector<double> p(n_cells, p_out_gauge), pp(n_cells, 0.0), div_u(n_cells, 0.0);
    std::vector<double> rho_f(n_cells, rho0), temp_f(n_cells, t_inf);
    std::vector<double> k_t(n_cells, k_inf), om_t(n_cells, omega_inf), mut(n_cells, mut_inf);
    std::vector<double> fx_disk(n_cells, 0.0), fy_disk(n_cells, 0.0), fz_disk(n_cells, 0.0);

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

    if (!cfg.load_checkpoint_path.empty()) {
        std::ifstream fin(cfg.load_checkpoint_path, std::ios::binary);
        if (fin.is_open()) {
            char magic[8]{};
            int cnx = 0, cny = 0, cnz = 0;
            fin.read(magic, 8);
            fin.read(reinterpret_cast<char *>(&cnx), sizeof(int));
            fin.read(reinterpret_cast<char *>(&cny), sizeof(int));
            fin.read(reinterpret_cast<char *>(&cnz), sizeof(int));
            if (fin && std::strncmp(magic, "AEROCFD1", 8) == 0 && cnx == nx && cny == ny && cnz == nz) {
                auto read_vec = [&](std::vector<double> &dst) {
                    fin.read(reinterpret_cast<char *>(dst.data()), static_cast<std::streamsize>(dst.size() * sizeof(double)));
                };
                read_vec(u);
                read_vec(v);
                read_vec(w);
                read_vec(p);
                read_vec(rho_f);
                read_vec(temp_f);
                read_vec(k_t);
                read_vec(om_t);
                read_vec(mut);
                if (fin) res.checkpoint_loaded = true;
            }
        }
    }

#ifdef _OPENMP
    res.omp_threads_used = omp_get_max_threads();
#endif

    // 4. Multi-step 3D SIMPLE / PISO Pressure-Velocity + Turbulence + CHT Iteration
    const int n_steps = (cfg.closure == ViscousClosureMode::DDES_SST || cfg.closure == ViscousClosureMode::LES_Smagorinsky)
                            ? std::max(2, cfg.transient_steps)
                            : 1;
    const int iters_per_step = std::max(8, cfg.max_outer_iters / n_steps);
    const double dt_pseudo = (n_steps > 1) ? std::max(1e-4, cfg.dt_s) : (0.55 * delta_les / V_inf);
    const double urf_u = 0.65;
    const double urf_p = 0.35;
    const double inv_dx = 1.0 / dx, inv_dy = 1.0 / dy, inv_dz = 1.0 / dz;
    const double ap_inv = dt_pseudo / rho0;

    std::vector<double> u_star(n_cells), v_star(n_cells), w_star(n_cells);
    double last_cont_res = 1.0, last_mom_res = 1.0;
    int total_iters = 0;
    std::vector<double> transient_cl_hist;

    for (int step = 0; step < n_steps; ++step) {
        for (int it = 0; it < iters_per_step; ++it) {
            ++total_iters;
            double mom_l2 = 0.0;
            int fluid_cnt = 0;

            // (a) Momentum Predictor (conservative wall zero-flux velocity & Neumann wall pressure)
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
                        const double mu_eff = sutherland_mu(temp_f[id]) + mut[id];
                        const double nu_eff = mu_eff / rho_f[id];
                        const double uc = u[id], vc = v[id], wc = w[id];

                        auto adv = [&](const std::vector<double> &f) -> double {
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

                        const double pip = solid[ip] ? p[id] : p[ip], pim = solid[im] ? p[id] : p[im];
                        const double pjp = solid[jp] ? p[id] : p[jp], pjm = solid[jm] ? p[id] : p[jm];
                        const double pkp = solid[kp] ? p[id] : p[kp], pkm = solid[km] ? p[id] : p[km];
                        const double dpdx = (pip - pim) * (0.5 * inv_dx);
                        const double dpdy = (pjp - pjm) * (0.5 * inv_dy);
                        const double dpdz = (pkp - pkm) * (0.5 * inv_dz);

                        const double du = dt_pseudo * (-adv(u) - dpdx / rho_f[id] + nu_eff * lap(u) + fx_disk[id] / rho_f[id]);
                        const double dv = dt_pseudo * (-adv(v) - dpdy / rho_f[id] + nu_eff * lap(v) + fy_disk[id] / rho_f[id]);
                        const double dw = dt_pseudo * (-adv(w) - dpdz / rho_f[id] + nu_eff * lap(w) + fz_disk[id] / rho_f[id]);

                        const double raw_ustar = u[id] + urf_u * du;
                        const double raw_vstar = v[id] + urf_u * dv;
                        const double raw_wstar = w[id] + urf_u * dw;
                        u_star[id] = count_clamp(raw_ustar, std::clamp(raw_ustar, -3.5 * V_inf, 3.5 * V_inf));
                        v_star[id] = count_clamp(raw_vstar, std::clamp(raw_vstar, -3.5 * V_inf, 3.5 * V_inf));
                        w_star[id] = count_clamp(raw_wstar, std::clamp(raw_wstar, -3.5 * V_inf, 3.5 * V_inf));
                        mom_l2 += du * du + dv * dv + dw * dw;
                    }
                }
            }

            // Boundary conditions for u_star (Dirichlet inlet/farfield, zero-grad wake outlet at i=0)
            for (int j = 0; j < ny; ++j) {
                for (int k = 0; k < nz; ++k) {
                    u_star[cid(nx - 1, j, k)] = u_inf; v_star[cid(nx - 1, j, k)] = v_inf; w_star[cid(nx - 1, j, k)] = w_inf;
                    u_star[cid(0, j, k)] = u_star[cid(1, j, k)];
                    v_star[cid(0, j, k)] = v_star[cid(1, j, k)];
                    w_star[cid(0, j, k)] = w_star[cid(1, j, k)];
                }
            }
            for (int i = 0; i < nx; ++i) {
                for (int k = 0; k < nz; ++k) {
                    for (int jb : {0, ny - 1}) {
                        u_star[cid(i, jb, k)] = u_inf; v_star[cid(i, jb, k)] = v_inf; w_star[cid(i, jb, k)] = w_inf;
                    }
                }
                for (int j = 0; j < ny; ++j) {
                    for (int kb : {0, nz - 1}) {
                        u_star[cid(i, j, kb)] = u_inf; v_star[cid(i, j, kb)] = v_inf; w_star[cid(i, j, kb)] = w_inf;
                    }
                }
            }

            // (b) Conservative Face-Flux Divergence & Wall-Neumann 3D Poisson Pressure Correction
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
                        const double u_fp = solid[ip] ? 0.0 : 0.5 * (u_star[id] + u_star[ip]);
                        const double u_fm = solid[im] ? 0.0 : 0.5 * (u_star[id] + u_star[im]);
                        const double v_fp = solid[jp] ? 0.0 : 0.5 * (v_star[id] + v_star[jp]);
                        const double v_fm = solid[jm] ? 0.0 : 0.5 * (v_star[id] + v_star[jm]);
                        const double w_fp = solid[kp] ? 0.0 : 0.5 * (w_star[id] + w_star[kp]);
                        const double w_fm = solid[km] ? 0.0 : 0.5 * (w_star[id] + w_star[km]);
                        div_u[id] = (u_fp - u_fm) * inv_dx + (v_fp - v_fm) * inv_dy + (w_fp - w_fm) * inv_dz;
                        div_l2 += div_u[id] * div_u[id];
                    }
                }
            }

            const double sor_w = 1.45;
            for (int gs = 0; gs < 28; ++gs) {
                for (int color = 0; color < 2; ++color) {
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
                    for (int i = 1; i < nx - 1; ++i) {
                        for (int j = 1; j < ny - 1; ++j) {
                            for (int k = 1; k < nz - 1; ++k) {
                                if (((i + j + k) & 1) != color) continue;
                                const int id = cid(i, j, k);
                                if (solid[id]) continue;
                                const int ip = cid(i + 1, j, k), im = cid(i - 1, j, k);
                                const int jp = cid(i, j + 1, k), jm = cid(i, j - 1, k);
                                const int kp = cid(i, j, k + 1), km = cid(i, j, k - 1);
                                const double cxp = solid[ip] ? 0.0 : ax2, cxm = solid[im] ? 0.0 : ax2;
                                const double cyp = solid[jp] ? 0.0 : ay2, cym = solid[jm] ? 0.0 : ay2;
                                const double czp = solid[kp] ? 0.0 : az2, czm = solid[km] ? 0.0 : az2;
                                const double diag = (cxp + cxm + cyp + cym + czp + czm) * ap_inv;
                                if (diag <= 1e-18) continue;
                                const double rhs = ap_inv * (cxp * pp[ip] + cxm * pp[im] +
                                                             cyp * pp[jp] + cym * pp[jm] +
                                                             czp * pp[kp] + czm * pp[km]) - div_u[id];
                                const double pp_new = std::clamp(rhs / diag, -8.0 * q_dyn, 8.0 * q_dyn);
                                pp[id] = (1.0 - sor_w) * pp[id] + sor_w * pp_new;
                            }
                        }
                    }
                }
            }

            // (c) Velocity & Pressure Correction (Neumann wall dp'/dn = 0)
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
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
                        u[id] = u_star[id] - ap_inv * dppx;
                        v[id] = v_star[id] - ap_inv * dppy;
                        w[id] = w_star[id] - ap_inv * dppz;
                        p[id] = std::clamp(p[id] + urf_p * pp[id], -3.5 * q_dyn, 3.5 * q_dyn);
                        if (mach_inf > 0.25) {
                            const double p_abs = std::max(1e3, 101325.0 * (rho0 / 1.225) + p[id]);
                            rho_f[id] = std::clamp(p_abs / (kRair * temp_f[id]), 0.1 * rho0, 3.0 * rho0);
                        }
                    }
                }
            }
            // Global FVM outlet continuity correction (prevents exit mass drift on truncated domains)
            double m_in_tot = 0.0, m_out_tot = 0.0;
            for (int j = 0; j < ny; ++j) {
                for (int k = 0; k < nz; ++k) {
                    const double area = dy * dz;
                    m_in_tot += rho_f[cid(nx - 1, j, k)] * (-u[cid(nx - 1, j, k)]) * area;
                    m_out_tot += rho_f[cid(1, j, k)] * (-u[cid(1, j, k)]) * area;
                }
            }
            const double raw_m_scale = (std::abs(m_out_tot) > 1e-9) ? (m_in_tot / m_out_tot) : 1.0;
            const double m_scale = count_clamp(raw_m_scale, std::clamp(raw_m_scale, 0.85, 1.15));
            if (std::abs(m_scale - 1.0) > 1e-6) {
                res.outlet_flux_correction_applied = true;
            }
            for (int j = 0; j < ny; ++j) {
                for (int k = 0; k < nz; ++k) {
                    const int out0 = cid(0, j, k), out1 = cid(1, j, k);
                    rho_f[out0] = rho_f[out1];
                    temp_f[out0] = temp_f[out1];
                    u[out0] = u[out1] * m_scale;
                    v[out0] = v[out1];
                    w[out0] = w[out1];
                    p[out0] = p_out_gauge;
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

                            const double lap_k = (k_t[ip] - 2*kc + k_t[im]) * ax2 + (k_t[jp] - 2*kc + k_t[jm]) * ay2 + (k_t[kp] - 2*kc + k_t[km]) * az2;
                            const double dk = (dt_pseudo / rho_f[id]) * (pk - rho_f[id] * eps_eff + (mu_mol + sigma_k * mut[id]) * lap_k);
                            k_t[id] = std::clamp(kc + 0.5 * dk, 1e-8, 0.45 * V_inf * V_inf);

                            const double pw = gamma_sst * (rho_f[id] / std::max(1e-8, mut[id] + mu_mol)) * pk;
                            const double lap_w = (om_t[ip] - 2*oc + om_t[im]) * ax2 + (om_t[jp] - 2*oc + om_t[jm]) * ay2 + (om_t[kp] - 2*oc + om_t[km]) * az2;
                            const double dw_src = (dt_pseudo / rho_f[id]) * (pw - beta * rho_f[id] * oc * oc + (mu_mol + sigma_w * mut[id]) * lap_w);
                            om_t[id] = std::clamp(oc + 0.5 * dw_src, 0.1, 1e6);

                            mut[id] = std::clamp(rho_f[id] * 0.31 * k_t[id] / std::max(0.31 * om_t[id], s_mag * f2),
                                                 0.0, 250.0 * mu_mol);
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
                            temp_f[id] = std::clamp(temp_f[id] + 0.45 * dtemp, 150.0, 2400.0);
                        }
                    }
                }
            }

            const double denom_f = std::max(1, fluid_cnt);
            last_cont_res = std::sqrt(div_l2 / denom_f) * (l_ref / V_inf);
            last_mom_res = std::sqrt(mom_l2 / denom_f) / V_inf;
            if (!std::isfinite(last_cont_res) || !std::isfinite(last_mom_res)) {
                res.nonfinite_detected = true;
                res.termination_reason = "NONFINITE_ABORT";
                res.converged = false;
                res.valid = false;
                return res;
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
    res.momentum_residual = last_mom_res;
    res.converged = !res.nonfinite_detected && std::isfinite(last_cont_res) && std::isfinite(last_mom_res) &&
                    (last_cont_res < 0.08 && last_mom_res < 0.08);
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
                const double mu_w = sutherland_mu(temp_f[id]);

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

    // Wind axes resolution (+u_inf is freestream direction; Lift normal in X-Z plane)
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
    const double mom_ref = std::max(1e-6, m_in_abs * V_inf);
    // CV momentum theorem: outflux - influx + net_pressure_on_CV = Force_body_on_fluid = -(fx_p + fx_v)
    res.momentum_imbalance_pct = 100.0 * std::abs(mom_x_net + (fx_p + fx_v)) / mom_ref;
    res.energy_imbalance_pct = 100.0 * std::abs(e_flux_net) / std::max(1e-6, e_in_abs);
    res.conservation_ok = (res.mass_imbalance_pct < 5.0) && (res.momentum_imbalance_pct < 25.0) && (res.energy_imbalance_pct < 5.0);

    if (!cfg.save_checkpoint_path.empty()) {
        std::ofstream fout(cfg.save_checkpoint_path, std::ios::binary);
        if (fout.is_open()) {
            const char magic[8] = {'A', 'E', 'R', 'O', 'C', 'F', 'D', '1'};
            fout.write(magic, 8);
            fout.write(reinterpret_cast<const char *>(&nx), sizeof(int));
            fout.write(reinterpret_cast<const char *>(&ny), sizeof(int));
            fout.write(reinterpret_cast<const char *>(&nz), sizeof(int));
            auto write_vec = [&](const std::vector<double> &src) {
                fout.write(reinterpret_cast<const char *>(src.data()), static_cast<std::streamsize>(src.size() * sizeof(double)));
            };
            write_vec(u);
            write_vec(v);
            write_vec(w);
            write_vec(p);
            write_vec(rho_f);
            write_vec(temp_f);
            write_vec(k_t);
            write_vec(om_t);
            write_vec(mut);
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
    if (n_cells <= 24000) {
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
            out_indices.push_back(static_cast<std::uint32_t>(r1 + ic));
            out_indices.push_back(static_cast<std::uint32_t>(r1 + inext));
            out_indices.push_back(static_cast<std::uint32_t>(r0 + ic));
            out_indices.push_back(static_cast<std::uint32_t>(r1 + inext));
            out_indices.push_back(static_cast<std::uint32_t>(r0 + inext));
        }
    }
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

} // namespace lab
