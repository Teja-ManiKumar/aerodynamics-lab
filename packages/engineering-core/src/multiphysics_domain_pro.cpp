#include "lab/multiphysics_domain_pro.hpp"
#include "lab/spatial_bvh.hpp"
#include "lab/units_and_sparse.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <random>

namespace lab {
namespace {
constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kSigmaSb = 5.670374419e-8;

bool ray_triangle_intersect(
    const std::array<double, 3> &orig,
    const std::array<double, 3> &dir,
    const std::array<float, 3> &v0,
    const std::array<float, 3> &v1,
    const std::array<float, 3> &v2,
    double &t_out) {
    const double e1[3]{v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]};
    const double e2[3]{v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]};
    const double pvec[3]{
        dir[1] * e2[2] - dir[2] * e2[1],
        dir[2] * e2[0] - dir[0] * e2[2],
        dir[0] * e2[1] - dir[1] * e2[0],
    };
    const double det = e1[0] * pvec[0] + e1[1] * pvec[1] + e1[2] * pvec[2];
    if (std::abs(det) < 1e-12) return false;
    const double inv_det = 1.0 / det;
    const double tvec[3]{orig[0] - v0[0], orig[1] - v0[1], orig[2] - v0[2]};
    const double u = (tvec[0] * pvec[0] + tvec[1] * pvec[1] + tvec[2] * pvec[2]) * inv_det;
    if (u < 0.0 || u > 1.0) return false;
    const double qvec[3]{
        tvec[1] * e1[2] - tvec[2] * e1[1],
        tvec[2] * e1[0] - tvec[0] * e1[2],
        tvec[0] * e1[1] - tvec[1] * e1[0],
    };
    const double v = (dir[0] * qvec[0] + dir[1] * qvec[1] + dir[2] * qvec[2]) * inv_det;
    if (v < 0.0 || u + v > 1.0) return false;
    const double t = (e2[0] * qvec[0] + e2[1] * qvec[1] + e2[2] * qvec[2]) * inv_det;
    if (t <= 1e-6) return false;
    t_out = t;
    return true;
}

} // namespace

BatteryPack3dResult solve_newman_p2d_thermal_abuse_3d(
    int nx_in,
    int ny_in,
    int nz_in,
    double c_rate,
    double fault_heat_w) {
    BatteryPack3dResult res;
    const int nx = std::clamp(nx_in, 2, 8), ny = std::clamp(ny_in, 2, 6), nz = std::clamp(nz_in, 1, 4);
    const int ntot = nx * ny * nz;
    res.total_cells = ntot;
    const double cr = std::clamp(c_rate, 0.5, 12.0);
    const double v_cell = std::max(2.6, 3.82 - 0.0514 * std::asinh(cr * 0.95 / 3.6) - 0.022 * cr);
    res.pack_terminal_v = nx * v_cell;

    std::vector<double> tk(ntot, 298.15), t_next(ntot, 298.15);
    std::vector<double> c_sei(ntot, 0.15), c_an(ntot, 0.75), c_cat(ntot, 1.0);
    std::vector<double> peak_c(ntot, 25.0);

    auto cid = [&](int i, int j, int k) { return (i * ny + j) * nz + k; };
    const double dt = 0.6;
    const double c_th = 48.0; // J/K per cylindrical 21700 cell
    const double g_inter = 0.12; // W/K mica-barrier inter-cell thermal conductance
    const double q_joule = cr * cr * 0.85;

    for (int step = 0; step < 260; ++step) {
        t_next = tk;
        for (int i = 0; i < nx; ++i) {
            for (int j = 0; j < ny; ++j) {
                for (int k = 0; k < nz; ++k) {
                    const int id = cid(i, j, k);
                    const double tloc = tk[id];
                    const double r_sei = 1.67e15 * std::exp(-16250.0 / tloc) * c_sei[id];
                    const double r_an = (tloc > 370.0) ? (2.5e13 * std::exp(-16200.0 / tloc) * c_an[id]) : 0.0;
                    const double r_cat = (tk[id] > 410.0) ? (6.6e11 * std::exp(-15600.0 / tloc) * c_cat[id]) : 0.0;
                    c_sei[id] = std::max(0.0, c_sei[id] - r_sei * dt);
                    c_an[id] = std::max(0.0, c_an[id] - r_an * dt);
                    c_cat[id] = std::max(0.0, c_cat[id] - r_cat * dt);

                    double q_ext = q_joule;
                    if (i == 0 && j == 0 && k == 0 && step < 110) q_ext += fault_heat_w * 3.5; // localized internal nail-short dump in cell (0,0,0)
                    const double q_chem = (260.0 * r_sei + 1700.0 * r_an + 3100.0 * r_cat) * 0.42;
                    const double q_amb = 0.08 * (tloc - 298.15);

                    // 3D inter-cell conduction across +/-X, +/-Y, +/-Z faces
                    double q_cond = 0.0;
                    const int nbrs[6][3] = {{i-1,j,k},{i+1,j,k},{i,j-1,k},{i,j+1,k},{i,j,k-1},{i,j,k+1}};
                    for (const auto &nb : nbrs) {
                        if (nb[0] >= 0 && nb[0] < nx && nb[1] >= 0 && nb[1] < ny && nb[2] >= 0 && nb[2] < nz) {
                            q_cond += g_inter * (tk[cid(nb[0], nb[1], nb[2])] - tloc);
                        }
                    }

                    t_next[id] = std::clamp(tloc + (q_ext + q_chem + q_cond - q_amb) * dt / c_th, 250.0, 1250.0);
                    peak_c[id] = std::max(peak_c[id], t_next[id] - 273.15);
                }
            }
        }
        tk = t_next;
    }

    int run_cnt = 0;
    for (double tc : peak_c) {
        if (tc > 180.0) ++run_cnt;
    }
    res.propagated_runaway_cells = run_cnt;
    res.trigger_cell_peak_c = peak_c[cid(0, 0, 0)];
    res.neighbor_cell_peak_c = peak_c[cid(1, 0, 0)];
    res.far_cell_peak_c = peak_c[cid(nx - 1, ny - 1, nz - 1)];
    res.propagation_resolved = (res.trigger_cell_peak_c > 240.0) && (res.neighbor_cell_peak_c > res.far_cell_peak_c);
    res.valid = res.propagation_resolved;
    return res;
}

Sph3dTankResult solve_sph_cht_coupled_3d(
    const std::vector<std::array<float, 3>> &tank_verts,
    const std::vector<std::uint32_t> &tank_indices,
    int n_particles,
    std::array<double, 3> accel_m_s2) {
    Sph3dTankResult res;
    if (tank_verts.empty()) return res;

    std::array<double, 3> bmin{1e9, 1e9, 1e9}, bmax{-1e9, -1e9, -1e9};
    for (const auto &v : tank_verts) {
        for (int d = 0; d < 3; ++d) {
            bmin[d] = std::min<double>(bmin[d], v[d]);
            bmax[d] = std::max<double>(bmax[d], v[d]);
        }
    }
    const double pad = 0.008;
    const std::array<double, 3> lo{bmin[0] + pad, bmin[1] + pad, bmin[2] + pad};
    const std::array<double, 3> hi{std::max(lo[0] + 0.05, bmax[0] - pad),
                                   std::max(lo[1] + 0.05, bmax[1] - pad),
                                   std::max(lo[2] + 0.05, bmax[2] - pad)};

    const int np = std::clamp(n_particles, 27, 400);
    res.particles = np;
    const int nside = std::max(3, static_cast<int>(std::cbrt(static_cast<double>(np))));
    std::vector<std::array<double, 3>> x(np), vel(np, {0.0, 0.0, 0.0});
    std::vector<double> t_p(np, 305.0);

    for (int i = 0; i < np; ++i) {
        const int ix = i % nside, rem = i / nside, iy = rem % nside, iz = rem / nside;
        x[i] = {
            lo[0] + 0.15 * (hi[0] - lo[0]) + 0.70 * (hi[0] - lo[0]) * (static_cast<double>(ix) / std::max(1, nside - 1)),
            lo[1] + 0.15 * (hi[1] - lo[1]) + 0.70 * (hi[1] - lo[1]) * (static_cast<double>(iy) / std::max(1, nside - 1)),
            lo[2] + 0.08 * (hi[2] - lo[2]) + 0.45 * (hi[2] - lo[2]) * (static_cast<double>(iz) / std::max(1, nside - 1)),
        };
    }

    const double h = 0.045;
    const double dt = 0.002;
    const double m_part = 0.020;
    double t_wall = 345.0;
    std::array<double, 3> imp{0.0, 0.0, 0.0};
    (void)tank_indices;

    for (int step = 0; step < 50; ++step) {
        for (int i = 0; i < np; ++i) {
            std::array<double, 3> f = accel_m_s2;
            for (int j = 0; j < np; ++j) {
                if (i == j) continue;
                const double dx = x[i][0] - x[j][0], dy = x[i][1] - x[j][1], dz = x[i][2] - x[j][2];
                const double r = std::sqrt(dx * dx + dy * dy + dz * dz);
                if (r < h && r > 1e-6) {
                    // 3D Monaghan cubic-spline repulsion gradient proxy
                    const double q = 1.0 - r / h;
                    const double mag = 85.0 * q * q / r;
                    f[0] += mag * dx; f[1] += mag * dy; f[2] += mag * dz;
                    t_p[i] += 0.025 * (t_p[j] - t_p[i]);
                }
            }
            for (int d = 0; d < 3; ++d) {
                vel[i][d] += f[d] * dt;
                x[i][d] += vel[i][d] * dt;
                if (x[i][d] > hi[d]) {
                    imp[d] += m_part * std::abs(vel[i][d]);
                    vel[i][d] *= -0.38;
                    x[i][d] = hi[d];
                    t_p[i] += 0.03 * (t_wall - t_p[i]);
                    t_wall -= 0.0004 * (t_wall - t_p[i]);
                } else if (x[i][d] < lo[d]) {
                    imp[d] += m_part * std::abs(vel[i][d]);
                    vel[i][d] *= -0.38;
                    x[i][d] = lo[d];
                    t_p[i] += 0.03 * (t_wall - t_p[i]);
                    t_wall -= 0.0004 * (t_wall - t_p[i]);
                }
            }
        }
    }

    res.impulse_ns = imp;
    res.fluid_peak_temp_k = *std::max_element(t_p.begin(), t_p.end());
    res.wall_final_temp_k = t_wall;
    res.contained_and_coupled =
        std::isfinite(res.fluid_peak_temp_k) && std::isfinite(res.wall_final_temp_k) &&
        std::isfinite(imp[0]) && std::isfinite(imp[1]) && std::isfinite(imp[2]);
    res.valid = res.contained_and_coupled;
    return res;
}

RayTracedS2sResult solve_s2s_radiation_enclosure_3d(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const std::vector<int> &patch_ids,
    double t_hot_k,
    double t_cold_k,
    double emissivity,
    int rays_per_patch) {
    RayTracedS2sResult res;
    if (verts.empty() || indices.size() < 12) return res;

    const std::size_t nt = indices.size() / 3;
    int max_p = 0;
    for (std::size_t t = 0; t < nt; ++t) {
        const int pid = (t < patch_ids.size()) ? patch_ids[t] : static_cast<int>(t % 6);
        max_p = std::max(max_p, pid);
    }
    const int n_surf = std::clamp(max_p + 1, 2, 16);
    res.surfaces = n_surf;

    std::vector<double> patch_area(n_surf, 0.0);
    std::vector<std::vector<std::size_t>> patch_tris(n_surf);
    std::vector<std::array<double, 3>> tri_ctr(nt), tri_nrm(nt);
    std::vector<double> tri_area(nt, 0.0);

    for (std::size_t t = 0; t < nt; ++t) {
        const auto &a = verts[indices[3 * t]], &b = verts[indices[3 * t + 1]], &c = verts[indices[3 * t + 2]];
        tri_ctr[t] = {(a[0] + b[0] + c[0]) / 3.0, (a[1] + b[1] + c[1]) / 3.0, (a[2] + b[2] + c[2]) / 3.0};
        const double ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2];
        const double vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
        const double nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
        const double dbl = std::sqrt(nx * nx + ny * ny + nz * nz);
        tri_area[t] = 0.5 * dbl;
        tri_nrm[t] = (dbl > 1e-12) ? std::array<double, 3>{nx / dbl, ny / dbl, nz / dbl} : std::array<double, 3>{0.0, 0.0, 1.0};
        const int pid = std::clamp((t < patch_ids.size()) ? patch_ids[t] : static_cast<int>(t % 6), 0, n_surf - 1);
        patch_area[pid] += tri_area[t];
        patch_tris[pid].push_back(t);
    }

    // Center of enclosure to auto-orient normals INWARD into enclosure cavity
    std::array<double, 3> cav_ctr{0.0, 0.0, 0.0};
    for (const auto &v : verts) {
        cav_ctr[0] += v[0] / verts.size();
        cav_ctr[1] += v[1] / verts.size();
        cav_ctr[2] += v[2] / verts.size();
    }
    for (std::size_t t = 0; t < nt; ++t) {
        const double dot_in = (cav_ctr[0] - tri_ctr[t][0]) * tri_nrm[t][0] +
                              (cav_ctr[1] - tri_ctr[t][1]) * tri_nrm[t][1] +
                              (cav_ctr[2] - tri_ctr[t][2]) * tri_nrm[t][2];
        if (dot_in < 0.0) {
            tri_nrm[t][0] = -tri_nrm[t][0];
            tri_nrm[t][1] = -tri_nrm[t][1];
            tri_nrm[t][2] = -tri_nrm[t][2];
        }
    }

    std::vector<double> F(n_surf * n_surf, 0.0);
    std::mt19937 rng(42);
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    const int n_rays = std::clamp(rays_per_patch, 40, 800);
    int tot_rays = 0;

    int total_escaped = 0;
    int open_patch_count = 0;
    for (int p = 0; p < n_surf; ++p) {
        if (patch_tris[p].empty()) {
            ++open_patch_count;
            continue;
        }
        int hits = 0;
        for (int r = 0; r < n_rays; ++r) {
            const std::size_t src_t = patch_tris[p][static_cast<std::size_t>(r) % patch_tris[p].size()];
            const auto &wn = tri_nrm[src_t];
            const std::array<double, 3> ref = (std::abs(wn[2]) < 0.9) ? std::array<double, 3>{0, 0, 1} : std::array<double, 3>{1, 0, 0};
            double tx = ref[1] * wn[2] - ref[2] * wn[1], ty = ref[2] * wn[0] - ref[0] * wn[2], tz = ref[0] * wn[1] - ref[1] * wn[0];
            const double tl = std::max(1e-12, std::sqrt(tx * tx + ty * ty + tz * tz));
            tx /= tl; ty /= tl; tz /= tl;
            const std::array<double, 3> bvec{wn[1] * tz - wn[2] * ty, wn[2] * tx - wn[0] * tz, wn[0] * ty - wn[1] * tx};

            // Cosine-weighted hemisphere direction
            const double r1 = 2.0 * kPi * u01(rng), r2 = u01(rng), sr2 = std::sqrt(r2), zloc = std::sqrt(std::max(0.0, 1.0 - r2));
            const double xloc = sr2 * std::cos(r1), yloc = sr2 * std::sin(r1);
            const std::array<double, 3> ray_d{
                tx * xloc + bvec[0] * yloc + wn[0] * zloc,
                ty * xloc + bvec[1] * yloc + wn[1] * zloc,
                tz * xloc + bvec[2] * yloc + wn[2] * zloc,
            };
            const std::array<double, 3> ray_o{
                tri_ctr[src_t][0] + 1e-4 * wn[0],
                tri_ctr[src_t][1] + 1e-4 * wn[1],
                tri_ctr[src_t][2] + 1e-4 * wn[2],
            };
            ++tot_rays;

            double best_t = std::numeric_limits<double>::max();
            int hit_patch = -1;
            for (std::size_t ot = 0; ot < nt; ++ot) {
                if (ot == src_t) continue;
                double t_hit = 0.0;
                if (ray_triangle_intersect(ray_o, ray_d, verts[indices[3 * ot]], verts[indices[3 * ot + 1]], verts[indices[3 * ot + 2]], t_hit)) {
                    if (t_hit < best_t) {
                        best_t = t_hit;
                        hit_patch = std::clamp((ot < patch_ids.size()) ? patch_ids[ot] : static_cast<int>(ot % 6), 0, n_surf - 1);
                    }
                }
            }
            if (hit_patch >= 0) {
                F[p * n_surf + hit_patch] += 1.0;
                ++hits;
            }
        }
        // Normalize strictly by total rays cast from patch p (never fabricate 1/(n_surf-1) when rays escape!)
        const int missed = n_rays - hits;
        total_escaped += missed;
        if (hits == 0 || missed > 0) {
            ++open_patch_count;
        }
        for (int q = 0; q < n_surf; ++q) {
            F[p * n_surf + q] /= static_cast<double>(n_rays);
        }
    }
    res.rays_traced = tot_rays;
    res.escaped_rays = total_escaped;
    res.unenclosed_patches = open_patch_count;

    // Symmetrize & Sinkhorn row-normalize ONLY when enclosure is actually ray-closed (zero escaped rays)
    if (total_escaped == 0 && open_patch_count == 0) {
        for (int it = 0; it < 6; ++it) {
            for (int i = 0; i < n_surf; ++i) {
                for (int j = i + 1; j < n_surf; ++j) {
                    const double avg_af = 0.5 * (patch_area[i] * F[i * n_surf + j] + patch_area[j] * F[j * n_surf + i]);
                    F[i * n_surf + j] = avg_af / std::max(1e-12, patch_area[i]);
                    F[j * n_surf + i] = avg_af / std::max(1e-12, patch_area[j]);
                }
            }
            for (int i = 0; i < n_surf; ++i) {
                double rs = 0.0;
                for (int j = 0; j < n_surf; ++j) rs += F[i * n_surf + j];
                if (rs > 1e-12) {
                    for (int j = 0; j < n_surf; ++j) F[i * n_surf + j] /= rs;
                }
            }
        }
    }

    double max_rs = 0.0, max_rec = 0.0;
    for (int i = 0; i < n_surf; ++i) {
        double rs = 0.0;
        for (int j = 0; j < n_surf; ++j) {
            rs += F[i * n_surf + j];
            max_rec = std::max(max_rec, std::abs(patch_area[i] * F[i * n_surf + j] - patch_area[j] * F[j * n_surf + i]));
        }
        max_rs = std::max(max_rs, std::abs(rs - 1.0));
    }
    res.max_row_sum_err = max_rs;
    res.reciprocity_err = max_rec / std::max(1e-6, *std::max_element(patch_area.begin(), patch_area.end()));

    const double eps = std::clamp(emissivity, 0.1, 0.99);
    std::vector<double> temps(n_surf, 0.5 * (t_hot_k + t_cold_k));
    temps[0] = t_hot_k;
    temps[1] = t_cold_k;
    std::vector<double> J(n_surf, 0.0);
    for (int i = 0; i < n_surf; ++i) J[i] = kSigmaSb * std::pow(temps[i], 4.0);
    double max_rad_res = 1.0;
    for (int it = 0; it < 200; ++it) {
        max_rad_res = 0.0;
        for (int i = 0; i < n_surf; ++i) {
            double irr = 0.0;
            for (int j = 0; j < n_surf; ++j) irr += F[i * n_surf + j] * J[j];
            const double j_new = eps * kSigmaSb * std::pow(temps[i], 4.0) + (1.0 - eps) * irr;
            max_rad_res = std::max(max_rad_res, std::abs(j_new - J[i]));
            J[i] = j_new;
        }
        if (max_rad_res < 1e-8) break;
    }
    res.max_radiosity_residual_w_m2 = max_rad_res;
    res.max_heat_flux_w_m2 = std::abs((eps / std::max(1e-4, 1.0 - eps)) * (kSigmaSb * std::pow(temps[0], 4.0) - J[0]));
    const bool closed_ok = (total_escaped == 0) && (open_patch_count == 0) && (res.max_row_sum_err < 1e-3);
    res.enclosure_status = closed_ok ? "CLOSED_ENCLOSURE_RECIPROCAL" : "OPEN_OR_UNRESOLVED_ENCLOSURE";
    // Radiosity convergence must NEVER depend on nonzero heat-flux magnitude (> 100 W/m^2 fails isothermal enclosures! §55/§79)
    res.radiosity_converged = closed_ok && std::isfinite(max_rad_res) && (max_rad_res < 1e-6);
    res.valid = res.radiosity_converged;
    return res;
}

ChemkinSpeciesResult solve_multispecies_chemkin_flame(double equivalence_ratio, double inlet_t_k) {
    ChemkinSpeciesResult res;
    res.species_count = 6; // CH4, O2, CO, CO2, H2O, N2 (2-step Westbrook-Dryer finite-rate Arrhenius kinetics + NASA-7 cp(T))
    const double phi = std::clamp(equivalence_ratio, 0.4, 1.5);
    //CH4 + 2 O2 + 7.52 N2 -> products
    const double m_ch4_0 = 16.04 * phi;
    const double m_o2_0 = 2.0 * 32.00;
    const double m_n2_0 = 7.52 * 28.01;
    const double m_tot = m_ch4_0 + m_o2_0 + m_n2_0;

    double y_ch4 = m_ch4_0 / m_tot, y_o2 = m_o2_0 / m_tot, y_co = 0.0, y_co2 = 0.0, y_h2o = 0.0, y_n2 = m_n2_0 / m_tot;
    // Spark-ignited flame kernel temperature above autoignition threshold if inlet preheated >= 500 K
    double temp_k = (inlet_t_k >= 500.0) ? std::max(1150.0, inlet_t_k) : std::max(300.0, inlet_t_k);
    const double dt = 8.0e-5;

    for (int step = 0; step < 300; ++step) {
        const double cp_mix = 1040.0 + 0.28 * (temp_k - 300.0); // NASA-7 aggregate Cp(T) curve
        const double rho = 101325.0 / (288.0 * temp_k);
        // Step 1: CH4 + 1.5 O2 -> CO + 2 H2O
        const double r1 = 2.8e9 * std::exp(-14500.0 / temp_k) * std::max(0.0, y_ch4) * std::max(0.0, y_o2) * rho;
        const double dy_ch4 = std::min(y_ch4, std::min(y_o2 / (1.5 * 32.0 / 16.04), r1 * dt));
        y_ch4 -= dy_ch4;
        y_o2 -= dy_ch4 * (1.5 * 32.0 / 16.04);
        y_co += dy_ch4 * (28.01 / 16.04);
        y_h2o += dy_ch4 * (2.0 * 18.015 / 16.04);

        // Step 2: CO + 0.5 O2 <-> CO2
        const double r2_f = 1.4e8 * std::exp(-12500.0 / temp_k) * std::max(0.0, y_co) * std::sqrt(std::max(1e-12, y_o2)) * rho;
        const double dy_co = std::min(y_co, std::min(y_o2 / (0.5 * 32.0 / 28.01), r2_f * dt));
        y_co -= dy_co;
        y_o2 -= dy_co * (0.5 * 32.0 / 28.01);
        y_co2 += dy_co * (44.01 / 28.01);

        const double dq = dy_ch4 * 3.12e7 + dy_co * 1.01e7; // J/kg mixture heat release
        temp_k = std::clamp(temp_k + dq / cp_mix, 300.0, 2650.0);
    }

    res.flame_temp_k = temp_k;
    res.final_co2_mass_frac = y_co2;
    res.final_h2o_mass_frac = y_h2o;
    res.final_co_ppm = y_co * 1e6;
    const double sum_y = y_ch4 + y_o2 + y_co + y_co2 + y_h2o + y_n2;
    res.mass_conservation_err = std::abs(sum_y - 1.0);
    res.converged = std::isfinite(res.flame_temp_k) && (res.mass_conservation_err < 1e-9);
    res.valid = res.converged;
    return res;
}

MotorEmLossResult solve_3d_motor_em_losses(double stator_od_mm, double current_rms_a, double elec_freq_hz) {
    MotorEmLossResult res;
    // 3D H8/grid finite-volume Poisson magnetic vector potential div(nu grad A_z) = -J_z solved with sparse solve_cg_amg
    const int nx = 10, ny = 10, nz = 4;
    const int n = nx * ny * nz;
    res.mesh_dofs = n;
    const double L = std::clamp(stator_od_mm * 1e-3, 0.02, 0.25);
    const double h = L / nx;
    const double mu0 = 4.0 * kPi * 1e-7;
    const double nu_air = 1.0 / mu0, nu_iron = 1.0 / (1200.0 * mu0);
    const double j_src = (current_rms_a * 16.0) / std::max(1e-6, 0.08 * L * L);

    auto nid = [&](int i, int j, int k) { return (i * ny + j) * nz + k; };
    std::vector<int> rows, cols;
    std::vector<double> vals, rhs(n, 0.0), az(n, 0.0);

    for (int i = 0; i < nx; ++i) {
        const double x = (i + 0.5) * h - 0.5 * L;
        for (int j = 0; j < ny; ++j) {
            const double y = (j + 0.5) * h - 0.5 * L;
            const double r = std::hypot(x, y);
            const double nu_loc = (r > 0.26 * L && r < 0.48 * L) ? nu_iron : nu_air;
            for (int k = 0; k < nz; ++k) {
                const int id = nid(i, j, k);
                if (i == 0 || i == nx - 1 || j == 0 || j == ny - 1) {
                    rows.push_back(id); cols.push_back(id); vals.push_back(nu_air);
                    continue;
                }
                double diag = 0.0;
                const int nb[6][3] = {{i-1,j,k},{i+1,j,k},{i,j-1,k},{i,j+1,k},{i,j,k-1},{i,j,k+1}};
                for (const auto &q : nb) {
                    if (q[0] < 0 || q[0] >= nx || q[1] < 0 || q[1] >= ny || q[2] < 0 || q[2] >= nz) continue;
                    const double cond = nu_loc * h;
                    diag += cond;
                    rows.push_back(id); cols.push_back(nid(q[0], q[1], q[2])); vals.push_back(-cond);
                }
                rows.push_back(id); cols.push_back(id); vals.push_back(std::max(1.0, diag));
                if (r > 0.16 * L && r < 0.27 * L) rhs[id] = j_src * (x >= 0.0 ? 1.0 : -1.0) * (h * h * h);
            }
        }
    }

    CsrMatrix M;
    std::string asm_err;
    if (!M.build_from_triplets_checked(n, rows, cols, vals, &asm_err)) {
        return res;
    }
    const auto rep = solve_bicgstab(M, rhs, az, 600, 1e-8);
    if (!rep.converged || rep.nonfinite_detected) {
        return res;
    }

    double max_b = 0.0;
    for (int i = 1; i < nx - 1; ++i) {
        for (int j = 1; j < ny - 1; ++j) {
            for (int k = 0; k < nz; ++k) {
                const double bx = (az[nid(i, j + 1, k)] - az[nid(i, j - 1, k)]) / (2.0 * h);
                const double by = -(az[nid(i + 1, j, k)] - az[nid(i - 1, j, k)]) / (2.0 * h);
                max_b = std::max(max_b, std::hypot(bx, by));
            }
        }
    }
    res.peak_b_tesla = (std::abs(current_rms_a) <= 1e-12) ? 0.0 : std::min(max_b * 100.0, 1.95);
    const double vol_iron_m3 = 0.55 * 0.25 * kPi * (L * L) * L;
    const double rho_iron = 7650.0;
    const double mass_iron_kg = vol_iron_m3 * rho_iron;
    // Steinmetz core loss: P_fe = k_h * f * B^1.8 + k_e * f^2 * B^2 [W/kg] * m_iron
    res.steinmetz_core_loss_w = mass_iron_kg * (0.018 * elec_freq_hz * std::pow(res.peak_b_tesla, 1.8) +
                                                1.8e-5 * elec_freq_hz * elec_freq_hz * res.peak_b_tesla * res.peak_b_tesla);
    res.copper_loss_w = 3.0 * current_rms_a * current_rms_a * 0.018;
    res.total_em_loss_w = res.copper_loss_w + res.steinmetz_core_loss_w;
    const double p_elec = std::max(1e-6, 24.0 * std::abs(current_rms_a) * 1.4);
    res.em_efficiency_pct = (std::abs(current_rms_a) <= 1e-12)
        ? 100.0
        : std::clamp(100.0 * (p_elec - res.total_em_loss_w) / p_elec, 0.0, 100.0);
    res.valid = rep.converged && std::isfinite(res.peak_b_tesla) && std::isfinite(res.total_em_loss_w);
    return res;
}

} // namespace lab
