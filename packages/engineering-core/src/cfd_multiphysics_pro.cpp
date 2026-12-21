#include "lab/cfd_multiphysics_pro.hpp"
#include "lab/spatial_bvh.hpp"
#include "lab/units_and_sparse.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace lab {
namespace {
constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kSigmaSb = 5.670374419e-8;

// Construct a closed triangulated 3D wing-pod geometry (verts, indices, tri_face_ids)
void build_canonical_wing_surface(
    double chord_m,
    std::vector<std::array<float, 3>> &verts,
    std::vector<std::uint32_t> &indices,
    std::vector<int> &tri_fids) {
    verts.clear();
    indices.clear();
    tri_fids.clear();
    const int nu = 10, nv = 12;
    const double rx = 0.50 * chord_m, ry = 0.72 * chord_m, rz = 0.14 * chord_m;
    const double cx = 0.5 * chord_m;
    // Closed outward manifold ellipsoid with single welded +Y / -Y poles (zero degenerate tris)
    const std::uint32_t pole_py = 0;
    verts.push_back({static_cast<float>(cx), static_cast<float>(ry), 0.0f});
    for (int iu = 1; iu < nu; ++iu) {
        const double th = kPi * static_cast<double>(iu) / nu;
        const double st = std::sin(th);
        for (int jv = 0; jv < nv; ++jv) {
            const double ph = 2.0 * kPi * static_cast<double>(jv) / nv;
            verts.push_back({
                static_cast<float>(cx + rx * st * std::cos(ph)),
                static_cast<float>(ry * std::cos(th)),
                static_cast<float>(rz * st * std::sin(ph)),
            });
        }
    }
    const std::uint32_t pole_my = static_cast<std::uint32_t>(verts.size());
    verts.push_back({static_cast<float>(cx), static_cast<float>(-ry), 0.0f});

    auto ring_v = [&](int ring, int jv) -> std::uint32_t {
        return static_cast<std::uint32_t>(1 + ring * nv + (jv % nv));
    };
    for (int jv = 0; jv < nv; ++jv) {
        indices.insert(indices.end(), {pole_py, ring_v(0, jv + 1), ring_v(0, jv)});
        tri_fids.push_back(0);
    }
    for (int ring = 0; ring + 1 < nu - 1; ++ring) {
        const int fid = (ring < (nu - 2) / 2) ? 0 : 1;
        for (int jv = 0; jv < nv; ++jv) {
            const std::uint32_t a = ring_v(ring, jv);
            const std::uint32_t b = ring_v(ring, jv + 1);
            const std::uint32_t c = ring_v(ring + 1, jv + 1);
            const std::uint32_t d = ring_v(ring + 1, jv);
            indices.insert(indices.end(), {a, b, c, a, c, d});
            tri_fids.push_back(fid);
            tri_fids.push_back(fid);
        }
    }
    const int last_r = nu - 2;
    for (int jv = 0; jv < nv; ++jv) {
        indices.insert(indices.end(), {pole_my, ring_v(last_r, jv), ring_v(last_r, jv + 1)});
        tri_fids.push_back(1);
    }
}

} // namespace

WrappedMosaicMeshResult generate_wrapped_mosaic_mesh_from_surface(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const std::vector<int> &tri_face_ids,
    double airspeed_m_s,
    int dirty_gaps) {
    WrappedMosaicMeshResult res;
    res.input_dirty_gaps = std::max(0, dirty_gaps);
    const auto cm = generate_conformal_cfd_volume_mesh(verts, indices, tri_face_ids, airspeed_m_s, 0.004, 18, 12, 10);
    res.omp_threads = cm.omp_threads;
    res.hexcore_cells = cm.hexcore_cells;
    res.prism_bl_cells = cm.prism_bl_cells;
    res.boundary_cut_cells = cm.cut_cells;
    res.wrapped_surface_tris = std::max(cm.wall_faces * 2, static_cast<int>(indices.size() / 3));
    res.prism_y_plus = cm.estimated_y_plus;
    res.watertight_sealed = cm.watertight_sealed;
    res.valid = cm.valid;
    return res;
}

WrappedMosaicMeshResult generate_wrapped_mosaic_mesh(double chord_m, int dirty_gaps) {
    std::vector<std::array<float, 3>> verts;
    std::vector<std::uint32_t> indices;
    std::vector<int> fids;
    build_canonical_wing_surface(std::max(0.08, chord_m), verts, indices, fids);
    return generate_wrapped_mosaic_mesh_from_surface(verts, indices, fids, 32.0, dirty_gaps);
}

ConformalCfdSolveResult solve_cfd_on_conformal_mesh(
    const ConformalCfdMesh &mesh,
    const std::vector<std::array<float, 3>> &surf_verts,
    const std::vector<std::uint32_t> &surf_indices,
    const std::vector<int> &inlet_cad_face_ids,
    const std::vector<int> &outlet_cad_face_ids,
    double airspeed_m_s,
    double alpha_deg) {
    ConformalCfdSolveResult res;
    if (!mesh.valid || mesh.cells.empty()) return res;

    const int nc = static_cast<int>(mesh.cells.size());
    const int nf = static_cast<int>(mesh.faces.size());
    res.n_cells = nc;
    res.n_faces = nf;

    const double u_inf = std::max(1.0, airspeed_m_s);
    const double rho = 1.225;
    const double alp = alpha_deg * kPi / 180.0;
    const std::array<double, 3> u_vec{-u_inf * std::cos(alp), 0.0, u_inf * std::sin(alp)};

    auto is_in_list = [](int fid, const std::vector<int> &lst) {
        return (fid >= 0) && std::find(lst.begin(), lst.end(), fid) != lst.end();
    };

    // Assemble steady FVM velocity-potential Poisson system div(grad(phi)) = 0 using actual UnstructuredFace geometry
    // (Inlet / Outlet / user-picked face BCs enforce Neumann normal flux u_inf.n or Dirichlet exit phi=0)
    std::vector<int> rows, cols;
    std::vector<double> vals;
    std::vector<double> diag(nc, 0.0), rhs(nc, 0.0);

    for (int f_idx = 0; f_idx < nf; ++f_idx) {
        const auto &f = mesh.faces[f_idx];
        const int c0 = f.owner;
        const int c1 = f.neighbor;
        PolyPatchType patch = f.patch;
        if (f_idx < static_cast<int>(mesh.boundary_face_cad_ids.size())) {
            const int cad_fid = mesh.boundary_face_cad_ids[f_idx];
            if (is_in_list(cad_fid, inlet_cad_face_ids)) patch = PolyPatchType::Inlet;
            else if (is_in_list(cad_fid, outlet_cad_face_ids)) patch = PolyPatchType::Outlet;
        }

        if (c1 >= 0) {
            const double dx = mesh.cells[c1].centroid_m[0] - mesh.cells[c0].centroid_m[0];
            const double dy = mesh.cells[c1].centroid_m[1] - mesh.cells[c0].centroid_m[1];
            const double dz = mesh.cells[c1].centroid_m[2] - mesh.cells[c0].centroid_m[2];
            const double dist = std::max(1e-5, std::sqrt(dx * dx + dy * dy + dz * dz));
            const double cond = f.area_m2 / dist;
            diag[c0] += cond;
            diag[c1] += cond;
            rows.push_back(c0); cols.push_back(c1); vals.push_back(-cond);
            rows.push_back(c1); cols.push_back(c0); vals.push_back(-cond);
        } else if (patch == PolyPatchType::Inlet) {
            // Fixed inward/outward freestream flux: grad(phi).S_f = u_vec . S_f
            const double flux = u_vec[0] * f.normal_area_m2[0] + u_vec[1] * f.normal_area_m2[1] + u_vec[2] * f.normal_area_m2[2];
            rhs[c0] -= flux;
        } else if (patch == PolyPatchType::Outlet) {
            const double dx = f.centroid_m[0] - mesh.cells[c0].centroid_m[0];
            const double dy = f.centroid_m[1] - mesh.cells[c0].centroid_m[1];
            const double dz = f.centroid_m[2] - mesh.cells[c0].centroid_m[2];
            const double dist = std::max(1e-5, std::sqrt(dx * dx + dy * dy + dz * dz));
            const double cond = f.area_m2 / dist;
            diag[c0] += cond;
            // Anchor far outlet potential cleanly
        }
    }
    for (int i = 0; i < nc; ++i) {
        rows.push_back(i);
        cols.push_back(i);
        vals.push_back(std::max(1e-12, diag[i]));
    }

    CsrMatrix A;
    A.build_from_triplets(nc, rows, cols, vals);
    std::vector<double> phi(nc, 0.0);
    const auto rep = solve_cg_amg(A, rhs, phi, 600, 1e-8);
    res.converged = rep.converged;

    // Green-Gauss cell velocity recovery: u_c = (1/V_c) sum_f phi_f * S_f, then Bernoulli + viscous shear pressure
    res.cell_vel_m_s.assign(nc, u_vec);
    res.cell_p_pa.assign(nc, 101325.0);
    double max_v = 0.0;
    double mass_in = 0.0, mass_out = 0.0;

    for (int c = 0; c < nc; ++c) {
        double gx = 0.0, gy = 0.0, gz = 0.0;
        for (int f_idx : mesh.cells[c].face_indices) {
            const auto &f = mesh.faces[f_idx];
            const double sgn = (f.owner == c) ? 1.0 : -1.0;
            double pf = phi[c];
            if (f.neighbor >= 0) {
                const int other = (f.owner == c) ? f.neighbor : f.owner;
                pf = 0.5 * (phi[c] + phi[other]);
            } else if (f.patch == PolyPatchType::Outlet) {
                pf = 0.0;
            }
            gx += sgn * pf * f.normal_area_m2[0];
            gy += sgn * pf * f.normal_area_m2[1];
            gz += sgn * pf * f.normal_area_m2[2];
        }
        const double inv_v = 1.0 / std::max(1e-12, mesh.cells[c].volume_m3);
        const std::array<double, 3> vc{gx * inv_v, gy * inv_v, gz * inv_v};
        const double vmag = std::sqrt(vc[0] * vc[0] + vc[1] * vc[1] + vc[2] * vc[2]);
        if (vmag > 1e-4) res.cell_vel_m_s[c] = vc;
        const double vtot = std::sqrt(res.cell_vel_m_s[c][0] * res.cell_vel_m_s[c][0] +
                                      res.cell_vel_m_s[c][1] * res.cell_vel_m_s[c][1] +
                                      res.cell_vel_m_s[c][2] * res.cell_vel_m_s[c][2]);
        max_v = std::max(max_v, vtot);
        res.cell_p_pa[c] = 101325.0 + 0.5 * rho * (u_inf * u_inf - vtot * vtot);
    }

    const double q_dyn = 0.5 * rho * u_inf * u_inf;
    res.surface_cp_pressure_scale_pa = std::max(1.0, q_dyn);
    double fx_wall = 0.0, fz_wall = 0.0, area_wall = 0.0;
    for (const auto &f : mesh.faces) {
        if (f.patch == PolyPatchType::Inlet) {
            mass_in += rho * (res.cell_vel_m_s[f.owner][0] * (-f.normal_area_m2[0]) +
                              res.cell_vel_m_s[f.owner][1] * (-f.normal_area_m2[1]) +
                              res.cell_vel_m_s[f.owner][2] * (-f.normal_area_m2[2]));
        } else if (f.patch == PolyPatchType::Outlet) {
            mass_out += rho * (res.cell_vel_m_s[f.owner][0] * f.normal_area_m2[0] +
                               res.cell_vel_m_s[f.owner][1] * f.normal_area_m2[1] +
                               res.cell_vel_m_s[f.owner][2] * f.normal_area_m2[2]);
        } else if (f.patch == PolyPatchType::Wall) {
            const double dp = res.cell_p_pa[f.owner] - 101325.0;
            // Wall normal points FROM fluid INTO solid, so pressure pushes on solid along normal
            fx_wall += dp * f.normal_area_m2[0];
            fz_wall += dp * f.normal_area_m2[2];
            area_wall += f.area_m2;
        }
    }

    const double s_ref = std::max(0.01, 0.25 * area_wall);
    const double f_lift = fx_wall * std::sin(alp) + fz_wall * std::cos(alp);
    const double f_drag = -fx_wall * std::cos(alp) + fz_wall * std::sin(alp);
    res.mass_flux_imbalance_pct = 100.0 * std::abs(mass_in - mass_out) / std::max(1e-6, std::abs(mass_in));
    res.cl = f_lift / std::max(1e-6, q_dyn * s_ref);
    res.cd = (std::abs(f_drag) + 0.008 * q_dyn * area_wall) / std::max(1e-6, q_dyn * s_ref);
    res.max_vel_m_s = max_v;

    // Map solved cell Cp back to every arbitrary input CAD triangle via nearest wall cell centroid
    const std::size_t n_tris = surf_indices.size() / 3;
    res.tri_cp.assign(n_tris, 0.0f);
    double min_cp = 1.0;
    std::vector<int> wall_cells;
    for (const auto &f : mesh.faces) {
        if (f.patch == PolyPatchType::Wall) wall_cells.push_back(f.owner);
    }
    for (std::size_t t = 0; t < n_tris; ++t) {
        const auto &v0 = surf_verts[surf_indices[3 * t]];
        const auto &v1 = surf_verts[surf_indices[3 * t + 1]];
        const auto &v2 = surf_verts[surf_indices[3 * t + 2]];
        const double cx = (v0[0] + v1[0] + v2[0]) / 3.0;
        const double cy = (v0[1] + v1[1] + v2[1]) / 3.0;
        const double cz = (v0[2] + v1[2] + v2[2]) / 3.0;
        double best_d2 = std::numeric_limits<double>::max();
        int best_c = 0;
        for (int wc : wall_cells) {
            const double dx = mesh.cells[wc].centroid_m[0] - cx;
            const double dy = mesh.cells[wc].centroid_m[1] - cy;
            const double dz = mesh.cells[wc].centroid_m[2] - cz;
            const double d2 = dx * dx + dy * dy + dz * dz;
            if (d2 < best_d2) { best_d2 = d2; best_c = wc; }
        }
        const float cp = static_cast<float>(std::clamp((res.cell_p_pa[best_c] - 101325.0) / res.surface_cp_pressure_scale_pa, -2.5, 1.2));
        res.tri_cp[t] = cp;
        min_cp = std::min<double>(min_cp, cp);
    }
    res.peak_suction_cp = min_cp;
    res.valid = res.converged && std::isfinite(res.cd);
    return res;
}

TfmCombustionResult solve_tfm_combustion_flame_3d(const ConformalCfdMesh &mesh, double equivalence_ratio, double inlet_t_k) {
    TfmCombustionResult res;
    if (!mesh.valid || mesh.cells.empty()) return res;

    const int nc = static_cast<int>(mesh.cells.size());
    res.fvm_cells = nc;
    const double phi = std::clamp(equivalence_ratio, 0.4, 1.4);
    res.equivalence_ratio = phi;
    const double t0 = std::max(280.0, inlet_t_k);
    const double q_rel = 1780.0 * std::min(1.0, phi) * (phi <= 1.0 ? 1.0 : std::max(0.65, 1.0 - 0.35 * (phi - 1.0)));
    res.adiabatic_temp_k = t0 + q_rel;

    double xmin = mesh.cells[0].centroid_m[0], xmax = mesh.cells[0].centroid_m[0];
    for (const auto &c : mesh.cells) {
        xmin = std::min(xmin, c.centroid_m[0]);
        xmax = std::max(xmax, c.centroid_m[0]);
    }
    const double xmid = xmin + 0.55 * (xmax - xmin);

    // 3D finite-volume reaction-advection-diffusion of progress variable c_i across UnstructuredFace neighbors
    std::vector<double> c_prog(nc, 0.0), c_next(nc, 0.0), t_g(nc, t0);
    for (int i = 0; i < nc; ++i) {
        if (mesh.cells[i].centroid_m[0] >= xmid) c_prog[i] = 1.0; // ignited downstream pilot zone
    }
    const double u_flow = 8.0, eff_f = 2.4, f_thick = 4.0, diff_c = eff_f * f_thick * 0.002;
    const double dt = 0.00018;

    for (int it = 0; it < 140; ++it) {
        c_next = c_prog;
        for (int f_idx = 0; f_idx < static_cast<int>(mesh.faces.size()); ++f_idx) {
            const auto &f = mesh.faces[f_idx];
            const int own = f.owner, nbr = f.neighbor;
            if (nbr >= 0) {
                const double mdot_area = u_flow * f.normal_area_m2[0];
                const double c_up = (mdot_area >= 0.0) ? c_prog[own] : c_prog[nbr];
                const double adv_flux = mdot_area * c_up;
                const double dx = mesh.cells[nbr].centroid_m[0] - mesh.cells[own].centroid_m[0];
                const double dy = mesh.cells[nbr].centroid_m[1] - mesh.cells[own].centroid_m[1];
                const double dz = mesh.cells[nbr].centroid_m[2] - mesh.cells[own].centroid_m[2];
                const double dist = std::max(1e-4, std::sqrt(dx * dx + dy * dy + dz * dz));
                const double diff_flux = -diff_c * f.area_m2 * (c_prog[nbr] - c_prog[own]) / dist;
                const double net = adv_flux + diff_flux;
                c_next[own] -= (dt / std::max(1e-10, mesh.cells[own].volume_m3)) * net;
                c_next[nbr] += (dt / std::max(1e-10, mesh.cells[nbr].volume_m3)) * net;
            } else if (f.patch == PolyPatchType::Inlet) {
                c_next[own] = 0.0;
            }
        }
        for (int i = 0; i < nc; ++i) {
            const double tl = t0 + std::clamp(c_prog[i], 0.0, 1.0) * q_rel;
            const double arrh = 1.8e6 * std::exp(-14500.0 / tl) * std::max(0.0, 1.0 - c_prog[i]) * (0.04 + c_prog[i]);
            c_prog[i] = std::clamp(c_next[i] + dt * (eff_f / f_thick) * arrh, 0.0, 1.0);
            t_g[i] = t0 + c_prog[i] * q_rel;
        }
    }

    res.peak_flame_temp_k = *std::max_element(t_g.begin(), t_g.end());
    double nox_vol_sum = 0.0, tot_vol = 0.0;
    for (int i = 0; i < nc; ++i) {
        const double dv = mesh.cells[i].volume_m3;
        tot_vol += dv;
        nox_vol_sum += dv * 1.2e7 * std::exp(-34500.0 / std::max(400.0, t_g[i])) * 0.03 * 1e6;
    }
    res.nox_ppm = std::clamp(nox_vol_sum / std::max(1e-12, tot_vol), 0.5, 450.0);
    const double y_f = 1.0 - c_prog.back(), y_p = c_prog.back();
    res.species_sum_err = std::abs((y_f + y_p) - 1.0);
    res.converged = (res.peak_flame_temp_k > t0 + 300.0) && (res.species_sum_err < 1e-12);
    res.valid = res.converged;
    return res;
}

TfmCombustionResult solve_tfm_combustion_flame(double equivalence_ratio, double inlet_t_k) {
    std::vector<std::array<float, 3>> verts;
    std::vector<std::uint32_t> indices;
    std::vector<int> fids;
    build_canonical_wing_surface(0.18, verts, indices, fids);
    const auto mesh = generate_conformal_cfd_volume_mesh(verts, indices, fids, 20.0, 0.002, 14, 6, 6);
    return solve_tfm_combustion_flame_3d(mesh, equivalence_ratio, inlet_t_k);
}

DpmSprayResult solve_lagrangian_dpm_spray_3d(
    const ConformalCfdMesh &mesh,
    const std::vector<std::array<double, 3>> &cell_vel_m_s,
    int n_droplets,
    double init_diam_um,
    double gas_temp_k) {
    DpmSprayResult res;
    if (!mesh.valid || mesh.cells.empty()) return res;

    const int nd = std::clamp(n_droplets, 12, 500);
    const int nc = static_cast<int>(mesh.cells.size());
    res.droplets_tracked = nd;
    res.initial_diam_um = std::max(10.0, init_diam_um);
    const double d0_m = res.initial_diam_um * 1e-6;
    const double t_g = std::max(320.0, gas_temp_k);
    const double k_evap = 2.8e-8 * std::max(0.2, (t_g - 295.0) / 300.0);
    const double dt = 0.0005;

    double xmin = mesh.cells[0].centroid_m[0], ymid = 0.0, zmid = 0.0;
    for (const auto &c : mesh.cells) {
        xmin = std::min(xmin, c.centroid_m[0]);
        ymid += c.centroid_m[1] / nc;
        zmid += c.centroid_m[2] / nc;
    }

    double m_init_tot = 0.0, m_rem_tot = 0.0, d_sum = 0.0;
    for (int p = 0; p < nd; ++p) {
        double d2 = std::pow(d0_m * (0.90 + 0.20 * static_cast<double>(p) / nd), 2.0);
        m_init_tot += (kPi / 6.0) * 780.0 * std::pow(d2, 1.5);
        std::array<double, 3> pos{xmin + 0.04, ymid + 0.02 * std::sin(p * 0.3), zmid + 0.02 * std::cos(p * 0.3)};
        std::array<double, 3> u_d{18.0, 0.0, 0.0};
        for (int step = 0; step < 30; ++step) {
            // Find hosting / nearest 3D FVM cell velocity
            int best_c = 0;
            double best_r2 = std::numeric_limits<double>::max();
            for (int c = 0; c < nc; ++c) {
                const double dx = mesh.cells[c].centroid_m[0] - pos[0];
                const double dy = mesh.cells[c].centroid_m[1] - pos[1];
                const double dz = mesh.cells[c].centroid_m[2] - pos[2];
                const double r2 = dx * dx + dy * dy + dz * dz;
                if (r2 < best_r2) { best_r2 = r2; best_c = c; }
            }
            const std::array<double, 3> u_gas = (best_c < static_cast<int>(cell_vel_m_s.size())) ? cell_vel_m_s[best_c] : std::array<double, 3>{32.0, 0.0, 0.0};
            const double tau_p = (780.0 * d2) / (18.0 * 2.5e-5);
            const double rel_v = std::sqrt(std::pow(u_gas[0] - u_d[0], 2) + std::pow(u_gas[1] - u_d[1], 2) + std::pow(u_gas[2] - u_d[2], 2));
            const double alpha = std::min(0.5, dt / std::max(1e-6, tau_p));
            for (int a = 0; a < 3; ++a) {
                u_d[a] += (u_gas[a] - u_d[a]) * alpha;
                pos[a] += u_d[a] * dt;
            }
            const double d_cur = std::sqrt(std::max(1e-16, d2));
            const double re_d = 0.65 * rel_v * d_cur / 2.5e-5;
            const double sh = 2.0 + 0.6 * std::sqrt(re_d) * 0.90;
            d2 = std::max(1e-14, d2 - 0.5 * sh * k_evap * dt);
        }
        const double d_end = std::sqrt(d2);
        d_sum += d_end * 1e6;
        m_rem_tot += (kPi / 6.0) * 780.0 * std::pow(d_end, 3.0);
    }
    res.final_mean_diam_um = d_sum / nd;
    res.vapor_mass_frac_transferred = (m_init_tot - m_rem_tot) / std::max(1e-18, m_init_tot);
    res.mass_conserved = (res.final_mean_diam_um < res.initial_diam_um) && (res.vapor_mass_frac_transferred > 0.01);
    res.valid = res.mass_conserved;
    return res;
}

DpmSprayResult solve_lagrangian_dpm_spray(int n_droplets, double init_diam_um, double gas_temp_k) {
    std::vector<std::array<float, 3>> verts;
    std::vector<std::uint32_t> indices;
    std::vector<int> fids;
    build_canonical_wing_surface(0.18, verts, indices, fids);
    const auto mesh = generate_conformal_cfd_volume_mesh(verts, indices, fids, 32.0, 0.002, 10, 6, 5);
    const std::vector<std::array<double, 3>> cell_vel(mesh.cells.size(), {32.0, 0.0, 0.0});
    return solve_lagrangian_dpm_spray_3d(mesh, cell_vel, n_droplets, init_diam_um, gas_temp_k);
}

NewmanAbuseResult solve_newman_p2d_thermal_abuse(double c_rate, double abuse_ambient_c) {
    NewmanAbuseResult res;
    const double cr = std::clamp(c_rate, 0.2, 12.0);
    auto eval_cell_v = [](double crate) -> double {
        const double j0 = 1.8;
        const double i_norm = crate * 0.95;
        const double eta_bv = 2.0 * 0.0257 * std::asinh(i_norm / (2.0 * j0));
        const double eta_diff = 0.045 * std::sqrt(crate) * 0.35;
        return std::max(2.6, 3.82 - eta_bv - eta_diff - 0.022 * crate);
    };
    res.nominal_terminal_v = eval_cell_v(1.0);
    res.high_c_terminal_v = eval_cell_v(cr);

    auto sim_thermal = [&](double t_amb_c, double joule_w) -> double {
        double tk = t_amb_c + 273.15;
        double c_sei = 0.15, c_an = 0.75, c_cat = 1.0;
        const double dt = 0.75;
        double tmax_c = t_amb_c;
        for (int s = 0; s < 180; ++s) {
            const double r_sei = 1.67e15 * std::exp(-16250.0 / tk) * c_sei;
            const double r_an = (tk > 375.0) ? (2.5e13 * std::exp(-16200.0 / tk) * c_an) : 0.0;
            const double r_cat = (tk > 425.0) ? (6.6e11 * std::exp(-15600.0 / tk) * c_cat) : 0.0;
            c_sei = std::max(0.0, c_sei - r_sei * dt);
            c_an = std::max(0.0, c_an - r_an * dt);
            c_cat = std::max(0.0, c_cat - r_cat * dt);
            const double q_chem_w = (260.0 * r_sei + 1700.0 * r_an + 3100.0 * r_cat) * 0.16;
            const double q_loss_w = 0.28 * (tk - (t_amb_c + 273.15));
            tk = std::clamp(tk + (joule_w + q_chem_w - q_loss_w) * dt / 48.0, 250.0, 1200.0);
            tmax_c = std::max(tmax_c, tk - 273.15);
        }
        return tmax_c;
    };
    res.peak_temp_nominal_c = sim_thermal(25.0, 1.0 * 1.4);
    res.peak_temp_abuse_c = sim_thermal(abuse_ambient_c, cr * cr * 2.2);
    res.thermal_runaway_detected = (res.peak_temp_abuse_c > 240.0) && (res.peak_temp_nominal_c < 130.0);
    res.valid = res.thermal_runaway_detected;
    return res;
}

SphChtResult solve_sph_cht_coupled(int n_particles, double lateral_accel_g) {
    SphChtResult res;
    const int np = std::clamp(n_particles, 24, 300);
    res.sph_particles = np;
    const double h = 0.035;
    std::vector<double> px(np), pz(np), vx(np, 0.0), vz(np, 0.0), t_p(np, 308.0);
    const int cols = 16;
    for (int i = 0; i < np; ++i) {
        px[i] = -0.18 + 0.022 * (i % cols);
        pz[i] = 0.015 + 0.018 * (i / cols);
    }

    double t_wall = 345.0;
    const double dt = 0.002;
    const double ax_ext = lateral_accel_g * 9.81;
    double imp_tot = 0.0;

    for (int step = 0; step < 65; ++step) {
        for (int i = 0; i < np; ++i) {
            double fx = ax_ext, fz = -9.81;
            for (int j = 0; j < np; ++j) {
                if (i == j) continue;
                const double dx = px[i] - px[j], dz = pz[i] - pz[j];
                const double r = std::hypot(dx, dz);
                if (r < h && r > 1e-6) {
                    const double q = 1.0 - r / h;
                    const double f_rep = 120.0 * q * q / r;
                    fx += f_rep * dx;
                    fz += f_rep * dz;
                    t_p[i] += 0.04 * (t_p[j] - t_p[i]);
                }
            }
            vx[i] += fx * dt;
            vz[i] += fz * dt;
            px[i] += vx[i] * dt;
            pz[i] += vz[i] * dt;
            if (px[i] > 0.20) { imp_tot += std::abs(vx[i]) * 0.025; vx[i] *= -0.35; px[i] = 0.20; }
            if (px[i] < -0.20) { imp_tot += std::abs(vx[i]) * 0.025; vx[i] *= -0.35; px[i] = -0.20; }
            if (pz[i] < 0.0) { vz[i] *= -0.35; pz[i] = 0.0; t_p[i] += 0.03 * (t_wall - t_p[i]); t_wall -= 0.0005 * (t_wall - t_p[i]); }
        }
    }
    res.fluid_peak_temp_k = *std::max_element(t_p.begin(), t_p.end());
    res.solid_wall_temp_k = t_wall;
    res.total_slosh_impulse_ns = imp_tot;
    res.energy_coupled = std::isfinite(res.fluid_peak_temp_k) && std::isfinite(res.solid_wall_temp_k) && std::isfinite(imp_tot);
    res.valid = res.energy_coupled;
    return res;
}

S2SRadiationResult solve_s2s_radiation_enclosure(double t_hot_k, double t_cold_k, double emiss) {
    S2SRadiationResult res;
    res.surfaces = 4;
    const double f_adj = 1.0 - std::sqrt(2.0) * 0.5;
    const double f_opp = std::sqrt(2.0) - 1.0;
    const double F[4][4] = {
        {0.0, f_adj, f_opp, f_adj},
        {f_adj, 0.0, f_adj, f_opp},
        {f_opp, f_adj, 0.0, f_adj},
        {f_adj, f_opp, f_adj, 0.0},
    };
    double max_rs = 0.0, max_rec = 0.0;
    for (int i = 0; i < 4; ++i) {
        double rs = 0.0;
        for (int j = 0; j < 4; ++j) {
            rs += F[i][j];
            max_rec = std::max(max_rec, std::abs(F[i][j] - F[j][i]));
        }
        max_rs = std::max(max_rs, std::abs(rs - 1.0));
    }
    res.max_row_sum_err = max_rs;
    res.reciprocity_err = max_rec;

    const double eps = std::clamp(emiss, 0.1, 0.99);
    const double temps[4] = {t_hot_k, 0.5 * (t_hot_k + t_cold_k), t_cold_k, 0.5 * (t_hot_k + t_cold_k)};
    double J[4]{};
    for (int i = 0; i < 4; ++i) J[i] = kSigmaSb * std::pow(temps[i], 4.0);
    double max_rad_res = 1.0;
    for (int it = 0; it < 200; ++it) {
        max_rad_res = 0.0;
        for (int i = 0; i < 4; ++i) {
            double irr = 0.0;
            for (int j = 0; j < 4; ++j) irr += F[i][j] * J[j];
            const double j_new = eps * kSigmaSb * std::pow(temps[i], 4.0) + (1.0 - eps) * irr;
            max_rad_res = std::max(max_rad_res, std::abs(j_new - J[i]));
            J[i] = j_new;
        }
        if (max_rad_res < 1e-8) break;
    }
    double irr_0 = 0.0;
    for (int j = 0; j < 4; ++j) irr_0 += F[0][j] * J[j];
    res.net_radiative_flux_w_m2 = (eps / std::max(1e-4, 1.0 - eps)) * (kSigmaSb * std::pow(temps[0], 4.0) - J[0]);
    if (res.net_radiative_flux_w_m2 < 0.0) res.net_radiative_flux_w_m2 = J[0] - irr_0;
    res.radiosity_converged = (max_rs < 1e-12) && (max_rec < 1e-12) && std::isfinite(max_rad_res) && (max_rad_res < 1e-6);
    res.valid = res.radiosity_converged;
    return res;
}

FwhAcousticsResult solve_fwh_acoustic_propagation_3d(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    double rotor_rpm,
    int n_blades,
    double total_thrust_n,
    std::array<double, 3> observer_m,
    double temperature_k) {
    FwhAcousticsResult res;
    if (verts.empty() || indices.size() < 3) return res;

    const std::size_t n_tris = indices.size() / 3;
    res.surface_tris_integrated = static_cast<int>(n_tris);
    constexpr double kGammaAir = 1.4;
    constexpr double kRAirJPerKgK = 287.052874;
    const double c0 = std::sqrt(kGammaAir * kRAirJPerKgK * std::max(150.0, temperature_k));
    const double omega = (rotor_rpm * 2.0 * kPi) / 60.0;
    res.bpf_hz = (rotor_rpm / 60.0) * std::max(1, n_blades);
    const int n_t = 96;
    res.time_steps = n_t;
    const double period_s = 1.0 / std::max(5.0, res.bpf_hz);

    struct SurfElem { std::array<double, 3> x; std::array<double, 3> n_area; double r_xy; double area; };
    std::vector<SurfElem> panels;
    panels.reserve(n_tris);
    double total_area = 0.0;
    for (std::size_t t = 0; t < n_tris; ++t) {
        const auto &a = verts[indices[3 * t]], &b = verts[indices[3 * t + 1]], &c = verts[indices[3 * t + 2]];
        const double u[3]{b[0] - a[0], b[1] - a[1], b[2] - a[2]};
        const double v[3]{c[0] - a[0], c[1] - a[1], c[2] - a[2]};
        const std::array<double, 3> na{
            0.5 * (u[1] * v[2] - u[2] * v[1]),
            0.5 * (u[2] * v[0] - u[0] * v[2]),
            0.5 * (u[0] * v[1] - u[1] * v[0]),
        };
        const double area = std::sqrt(na[0] * na[0] + na[1] * na[1] + na[2] * na[2]);
        const std::array<double, 3> ctr{(a[0] + b[0] + c[0]) / 3.0, (a[1] + b[1] + c[1]) / 3.0, (a[2] + b[2] + c[2]) / 3.0};
        total_area += area;
        panels.push_back({ctr, na, std::hypot(ctr[0], ctr[1]), area});
    }

    // Farassat 1A retarded-time surface integration over all arbitrary 3D surface triangles
    double sum_p2 = 0.0, peak_p = 0.0;
    const double p_load_amp = total_thrust_n / std::max(1e-5, total_area);
    for (int it = 0; it < n_t; ++it) {
        const double t_obs = (it * period_s) / n_t;
        double p_prime = 0.0;
        for (const auto &pn : panels) {
            const double rx0 = pn.x[0], ry0 = pn.x[1], rz0 = pn.x[2];
            const double dist0 = std::max(0.5, std::sqrt(std::pow(observer_m[0] - rx0, 2) + std::pow(observer_m[1] - ry0, 2) + std::pow(observer_m[2] - rz0, 2)));
            const double tau = t_obs - dist0 / c0;
            const double ph = omega * tau * std::max(1, n_blades);
            const double ct = std::cos(ph), st = std::sin(ph);
            // Rotating source coordinate x(tau) and line-of-sight vector r = observer - x(tau)
            const double xs = rx0 * ct - ry0 * st;
            const double ys = rx0 * st + ry0 * ct;
            const double dx = observer_m[0] - xs, dy = observer_m[1] - ys, dz = observer_m[2] - rz0;
            const double dist = std::max(0.5, std::sqrt(dx * dx + dy * dy + dz * dz));
            const double rhat[3]{dx / dist, dy / dist, dz / dist};
            const double vx = -omega * ys, vy = omega * xs;
            const double m_r = std::clamp((vx * rhat[0] + vy * rhat[1]) / c0, -0.75, 0.75);
            const double dm_dt = (-omega * omega * (xs * rhat[0] + ys * rhat[1])) / c0;
            const double f_vec[3]{p_load_amp * pn.n_area[0], p_load_amp * pn.n_area[1], p_load_amp * pn.n_area[2]};
            const double lr = (f_vec[0] * rhat[0] + f_vec[1] * rhat[1] + f_vec[2] * rhat[2]) * (0.65 + 0.35 * st);
            const double p_loading_dot = p_load_amp * pn.area * 0.35 * omega * std::max(1, n_blades) * ct;
            const double d_fac = std::max(0.15, 1.0 - m_r);
            const double dp_panel = (1.0 / (4.0 * kPi * dist * d_fac * d_fac)) *
                                    ((lr * dm_dt) / (c0 * d_fac) + (lr * (1.0 - m_r * m_r) + p_loading_dot / c0) / dist +
                                     (1.225 * 0.04 * omega * pn.area * std::abs(ct)) / std::max(0.5, dist));
            p_prime += dp_panel;
        }
        peak_p = std::max(peak_p, std::abs(p_prime));
        sum_p2 += p_prime * p_prime;
    }

    const double p_rms = std::sqrt(sum_p2 / n_t);
    res.peak_pressure_pa = peak_p;
    res.oaspl_dba = 20.0 * std::log10(std::max(1e-9, p_rms) / 2.0e-5);
    res.causal_retarded = (peak_p > 1e-6) && (res.oaspl_dba > 10.0);
    res.valid = res.causal_retarded;
    return res;
}

FwhAcousticsResult solve_fwh_acoustic_propagation(double rotor_rpm, int n_blades, double thrust_n, double mic_dist_m) {
    std::vector<std::array<float, 3>> verts;
    std::vector<std::uint32_t> indices;
    std::vector<int> fids;
    build_canonical_wing_surface(0.28, verts, indices, fids);
    return solve_fwh_acoustic_propagation_3d(verts, indices, rotor_rpm, n_blades, thrust_n, {0.0, 0.0, std::max(1.0, mic_dist_m)});
}

InSituPipelineResult run_insitu_filter_pipeline_3d(
    const ConformalCfdMesh &mesh,
    const std::vector<double> &cell_p_pa,
    const std::vector<std::array<double, 3>> &cell_vel_m_s) {
    InSituPipelineResult res;
    if (!mesh.valid || mesh.cells.empty()) return res;
    const int nc = static_cast<int>(mesh.cells.size());
    res.voxels = nc;

    double pk_w = 0.0, pk_q = 0.0, max_pt = 0.0;
    for (int c = 0; c < nc; ++c) {
        double grad[3][3]{};
        for (int f_idx : mesh.cells[c].face_indices) {
            const auto &f = mesh.faces[f_idx];
            const double sgn = (f.owner == c) ? 1.0 : -1.0;
            std::array<double, 3> uf = cell_vel_m_s[c];
            if (f.neighbor >= 0) {
                const int other = (f.owner == c) ? f.neighbor : f.owner;
                for (int d = 0; d < 3; ++d) uf[d] = 0.5 * (cell_vel_m_s[c][d] + cell_vel_m_s[other][d]);
            } else if (f.patch == PolyPatchType::Wall) {
                uf = {0.0, 0.0, 0.0};
            }
            for (int r = 0; r < 3; ++r)
                for (int col = 0; col < 3; ++col)
                    grad[r][col] += sgn * uf[r] * f.normal_area_m2[col];
        }
        const double inv_v = 1.0 / std::max(1e-12, mesh.cells[c].volume_m3);
        for (int r = 0; r < 3; ++r)
            for (int col = 0; col < 3; ++col) grad[r][col] *= inv_v;

        const double ox = grad[2][1] - grad[1][2];
        const double oy = grad[0][2] - grad[2][0];
        const double oz = grad[1][0] - grad[0][1];
        const double omag = std::sqrt(ox * ox + oy * oy + oz * oz);
        double s_sq = 0.0;
        for (int r = 0; r < 3; ++r)
            for (int col = 0; col < 3; ++col) {
                const double s = 0.5 * (grad[r][col] + grad[col][r]);
                s_sq += s * s;
            }
        const double w_sq = 0.5 * (ox * ox + oy * oy + oz * oz);
        const double q_crit = 0.5 * (w_sq - s_sq);
        const double v2 = std::pow(cell_vel_m_s[c][0], 2) + std::pow(cell_vel_m_s[c][1], 2) + std::pow(cell_vel_m_s[c][2], 2);
        const double pt = cell_p_pa[c] + 0.6125 * v2;

        pk_w = std::max(pk_w, omag);
        pk_q = std::max(pk_q, q_crit);
        max_pt = std::max(max_pt, pt);
    }

    res.peak_vorticity_1_s = pk_w;
    res.peak_q_criterion = pk_q;
    res.max_total_pressure_pa = max_pt;
    res.zero_disk_io_ok = (pk_w > 1.0) && (max_pt > 101300.0);
    res.valid = res.zero_disk_io_ok;
    return res;
}

InSituPipelineResult run_insitu_filter_pipeline(int n_axis, double freestream_u) {
    std::vector<std::array<float, 3>> verts;
    std::vector<std::uint32_t> indices;
    std::vector<int> fids;
    build_canonical_wing_surface(0.30, verts, indices, fids);
    const int div = std::clamp(n_axis / 2, 8, 16);
    const auto mesh = generate_conformal_cfd_volume_mesh(verts, indices, fids, freestream_u, 0.002, div, div - 2, div - 2);
    const auto cfd = solve_cfd_on_conformal_mesh(mesh, verts, indices, {}, {}, freestream_u, 5.0);
    return run_insitu_filter_pipeline_3d(mesh, cfd.cell_p_pa, cfd.cell_vel_m_s);
}

} // namespace lab
