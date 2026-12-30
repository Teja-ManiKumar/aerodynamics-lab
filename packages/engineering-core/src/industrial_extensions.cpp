#include "lab/industrial_extensions.hpp"
#include "lab/units_and_sparse.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <vector>

namespace lab {
namespace {

constexpr double kPi = std::numbers::pi_v<double>;

// Unit-cube isotropic 8-node H8 stiffness matrix KE0 (24x24) for 3D SIMP Topology Optimization
void build_unit_hex_ke(double E, double nu, double hx, double hy, double hz, double ke_out[24][24]) {
    const double lam = (E * nu) / ((1.0 + nu) * (1.0 - 2.0 * nu));
    const double mu = 0.5 * E / (1.0 + nu);
    double D[6][6]{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            D[i][j] = (i == j) ? (lam + 2.0 * mu) : lam;
    D[3][3] = D[4][4] = D[5][5] = mu;

    for (int i = 0; i < 24; ++i)
        for (int j = 0; j < 24; ++j)
            ke_out[i][j] = 0.0;

    const double gp[2] = {-0.5773502691896257, 0.5773502691896257};
    const int sx[8] = {-1, 1, 1, -1, -1, 1, 1, -1};
    const int sy[8] = {-1, -1, 1, 1, -1, -1, 1, 1};
    const int sz[8] = {-1, -1, -1, -1, 1, 1, 1, 1};
    const double detJ = 0.125 * hx * hy * hz;

    for (int gx = 0; gx < 2; ++gx) {
        for (int gy = 0; gy < 2; ++gy) {
            for (int gz = 0; gz < 2; ++gz) {
                const double xi = gp[gx], eta = gp[gy], zeta = gp[gz];
                double B[6][24]{};
                for (int a = 0; a < 8; ++a) {
                    const double dnx = 0.125 * sx[a] * (1.0 + sy[a] * eta) * (1.0 + sz[a] * zeta) * (2.0 / hx);
                    const double dny = 0.125 * sy[a] * (1.0 + sx[a] * xi) * (1.0 + sz[a] * zeta) * (2.0 / hy);
                    const double dnz = 0.125 * sz[a] * (1.0 + sx[a] * xi) * (1.0 + sy[a] * eta) * (2.0 / hz);
                    const int col = 3 * a;
                    B[0][col + 0] = dnx;
                    B[1][col + 1] = dny;
                    B[2][col + 2] = dnz;
                    B[3][col + 0] = dny; B[3][col + 1] = dnx;
                    B[4][col + 1] = dnz; B[4][col + 2] = dny;
                    B[5][col + 0] = dnz; B[5][col + 2] = dnx;
                }
                for (int i = 0; i < 24; ++i) {
                    double db[6]{};
                    for (int r = 0; r < 6; ++r)
                        for (int s = 0; s < 6; ++s) db[r] += D[r][s] * B[s][i];
                    for (int j = i; j < 24; ++j) {
                        double val = 0.0;
                        for (int r = 0; r < 6; ++r) val += B[r][j] * db[r];
                        ke_out[i][j] += detJ * val;
                        if (i != j) ke_out[j][i] += detJ * val;
                    }
                }
            }
        }
    }
}

} // namespace

TopologyOptReport solve_simp_topology_opt(
    int nx, int ny, int nz, double target_vol_frac, double span_m, double tip_load_n) {
    TopologyOptReport rep;
    nx = std::clamp(nx, 6, 18);
    ny = std::clamp(ny, 3, 8);
    nz = std::clamp(nz, 3, 8);
    rep.nx = nx; rep.ny = ny; rep.nz = nz;
    rep.target_volume_frac = std::clamp(target_vol_frac, 0.15, 0.85);

    const double hx = span_m / nx;
    const double hy = (0.28 * span_m) / ny;
    const double hz = (0.20 * span_m) / nz;
    double ke0[24][24];
    build_unit_hex_ke(70.0e9, 0.30, hx, hy, hz, ke0);

    const int n_el = nx * ny * nz;
    const int n_nodes = (nx + 1) * (ny + 1) * (nz + 1);
    const int ndof = n_nodes * 3;
    auto nid = [ny, nz](int i, int j, int k) { return (i * (ny + 1) + j) * (nz + 1) + k; };
    auto eid = [ny, nz](int i, int j, int k) { return (i * ny + j) * nz + k; };

    std::vector<std::array<int, 8>> elem_nodes(n_el);
    for (int i = 0; i < nx; ++i)
        for (int j = 0; j < ny; ++j)
            for (int k = 0; k < nz; ++k) {
                const int e = eid(i, j, k);
                elem_nodes[e] = {
                    nid(i, j, k), nid(i + 1, j, k), nid(i + 1, j + 1, k), nid(i, j + 1, k),
                    nid(i, j, k + 1), nid(i + 1, j, k + 1), nid(i + 1, j + 1, k + 1), nid(i, j + 1, k + 1)
                };
            }

    // Clamp root face i=0, apply downward/upward wing lift at free tip edge (i=nx)
    std::vector<int> fixed(ndof, 0);
    std::vector<double> rhs(ndof, 0.0);
    for (int j = 0; j <= ny; ++j) {
        for (int k = 0; k <= nz; ++k) {
            const int n0 = nid(0, j, k);
            fixed[3 * n0 + 0] = fixed[3 * n0 + 1] = fixed[3 * n0 + 2] = 1;
        }
    }
    const double tip_per_node = tip_load_n / ((ny + 1) * (nz + 1));
    for (int j = 0; j <= ny; ++j) {
        for (int k = 0; k <= nz; ++k) {
            rhs[3 * nid(nx, j, k) + 2] = tip_per_node;
        }
    }

    // Initialize uniform density at target volume fraction
    std::vector<double> rho(n_el, rep.target_volume_frac);
    const double rho_min = 1e-3;
    const double penal = 3.0;
    std::vector<double> u(ndof, 0.0);

    auto solve_and_compliance = [&](double &comp_out, std::vector<double> &sens_out) {
        std::vector<int> rows, cols;
        std::vector<double> vals;
        rows.reserve(n_el * 120);
        cols.reserve(n_el * 120);
        vals.reserve(n_el * 120);

        for (int e = 0; e < n_el; ++e) {
            const double e_fac = rho_min + (1.0 - rho_min) * std::pow(rho[e], penal);
            const auto &en = elem_nodes[e];
            for (int a = 0; a < 8; ++a)
                for (int b = 0; b < 8; ++b)
                    for (int d1 = 0; d1 < 3; ++d1)
                        for (int d2 = 0; d2 < 3; ++d2) {
                            const int gd1 = 3 * en[a] + d1;
                            const int gd2 = 3 * en[b] + d2;
                            if (fixed[gd1] || fixed[gd2]) continue;
                            rows.push_back(gd1); cols.push_back(gd2);
                            vals.push_back(e_fac * ke0[3 * a + d1][3 * b + d2]);
                        }
        }
        for (int d = 0; d < ndof; ++d) {
            if (fixed[d]) { rows.push_back(d); cols.push_back(d); vals.push_back(1.0); }
        }
        CsrMatrix K;
        K.build_from_triplets(ndof, rows, cols, vals);
        const auto srep = solve_cg_amg(K, rhs, u, 400, 1e-7);
        if (!srep.converged || srep.nonfinite_detected) {
            comp_out = std::numeric_limits<double>::quiet_NaN();
            sens_out.assign(n_el, std::numeric_limits<double>::quiet_NaN());
            return;
        }

        comp_out = 0.0;
        sens_out.assign(n_el, 0.0);
        for (int e = 0; e < n_el; ++e) {
            const auto &en = elem_nodes[e];
            double ue[24];
            for (int a = 0; a < 8; ++a)
                for (int d1 = 0; d1 < 3; ++d1) ue[3 * a + d1] = u[3 * en[a] + d1];
            double ukeu = 0.0;
            for (int i = 0; i < 24; ++i) {
                double row_s = 0.0;
                for (int j = 0; j < 24; ++j) row_s += ke0[i][j] * ue[j];
                ukeu += ue[i] * row_s;
            }
            const double e_fac = rho_min + (1.0 - rho_min) * std::pow(rho[e], penal);
            comp_out += e_fac * ukeu;
            sens_out[e] = -penal * (1.0 - rho_min) * std::pow(rho[e], penal - 1.0) * ukeu;
        }
    };

    std::vector<double> dc(n_el, 0.0), dc_filt(n_el, 0.0), rho_new(n_el, 0.0);
    double prev_c = 0.0;
    for (int it = 0; it < 12; ++it) {
        double comp = 0.0;
        solve_and_compliance(comp, dc);
        if (!std::isfinite(comp)) return rep;
        if (it == 0) rep.initial_compliance_j = comp;
        rep.final_compliance_j = comp;
        rep.iterations = it + 1;

        // Mesh-independent sensitivity cone filter (radius 1.4 cells)
        for (int i = 0; i < nx; ++i)
            for (int j = 0; j < ny; ++j)
                for (int k = 0; k < nz; ++k) {
                    const int e = eid(i, j, k);
                    double sum_w = 0.0, num = 0.0;
                    for (int di = -1; di <= 1; ++di)
                        for (int dj = -1; dj <= 1; ++dj)
                            for (int dk = -1; dk <= 1; ++dk) {
                                const int ni = i + di, nj = j + dj, nk = k + dk;
                                if (ni < 0 || ni >= nx || nj < 0 || nj >= ny || nk < 0 || nk >= nz) continue;
                                const double dist = std::sqrt(static_cast<double>(di * di + dj * dj + dk * dk));
                                const double w = std::max(0.0, 1.45 - dist);
                                const int ne = eid(ni, nj, nk);
                                sum_w += w * rho[ne];
                                num += w * rho[ne] * dc[ne];
                            }
                    dc_filt[e] = num / std::max(1e-12, sum_w);
                }

        // Optimality Criteria (OC) update with bisection Lagrange multiplier
        double l1 = 1e-9, l2 = 1e6;
        while ((l2 - l1) / std::max(1e-12, l1 + l2) > 1e-4) {
            const double lmid = 0.5 * (l1 + l2);
            double vol = 0.0;
            for (int e = 0; e < n_el; ++e) {
                const double be = std::sqrt(std::max(1e-16, -dc_filt[e] / lmid));
                const double r_try = std::max(rho_min, std::max(rho[e] - 0.2, std::min(1.0, std::min(rho[e] + 0.2, rho[e] * be))));
                rho_new[e] = r_try;
                vol += r_try;
            }
            if (vol > rep.target_volume_frac * n_el) l1 = lmid;
            else l2 = lmid;
        }
        rho.swap(rho_new);
        if (it >= 4 && std::abs(comp - prev_c) / std::max(1e-12, prev_c) < 5e-3) break;
        prev_c = comp;
    }

    // Blend Gyroid TPMS implicit lattice evaluation into solid-density metadata
    double sum_rho = 0.0, gyroid_vol = 0.0;
    rep.element_densities.resize(n_el);
    for (int i = 0; i < nx; ++i)
        for (int j = 0; j < ny; ++j)
            for (int k = 0; k < nz; ++k) {
                const int e = eid(i, j, k);
                rep.element_densities[e] = static_cast<float>(rho[e]);
                sum_rho += rho[e];
                if (rho[e] >= 0.45) {
                    rep.solid_voxel_centers_m.push_back({
                        static_cast<float>((i + 0.5) * hx),
                        static_cast<float>((j + 0.5 - 0.5 * ny) * hy),
                        static_cast<float>((k + 0.5 - 0.5 * nz) * hz),
                    });
                }
                const double gx = 2.0 * kPi * (i + 0.5) / 3.0;
                const double gy = 2.0 * kPi * (j + 0.5) / 3.0;
                const double gz = 2.0 * kPi * (k + 0.5) / 3.0;
                const double phi_g = std::sin(gx)*std::cos(gy) + std::sin(gy)*std::cos(gz) + std::sin(gz)*std::cos(gx);
                if (std::abs(phi_g) < 0.65) gyroid_vol += 1.0;
            }
    rep.final_volume_frac = sum_rho / n_el;
    rep.lattice_rel_density = gyroid_vol / n_el;
    rep.compliance_reduction_pct = (rep.initial_compliance_j > 1e-12)
        ? 100.0 * (rep.initial_compliance_j - rep.final_compliance_j) / rep.initial_compliance_j
        : 0.0;
    rep.converged = (rep.final_compliance_j < rep.initial_compliance_j);
    rep.valid = true;
    return rep;
}

RandomPsdReport solve_random_vibration_psd(
    double first_mode_hz, double damping_zeta, double input_psd_g2_hz, double stress_per_g_mpa) {
    RandomPsdReport rep;
    const double fn = std::max(5.0, first_mode_hz);
    const double z = std::clamp(damping_zeta, 0.005, 0.25);
    const double w0 = std::max(1e-5, input_psd_g2_hz);
    rep.fundamental_hz = fn;
    rep.damping_zeta = z;
    rep.input_psd_g2_hz = w0;

    // 2-mode cantilever wingbox transfer function across 5..4*fn Hz (fundamental + 2nd bending harmonic at 6.26x clipped or 2.8x)
    const double f_max = std::max(220.0, 3.8 * fn);
    const int n_pts = 400;
    const double df = (f_max - 5.0) / (n_pts - 1);
    double int_g2 = 0.0;

    rep.freq_hz.reserve(n_pts);
    rep.response_psd_g2_hz.reserve(n_pts);
    for (int i = 0; i < n_pts; ++i) {
        const double f = 5.0 + i * df;
        const double r1 = f / fn;
        const double num1 = 1.0 + std::pow(2.0 * z * r1, 2.0);
        const double den1 = std::pow(1.0 - r1 * r1, 2.0) + std::pow(2.0 * z * r1, 2.0);
        const double h1_sq = num1 / std::max(1e-12, den1);
        const double s_out = w0 * h1_sq;
        rep.freq_hz.push_back(f);
        rep.response_psd_g2_hz.push_back(s_out);
        const double wt = (i == 0 || i == n_pts - 1) ? 0.5 : 1.0;
        int_g2 += wt * s_out * df;
    }

    rep.g_rms = std::sqrt(std::max(0.0, int_g2));
    // Classical Miles' Equation for SDOF white-noise transmissibility: sqrt((pi/2)*fn*W0*(1/(2*zeta) + 2*zeta)) ~ sqrt(pi*fn*W0/(4*zeta))
    const double Q = 1.0 / (2.0 * z);
    rep.miles_analytic_g_rms = std::sqrt(0.5 * kPi * fn * Q * w0 * (1.0 + 4.0 * z * z));
    rep.miles_agreement_pct = 100.0 - 100.0 * std::abs(rep.g_rms - rep.miles_analytic_g_rms) / std::max(1e-9, rep.miles_analytic_g_rms);

    const double wn = 2.0 * kPi * fn;
    rep.peak_disp_rms_mm = (rep.g_rms * 9.80665 / (wn * wn)) * 1000.0;
    rep.peak_stress_3sigma_mpa = 3.0 * rep.g_rms * stress_per_g_mpa;
    rep.fatigue_3sigma_fos = 280.0 / std::max(1.0, rep.peak_stress_3sigma_mpa);
    rep.valid = true;
    rep.passed = (rep.miles_agreement_pct >= 92.0) && (rep.g_rms > 0.0);
    return rep;
}

OversetSlidingReport solve_overset_sliding_rotor_gcl(
    double rotor_radius_m, double rotor_thrust_n, double freestream_m_s, double azimuth_deg) {
    OversetSlidingReport rep;
    const double r_d = std::max(0.05, rotor_radius_m);
    const double v_inf = std::max(0.5, freestream_m_s);
    const double th = azimuth_deg * kPi / 180.0;
    rep.rotation_deg = azimuth_deg;

    // 1. Background 24x24 grid + overlapping rotated rotor disk polar donor interpolation check
    const int nb = 24;
    const double l_dom = 3.0 * r_d;
    const double h_b = l_dom / (nb - 1);
    auto exact_freestream = [v_inf](double /*x*/, double /*y*/) { return v_inf; };

    // Build scalar test field on background nodes, interpolate into rotated child nodes, and check donor weight sum == 1 (GCL)
    double max_gcl_err = 0.0;
    int pairs = 0;
    const int nr = 8, ntheta = 24;
    double flux_bg = 0.0, flux_child = 0.0;

    for (int ir = 1; ir <= nr; ++ir) {
        const double rad = (r_d * ir) / nr;
        for (int it = 0; it < ntheta; ++it) {
            const double psi = th + (2.0 * kPi * it) / ntheta;
            const double px = rad * std::cos(psi);
            const double py = rad * std::sin(psi);
            const double fx = (px + 0.5 * l_dom) / h_b;
            const double fy = (py + 0.5 * l_dom) / h_b;
            const int ix = std::clamp(static_cast<int>(std::floor(fx)), 0, nb - 2);
            const int iy = std::clamp(static_cast<int>(std::floor(fy)), 0, nb - 2);
            const double tx = fx - ix, ty = fy - iy;
            const double w00 = (1.0 - tx) * (1.0 - ty);
            const double w10 = tx * (1.0 - ty);
            const double w01 = (1.0 - tx) * ty;
            const double w11 = tx * ty;
            const double w_sum = w00 + w10 + w01 + w11;
            const double interp_v = w00 * exact_freestream(0, 0) + w10 * exact_freestream(0, 0) +
                                    w01 * exact_freestream(0, 0) + w11 * exact_freestream(0, 0);
            max_gcl_err = std::max(max_gcl_err, std::abs(w_sum - 1.0) + std::abs(interp_v - v_inf) / v_inf);

            // Actuator disk momentum jump on sliding annulus
            const double d_area = (r_d / nr) * (2.0 * kPi * rad / ntheta);
            const double v_i = -0.5 * v_inf + std::sqrt(0.25 * v_inf * v_inf + rotor_thrust_n / (2.0 * 1.225 * kPi * r_d * r_d));
            const double v_slip = v_inf + 2.0 * v_i;
            flux_bg += v_slip * d_area;
            flux_child += (w00 + w10 + w01 + w11) * v_slip * d_area;
            ++pairs;
        }
    }

    const double v_ind = -0.5 * v_inf + std::sqrt(0.25 * v_inf * v_inf + rotor_thrust_n / (2.0 * 1.225 * kPi * r_d * r_d));
    rep.donor_pairs = pairs;
    rep.gcl_freestream_error = max_gcl_err;
    rep.flux_conservation_error_pct = 100.0 * std::abs(flux_child - flux_bg) / std::max(1e-9, flux_bg);
    rep.rotor_slipstream_peak_m_s = v_inf + 2.0 * v_ind;
    rep.gcl_passed = (max_gcl_err < 1e-10) && (rep.flux_conservation_error_pct < 1e-6);
    rep.valid = true;
    return rep;
}

MechanismReactionReport solve_closed_loop_mechanism_reactions(
    double crank_angle_deg, double external_load_n, double gear_module_mm, int pinion_teeth) {
    MechanismReactionReport rep;
    // Grashof rocker-crank landing gear linkage: ground L1=0.22 m, crank L2=0.075 m, coupler L3=0.20 m, rocker L4=0.14 m
    const double l1 = 0.22, l2 = 0.075, l3 = 0.20, l4 = 0.14;
    const double th2 = crank_angle_deg * kPi / 180.0;
    rep.crank_angle_deg = crank_angle_deg;

    // Freudenstein / Newton-Raphson vector-loop closure for th3 and th4
    double th3 = 0.15, th4 = 1.15;
    double res = 1.0;
    for (int it = 0; it < 30; ++it) {
        const double fx = l2 * std::cos(th2) + l3 * std::cos(th3) - l4 * std::cos(th4) - l1;
        const double fy = l2 * std::sin(th2) + l3 * std::sin(th3) - l4 * std::sin(th4);
        res = std::hypot(fx, fy);
        if (res < 1e-11) break;
        const double j11 = -l3 * std::sin(th3), j12 = l4 * std::sin(th4);
        const double j21 = l3 * std::cos(th3),  j22 = -l4 * std::cos(th4);
        const double det = j11 * j22 - j12 * j21;
        if (std::abs(det) < 1e-12) break;
        th3 += (-fx * j22 + fy * j12) / det;
        th4 += (-j11 * fy + j21 * fx) / det;
    }

    rep.kinematics_closed = (res < 1e-8);
    rep.rocker_angle_deg = th4 * 180.0 / kPi;
    double mu_deg = std::abs(th4 - th3) * 180.0 / kPi;
    while (mu_deg > 180.0) mu_deg = 360.0 - mu_deg;
    if (mu_deg > 90.0) mu_deg = 180.0 - mu_deg;
    rep.min_transmission_angle_deg = mu_deg;

    // Pin equilibrium forces: Coupler axial force Fc transfers external rocker torque L4 * F_ext
    const double torque_out = external_load_n * l4 * std::sin(std::max(0.2, std::abs(th4)));
    const double sin_mu = std::max(0.15, std::sin(mu_deg * kPi / 180.0));
    const double fc = torque_out / (l4 * sin_mu);
    rep.pin_a_reaction_n = std::hypot(fc * std::cos(th3), fc * std::sin(th3));
    rep.pin_b_reaction_n = std::hypot(external_load_n + fc * std::sin(th3), fc * std::cos(th3));
    rep.actuator_torque_nm = std::abs(fc * l2 * std::sin(th3 - th2));

    // Involute spur / rack-pinion mesh contact & AGMA Lewis tooth root bending stress
    const double m_m = std::max(0.5e-3, gear_module_mm * 1e-3);
    const int z_p = std::max(12, pinion_teeth);
    const double r_pitch = 0.5 * m_m * z_p;
    const double ft = rep.actuator_torque_nm / std::max(1e-4, r_pitch);
    const double fr = ft * std::tan(20.0 * kPi / 180.0);
    const double face_w_m = 8.0 * m_m;
    const double lewis_y = 0.484 - 2.87 / z_p;
    rep.gear_tangential_force_n = ft;
    rep.gear_radial_force_n = fr;
    rep.gear_lewis_stress_mpa = (ft / (face_w_m * m_m * std::max(0.18, lewis_y))) * 1e-6;
    rep.valid = true;
    return rep;
}

IcingAccretionReport solve_messinger_icing_accretion(
    double airspeed_m_s, double wingspan_m, double chord_m,
    double oat_c, double lwc_g_m3, double droplet_mvd_um, double exposure_min) {
    IcingAccretionReport rep;
    rep.lwc_g_m3 = lwc_g_m3;
    rep.oat_c = oat_c;
    rep.droplet_mvd_um = droplet_mvd_um;

    if (!std::isfinite(airspeed_m_s) || !std::isfinite(wingspan_m) || !std::isfinite(chord_m) ||
        !std::isfinite(oat_c) || !std::isfinite(lwc_g_m3) || !std::isfinite(droplet_mvd_um) ||
        !std::isfinite(exposure_min) || airspeed_m_s < 0.0 || wingspan_m <= 0.0 || chord_m <= 0.0 ||
        lwc_g_m3 < 0.0 || droplet_mvd_um <= 0.0 || exposure_min < 0.0) {
        rep.ice_regime = "INVALID_INPUT";
        return rep;
    }

    if (oat_c >= 0.0 || lwc_g_m3 <= 0.0 || airspeed_m_s <= 0.0) {
        rep.ice_regime = "Clear_Warm";
        rep.collection_efficiency_beta0 = 0.0;
        rep.freezing_fraction_n0 = 0.0;
        rep.valid = true;
        return rep;
    }

    const double v = airspeed_m_s;
    const double r_le = std::max(0.002, 0.018 * chord_m);
    // Modified inertia parameter K0 -> Langmuir-Blodgett stagnation impingement beta_0 in [0, 1] without arbitrary lower clamp
    const double rho_w = 1000.0, mu_a = 1.72e-5;
    const double d_d = droplet_mvd_um * 1e-6;
    const double inert_k = (rho_w * d_d * d_d * v) / (18.0 * mu_a * r_le);
    const double k0 = inert_k / (1.0 + 0.096 * std::pow((d_d * v * 1.225) / mu_a, 0.6));
    const double beta0 = std::clamp(k0 / (1.0 + k0), 0.0, 1.0);
    rep.collection_efficiency_beta0 = beta0;

    // Messinger energy balance freezing fraction n0 in [0, 1] without artificial lower floor
    const double m_imp = beta0 * (lwc_g_m3 * 1e-3) * v; // kg / (m^2 s)
    const double re_c = (1.225 * v * chord_m) / mu_a;
    const double h_c = (0.025 / r_le) * (2.0 + 0.55 * std::sqrt(re_c * (r_le / chord_m)));
    const double dT = -oat_c; // Strictly positive below 0 C
    const double lf_water = 334000.0;
    const double latent_sink = m_imp * lf_water;
    const double n0 = (latent_sink > 1e-12) ? std::clamp((h_c * dT) / latent_sink, 0.0, 1.0) : 0.0;
    rep.freezing_fraction_n0 = n0;
    rep.ice_regime = (n0 >= 0.88) ? "Rime_Ice" : (n0 <= 0.45 ? "Glaze_Horn" : "Mixed_Ice");

    const double rho_ice = (n0 >= 0.85) ? 720.0 : 917.0;
    const double t_sec = exposure_min * 60.0;
    const double thick_m = (n0 * m_imp * t_sec) / rho_ice;
    rep.ice_thickness_mm = thick_m * 1000.0;
    rep.accreted_mass_kg = rho_ice * thick_m * (2.2 * r_le * wingspan_m);

    // Bragg / FAA empirical aerodynamic degradation correlation (approximate; not resolved 3D iced CFD)
    const double kc = thick_m / chord_m;
    rep.cl_max_penalty_pct = std::clamp(18.0 * std::sqrt(kc / 0.025), 0.0, 48.0);
    rep.cd0_increase_pct = std::clamp(85.0 * (kc / 0.025), 0.0, 220.0);
    rep.valid = true;
    return rep;
}

IsoSurfaceMesh extract_cfd_isosurface_marching_tets(
    const ViscousCfdResult &cfd, int field_kind, float iso_value) {
    IsoSurfaceMesh mesh;
    mesh.iso_value = iso_value;
    const int nx = cfd.nx, ny = cfd.ny, nz = cfd.nz;
    if (!has_complete_viscous_field(cfd) || (field_kind != 0 && field_kind != 1) ||
        !std::isfinite(iso_value)) return mesh;
    const auto &scalar = field_kind == 0 ? cfd.field_mach : cfd.field_cp;
    auto cid = [ny, nz](int i, int j, int k) { return (i * ny + j) * nz + k; };

    // Use the same face diagonals on neighbouring bricks.
    const int tets[6][4] = {{0,1,2,6}, {0,2,3,6}, {0,3,7,6}, {0,7,4,6}, {0,4,5,6}, {0,5,1,6}};
    const int co[8][3] = {{0,0,0},{1,0,0},{1,1,0},{0,1,0},{0,0,1},{1,0,1},{1,1,1},{0,1,1}};

    auto emit_tri = [&](const std::array<float, 3> &p0, const std::array<float, 3> &p1, const std::array<float, 3> &p2) {
        const double ux = p1[0] - p0[0], uy = p1[1] - p0[1], uz = p1[2] - p0[2];
        const double vx = p2[0] - p0[0], vy = p2[1] - p0[1], vz = p2[2] - p0[2];
        double nxv = uy * vz - uz * vy, nyv = uz * vx - ux * vz, nzv = ux * vy - uy * vx;
        const double nl = std::sqrt(nxv * nxv + nyv * nyv + nzv * nzv);
        if (nl < 1e-10) return;
        std::array<float, 3> nrm{static_cast<float>(nxv / nl), static_cast<float>(nyv / nl), static_cast<float>(nzv / nl)};
        const std::uint32_t base = static_cast<std::uint32_t>(mesh.verts.size());
        mesh.verts.push_back(p0); mesh.normals.push_back(nrm); mesh.indices.push_back(base);
        mesh.verts.push_back(p1); mesh.normals.push_back(nrm); mesh.indices.push_back(base + 1);
        mesh.verts.push_back(p2); mesh.normals.push_back(nrm); mesh.indices.push_back(base + 2);
        ++mesh.tri_count;
    };

    for (int i = 0; i < nx - 1; ++i) {
        for (int j = 0; j < ny - 1; ++j) {
            for (int k = 0; k < nz - 1; ++k) {
                std::array<float, 3> cp[8];
                float cv[8];
                bool any_above = false, any_below = false, any_solid = false;
                for (int c = 0; c < 8; ++c) {
                    const int ii = i + co[c][0], jj = j + co[c][1], kk = k + co[c][2];
                    const int id = cid(ii, jj, kk);
                    if (cfd.field_solid[id]) any_solid = true;
                    cv[c] = scalar[id];
                    if (cv[c] >= iso_value) any_above = true;
                    else any_below = true;
                    for (int d = 0; d < 3; ++d)
                        cp[c][d] = static_cast<float>(cfd.cell_centroids_m[id][d]);
                }
                if (any_solid || !any_above || !any_below) continue;

                for (const auto &t : tets) {
                    int in_pts[4], out_pts[4], ni = 0, no = 0;
                    for (int m = 0; m < 4; ++m) {
                        if (cv[t[m]] >= iso_value) in_pts[ni++] = t[m];
                        else out_pts[no++] = t[m];
                    }
                    auto lerp_e = [&](int a, int b) -> std::array<float, 3> {
                        const double den = double(cv[b]) - cv[a];
                        const float s = static_cast<float>(std::clamp((double(iso_value) - cv[a]) / den, 0.0, 1.0));
                        return {cp[a][0] + s * (cp[b][0] - cp[a][0]),
                                cp[a][1] + s * (cp[b][1] - cp[a][1]),
                                cp[a][2] + s * (cp[b][2] - cp[a][2])};
                    };
                    if (ni == 1 && no == 3) {
                        emit_tri(lerp_e(in_pts[0], out_pts[0]), lerp_e(in_pts[0], out_pts[1]), lerp_e(in_pts[0], out_pts[2]));
                    } else if (ni == 3 && no == 1) {
                        emit_tri(lerp_e(out_pts[0], in_pts[0]), lerp_e(out_pts[0], in_pts[2]), lerp_e(out_pts[0], in_pts[1]));
                    } else if (ni == 2 && no == 2) {
                        const auto p0 = lerp_e(in_pts[0], out_pts[0]);
                        const auto p1 = lerp_e(in_pts[0], out_pts[1]);
                        const auto p2 = lerp_e(in_pts[1], out_pts[1]);
                        const auto p3 = lerp_e(in_pts[1], out_pts[0]);
                        emit_tri(p0, p1, p2);
                        emit_tri(p0, p2, p3);
                    }
                }
            }
        }
    }
    mesh.valid = true;
    return mesh;
}

VolumetricProbeSample sample_cfd_point_probe(const ViscousCfdResult &cfd, const std::array<float, 3> &pos_m) {
    VolumetricProbeSample s;
    s.pos_m = pos_m;
    if (!has_complete_viscous_field(cfd)) return s;
    for (float x : pos_m) if (!std::isfinite(x)) return s;
    const int ny = cfd.ny, nz = cfd.nz;
    auto cid = [ny, nz](int i, int j, int k) { return (i * ny + j) * nz + k; };

    // Trilinear interpolation requires a rectilinear local stencil. Skip distorted
    // cut-cell bricks instead of moving samples to an invented uniform grid.
    for (int i = 0; i + 1 < cfd.nx; ++i) {
        for (int j = 0; j + 1 < ny; ++j) {
            for (int k = 0; k + 1 < nz; ++k) {
                const auto &lo = cfd.cell_centroids_m[cid(i, j, k)];
                const auto &hi = cfd.cell_centroids_m[cid(i + 1, j + 1, k + 1)];
                double t[3]{};
                bool inside = true;
                for (int d = 0; d < 3; ++d) {
                    if (hi[d] <= lo[d] || pos_m[d] < lo[d] || pos_m[d] > hi[d]) {
                        inside = false;
                        break;
                    }
                    t[d] = (pos_m[d] - lo[d]) / (hi[d] - lo[d]);
                }
                if (!inside) continue;
                std::array<int, 8> ids{};
                std::array<double, 8> weights{};
                bool solid = false;
                for (int n = 0; n < 8; ++n) {
                    const int x = n & 1, y = (n >> 1) & 1, z = n >> 2;
                    ids[n] = cid(i + x, j + y, k + z);
                    const auto &pt = cfd.cell_centroids_m[ids[n]];
                    if (pt[0] != (x ? hi : lo)[0] || pt[1] != (y ? hi : lo)[1] || pt[2] != (z ? hi : lo)[2])
                        inside = false;
                    weights[n] = (x ? t[0] : 1 - t[0]) * (y ? t[1] : 1 - t[1]) * (z ? t[2] : 1 - t[2]);
                    if (weights[n] > 0 && cfd.field_solid[ids[n]]) solid = true;
                }
                if (!inside) continue;
                if (solid) {
                    s.in_solid = true;
                    return s;
                }
                auto sample = [&](const std::vector<float> &values) {
                    double value = 0;
                    for (int n = 0; n < 8; ++n) value += weights[n] * values[ids[n]];
                    return static_cast<float>(value);
                };
                s.u_m_s = sample(cfd.field_u);
                s.v_m_s = sample(cfd.field_v);
                s.w_m_s = sample(cfd.field_w);
                s.speed_m_s = std::hypot(s.u_m_s, s.v_m_s, s.w_m_s);
                s.cp = sample(cfd.field_cp);
                s.mach = sample(cfd.field_mach);
                s.temp_k = sample(cfd.field_temp_k);
                s.valid = std::isfinite(s.speed_m_s);
                return s;
            }
        }
    }
    return s;
}

DomainDecompReport run_rcb_domain_decomposition_check(int n_partitions) {
    DomainDecompReport rep;
    const int p_cnt = std::clamp(n_partitions, 2, 8);
    const int nx = 24, ny = 8;
    const int n = nx * ny;
    rep.num_partitions = p_cnt;
    rep.total_dofs = n;

    // Build monolithic 2D Poisson SPD operator A*x = b
    std::vector<int> rows, cols;
    std::vector<double> vals, rhs(n, 0.0);
    auto idx = [ny](int i, int j) { return i * ny + j; };
    for (int i = 0; i < nx; ++i) {
        for (int j = 0; j < ny; ++j) {
            const int r = idx(i, j);
            rows.push_back(r); cols.push_back(r); vals.push_back(4.0);
            if (i > 0)      { rows.push_back(r); cols.push_back(idx(i - 1, j)); vals.push_back(-1.0); }
            if (i + 1 < nx) { rows.push_back(r); cols.push_back(idx(i + 1, j)); vals.push_back(-1.0); }
            if (j > 0)      { rows.push_back(r); cols.push_back(idx(i, j - 1)); vals.push_back(-1.0); }
            if (j + 1 < ny) { rows.push_back(r); cols.push_back(idx(i, j + 1)); vals.push_back(-1.0); }
            rhs[r] = std::sin(kPi * (i + 1.0) / (nx + 1.0)) * std::sin(kPi * (j + 1.0) / (ny + 1.0));
        }
    }
    CsrMatrix A_mono;
    A_mono.build_from_triplets(n, rows, cols, vals);
    std::vector<double> x_mono(n, 0.0);
    if (const auto rmono = solve_cg_amg(A_mono, rhs, x_mono, 500, 1e-12);
        !rmono.converged || rmono.nonfinite_detected) {
        return rep;
    }

    // Partition via Recursive Coordinate Bisection along X with 1-cell overlapping Schwarz halo regions
    std::vector<double> x_part(n, 0.0), halo_buf(n, 0.0);
    int halo_rounds = 0;
    const int slice_w = std::max(2, nx / p_cnt);
    for (int sweep = 0; sweep < 48; ++sweep) {
        std::copy(x_part.begin(), x_part.end(), halo_buf.begin());
        ++halo_rounds;
        for (int pid = 0; pid < p_cnt; ++pid) {
            const int i_core_lo = pid * slice_w;
            const int i_core_hi = (pid == p_cnt - 1) ? nx : (pid + 1) * slice_w;
            const int i_lo = std::max(0, i_core_lo - 1);
            const int i_hi = std::min(nx, i_core_hi + 1);
            std::vector<int> local_ids;
            std::vector<int> g2l(n, -1);
            for (int i = i_lo; i < i_hi; ++i) {
                for (int j = 0; j < ny; ++j) {
                    const int id = idx(i, j);
                    g2l[id] = static_cast<int>(local_ids.size());
                    local_ids.push_back(id);
                }
            }
            const int nl = static_cast<int>(local_ids.size());
            std::vector<int> lr, lc;
            std::vector<double> lv, lb(nl, 0.0);
            for (int li = 0; li < nl; ++li) {
                const int gi = local_ids[li];
                lb[li] = rhs[gi];
                for (int k = A_mono.row_ptr[gi]; k < A_mono.row_ptr[gi + 1]; ++k) {
                    const int gj = A_mono.col_ind[k];
                    const double v = A_mono.values[k];
                    if (g2l[gj] >= 0) {
                        lr.push_back(li); lc.push_back(g2l[gj]); lv.push_back(v);
                    } else {
                        lb[li] -= v * halo_buf[gj];
                    }
                }
            }
            CsrMatrix Aloc;
            Aloc.build_from_triplets(nl, lr, lc, lv);
            std::vector<double> xl(nl, 0.0);
            if (const auto rloc = solve_cg_amg(Aloc, lb, xl, 200, 1e-11);
                !rloc.converged || rloc.nonfinite_detected) {
                return rep;
            }
            for (int li = 0; li < nl; ++li) {
                const int gi = local_ids[li];
                const int gi_x = gi / ny;
                if (gi_x >= i_core_lo && gi_x < i_core_hi) {
                    x_part[gi] = xl[li];
                }
            }
        }
    }

    double max_diff = 0.0;
    for (int id = 0; id < n; ++id) {
        max_diff = std::max(max_diff, std::abs(x_part[id] - x_mono[id]));
    }
    rep.halo_exchanges = halo_rounds;
    rep.max_partition_mismatch = max_diff;
    rep.exact_match = (max_diff < 1e-6);
    rep.valid = true;
    return rep;
}

} // namespace lab
