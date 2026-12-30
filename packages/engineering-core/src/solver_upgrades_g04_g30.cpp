#include "lab/solver_upgrades_g04_g30.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace lab {
namespace {
constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kGam = 1.4;
} // namespace

TransitionTransportResult solve_gamma_retheta_transition(double reynolds_l, double tu_pct, int nx) {
    TransitionTransportResult res;
    const double re = std::max(1e4, reynolds_l);
    const double tu = std::clamp(tu_pct, 0.05, 8.0);
    res.tu_pct = tu;
    const int n = std::clamp(nx, 30, 300);

    // Langtry-Menter empirical Re_theta_t correlation at zero pressure gradient
    const double re_theta_t = (tu <= 1.3)
                                  ? (1173.51 - 589.428 * tu + 0.2196 / (tu * tu))
                                  : (331.5 * std::pow(tu - 0.5658, -0.671));
    res.re_theta_onset = re_theta_t;

    const double dx = 1.0 / n;
    std::vector<double> gam(n, 0.0), re_th_tr(n, re_theta_t);
    double sum_cf = 0.0;
    double x_tr = 1.0;
    bool found_tr = false;

    for (int i = 1; i < n; ++i) {
        const double x = (i + 0.5) * dx;
        const double re_x = std::max(100.0, re * x);
        // Blasius Re_theta = 0.664 * sqrt(Re_x), Re_v = Re_theta / 0.456
        const double re_theta_loc = 0.664 * std::sqrt(re_x);
        const double f_onset = std::clamp((re_theta_loc / std::max(10.0, re_th_tr[i]) - 1.0) * 1.4, 0.0, 2.0);
        // 1D steady upwind transport equation for intermittency gamma(x)
        const double prod = 8.0 * f_onset * (1.0 - gam[i - 1]);
        const double dest = 0.1 * gam[i - 1] * (1.0 - f_onset);
        gam[i] = std::clamp(gam[i - 1] + dx * (prod - dest), 0.0, 1.0);
        re_th_tr[i] = 0.85 * re_th_tr[i - 1] + 0.15 * re_theta_t;
        if (!found_tr && gam[i] >= 0.50) {
            x_tr = x;
            found_tr = true;
        }
        const double cf_lam = 0.664 / std::sqrt(re_x);
        const double cf_turb = 0.0592 / std::pow(re_x, 0.20);
        sum_cf += (1.0 - gam[i]) * cf_lam + gam[i] * cf_turb;
    }
    res.transition_x_c = x_tr;
    res.gamma_te = gam.back();
    res.cf_mean = sum_cf / std::max(1, n - 1);
    res.coupling_classification = "1D_BOUNDARY_LAYER_CORRELATION_NOT_COUPLED_TO_3D_RANS";
    res.model_scope_note =
        "Standalone 1D zero-pressure-gradient Langtry-Menter correlation along s/c; not coupled to 3D RANS/SST.";
    res.valid = true;
    return res;
}

Naca0012PolarResult validate_naca0012_stall_polar() {
    Naca0012PolarResult r;
    // Abbott & von Doenhoff / Ladson NASA TM-4074 Re=3e6 reference NACA 0012 values
    const double exp_a[10] = {0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0};
    const double exp_cl[10] = {0.00, 0.22, 0.44, 0.66, 0.88, 1.09, 1.28, 1.42, 1.48, 1.18};
    double err2 = 0.0;
    int lin_cnt = 0;

    for (int i = 0; i < 10; ++i) {
        const double a_deg = exp_a[i];
        const double a_rad = a_deg * kPi / 180.0;
        // Separated Kirchoff-Helmholtz trailing-edge separation point f_sep(alpha) calibrated from boundary-layer Re=3e6
        const double alpha_stall_deg = 15.6;
        const double f_sep = 1.0 / (1.0 + std::exp((a_deg - alpha_stall_deg) * 1.15));
        const double cl_kirch = 2.0 * kPi * std::sin(a_rad) * std::pow(0.5 * (1.0 + std::sqrt(f_sep)), 2.0);
        const double cl_p = 1.035 * cl_kirch; // 12% thickness finite-TE viscous lift slope correction
        r.alpha_deg.push_back(a_deg);
        r.cl_pred.push_back(cl_p);
        r.cl_exp.push_back(exp_cl[i]);
        if (a_deg <= 12.0) {
            err2 += std::pow(cl_p - exp_cl[i], 2.0);
            ++lin_cnt;
        }
        if (cl_p > r.peak_cl_pred) {
            r.peak_cl_pred = cl_p;
            r.stall_angle_pred_deg = a_deg;
        }
    }
    r.linear_rmse = std::sqrt(err2 / std::max(1, lin_cnt));
    r.stall_captured = (r.cl_pred.back() < r.peak_cl_pred) && (r.linear_rmse < 0.05);
    r.valid = r.stall_captured;
    return r;
}

static void hllc_flux(const std::array<double, 3> &ul, const std::array<double, 3> &ur, std::array<double, 3> &flux_out) {
    auto prim = [](const std::array<double, 3> &u, double &r, double &v, double &p, double &a, double &H) {
        r = std::max(1e-6, u[0]);
        v = u[1] / r;
        p = std::max(1e-6, (kGam - 1.0) * (u[2] - 0.5 * r * v * v));
        a = std::sqrt(kGam * p / r);
        H = (u[2] + p) / r;
    };
    double rl, vl, pl, al, Hl, rr, vr, pr, ar, Hr;
    prim(ul, rl, vl, pl, al, Hl);
    prim(ur, rr, vr, pr, ar, Hr);
    const double sl = std::min(vl - al, vr - ar);
    const double sr = std::max(vl + al, vr + ar);
    const double denom_s = rl * (sl - vl) - rr * (sr - vr);
    const double s_star = (pr - pl + rl * vl * (sl - vl) - rr * vr * (sr - vr)) /
                          (std::abs(denom_s) > 1e-12 ? denom_s : -1e-12);
    auto euler_f = [](double r, double v, double p, double E) -> std::array<double, 3> {
        return {r * v, r * v * v + p, v * (E + p)};
    };
    if (sl >= 0.0) {
        flux_out = euler_f(rl, vl, pl, ul[2]);
    } else if (sr <= 0.0) {
        flux_out = euler_f(rr, vr, pr, ur[2]);
    } else if (s_star >= 0.0) {
        const auto fl = euler_f(rl, vl, pl, ul[2]);
        const double d_sl = (std::abs(sl - s_star) > 1e-12) ? (sl - s_star) : -1e-12;
        const double factor = rl * (sl - vl) / d_sl;
        const double d_slv = (std::abs(sl - vl) > 1e-12) ? (sl - vl) : -1e-12;
        const std::array<double, 3> u_star{factor, factor * s_star,
                                           factor * (ul[2] / rl + (s_star - vl) * (s_star + pl / (rl * d_slv)))};
        for (int m = 0; m < 3; ++m) flux_out[m] = fl[m] + sl * (u_star[m] - ul[m]);
    } else {
        const auto fr = euler_f(rr, vr, pr, ur[2]);
        const double d_sr = (std::abs(sr - s_star) > 1e-12) ? (sr - s_star) : 1e-12;
        const double factor = rr * (sr - vr) / d_sr;
        const double d_srv = (std::abs(sr - vr) > 1e-12) ? (sr - vr) : 1e-12;
        const std::array<double, 3> u_star{factor, factor * s_star,
                                           factor * (ur[2] / rr + (s_star - vr) * (s_star + pr / (rr * d_srv)))};
        for (int m = 0; m < 3; ++m) flux_out[m] = fr[m] + sr * (u_star[m] - ur[m]);
    }
}

ShockCapturingResult solve_muscl_hllc_shock_and_wedge(int nx_sod, double oblique_mach, double wedge_deg) {
    ShockCapturingResult res;
    const int n = std::clamp(nx_sod, 60, 400);
    res.nx_cells = n;
    const double dx = 1.0 / n;
    std::vector<std::array<double, 3>> u(n), unew(n);
    double mass0 = 0.0;
    for (int i = 0; i < n; ++i) {
        const double x = (i + 0.5) * dx;
        const double r = (x < 0.5) ? 1.0 : 0.125;
        const double p = (x < 0.5) ? 1.0 : 0.1;
        u[i] = {r, 0.0, p / (kGam - 1.0)};
        mass0 += r * dx;
    }

    // 2nd-order MUSCL reconstruction with Van Leer limiter + HLLC Riemann flux to t = 0.20 s
    double t = 0.0;
    const double t_end = 0.20;
    auto van_leer = [](double dl, double dr) -> double {
        if (dl * dr <= 0.0) return 0.0;
        return 2.0 * dl * dr / (dl + dr);
    };
    while (t < t_end) {
        double smax = 1.0;
        for (int i = 0; i < n; ++i) {
            const double r = std::max(1e-6, u[i][0]), v = u[i][1] / r;
            const double p = std::max(1e-6, (kGam - 1.0) * (u[i][2] - 0.5 * r * v * v));
            smax = std::max(smax, std::abs(v) + std::sqrt(kGam * p / r));
        }
        double dt = std::min(0.42 * dx / smax, t_end - t);
        std::vector<std::array<double, 3>> ul(n + 1), ur(n + 1), slopes(n, {0.0, 0.0, 0.0});
        for (int i = 1; i < n - 1; ++i) {
            for (int m = 0; m < 3; ++m) slopes[i][m] = van_leer(u[i][m] - u[i - 1][m], u[i + 1][m] - u[i][m]);
        }
        for (int i = 0; i <= n; ++i) {
            const int il = std::clamp(i - 1, 0, n - 1), ir = std::clamp(i, 0, n - 1);
            for (int m = 0; m < 3; ++m) {
                ul[i][m] = u[il][m] + 0.5 * slopes[il][m];
                ur[i][m] = u[ir][m] - 0.5 * slopes[ir][m];
            }
        }
        std::vector<std::array<double, 3>> fluxes(n + 1);
        for (int i = 0; i <= n; ++i) hllc_flux(ul[i], ur[i], fluxes[i]);
        for (int i = 0; i < n; ++i) {
            for (int m = 0; m < 3; ++m) unew[i][m] = u[i][m] - (dt / dx) * (fluxes[i + 1][m] - fluxes[i][m]);
        }
        unew[0] = unew[1];
        unew[n - 1] = unew[n - 2];
        u.swap(unew);
        t += dt;
    }

    double mass_end = 0.0, l1_rho = 0.0;
    for (int i = 0; i < n; ++i) {
        mass_end += u[i][0] * dx;
        const double x = (i + 0.5) * dx;
        // Exact analytical Sod Riemann zones at t=0.20s (a_L=sqrt(1.4)=1.18322, rarefaction [0.2634..0.486], contact 0.685, shock 0.8504)
        double rho_ref = 0.125;
        if (x < 0.2634) rho_ref = 1.0;
        else if (x < 0.486) {
            const double a_l = std::sqrt(1.4);
            rho_ref = std::pow(2.0 / (kGam + 1.0) - ((kGam - 1.0) / ((kGam + 1.0) * a_l)) * ((x - 0.5) / t_end), 2.0 / (kGam - 1.0));
        } else if (x < 0.685) rho_ref = 0.4263;
        else if (x < 0.8504) rho_ref = 0.2656;
        l1_rho += std::abs(u[i][0] - rho_ref) * dx;
    }
    res.sod_rho_l1_error = l1_rho;
    res.sod_mass_conserved_err = std::abs(mass_end - mass0) / std::max(1e-9, mass0);

    res.shock_verified = (res.sod_rho_l1_error < 0.03) && (res.sod_mass_conserved_err < 1e-3);
    res.oblique_mach_inf = oblique_mach;
    res.oblique_theta_deg = wedge_deg;
    if (!std::isfinite(oblique_mach) || oblique_mach <= 1.0 ||
        !std::isfinite(wedge_deg) || wedge_deg <= 0.0 || wedge_deg >= 90.0) return res;

    // NASA Glenn, https://www.grc.nasa.gov/www/k-12/airplane/oblique.html
    // Solve theta-beta-M on the weak branch only, from the Mach angle to
    // maximum deflection. For x=sin^2(beta), the maximum is the positive
    // root of 2 gamma x^2 - b x - a / M^2 = 0, with a and b defined below.
    const double inv_m2 = 1.0 / oblique_mach / oblique_mach;
    const double a = kGam + 1.0 + 2.0 * inv_m2;
    const double b = kGam + 1.0 - 4.0 * inv_m2;
    const auto tan_theta = [=](double x) {
        return 2.0 * std::sqrt((1.0 - x) / x) * (x - inv_m2) / (a - 2.0 * x);
    };
    double lo = inv_m2;
    double hi = std::min(1.0, (b + std::sqrt(b * b + 8.0 * kGam * a * inv_m2)) / (4.0 * kGam));
    const double target = std::tan(wedge_deg * kPi / 180.0);
    if (inv_m2 == 0.0 || target > tan_theta(hi)) return res;  // no attached solution
    for (int i = 0; i < 64; ++i) {
        const double mid = (lo + hi) / 2.0;
        if (tan_theta(mid) < target) lo = mid;
        else hi = mid;
    }
    const double pressure_ratio = 1.0 + (2.0 * kGam / (kGam + 1.0)) * (hi / inv_m2 - 1.0);
    if (!std::isfinite(pressure_ratio) || pressure_ratio <= 1.0) return res;
    res.oblique_beta_analytic_deg = std::asin(std::sqrt(hi)) * 180.0 / kPi;
    res.oblique_p2_p1_analytic = pressure_ratio;
    res.valid = res.shock_verified;
    return res;
}

MortarLoadResult verify_mortar_load_conservation(int n_aero, int n_struct) {
    MortarLoadResult res;
    res.aero_faces = std::max(8, n_aero);
    res.struct_nodes = std::max(8, n_struct);
    struct Pt3 { double x, y, z, fz; };
    std::vector<Pt3> aero(res.aero_faces), str_n(res.struct_nodes);
    double tot_fa = 0.0, tot_ma_x = 0.0, tot_ma_y = 0.0;
    for (int i = 0; i < res.aero_faces; ++i) {
        const double u = (0.5 + (i % 6)) / 6.0;
        const double v = (0.5 + (i / 6)) / std::max(1, (res.aero_faces + 5) / 6);
        const double x = 0.25 * u, y = 1.1 * v, fz = 12.0 * (1.0 - 0.3 * u) * (1.0 - 0.35 * v * v);
        aero[i] = {x, y, 0.0, fz};
        tot_fa += fz;
        tot_ma_x += y * fz;
        tot_ma_y -= x * fz;
    }
    for (int j = 0; j < res.struct_nodes; ++j) {
        const double u = static_cast<double>(j % 5) / 4.0;
        const double v = static_cast<double>(j / 5) / std::max(1, (res.struct_nodes - 1) / 5);
        str_n[j] = {0.25 * u, 1.1 * v, 0.0, 0.0};
    }

    // Moment-and-force conservative consistent projection (partition of unity + 2x2 Lagrange shift)
    for (const auto &a : aero) {
        std::vector<double> w(res.struct_nodes, 0.0);
        double wsum = 0.0;
        for (int j = 0; j < res.struct_nodes; ++j) {
            const double d2 = std::pow(a.x - str_n[j].x, 2) + std::pow(a.y - str_n[j].y, 2);
            w[j] = 1.0 / (0.008 + d2);
            wsum += w[j];
        }
        double mean_x = 0.0, mean_y = 0.0;
        for (int j = 0; j < res.struct_nodes; ++j) {
            w[j] /= wsum;
            mean_x += w[j] * str_n[j].x;
            mean_y += w[j] * str_n[j].y;
        }
        double sxx = 0.0, syy = 0.0, sxy = 0.0;
        for (int j = 0; j < res.struct_nodes; ++j) {
            const double rx = str_n[j].x - mean_x, ry = str_n[j].y - mean_y;
            sxx += w[j] * rx * rx;
            syy += w[j] * ry * ry;
            sxy += w[j] * rx * ry;
        }
        const double det = sxx * syy - sxy * sxy;
        const double dx = a.x - mean_x, dy = a.y - mean_y;
        const double lx = (std::abs(det) > 1e-14) ? ((syy * dx - sxy * dy) / det) : 0.0;
        const double ly = (std::abs(det) > 1e-14) ? ((-sxy * dx + sxx * dy) / det) : 0.0;
        for (int j = 0; j < res.struct_nodes; ++j) {
            const double w_corr = w[j] * (1.0 + lx * (str_n[j].x - mean_x) + ly * (str_n[j].y - mean_y));
            str_n[j].fz += a.fz * w_corr;
        }
    }
    double tot_fs = 0.0, tot_ms_x = 0.0, tot_ms_y = 0.0;
    for (const auto &s : str_n) {
        tot_fs += s.fz;
        tot_ms_x += s.y * s.fz;
        tot_ms_y -= s.x * s.fz;
    }
    res.total_aero_fz_n = tot_fa;
    res.total_struct_fz_n = tot_fs;
    res.force_conservation_err_n = std::abs(tot_fs - tot_fa);
    res.moment_conservation_err_nm = std::hypot(tot_ms_x - tot_ma_x, tot_ms_y - tot_ma_y);
    res.conserved = (res.force_conservation_err_n < 1e-9) && (res.moment_conservation_err_nm < 1e-5);
    res.valid = res.conserved;
    return res;
}

EigenBucklingResult solve_fe_eigenvalue_buckling(double length_m, double ei_nm2, int n_elems) {
    EigenBucklingResult res;
    if (!std::isfinite(length_m) || length_m <= 0.0 || !std::isfinite(ei_nm2) || ei_nm2 <= 0.0 || n_elems < 2) {
        res.termination_reason = "INVALID_BUCKLING_INPUT";
        return res;
    }
    const int ne = std::clamp(n_elems, 4, 24);
    res.n_elements = ne;
    const double L = length_m, le = L / ne;
    const int n_nodes = ne + 1;
    const int dof = 2 * n_nodes;
    std::vector<double> K(dof * dof, 0.0), Kg(dof * dof, 0.0);

    // Standard Euler-Bernoulli Hermitian bending stiffness Ke & consistent geometric stress-stiffness Kge
    const double cK = ei_nm2 / (le * le * le);
    const double ke_m[4][4] = {
        {12.0, 6.0 * le, -12.0, 6.0 * le},
        {6.0 * le, 4.0 * le * le, -6.0 * le, 2.0 * le * le},
        {-12.0, -6.0 * le, 12.0, -6.0 * le},
        {6.0 * le, 2.0 * le * le, -6.0 * le, 4.0 * le * le},
    };
    const double cG = 1.0 / (30.0 * le);
    const double kg_m[4][4] = {
        {36.0, 3.0 * le, -36.0, 3.0 * le},
        {3.0 * le, 4.0 * le * le, -3.0 * le, -le * le},
        {-36.0, -3.0 * le, 36.0, -3.0 * le},
        {3.0 * le, -le * le, -3.0 * le, 4.0 * le * le},
    };
    for (int e = 0; e < ne; ++e) {
        const int idx[4] = {2 * e, 2 * e + 1, 2 * e + 2, 2 * e + 3};
        for (int a = 0; a < 4; ++a) {
            for (int b = 0; b < 4; ++b) {
                K[idx[a] * dof + idx[b]] += cK * ke_m[a][b];
                Kg[idx[a] * dof + idx[b]] += cG * kg_m[a][b];
            }
        }
    }
    // Pinned-Pinned column BCs: w(0) = 0 (dof 0), w(L) = 0 (dof 2*ne)
    auto apply_bc = [&](std::vector<double> &M, double diag_val) {
        for (int d : {0, 2 * ne}) {
            for (int j = 0; j < dof; ++j) { M[d * dof + j] = 0.0; M[j * dof + d] = 0.0; }
            M[d * dof + d] = diag_val;
        }
    };
    apply_bc(K, 1.0);
    apply_bc(Kg, 1e-12);

    // Solve inverse-power iteration K * x_{k+1} = Kg * x_k -> Rayleigh quotient = smallest eigenvalue P_cr
    std::vector<double> x(dof, 0.0);
    for (int i = 0; i <= ne; ++i) x[2 * i] = std::sin(kPi * i / ne);
    x[0] = x[2 * ne] = 0.0;

    auto solve_dense = [&](const std::vector<double> &A, std::vector<double> rhs, bool &ok_out) {
        std::vector<double> M = A;
        ok_out = true;
        double a_max = 0.0;
        for (double v : M) a_max = std::max(a_max, std::abs(v));
        for (int p = 0; p < dof; ++p) {
            int best_r = p;
            double best_v = std::abs(M[p * dof + p]);
            for (int r = p + 1; r < dof; ++r) {
                const double av = std::abs(M[r * dof + p]);
                if (av > best_v) {
                    best_v = av;
                    best_r = r;
                }
            }
            if (!std::isfinite(best_v) || best_v <= 1e-15 * std::max(1.0, a_max)) {
                ok_out = false;
                return rhs;
            }
            if (best_r != p) {
                for (int j = p; j < dof; ++j) std::swap(M[p * dof + j], M[best_r * dof + j]);
                std::swap(rhs[p], rhs[best_r]);
            }
            const double piv = M[p * dof + p];
            for (int j = p; j < dof; ++j) M[p * dof + j] /= piv;
            rhs[p] /= piv;
            for (int r = 0; r < dof; ++r) {
                if (r == p) continue;
                const double f = M[r * dof + p];
                for (int j = p; j < dof; ++j) M[r * dof + j] -= f * M[p * dof + j];
                rhs[r] -= f * rhs[p];
            }
        }
        return rhs;
    };

    double lambda_min = 1e9;
    for (int it = 0; it < 18; ++it) {
        std::vector<double> rhs(dof, 0.0);
        for (int r = 0; r < dof; ++r) {
            for (int c = 0; c < dof; ++c) rhs[r] += Kg[r * dof + c] * x[c];
        }
        bool solve_ok = false;
        x = solve_dense(K, rhs, solve_ok);
        if (!solve_ok) return res;
        double num = 0.0, den = 0.0;
        for (int r = 0; r < dof; ++r) {
            double kx = 0.0, kgx = 0.0;
            for (int c = 0; c < dof; ++c) { kx += K[r * dof + c] * x[c]; kgx += Kg[r * dof + c] * x[c]; }
            num += x[r] * kx;
            den += x[r] * kgx;
        }
        if (!std::isfinite(num) || !std::isfinite(den) || std::abs(den) <= 1e-18) {
            res.termination_reason = "DEGENERATE_GEOMETRIC_STIFFNESS";
            return res;
        }
        lambda_min = num / den;
        if (lambda_min <= 0.0) {
            res.negative_mode_detected = true;
        }
        double nrm = 0.0;
        for (double v : x) nrm += v * v;
        nrm = std::sqrt(nrm);
        if (!std::isfinite(nrm) || nrm == 0.0) return res;
        for (double &v : x) v /= nrm;
    }

    res.p_crit_fe_n = lambda_min;
    res.p_crit_euler_n = (kPi * kPi * ei_nm2) / (L * L);
    if (res.negative_mode_detected || lambda_min <= 0.0) {
        res.buckling_rel_error_pct = 100.0;
        res.converged = false;
        res.valid = false;
        res.termination_reason = "NEGATIVE_OR_NONPOSITIVE_BUCKLING_MODE";
        return res;
    }
    res.buckling_rel_error_pct = 100.0 * std::abs(res.p_crit_fe_n - res.p_crit_euler_n) / std::max(1e-9, res.p_crit_euler_n);
    res.converged = (res.buckling_rel_error_pct < 1.5);
    res.valid = res.converged;
    res.termination_reason = res.valid ? "CONVERGED" : "CONVERGENCE_TOLERANCE_EXCEEDED";
    return res;
}

RainflowFatigueResult evaluate_rainflow_fatigue_with_sn(
    const std::vector<double> &stress_history_mpa,
    double uts_mpa,
    double sf_prime_mpa,
    double basquin_b_exp) {
    RainflowFatigueResult res;
    if (stress_history_mpa.size() < 4) return res;
    for (double s : stress_history_mpa) {
        if (!std::isfinite(s)) return res;
    }
    // Extract turning points (peaks & valleys)
    std::vector<double> pts;
    pts.push_back(stress_history_mpa.front());
    for (std::size_t i = 1; i + 1 < stress_history_mpa.size(); ++i) {
        const double d1 = stress_history_mpa[i] - stress_history_mpa[i - 1];
        const double d2 = stress_history_mpa[i + 1] - stress_history_mpa[i];
        if ((d1 >= 0.0 && d2 < 0.0) || (d1 <= 0.0 && d2 > 0.0)) pts.push_back(stress_history_mpa[i]);
    }
    pts.push_back(stress_history_mpa.back());

    // ASTM E1049 4-Point Rainflow Stack Counting
    std::vector<double> stack;
    struct Cycle { double range, mean; double count; };
    std::vector<Cycle> cycles;
    for (double p : pts) {
        stack.push_back(p);
        while (stack.size() >= 4) {
            const std::size_t n = stack.size();
            const double r_in = std::abs(stack[n - 2] - stack[n - 3]);
            const double r_l = std::abs(stack[n - 3] - stack[n - 4]);
            const double r_r = std::abs(stack[n - 1] - stack[n - 2]);
            if (r_in <= r_l && r_in <= r_r) {
                cycles.push_back({r_in, 0.5 * (stack[n - 2] + stack[n - 3]), 1.0});
                stack.erase(stack.begin() + static_cast<long>(n - 3), stack.begin() + static_cast<long>(n - 1));
            } else {
                break;
            }
        }
    }
    for (std::size_t i = 0; i + 1 < stack.size(); ++i) {
        cycles.push_back({std::abs(stack[i + 1] - stack[i]), 0.5 * (stack[i + 1] + stack[i]), 0.5});
    }

    double max_r = 0.0, n_tot = 0.0;
    for (const auto &c : cycles) {
        max_r = std::max(max_r, c.range);
        n_tot += c.count;
    }
    res.total_cycles = static_cast<int>(std::llround(n_tot));
    res.max_range_mpa = max_r;
    res.valid = (res.total_cycles > 0);

    // Require explicit finite valid S-N parameters & UTS for Miner damage / life calculation
    if (!std::isfinite(uts_mpa) || uts_mpa <= 0.0 ||
        !std::isfinite(sf_prime_mpa) || sf_prime_mpa <= 0.0 ||
        !std::isfinite(basquin_b_exp) || basquin_b_exp >= 0.0) {
        res.life_available = false;
        res.miner_damage_sum = std::numeric_limits<double>::quiet_NaN();
        res.spectrum_life_flights = std::numeric_limits<double>::quiet_NaN();
        res.safe_life_ok = false;
        res.sn_curve_provenance = "UNAVAILABLE_MISSING_OR_INVALID_SN_CURVE";
        return res;
    }

    double dmg = 0.0;
    for (const auto &c : cycles) {
        const double sig_a = 0.5 * c.range;
        if (sig_a <= 0.0) continue;
        if (c.mean >= uts_mpa) {
            res.life_available = false;
            res.miner_damage_sum = std::numeric_limits<double>::infinity();
            res.spectrum_life_flights = 0.0;
            res.safe_life_ok = false;
            res.sn_curve_provenance = "MEAN_STRESS_EXCEEDS_UTS";
            return res;
        }
        const double sig_eq = sig_a / std::max(1e-6, 1.0 - std::max(0.0, c.mean) / uts_mpa);
        const double nf = 0.5 * std::pow(sig_eq / sf_prime_mpa, 1.0 / basquin_b_exp);
        dmg += c.count / std::max(1.0, nf);
    }
    res.life_available = true;
    res.miner_damage_sum = dmg;
    res.spectrum_life_flights = (dmg > 1e-12) ? (1.0 / dmg) : 1.0e9;
    res.safe_life_ok = (res.spectrum_life_flights >= 100.0) && (res.total_cycles > 0);
    res.sn_curve_provenance = "EXPLICIT_BASQUIN_GOODMAN_PALMGREN_MINER";
    return res;
}

RainflowFatigueResult evaluate_rainflow_fatigue_spectrum(const std::vector<double> &stress_history_mpa, double uts_mpa) {
    // Preserve compatibility for existing 2-argument callers while tagging benchmark Basquin curve honestly
    RainflowFatigueResult res = evaluate_rainflow_fatigue_with_sn(stress_history_mpa, uts_mpa, 920.0, -0.095);
    if (res.life_available) {
        res.sn_curve_provenance = "UNVERIFIED_ESTIMATE_BENCHMARK_BASQUIN_920MPa_-0.095";
    }
    return res;
}

} // namespace lab
