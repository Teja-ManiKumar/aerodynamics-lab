#include "lab/hypersonic_multiphase.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace lab {
namespace {

constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kStefanBoltz = 5.670374419e-8;

void us_std_atmosphere(double alt_km, double &rho_out, double &t_out, double &p_out) {
    const double h = std::clamp(alt_km, 0.0, 95.0);
    if (h < 11.0) {
        t_out = 288.15 - 6.5 * h;
        p_out = 101325.0 * std::pow(t_out / 288.15, 5.2561);
    } else if (h < 20.0) {
        t_out = 216.65;
        p_out = 22632.1 * std::exp(-0.15769 * (h - 11.0));
    } else if (h < 47.0) {
        t_out = 216.65 + 1.8 * (h - 20.0);
        p_out = 5474.89 * std::exp(-0.138 * (h - 20.0));
    } else {
        t_out = std::max(185.0, 270.65 - 2.6 * (h - 47.0));
        p_out = 110.9 * std::exp(-0.125 * (h - 47.0));
    }
    rho_out = p_out / (287.058 * t_out);
}

} // namespace

HypersonicRealGasResult evaluate_hypersonic_real_gas(const HypersonicRealGasParams &p) {
    HypersonicRealGasResult r;
    const double mach = std::clamp(p.mach, 2.0, 32.0);
    double rho1 = 0.0, t1 = 0.0, p1 = 0.0;
    us_std_atmosphere(p.altitude_km, rho1, t1, p1);
    const double a1 = std::sqrt(1.4 * 287.058 * t1);
    const double v_inf = mach * a1;

    r.freestream_rho_kg_m3 = rho1;
    r.freestream_t_k = t1;
    r.ideal_gas_stagnation_t_k = t1 * (1.0 + 0.2 * mach * mach);

    // Equilibrium air iteration (vibrational theta_v=3056K + O2 59500K + N2 113200K dissociation)
    const double h0_spec = 1004.5 * t1 + 0.5 * v_inf * v_inf;
    double p2 = p1 * (1.167 * mach * mach); // initial Rayleigh pitot estimate
    double t2 = std::min(16000.0, r.ideal_gas_stagnation_t_k);
    double alpha_o2 = 0.0, alpha_n2 = 0.0, gamma_eff = 1.4;

    for (int it = 0; it < 20; ++it) {
        const double p_atm = std::max(1e-4, p2 / 101325.0);
        // Equilibrium dissociation fractions via Law of Mass Action fits
        const double kp_o2 = std::exp(15.2 - 59500.0 / std::max(300.0, t2));
        alpha_o2 = std::clamp(std::sqrt(kp_o2 / (kp_o2 + 4.0 * p_atm)), 0.0, 1.0);
        const double kp_n2 = std::exp(16.8 - 113200.0 / std::max(300.0, t2));
        alpha_n2 = std::clamp(std::sqrt(kp_n2 / (kp_n2 + 4.0 * p_atm)), 0.0, 1.0);

        const double h_vib = (t2 > 450.0) ? (287.0 * (3056.0 / (std::exp(3056.0 / t2) - 1.0))) : 0.0;
        const double h_chem = 0.233 * alpha_o2 * 1.54e7 + 0.767 * alpha_n2 * 3.36e7;
        const double cp_eff = 1004.5 + h_vib / std::max(300.0, t2) + 0.45 * h_chem / std::max(800.0, t2);
        const double r_eff = 287.058 * (1.0 + 0.233 * alpha_o2 + 0.767 * alpha_n2);
        gamma_eff = std::clamp(cp_eff / std::max(200.0, cp_eff - r_eff), 1.12, 1.40);

        const double t_target = std::max(t1, (h0_spec - h_chem - h_vib) / 1180.0);
        t2 = 0.55 * t2 + 0.45 * std::clamp(t_target, t1, 14500.0);
        p2 = p1 * ((gamma_eff + 1.0) * mach * mach / 2.0);
    }

    r.gamma_eff = gamma_eff;
    r.real_gas_stagnation_t_k = t2;
    const double r_eff = 287.058 * (1.0 + 0.233 * alpha_o2 + 0.767 * alpha_n2);
    const double rho2 = p2 / std::max(1e2, r_eff * t2);
    r.normal_shock_density_ratio = std::clamp(rho2 / std::max(1e-9, rho1), 2.0, 22.0);

    // Rayleigh pitot stagnation pressure
    const double cp_max = (2.0 / (gamma_eff * mach * mach)) *
                          (std::pow(((gamma_eff + 1.0) * (gamma_eff + 1.0) * mach * mach) /
                                    (4.0 * gamma_eff * mach * mach - 2.0 * (gamma_eff - 1.0)),
                                    gamma_eff / (gamma_eff - 1.0)) *
                               ((1.0 - gamma_eff + 2.0 * gamma_eff * mach * mach) / (gamma_eff + 1.0)) -
                           1.0);
    r.stagnation_pressure_kpa = (p1 + 0.5 * rho1 * v_inf * v_inf * cp_max) * 1e-3;

    // 5-species equilibrium air composition
    const double no_frac = 0.08 * std::exp(-std::pow((t2 - 4200.0) / 1800.0, 2.0)) * (1.0 - alpha_n2);
    r.y_o_atom = 0.233 * alpha_o2;
    r.y_n_atom = 0.767 * alpha_n2;
    r.y_no = std::clamp(no_frac, 0.0, 0.12);
    r.y_o2 = std::max(0.0, 0.233 - r.y_o_atom - 0.533 * r.y_no);
    r.y_n2 = std::max(0.0, 0.767 - r.y_n_atom - 0.467 * r.y_no);

    // Fay-Riddell / Sutton-Graves catalytic convective stagnation heating + Tauber-Sutton radiative heating
    const double rn = std::max(0.01, p.nose_radius_m);
    const double cat = std::clamp(p.wall_catalytic_efficiency, 0.1, 1.0);
    const double q_conv_w_m2 = 1.7415e-4 * cat * std::sqrt(rho1 / rn) * std::pow(v_inf, 3.0);
    double q_rad_w_m2 = 0.0;
    if (mach > 9.0 && v_inf > 2800.0) {
        q_rad_w_m2 = 4.736e4 * std::pow(rn, 0.55) * std::pow(rho1 / 1.225, 1.22) * std::pow(v_inf / 10000.0, 8.5) * 1e4;
    }
    r.fay_riddell_conv_w_cm2 = q_conv_w_m2 * 1e-4;
    r.tauber_sutton_rad_w_cm2 = q_rad_w_m2 * 1e-4;
    r.total_stagnation_heat_w_cm2 = r.fay_riddell_conv_w_cm2 + r.tauber_sutton_rad_w_cm2;

    const double eps = std::clamp(p.surface_emissivity, 0.2, 0.98);
    r.radiation_eq_wall_temp_k = std::pow((q_conv_w_m2 + q_rad_w_m2) / (eps * kStefanBoltz), 0.25);

    const double th_c = p.half_cone_deg * kPi / 180.0;
    r.mod_newtonian_cd_forebody = cp_max * (0.5 * std::pow(rn / (0.25 * p.body_length_m + rn), 2.0) +
                                            std::pow(std::sin(th_c), 3.0));
    r.valid = true;
    return r;
}

VofPlaningResult solve_vof_seaplane_planing(const VofPlaningParams &p) {
    VofPlaningResult r;
    if (!std::isfinite(p.beam_m) || p.beam_m < 0.05 ||
        !std::isfinite(p.hull_length_m) || p.hull_length_m < 0.2 ||
        !std::isfinite(p.water_density_kg_m3) || p.water_density_kg_m3 < 500.0 ||
        !std::isfinite(p.speed_m_s) || p.speed_m_s < 1.0 ||
        !std::isfinite(p.trim_deg) || p.trim_deg < 1.0 || p.trim_deg > 18.0 ||
        !std::isfinite(p.deadrise_deg) || p.deadrise_deg < 0.0 || p.deadrise_deg > 45.0 ||
        p.nx < 16 || p.nx > 120 || p.nz < 8 || p.nz > 48) {
        return r;
    }
    const double b = p.beam_m;
    const double l = p.hull_length_m;
    const double rho_w = p.water_density_kg_m3;
    const double rho_a = 1.225;
    const double v = p.speed_m_s;
    const double trim_rad = p.trim_deg * kPi / 180.0;
    const double beta_deg = p.deadrise_deg;
    const double cv = v / std::sqrt(9.81 * b);
    r.froude_beam = cv;

    // Sample a prescribed air-water interface along the hull and across the surface.
    const int nx = p.nx;
    const int nz = p.nz;
    const double dx = l / nx;
    const double dz = 0.22 / nz;
    const double keel_immersion_m = std::max(0.015, 0.14 * l * std::sin(trim_rad));
    r.free_surface_eta_m.resize(nx, 0.0);

    double f_lift_vof = 0.0, f_drag_vof = 0.0, wetted_len = 0.0;
    const double spray_thickness_m = 0.018 * std::min(1.8, cv / 4.0);
    for (int i = 0; i < nx; ++i) {
        const double x = (i + 0.5) * dx;
        const double z_hull = -keel_immersion_m + x * std::tan(trim_rad);
        // Kelvin wave pile-up + spray root wave elevation eta(x)
        const double xi = x / l;
        const double eta = 0.018 * keel_immersion_m * std::exp(-2.2 * xi) * std::cos(2.0 * kPi * xi / std::max(0.35, 0.16 * cv * cv));
        r.free_surface_eta_m[i] = eta;
        r.wave_crest_m = std::max(r.wave_crest_m, eta);

        // Smooth the prescribed interface and sample water fraction at the hull.
        double col_alpha_hull = 0.0;
        for (int k = 0; k < nz; ++k) {
            const double z = -0.14 + (k + 0.5) * dz;
            const double alpha_w = 1.0 / (1.0 + std::exp((z - eta) / (0.35 * dz))); // sharp VOF interface
            if (std::abs(z - z_hull) <= spray_thickness_m + 0.5 * dz) {
                col_alpha_hull = std::max(col_alpha_hull, alpha_w);
            }
        }
        const double rho_mix = col_alpha_hull * rho_w + (1.0 - col_alpha_hull) * rho_a;
        if (col_alpha_hull > 0.35) {
            wetted_len = x;
            const double p_hydro_stat = rho_mix * 9.81 * std::max(0.0, eta - z_hull);
            const double p_dyn = 0.5 * rho_mix * v * v * std::sin(trim_rad) * (1.0 - 0.0065 * beta_deg) * (0.42 + 0.58 * (1.0 - xi));
            const double df = (p_hydro_stat + p_dyn) * b * dx;
            f_lift_vof += df * std::cos(trim_rad);
            f_drag_vof += df * std::sin(trim_rad) + 0.0038 * 0.5 * rho_mix * v * v * b * dx;
        }
    }

    // Local Savitsky-form correlation provides a second development estimate.
    const double lambda_w = std::max(0.25, wetted_len / b);
    const double cl_0 = std::pow(p.trim_deg, 1.1) * (0.012 * std::sqrt(lambda_w) + 0.0055 * std::pow(lambda_w, 2.5) / std::max(0.5, cv * cv));
    const double cl_beta = std::max(1e-4, cl_0 - 0.0065 * beta_deg * std::pow(std::max(1e-4, cl_0), 0.60));
    r.savitsky_lift_n = 0.5 * rho_w * v * v * b * b * cl_beta;
    r.vof_hydro_lift_n = f_lift_vof;
    r.vof_hydro_drag_n = f_drag_vof;
    if (!std::isfinite(cv) || !std::isfinite(r.savitsky_lift_n) || r.savitsky_lift_n <= 0.0 ||
        !std::isfinite(f_lift_vof) || !std::isfinite(f_drag_vof)) {
        return {};
    }
    r.lift_difference_pct_of_reference = 100.0 * (std::abs(f_lift_vof - r.savitsky_lift_n) / r.savitsky_lift_n);
    if (!std::isfinite(r.lift_difference_pct_of_reference)) return {};
    r.spray_root_wetting_m = wetted_len;
    r.valid = true;
    return r;
}

HygrothermalCreepResult evaluate_hygrothermal_creep(const HygrothermalCreepParams &p) {
    HygrothermalCreepResult r;
    const double dt_c = p.temp_c - 22.0;
    const double dm = std::clamp(p.moisture_pct, 0.0, 3.0) * 0.01;
    // Matrix moisture expansion beta_2 = 0.65 (strain per unit moisture weight fraction)
    const double eps_swelling = 0.65 * dm;
    r.hygro_swelling_strain_ue = eps_swelling * 1e6;
    const double e_t = 9.2e9 * std::max(0.35, 1.0 - 0.14 * p.moisture_pct - 0.002 * std::max(0.0, p.temp_c - 80.0));
    r.thermal_mismatch_stress_mpa = 1e-6 * e_t * (std::abs(28.0e-6 * dt_c) + eps_swelling);

    // Fox-Loshaek Tg wet plasticization shift (~18 K drop per 1% moisture in epoxy)
    const double tg_wet_c = 185.0 - 18.0 * p.moisture_pct;
    r.wet_tg_margin_c = tg_wet_c - p.temp_c;

    // Norton-Bailey secondary creep: edot = A * sigma^n * exp(-Q / (R*T))
    const double tk = std::max(220.0, p.temp_c + 273.15);
    const double sigma_eff = std::max(1.0, p.transverse_stress_mpa + 0.12 * p.fiber_stress_mpa + r.thermal_mismatch_stress_mpa);
    const double creep_rate_per_hr = 1.4e-10 * std::pow(sigma_eff / 100.0, 3.2) * std::exp(-18500.0 * (1.0 / tk - 1.0 / 400.0));
    r.norton_creep_strain_ue = std::clamp(creep_rate_per_hr * p.exposure_hours * 1e6, 0.0, 50000.0);

    const double xt_allow_mpa = 62.0 * std::max(0.25, 1.0 - 0.18 * p.moisture_pct);
    r.net_safety_factor = xt_allow_mpa / std::max(1.0, p.transverse_stress_mpa + r.thermal_mismatch_stress_mpa);
    r.durability_ok = (r.wet_tg_margin_c >= 15.0) && (r.net_safety_factor >= 1.25) && (r.norton_creep_strain_ue < 2500.0);
    r.valid = true;
    return r;
}

} // namespace lab
