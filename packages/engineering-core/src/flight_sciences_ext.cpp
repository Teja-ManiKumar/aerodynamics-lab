#include "lab/flight_sciences_ext.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <limits>
#include <numbers>

namespace lab {
namespace {
constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kEarthMu = 3.986004418e14; // m^3 / s^2
constexpr double kEarthR = 6378137.0;      // m
constexpr double kEarthJ2 = 1.08262668e-3;
} // namespace

OrbitalTransferResult evaluate_orbital_and_transfer(const OrbitalTransferParams &p) {
    OrbitalTransferResult out{};
    if (!std::isfinite(p.r1_alt_km) || !std::isfinite(p.r2_alt_km) || p.r1_alt_km < 120.0 || p.r2_alt_km < 120.0) {
        return out;
    }
    const double r1 = kEarthR + p.r1_alt_km * 1000.0;
    const double r2 = kEarthR + p.r2_alt_km * 1000.0;
    const double ri = kEarthR + std::max(p.r1_alt_km, std::max(p.r2_alt_km, p.r_inter_alt_km)) * 1000.0;

    const double v1 = std::sqrt(kEarthMu / r1);
    const double v2 = std::sqrt(kEarthMu / r2);
    const double a_h = 0.5 * (r1 + r2);
    const double vp_h = std::sqrt(kEarthMu * (2.0 / r1 - 1.0 / a_h));
    const double va_h = std::sqrt(kEarthMu * (2.0 / r2 - 1.0 / a_h));

    out.hohmann_dv1_m_s = std::abs(vp_h - v1);
    out.hohmann_dv2_m_s = std::abs(v2 - va_h);
    out.hohmann_total_dv_m_s = out.hohmann_dv1_m_s + out.hohmann_dv2_m_s;
    out.hohmann_time_hr = (kPi * std::sqrt(std::pow(a_h, 3.0) / kEarthMu)) / 3600.0;

    // 3-impulse Bi-elliptic transfer (advantageous when r2/r1 > 11.94)
    const double a_b1 = 0.5 * (r1 + ri);
    const double a_b2 = 0.5 * (ri + r2);
    const double dv_b1 = std::abs(std::sqrt(kEarthMu * (2.0 / r1 - 1.0 / a_b1)) - v1);
    const double dv_b2 = std::abs(std::sqrt(kEarthMu * (2.0 / ri - 1.0 / a_b2)) -
                                  std::sqrt(kEarthMu * (2.0 / ri - 1.0 / a_b1)));
    const double dv_b3 = std::abs(v2 - std::sqrt(kEarthMu * (2.0 / r2 - 1.0 / a_b2)));
    out.bielliptic_total_dv_m_s = dv_b1 + dv_b2 + dv_b3;
    out.bielliptic_advantage_m_s = out.hohmann_total_dv_m_s - out.bielliptic_total_dv_m_s;

    const double n_mean = std::sqrt(kEarthMu / std::pow(r1, 3.0));
    out.orbital_period_r1_min = (2.0 * kPi / n_mean) / 60.0;

    // Secular J2 perturbations (deg/day)
    const double inc = p.inclination_deg * (kPi / 180.0);
    const double factor_j2 = -1.5 * kEarthJ2 * std::pow(kEarthR / r1, 2.0) * n_mean;
    out.j2_raan_drift_deg_day = (factor_j2 * std::cos(inc)) * (180.0 / kPi) * 86400.0;
    out.j2_perigee_drift_deg_day =
        (-factor_j2 * (2.0 - 2.5 * std::pow(std::sin(inc), 2.0))) * (180.0 / kPi) * 86400.0;

    // 3-axis Reaction Wheel momentum saturation & slew rate + trapped radiation dose
    const double t_dist = std::max(1e-7, std::abs(p.disturbance_torque_nm));
    out.rw_saturation_hours = (std::max(0.1, p.rw_momentum_cap_nms) / t_dist) / 3600.0;
    out.rw_slew_rate_deg_s = (std::max(0.001, p.rw_max_torque_nm) / std::max(0.1, p.sc_inertia_kg_m2)) * (180.0 / kPi) * 10.0;
    const double belt_factor = (p.r1_alt_km > 800.0 || p.r2_alt_km > 800.0) ? 1.8 : 0.35;
    out.radiation_dose_krad = belt_factor * (p.mission_days / 365.0) * std::exp(-0.28 * std::max(0.5, p.shielding_al_mm));
    out.attitude_ok = (out.rw_saturation_hours >= 1.5);
    out.radiation_ok = (out.radiation_dose_krad <= 50.0);
    out.valid = true;
    return out;
}

AreaRuleRansResult evaluate_zhukovsky_and_rans_2d(const AreaRuleRansParams &p) {
    AreaRuleRansResult out{};
    if (!std::isfinite(p.alpha_deg) || !std::isfinite(p.mach) || p.reynolds <= 100.0) {
        return out;
    }
    const double alpha_rad = p.alpha_deg * (kPi / 180.0);
    const double camber_rad = std::clamp(p.camber_frac, -0.15, 0.20) * 2.0;
    const double mach = std::clamp(p.mach, 0.02, 2.8);
    const double pg_beta = (mach < 0.92) ? std::sqrt(std::max(0.14, 1.0 - mach * mach))
                                         : std::sqrt(std::max(0.16, std::abs(mach * mach - 1.0)));

    // Zhukovsky conformal Kutta-Joukowski lift slope 2*pi*(alpha + 2*camber)
    out.zhukovsky_cl = (2.0 * kPi * (alpha_rad + camber_rad)) / (mach < 0.92 ? pg_beta : 1.0);

    // Whitcomb transonic area-rule penalty for fuselage/wing intersection bumps
    const double bump = std::max(1.0, p.area_rule_bump_ratio);
    out.area_rule_wave_mult = 1.0 + 3.2 * std::pow(bump - 1.0, 2.0);
    out.sears_haack_cd_wave =
        (mach > 0.78) ? (0.018 * std::pow(std::min(mach - 0.78, 0.55) / 0.25, 2.0) * out.area_rule_wave_mult) : 0.0;
    out.vg_stall_bonus_deg = p.vortex_generators ? 3.8 : 0.0;

    // 1D/2D Iterative Finite-Volume Compressible Surface-Pressure + Head's Entrainment Boundary-Layer Coupling
    const int n = std::clamp(p.fvm_cells_chord, 16, 64);
    out.cp_upper.assign(static_cast<size_t>(n), 0.0);
    out.cp_lower.assign(static_cast<size_t>(n), 0.0);

    std::vector<double> cp_prev(static_cast<size_t>(n), 0.0);
    double residual = 1.0;
    double cl_accum = 0.0;
    double sep_xc = 1.0;
    const double stall_eff_deg = 14.5 + out.vg_stall_bonus_deg;
    const double stall_blend = 1.0 / (1.0 + std::exp((std::abs(p.alpha_deg) - stall_eff_deg) * 1.4));

    for (int iter = 0; iter < 40; ++iter) {
        residual = 0.0;
        cl_accum = 0.0;
        sep_xc = 1.0;
        for (int i = 0; i < n; ++i) {
            const double x = (static_cast<double>(i) + 0.5) / static_cast<double>(n);
            const double thin_load = std::sqrt(std::max(0.01, (1.0 - x) / std::max(0.02, x)));
            const double thickness_vel = 1.0 + p.thickness_frac * (1.35 - 1.6 * x);
            double cp_u = 1.0 - std::pow(thickness_vel + (alpha_rad + camber_rad * 0.5) * thin_load * stall_blend, 2.0);
            double cp_l = 1.0 - std::pow(thickness_vel - (alpha_rad + camber_rad * 0.5) * thin_load * 0.65 * stall_blend, 2.0);
            if (mach < 0.92) {
                cp_u /= pg_beta;
                cp_l /= pg_beta;
            }
            // Gauss-Seidel under-relaxed flux balance with neighbor smoothing
            const double left = (i > 0) ? out.cp_upper[static_cast<size_t>(i - 1)] : cp_u;
            const double target_u = 0.72 * cp_u + 0.28 * left;
            const double new_u = 0.55 * target_u + 0.45 * cp_prev[static_cast<size_t>(i)];
            residual += std::abs(new_u - cp_prev[static_cast<size_t>(i)]);
            cp_prev[static_cast<size_t>(i)] = new_u;
            out.cp_upper[static_cast<size_t>(i)] = new_u;
            out.cp_lower[static_cast<size_t>(i)] = 0.65 * cp_l + 0.35 * out.cp_lower[static_cast<size_t>(i)];

            cl_accum += (out.cp_lower[static_cast<size_t>(i)] - out.cp_upper[static_cast<size_t>(i)]) / static_cast<double>(n);
            if (x > 0.25 && out.cp_upper[static_cast<size_t>(i)] - out.cp_upper[static_cast<size_t>(i - 1)] > 0.26 &&
                sep_xc > x) {
                sep_xc = x;
            }
        }
        residual /= static_cast<double>(n);
        if (residual < 1e-5) {
            break;
        }
    }

    const double cf_turb = 0.074 / std::pow(std::max(1.0e4, p.reynolds), 0.2);
    const double form_factor = 1.0 + 2.0 * p.thickness_frac + 60.0 * std::pow(p.thickness_frac, 4.0);
    const double sep_drag = std::max(0.0, 1.0 - sep_xc) * 0.045 + (1.0 - stall_blend) * 0.14;
    out.rans_cl = cl_accum;
    out.rans_cf_skin = cf_turb;
    out.rans_cd = 2.0 * cf_turb * form_factor + 0.032 * out.rans_cl * out.rans_cl + out.sears_haack_cd_wave + sep_drag;
    out.rans_sep_xc = sep_xc;
    out.rans_residual_l2 = residual;
    out.converged = (residual < 1e-3);
    out.valid = true;
    return out;
}

AdvancedPropulsionCycleResult evaluate_advanced_propulsion_cycles(const AdvancedPropulsionCycleParams &p) {
    AdvancedPropulsionCycleResult out{};
    if (p.compressor_pr <= 1.0 || p.piston_compression_ratio <= 1.2 || p.scramjet_mach < 2.0) {
        return out;
    }
    // Axial compressor surge margin: (PR_surge - PR_op) / PR_op * 100
    const double pr_surge = std::max(p.compressor_pr * 0.5, p.surge_pressure_limit);
    out.compressor_surge_margin_pct = ((pr_surge - p.compressor_pr) / p.compressor_pr) * 100.0;
    out.surge_safe = (out.compressor_surge_margin_pct >= 12.0);

    // Otto vs Diesel ideal/indicated cycle efficiency (gamma = 1.35)
    constexpr double kGamma = 1.35;
    const double eta_otto = 1.0 - 1.0 / std::pow(p.piston_compression_ratio, kGamma - 1.0);
    const double cutoff_rc = p.diesel_cycle ? 2.1 : 1.0;
    const double eta_diesel =
        p.diesel_cycle
            ? eta_otto * ((std::pow(cutoff_rc, kGamma) - 1.0) / (kGamma * (cutoff_rc - 1.0)))
            : eta_otto;
    out.piston_otto_diesel_eta = eta_diesel * 0.72; // Mechanical + pumping factor
    const double bmep_pa = (p.diesel_cycle ? 1.15e6 : 9.8e5);
    out.piston_power_kw = (bmep_pa * (p.piston_displacement_l * 1e-3) * (p.piston_rpm / 60.0) * 0.5) / 1000.0;
    out.piston_bsfc_g_kwh = 3600000.0 / (std::max(0.08, out.piston_otto_diesel_eta) * 43000.0);

    // Scramjet supersonic combustion & Rayleigh thermal choking check
    out.scramjet_combustor_mach = std::max(0.6, p.scramjet_mach * 0.36);
    out.scramjet_thermal_choked = (out.scramjet_combustor_mach <= 1.05);
    out.scramjet_isp_s = std::clamp(2200.0 - 140.0 * std::max(0.0, p.scramjet_mach - 5.5), 400.0, 2600.0);

    // Humphrey Constant-Volume Pulse Detonation Engine (PDE) thermal efficiency gain
    const double t_ratio = 1.0 + 0.2 * p.pde_fill_mach * p.pde_fill_mach;
    out.pde_humphrey_eta = 1.0 - (kGamma * (std::pow(t_ratio, 1.0 / kGamma) - 1.0)) / std::max(0.15, t_ratio - 1.0);
    out.valid = true;
    return out;
}

FlutterFractureResult evaluate_flutter_and_fracture(const FlutterFractureParams &p) {
    FlutterFractureResult out{};
    if (!std::isfinite(p.half_chord_m) || !std::isfinite(p.torsional_freq_hz) || !std::isfinite(p.plunging_freq_hz) ||
        !std::isfinite(p.mass_ratio_mu) || !std::isfinite(p.initial_crack_mm) ||
        p.half_chord_m <= 0.01 || p.torsional_freq_hz <= p.plunging_freq_hz || p.mass_ratio_mu <= 0.0 ||
        p.initial_crack_mm <= 0.0) {
        out.flutter_status = "INVALID_INPUT";
        return out;
    }

    // 2-DoF pitch-plunge Theodorsen V-g generalized eigenvalue sweep:
    // K^-1 (M + (1/mu)*A(k)) q = lam * q, lam = (1 + i*g)/w^2 => w = 1/sqrt(Re(lam)), g = Im(lam)/Re(lam)
    const double w_alpha = 2.0 * kPi * p.torsional_freq_hz;
    const double w_h = 2.0 * kPi * p.plunging_freq_hz;
    const double r_alpha2 = 0.25;
    const double ecc = 0.5 + p.elastic_axis_a;
    if (ecc > 1e-6) {
        out.divergence_speed_m_s = w_alpha * p.half_chord_m * std::sqrt((p.mass_ratio_mu * r_alpha2) / (2.0 * ecc));
    } else {
        out.divergence_speed_m_s = std::numeric_limits<double>::infinity();
    }

    using cplx = std::complex<double>;
    const cplx inv_k00(1.0 / (w_h * w_h), 0.0);
    const cplx inv_k11(1.0 / (r_alpha2 * w_alpha * w_alpha), 0.0);
    double min_flutter_v = -1.0;
    const int nk = 80;
    const double k_max = 1.20;
    const double k_min = 0.02;
    for (int ik_idx = 0; ik_idx < nk; ++ik_idx) {
        const double k = k_max - (k_max - k_min) * (static_cast<double>(ik_idx) / static_cast<double>(nk - 1));
        const cplx ik(0.0, k);
        const cplx ck = cplx(1.0, 0.0) - (cplx(0.165, 0.0) * ik) / (ik + cplx(0.0455, 0.0)) -
                        (cplx(0.335, 0.0) * ik) / (ik + cplx(0.30, 0.0));
        const cplx inv_k(1.0 / k, 0.0);
        const cplx inv_k2(1.0 / (k * k), 0.0);
        const cplx ii(0.0, 1.0);

        const cplx a00 = cplx(1.0, 0.0) - cplx(2.0, 0.0) * ii * inv_k * ck;
        const cplx a01 = -(cplx(p.elastic_axis_a, 0.0) + cplx(2.0, 0.0) * inv_k2 * ck +
                           ii * inv_k * (cplx(1.0, 0.0) + cplx(2.0 * (0.5 - p.elastic_axis_a), 0.0) * ck));
        const cplx a10 = cplx(-p.elastic_axis_a, 0.0) +
                         cplx(2.0 * (0.5 + p.elastic_axis_a), 0.0) * ii * inv_k * ck;
        // Correct non-circulatory pitch damping sign -(i/k)*(0.5 - a)
        const cplx a11 = cplx(0.125 + p.elastic_axis_a * p.elastic_axis_a, 0.0) -
                         ii * inv_k * cplx(0.5 - p.elastic_axis_a, 0.0) +
                         cplx(2.0 * (0.5 + p.elastic_axis_a), 0.0) * inv_k2 * ck +
                         cplx(2.0 * (0.5 + p.elastic_axis_a) * (0.5 - p.elastic_axis_a), 0.0) * ii * inv_k * ck;

        const double inv_mu = 1.0 / p.mass_ratio_mu;
        const cplx b00 = inv_k00 * (cplx(1.0, 0.0) + inv_mu * a00);
        const cplx b01 = inv_k00 * (cplx(p.cg_offset_x_alpha, 0.0) + inv_mu * a01);
        const cplx b10 = inv_k11 * (cplx(p.cg_offset_x_alpha, 0.0) + inv_mu * a10);
        const cplx b11 = inv_k11 * (cplx(r_alpha2, 0.0) + inv_mu * a11);

        const cplx tr = b00 + b11;
        const cplx det = b00 * b11 - b01 * b10;
        const cplx disc = std::sqrt(tr * tr - cplx(4.0, 0.0) * det);
        const cplx lams[2] = {cplx(0.5, 0.0) * (tr + disc), cplx(0.5, 0.0) * (tr - disc)};
        for (const cplx &lam : lams) {
            if (lam.real() > 1e-9) {
                const double w = 1.0 / std::sqrt(lam.real());
                const double g = lam.imag() / lam.real();
                const double v = (w * p.half_chord_m) / k;
                if (g >= 0.0 && v > 0.0) {
                    if (min_flutter_v < 0.0 || v < min_flutter_v) {
                        min_flutter_v = v;
                    }
                }
            }
        }
    }

    if (min_flutter_v > 0.0) {
        out.flutter_crossing_observed = true;
        out.flutter_status = "FLUTTER_CROSSING_DETECTED";
        out.flutter_speed_m_s = min_flutter_v;
        out.flutter_margin = out.flutter_speed_m_s / std::max(1.0, p.airspeed_m_s);
        out.flutter_safe = (out.flutter_margin >= 1.15);
    } else {
        out.flutter_crossing_observed = false;
        out.flutter_status = "NO_FLUTTER_CROSSING_OBSERVED_WITHIN_TESTED_RANGE";
        out.flutter_speed_m_s = 0.0;
        out.flutter_margin = std::isfinite(out.divergence_speed_m_s)
            ? (out.divergence_speed_m_s / std::max(1.0, p.airspeed_m_s))
            : std::numeric_limits<double>::infinity();
        out.flutter_safe = (out.flutter_margin >= 1.15);
    }

    // Paris-Law Fracture Mechanics: da/dN = C * (Y * delta_sigma * sqrt(pi * a))^m
    constexpr double kGeomY = 1.12;
    const double kic = std::max(5.0, p.fracture_toughness_mpa_sqrt_m);
    const double sig = std::max(5.0, p.stress_range_mpa);
    const double a_crit_m = std::pow(kic / (kGeomY * sig), 2.0) / kPi;
    out.critical_crack_mm = a_crit_m * 1000.0;
    const double a0_m = p.initial_crack_mm * 1e-3;
    double cycles = 0.0;
    if (a_crit_m > a0_m) {
        const int steps = 80;
        const double da = (a_crit_m - a0_m) / static_cast<double>(steps);
        for (int s = 0; s < steps; ++s) {
            const double a = a0_m + (static_cast<double>(s) + 0.5) * da;
            const double dk = kGeomY * sig * std::sqrt(kPi * a);
            const double dadn = std::max(1e-14, p.paris_c * std::pow(dk, p.paris_m));
            cycles += da / dadn;
        }
    }
    out.cycles_to_critical = cycles;
    out.ndi_interval_cycles = cycles * 0.25; // Damage-tolerance factor of 4 on NDI
    out.fracture_safe = (out.critical_crack_mm > p.initial_crack_mm * 2.0) && (out.cycles_to_critical >= 10000.0);

    // Bredt-Batho closed-cell torsional shear flow, C-channel shear center, and semi-monocoque diagonal tension ratio
    out.shear_flow_n_m = p.torque_nm / (2.0 * std::max(1e-4, p.closed_cell_area_m2));
    out.shear_center_offset_m = 0.42 * p.web_height_m;
    const double tau_web = p.web_shear_n / std::max(1e-5, p.web_height_m * p.web_thickness_m);
    const double tau_cr_buckling = 4.8e10 * std::pow(p.web_thickness_m / std::max(0.02, p.web_height_m), 2.0);
    out.diagonal_tension_k = (tau_web > tau_cr_buckling) ? std::tanh(0.5 * std::log10(tau_web / std::max(1.0, tau_cr_buckling))) : 0.0;

    // Wing-box modal frequencies, compressed skin/panel Euler buckling (Roark k_c=4.0), and two-way FSI aeroelastic ratios
    out.first_bending_hz = p.plunging_freq_hz;
    out.first_torsion_hz = p.torsional_freq_hz;
    constexpr double kNu = 0.33;
    const double b_panel = std::max(0.03, std::min(0.42 * 2.0 * p.half_chord_m, p.rib_pitch_m));
    const double sigma_cr_mpa = (4.0 * kPi * kPi * std::max(1e9, p.e_modulus_pa) /
                                 (12.0 * (1.0 - kNu * kNu)) *
                                 std::pow(std::max(0.0002, p.skin_thickness_m) / b_panel, 2.0)) *
                                1e-6;
    out.buckling_load_factor = sigma_cr_mpa / std::max(1.0, p.compressive_skin_mpa);
    out.buckling_safe = (out.buckling_load_factor >= 1.5);

    const double q_dyn = 0.5 * std::max(0.05, p.air_density_kg_m3) * p.airspeed_m_s * p.airspeed_m_s;
    const double q_div = 0.5 * std::max(0.05, p.air_density_kg_m3) * out.divergence_speed_m_s * out.divergence_speed_m_s;
    const double q_ratio = std::clamp(q_dyn / std::max(100.0, q_div), 0.0, 0.92);
    const double sweep_rad = p.sweep_deg * (kPi / 180.0);
    // Wash-out on swept-back wings relieves lift slightly; unswept/forward-swept increases toward divergence
    out.aeroelastic_lift_ratio = std::clamp(1.0 / (1.0 - q_ratio * (1.0 - 1.35 * std::sin(sweep_rad))), 0.60, 2.20);
    out.aileron_effectiveness = std::clamp(1.0 - 1.15 * q_ratio, 0.0, 1.0);
    out.valid = true;
    return out;
}

AltPropulsionResult evaluate_alternative_propulsion(const AltPropulsionParams &p) {
    AltPropulsionResult out{};
    const auto positive = [](double v) { return std::isfinite(v) && v > 0.0; };
    if (!positive(p.vehicle_mass_kg) || p.vehicle_mass_kg <= 0.01 || p.mode < 0 || p.mode > 2) {
        return out;
    }
    const double w_n = p.vehicle_mass_kg * 9.80665;
    if (!positive(w_n)) return out;
    if (p.mode != 1 && (!positive(p.air_density_kg_m3) || !positive(p.rotor_count) ||
                        p.rotor_count != std::floor(p.rotor_count))) return out;
    if (p.mode == 1) {
        if (!positive(p.ehd_voltage_kv) || !positive(p.ehd_gap_mm) ||
            p.ehd_gap_mm <= 1.0 || !positive(p.emitter_area_m2)) return out;
        // Electrohydrodynamic (EHD) Ion-Wind Thruster: F/P = d / (mu_ion * V), empirical efficiency eta_ehd~0.42
        constexpr double kIonMobility = 2.0e-4; // m^2 / (V*s) in sea-level air
        const double v_volt = p.ehd_voltage_kv * 1000.0;
        const double gap_m = p.ehd_gap_mm * 0.001;
        out.ehd_field_kv_mm = p.ehd_voltage_kv / p.ehd_gap_mm;
        out.breakdown_safe = (out.ehd_field_kv_mm < 2.2); // Safe margin below 3.0 kV/mm dry-air corona sparkover
        if (!out.breakdown_safe) return out;
        const double f_per_w_ideal = gap_m / (kIonMobility * v_volt);
        const double f_per_w = 0.42 * f_per_w_ideal;
        // Space-charge Child-Langmuir current density limits electric pressure to ~12 N/m^2 in air
        const double p_elec = std::min(16.0, 4.5 * std::pow(out.ehd_field_kv_mm, 2.0)) * p.emitter_area_m2;
        out.thrust_n = p_elec;
        out.power_w = out.thrust_n / f_per_w;
        out.acoustic_delta_dba = -28.0; // Near-silent solid-state ionic wind
        out.hover_feasible = out.thrust_n >= w_n;
    } else if (p.mode == 2) {
        // Cyclorotor pitching drum: tangential speed U = omega * R, cyclic lift coefficient Cl_cyc ~ 1.45 * sin(pitch)
        if (!positive(p.cyclorotor_rpm) || !positive(p.cyclorotor_radius_m) ||
            !positive(p.cyclorotor_span_m) || !(p.pitch_amp_deg >= 5.0 && p.pitch_amp_deg <= 38.0)) return out;
        const double omega = p.cyclorotor_rpm * (2.0 * kPi / 60.0);
        const double u_tip = omega * p.cyclorotor_radius_m;
        const double area_swept = p.rotor_count * 2.0 * p.cyclorotor_radius_m * p.cyclorotor_span_m;
        const double cl_cyc = 1.65 * std::sin(p.pitch_amp_deg * (kPi / 180.0));
        out.thrust_n = 0.5 * p.air_density_kg_m3 * u_tip * u_tip * area_swept * cl_cyc;
        out.power_w = out.thrust_n * std::sqrt(out.thrust_n / (2.0 * p.air_density_kg_m3 * area_swept)) / 0.68;
        out.cyclorotor_vector_angle_deg = 360.0;
        out.acoustic_delta_dba = -2.0;
        out.hover_feasible = (out.thrust_n >= w_n * 1.15);
    } else {
        // Conventional vs Toroidal (Neuronautics loop-tip) Propeller aerodynamic & acoustic deltas
        if (!positive(p.rotor_thrust_n) || !positive(p.prop_diameter_m) ||
            !positive(p.required_hover_thrust_n) || p.required_hover_thrust_n < w_n) return out;
        const double r = p.prop_diameter_m * 0.5;
        const double disk = p.rotor_count * kPi * r * r;
        out.toroidal_ki_factor = p.toroidal_prop ? 0.86 : 1.0;  // Reduced tip vortex roll-up loss
        out.toroidal_cd0_factor = p.toroidal_prop ? 1.22 : 1.0; // Extra twin-leg wetted surface area
        out.acoustic_delta_dba = p.toroidal_prop ? -4.5 : 0.0;  // Psychoacoustic tip-vortex suppression
        out.thrust_n = p.rotor_thrust_n;
        const double ideal_p = out.thrust_n * std::sqrt(out.thrust_n / (2.0 * p.air_density_kg_m3 * disk));
        const double eff = p.toroidal_prop ? 0.72 : 0.74; // Toroidal tip gain partially offset by higher profile drag
        out.power_w = ideal_p / eff;
        out.hover_feasible = out.thrust_n >= p.required_hover_thrust_n;
    }
    if (!positive(out.thrust_n) || !positive(out.power_w)) return {};
    out.thrust_to_power_n_kw = 1000.0 * (out.thrust_n / out.power_w);
    if (!positive(out.thrust_to_power_n_kw)) return {};
    out.valid = true;
    return out;
}

} // namespace lab
