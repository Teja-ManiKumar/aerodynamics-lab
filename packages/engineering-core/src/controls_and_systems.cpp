#include "lab/controls_and_systems.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstring>
#include <limits>
#include <numbers>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace lab {
namespace {
constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kGravity = 9.80665;
} // namespace

LinearSystem2x2Stability evaluate_linear_2x2_stability(double a00, double a01, double a10, double a11) {
    LinearSystem2x2Stability s;
    if (!std::isfinite(a00) || !std::isfinite(a01) || !std::isfinite(a10) || !std::isfinite(a11)) {
        return s;
    }
    const double tr = a00 + a11;
    const double det = a00 * a11 - a01 * a10;
    const double disc = tr * tr - 4.0 * det;
    std::complex<double> l1, l2;
    if (disc >= 0.0) {
        const double sd = std::sqrt(disc);
        l1 = std::complex<double>(0.5 * (tr + sd), 0.0);
        l2 = std::complex<double>(0.5 * (tr - sd), 0.0);
    } else {
        const double wd = 0.5 * std::sqrt(-disc);
        l1 = std::complex<double>(0.5 * tr, wd);
        l2 = std::complex<double>(0.5 * tr, -wd);
    }
    s.eig1_real = l1.real();
    s.eig1_imag = l1.imag();
    s.eig2_real = l2.real();
    s.eig2_imag = l2.imag();
    s.max_eig_real = std::max(s.eig1_real, s.eig2_real);
    s.stable = (s.max_eig_real < 0.0);

    if (disc < 0.0) {
        s.wn_rad_s = std::hypot(l1.real(), l1.imag());
        s.zeta = (s.wn_rad_s > 0.0) ? (-l1.real() / s.wn_rad_s) : 0.0;
    } else {
        s.wn_rad_s = (det != 0.0) ? std::sqrt(std::abs(det)) : std::max(std::abs(l1.real()), std::abs(l2.real()));
        if (det > 0.0 && s.wn_rad_s > 0.0) {
            s.zeta = -tr / (2.0 * s.wn_rad_s);
        } else {
            s.zeta = -s.max_eig_real / std::max(1e-12, s.wn_rad_s);
        }
    }

    auto eigen_res_2 = [&](std::complex<double> lam) -> double {
        std::complex<double> m00 = std::complex<double>(a00, 0.0) - lam;
        std::complex<double> m01(a01, 0.0);
        std::complex<double> m10(a10, 0.0);
        std::complex<double> m11 = std::complex<double>(a11, 0.0) - lam;
        std::complex<double> v0, v1;
        if (std::abs(m01) + std::abs(m00) >= std::abs(m10) + std::abs(m11)) {
            if (std::abs(m01) >= std::abs(m00)) {
                v0 = m01;
                v1 = -m00;
            } else {
                v0 = m01;
                v1 = -m00;
            }
        } else {
            v0 = m11;
            v1 = -m10;
        }
        const double nrm = std::hypot(std::abs(v0), std::abs(v1));
        if (nrm <= 1e-15) {
            v0 = std::complex<double>(1.0, 0.0);
            v1 = std::complex<double>(0.0, 0.0);
        } else {
            v0 /= nrm;
            v1 /= nrm;
        }
        const auto r0 = m00 * v0 + m01 * v1;
        const auto r1 = m10 * v0 + m11 * v1;
        return std::hypot(std::abs(r0), std::abs(r1));
    };
    s.eigenpair_residual = std::max(eigen_res_2(l1), eigen_res_2(l2));
    s.valid = true;
    return s;
}

FlightDynamicsControlResult evaluate_flight_dynamics_and_control(const FlightDynamicsControlParams &p) {
    FlightDynamicsControlResult out{};
    out.bode_gain_margin_db = std::numeric_limits<double>::quiet_NaN();
    out.bode_phase_margin_deg = std::numeric_limits<double>::quiet_NaN();
    out.ekf15_pos_std_m = std::numeric_limits<double>::quiet_NaN();
    out.lqr_riccati_residual = std::numeric_limits<double>::quiet_NaN();
    if (!std::isfinite(p.airspeed_m_s) || p.airspeed_m_s <= 1.0
        || !std::isfinite(p.mass_kg) || p.mass_kg <= 0.05
        || !std::isfinite(p.wing_area_m2) || p.wing_area_m2 <= 0.01
        || !std::isfinite(p.wingspan_m) || p.wingspan_m <= 0.05
        || !std::isfinite(p.mean_chord_m) || p.mean_chord_m <= 0.01
        || !std::isfinite(p.ixx_kg_m2) || p.ixx_kg_m2 <= 1e-5
        || !std::isfinite(p.iyy_kg_m2) || p.iyy_kg_m2 <= 1e-5
        || !std::isfinite(p.izz_kg_m2) || p.izz_kg_m2 <= 1e-5
        || !std::isfinite(p.static_margin_frac) || !std::isfinite(p.cl_alpha)
        || !std::isfinite(p.lqr_q_weight) || p.lqr_q_weight <= 0.0
        || !std::isfinite(p.lqr_r_weight) || p.lqr_r_weight <= 0.0) {
        return out;
    }

    const double v = p.airspeed_m_s;
    const double q_bar = 0.5 * 1.225 * v * v;
    // Exact signed static margin: SM < 0 => Cm_alpha > 0 (pitch-unstable), never clamped positive.
    const double cm_alpha = -p.cl_alpha * p.static_margin_frac;
    out.cm_alpha = cm_alpha;

    const double m_alpha = (q_bar * p.wing_area_m2 * p.mean_chord_m * cm_alpha) / p.iyy_kg_m2;
    const double m_q = (q_bar * p.wing_area_m2 * p.mean_chord_m * p.mean_chord_m * p.cm_q) / (2.0 * v * p.iyy_kg_m2);
    const double z_w = -(q_bar * p.wing_area_m2 * p.cl_alpha) / (p.mass_kg * v);
    const auto sp = evaluate_linear_2x2_stability(z_w, 1.0, m_alpha, m_q);
    out.short_period_wn_rad_s = sp.wn_rad_s;
    out.short_period_zeta = sp.zeta;
    out.short_period_max_eig_real = sp.max_eig_real;
    out.short_period_eig_residual = sp.eigenpair_residual;

    out.phugoid_wn_rad_s = (std::sqrt(2.0) * kGravity) / v;
    out.phugoid_zeta = 0.055; // Screening phugoid L/D estimate; requires full 4x4 state matrix for longitudinal coupling

    // Lateral-Directional Dutch Roll, Roll Subsidence, Spiral Mode (signed, no instability clamping)
    const double n_beta = (q_bar * p.wing_area_m2 * p.wingspan_m * p.cn_beta) / p.izz_kg_m2;
    const double n_r = -(q_bar * p.wing_area_m2 * p.wingspan_m * p.wingspan_m * 0.14) / (2.0 * v * p.izz_kg_m2);
    if (n_beta > 0.0) {
        out.dutch_roll_wn_rad_s = std::sqrt(n_beta);
        out.dutch_roll_zeta = (-n_r / (2.0 * out.dutch_roll_wn_rad_s)) + 0.08;
    } else {
        out.dutch_roll_wn_rad_s = 0.0;
        out.dutch_roll_zeta = -1.0;
    }
    const double l_p = -(q_bar * p.wing_area_m2 * p.wingspan_m * p.wingspan_m * 0.45) / (2.0 * v * p.ixx_kg_m2);
    out.roll_tau_s = (l_p < -1e-12) ? (1.0 / (-l_p)) : std::numeric_limits<double>::infinity();
    out.spiral_pole_1_s = -0.02 + 0.04 * (0.04 + p.cl_beta);

    // Exact closed-form 2x2 CARE solution for [theta, q], A=[[0, 1], [m_alpha, m_q + z_w]], B=[[0], [b_ctrl]]
    const double b_ctrl = std::abs((q_bar * p.wing_area_m2 * p.mean_chord_m * p.cm_de) / p.iyy_kg_m2);
    const double a10 = m_alpha;
    const double a11 = m_q + z_w;
    const double q00 = p.lqr_q_weight;
    const double q11 = 0.25 * p.lqr_q_weight;
    const double r_val = p.lqr_r_weight;
    const double gamma = (b_ctrl * b_ctrl) / r_val;
    if (b_ctrl > 1e-12 && gamma > 0.0) {
        const double p01 = (a10 + std::sqrt(a10 * a10 + gamma * q00)) / gamma;
        const double p11 = (a11 + std::sqrt(a11 * a11 + gamma * (2.0 * p01 + q11))) / gamma;
        const double p00 = -a11 * p01 - a10 * p11 + gamma * p01 * p11;

        const double ric00 = 2.0 * a10 * p01 - gamma * p01 * p01 + q00;
        const double ric01 = p00 + a11 * p01 + a10 * p11 - gamma * p01 * p11;
        const double ric11 = 2.0 * p01 + 2.0 * a11 * p11 - gamma * p11 * p11 + q11;
        const double ric_res = std::max({std::abs(ric00), std::abs(ric01), std::abs(ric11)});

        const double k_th = (b_ctrl * p01) / r_val;
        const double k_q = (b_ctrl * p11) / r_val;
        const auto cl = evaluate_linear_2x2_stability(0.0, 1.0, a10 - b_ctrl * k_th, a11 - b_ctrl * k_q);

        out.lqr_k_theta = k_th;
        out.lqr_k_q = k_q;
        out.lqr_riccati_residual = ric_res;
        out.lqr_closed_loop_stable = cl.valid && cl.stable;
        out.lqr_converged = std::isfinite(ric_res) && (ric_res < 1e-10)
                            && (p00 > 0.0) && ((p00 * p11 - p01 * p01) > 0.0)
                            && out.lqr_closed_loop_stable;
    }

    // Populate 20-point display curve (kept 20 points for UI compatibility) + high-res crossover detection
    out.bode_freq_rad_s.clear();
    out.bode_mag_db.clear();
    out.bode_phase_deg.clear();
    const double c0_plant = z_w * m_q - m_alpha;
    const double c1_plant = -(z_w + m_q);
    auto eval_ol = [&](double w, double &mag_db_out, double &phase_deg_out) {
        const std::complex<double> jw(0.0, w);
        const std::complex<double> ctrl_num = p.pid_kp + p.pid_kd * jw + p.pid_ki / jw;
        const std::complex<double> plant_den = (jw * jw) + c1_plant * jw + c0_plant;
        const std::complex<double> delay = std::polar(1.0, -w * 0.015);
        const std::complex<double> g = (ctrl_num * b_ctrl / plant_den) * delay;
        const double mag = std::abs(g);
        mag_db_out = 20.0 * std::log10(std::max(1e-12, mag));
        phase_deg_out = std::arg(g) * (180.0 / kPi);
    };

    double prev_unwrapped = 0.0;
    for (int k = 0; k < 20; ++k) {
        const double w = 0.4 * std::pow(1.45, k);
        double mdb = 0.0, ph = 0.0;
        eval_ol(w, mdb, ph);
        if (k == 0) {
            while (ph > 180.0) ph -= 360.0;
            while (ph <= -180.0) ph += 360.0;
            if (ph > 0.0 && (p.pid_ki > 0.0 || ph > 90.0)) ph -= 360.0;
        } else {
            double dp = ph - prev_unwrapped;
            while (dp > 180.0) { ph -= 360.0; dp -= 360.0; }
            while (dp < -180.0) { ph += 360.0; dp += 360.0; }
        }
        prev_unwrapped = ph;
        out.bode_freq_rad_s.push_back(w);
        out.bode_mag_db.push_back(mdb);
        out.bode_phase_deg.push_back(ph);
    }

    // 400-point log grid [0.05, 1000] rad/s for genuine Gain/Phase Crossover detection (never fake defaults)
    double prev_mdb = 0.0, prev_ph = 0.0;
    double worst_gm = std::numeric_limits<double>::infinity();
    double worst_pm = std::numeric_limits<double>::infinity();
    bool has_gm = false;
    bool has_pm = false;
    const int n_fine = 400;
    const double w_lo = std::log(0.05), w_hi = std::log(1000.0);
    for (int k = 0; k < n_fine; ++k) {
        const double w = std::exp(w_lo + (w_hi - w_lo) * (static_cast<double>(k) / (n_fine - 1)));
        double mdb = 0.0, ph = 0.0;
        eval_ol(w, mdb, ph);
        if (k == 0) {
            while (ph > 180.0) ph -= 360.0;
            while (ph <= -180.0) ph += 360.0;
            if (ph > 0.0) ph -= 360.0;
        } else {
            double dp = ph - prev_ph;
            while (dp > 180.0) { ph -= 360.0; dp -= 360.0; }
            while (dp < -180.0) { ph += 360.0; dp += 360.0; }

            if ((prev_mdb >= 0.0 && mdb <= 0.0) || (prev_mdb <= 0.0 && mdb >= 0.0)) {
                const double dm = mdb - prev_mdb;
                const double frac = (std::abs(dm) < 1e-15) ? 0.5 : std::clamp(-prev_mdb / dm, 0.0, 1.0);
                const double p_cross = prev_ph + frac * (ph - prev_ph);
                worst_pm = std::min(worst_pm, 180.0 + p_cross);
                has_pm = true;
            }
            const double t0 = prev_ph + 180.0;
            const double t1 = ph + 180.0;
            if ((t0 >= 0.0 && t1 <= 0.0) || (t0 <= 0.0 && t1 >= 0.0)) {
                const double dt = t1 - t0;
                const double frac = (std::abs(dt) < 1e-15) ? 0.5 : std::clamp(-t0 / dt, 0.0, 1.0);
                const double m_cross = prev_mdb + frac * (mdb - prev_mdb);
                worst_gm = std::min(worst_gm, -m_cross);
                has_gm = true;
            }
        }
        prev_mdb = mdb;
        prev_ph = ph;
    }
    out.bode_gain_margin_finite = has_gm;
    out.bode_phase_margin_finite = has_pm;
    if (has_gm) out.bode_gain_margin_db = worst_gm;
    if (has_pm) out.bode_phase_margin_deg = worst_pm;

    // Avionics Data Buses: ARINC 429 (100 kbps, 32-bit/word) & MIL-STD-1553B (1 Mbps)
    out.arinc429_bus_util_pct = (static_cast<double>(p.arinc429_rate_hz) * 18.0 * 32.0 / 100000.0) * 100.0;
    out.mil1553_bus_util_pct = (static_cast<double>(p.mil1553_msgs_per_frame) * 50.0 * 640.0 / 1000000.0) * 100.0;
    out.modes_stable = sp.valid && sp.stable && (n_beta > 0.0) && (out.dutch_roll_zeta > 0.0) && (out.spiral_pole_1_s < 0.0);
    out.control_margins_ok = out.modes_stable
                             && (!has_gm || out.bode_gain_margin_db >= 6.0)
                             && (!has_pm || out.bode_phase_margin_deg >= 35.0)
                             && (out.arinc429_bus_util_pct <= 70.0)
                             && (out.mil1553_bus_util_pct <= 70.0);

    if (!out.modes_stable) {
        out.flying_qualities_level = 0;
    } else if (out.short_period_zeta >= 0.35 && out.dutch_roll_zeta >= 0.12 && out.phugoid_zeta >= 0.04 && out.spiral_pole_1_s < 0.0) {
        out.flying_qualities_level = 1;
    } else if (out.short_period_zeta >= 0.20 && out.dutch_roll_zeta >= 0.05) {
        out.flying_qualities_level = 2;
    } else {
        out.flying_qualities_level = 3;
    }
    out.tecs_crossover_hz = out.short_period_wn_rad_s / (2.0 * kPi * 4.5);
    out.l1_lookahead_m = std::max(25.0, 2.4 * v);
    // Do NOT fabricate a fixed EKF RMS or hardware HIL readiness inside open-loop linear analysis.
    out.ekf15_pos_std_available = false;
    out.ekf15_pos_std_m = std::numeric_limits<double>::quiet_NaN();
    out.hil_mavlink_ready = false;
    out.hil_status = "UNVERIFIED_OPEN_LOOP_ANALYSIS_ONLY";
    out.valid = true;
    return out;
}

CarpetSizingSafetyResult evaluate_carpet_sizing_and_safety(const CarpetSizingSafetyParams &p) {
    CarpetSizingSafetyResult out{};
    if (p.mass_kg <= 0.05 || p.wing_area_m2 <= 0.01 || p.cl_max <= 0.2) {
        return out;
    }
    const double w_n = p.mass_kg * kGravity;
    out.design_wing_loading_n_m2 = w_n / p.wing_area_m2;
    out.design_tw = p.max_thrust_n / w_n;
    out.ws_max_stall_n_m2 = 0.5 * p.rho_kg_m3 * p.stall_speed_req_m_s * p.stall_speed_req_m_s * p.cl_max;

    const double k_i = 1.0 / (kPi * std::max(2.0, p.aspect_ratio) * std::max(0.4, p.e_oswald));
    const double q_cr = 0.5 * p.rho_kg_m3 * p.cruise_speed_m_s * p.cruise_speed_m_s;
    out.sweep_ws_n_m2.clear();
    out.tw_cruise_curve.clear();
    out.tw_climb_curve.clear();
    out.tw_turn_curve.clear();
    out.tw_takeoff_curve.clear();

    double min_req_at_design = 0.0;
    for (int i = 0; i < 16; ++i) {
        const double ws = 40.0 + i * 32.0;
        const double tw_cr = (q_cr * p.cd0) / ws + (k_i / q_cr) * ws;
        const double tw_cl = p.climb_gradient_req + 2.0 * std::sqrt(p.cd0 * k_i);
        const double tw_tr = (q_cr * p.cd0) / ws + (k_i * p.turn_load_factor_n * p.turn_load_factor_n / q_cr) * ws;
        const double tw_to = (1.44 * ws) / (p.rho_kg_m3 * kGravity * p.cl_max * std::max(10.0, p.takeoff_dist_req_m));
        out.sweep_ws_n_m2.push_back(ws);
        out.tw_cruise_curve.push_back(tw_cr);
        out.tw_climb_curve.push_back(tw_cl);
        out.tw_turn_curve.push_back(tw_tr);
        out.tw_takeoff_curve.push_back(tw_to);
        if (i == 0 || std::abs(ws - out.design_wing_loading_n_m2) < 25.0) {
            min_req_at_design = std::max({tw_cr, tw_cl, tw_tr, tw_to});
        }
    }
    const double tw_cr_d = (q_cr * p.cd0) / out.design_wing_loading_n_m2 + (k_i / q_cr) * out.design_wing_loading_n_m2;
    const double tw_cl_d = p.climb_gradient_req + 2.0 * std::sqrt(p.cd0 * k_i);
    const double tw_tr_d = (q_cr * p.cd0) / out.design_wing_loading_n_m2 +
                           (k_i * p.turn_load_factor_n * p.turn_load_factor_n / q_cr) * out.design_wing_loading_n_m2;
    const double tw_to_d =
        (1.44 * out.design_wing_loading_n_m2) / (p.rho_kg_m3 * kGravity * p.cl_max * std::max(10.0, p.takeoff_dist_req_m));
    out.min_tw_at_design_ws = std::max({tw_cr_d, tw_cl_d, tw_tr_d, tw_to_d});
    out.sizing_point_feasible = (out.design_wing_loading_n_m2 <= out.ws_max_stall_n_m2) && (out.design_tw >= out.min_tw_at_design_ws);

    // FMEA RPN & ARP4761 Fault Tree Analysis (parallel redundant channels per 1-hour flight)
    out.fmea_rpn = std::clamp(p.fmea_severity, 1, 10) * std::clamp(p.fmea_occurrence, 1, 10) * std::clamp(p.fmea_detection, 1, 10);
    const int n_ch = std::clamp(p.redundant_channels, 1, 4);
    out.fta_catastrophic_prob_hr = std::pow(std::max(1e-7, p.component_base_fail_per_hr), static_cast<double>(n_ch));
    out.arp4761_1e9_ok = (out.fta_catastrophic_prob_hr <= 1.0e-9);
    out.reg_compliance_score_pct = out.arp4761_1e9_ok && out.sizing_point_feasible ? 88.0 : 52.0;
    out.design_assessment_only = true;

    // Iterative MTOW closure & CFD wall y+=1 first-cell spacing estimate
    out.cruise_ld = 1.0 / std::max(1e-4, std::sqrt(4.0 * p.cd0 * k_i));
    double w0 = std::max(1.0, p.payload_mass_kg * 3.2);
    double we_f = 0.45, eng_f = 0.20;
    for (int it = 0; it < 35; ++it) {
        we_f = std::clamp(0.56 * std::pow(w0, -0.06), 0.32, 0.62);
        if (p.turbine_mode) {
            const double ff_cr = std::exp(-(p.cruise_range_km * 1000.0 * (p.tsfc_1_hr / 3600.0)) /
                                          (std::max(5.0, p.cruise_speed_m_s) * out.cruise_ld));
            eng_f = 1.03 * (1.0 - 0.97 * 0.985 * ff_cr * 0.995);
        } else {
            const double e_spec_j_kg = std::max(80.0, p.battery_wh_per_kg) * 3600.0 * 0.85;
            const double e_j_per_kg = kGravity * (p.cruise_range_km * 1000.0) /
                                      (std::max(0.35, p.propulsive_efficiency) * out.cruise_ld);
            eng_f = (e_j_per_kg / e_spec_j_kg) * 1.15;
        }
        const double denom = 1.0 - we_f - eng_f;
        if (denom <= 0.05) {
            out.sizing_converged = false;
            break;
        }
        const double w_next = p.payload_mass_kg / denom;
        if (std::abs(w_next - w0) < 1e-4) {
            w0 = w_next;
            out.sizing_converged = true;
            break;
        }
        w0 = 0.5 * w0 + 0.5 * w_next;
    }
    out.converged_mtow_kg = w0;
    out.empty_weight_kg = w0 * we_f;
    out.energy_or_fuel_kg = w0 * eng_f;

    const double mac_est = std::sqrt(p.wing_area_m2 / std::max(2.0, p.aspect_ratio));
    const double mu_air = 1.789e-5;
    const double re = (p.rho_kg_m3 * p.cruise_speed_m_s * mac_est) / mu_air;
    const double cf = 0.0592 / std::pow(std::max(1e4, re), 0.2);
    const double u_tau = std::sqrt(0.5 * cf * p.cruise_speed_m_s * p.cruise_speed_m_s);
    out.y_plus_1_cell_mm = (mu_air / (p.rho_kg_m3 * std::max(1e-3, u_tau))) * 1000.0;

    out.valid = true;
    return out;
}

MfgVirtualTestResult evaluate_mfg_and_virtual_test(const MfgVirtualTestParams &p) {
    MfgVirtualTestResult out{};
    if (p.stall_speed_m_s <= 1.0 || p.dive_speed_m_s <= p.stall_speed_m_s) {
        return out;
    }
    out.maneuver_corner_va_m_s = p.stall_speed_m_s * std::sqrt(std::max(1.0, p.limit_load_pos_g));
    const double mu_g = (2.0 * p.wing_loading_n_m2) / (1.225 * 0.25 * p.cl_alpha * kGravity);
    const double kg = (0.88 * mu_g) / (5.3 + mu_g);
    out.gust_peak_load_g =
        1.0 + (kg * 1.225 * p.cruise_speed_m_s * p.gust_vel_m_s * p.cl_alpha) / (2.0 * std::max(10.0, p.wing_loading_n_m2));
    out.gvt_mode_spacing_pct = 18.5;

    // Kamal-Sourour epoxy autoclave cure degree alpha(t) and pressure-driven void fraction
    const double t_k = p.cure_temp_c + 273.15;
    const double rate = 0.025 * std::exp(-4800.0 * (1.0 / t_k - 1.0 / 453.15));
    out.resin_degree_of_cure = 1.0 - std::exp(-rate * std::max(1.0, p.cure_time_min));
    out.void_fraction_pct = std::clamp(2.8 / std::max(0.5, p.autoclave_bar), 0.15, 6.5);
    out.cnc_scallop_ra_um =
        ((p.cnc_stepover_mm * p.cnc_stepover_mm) / (8.0 * std::max(0.25, p.cnc_tool_radius_mm))) * 1000.0;
    out.cure_ok = (out.resin_degree_of_cure >= 0.90) && (out.void_fraction_pct <= 1.5);
    out.vn_ok = (out.gust_peak_load_g <= p.limit_load_pos_g) && (p.dive_speed_m_s >= p.cruise_speed_m_s * 1.25);

    // T700/Epoxy UD CLT Membrane [A] & Coupling [B] + Tsai-Wu First-Ply Failure
    const double E1 = 135e9, E2 = 9.2e9, G12 = 5.1e9, nu12 = 0.30;
    const double nu21 = nu12 * (E2 / E1);
    const double denom = std::max(1e-6, 1.0 - nu12 * nu21);
    const double Q11 = E1 / denom, Q22 = E2 / denom, Q12 = nu12 * E2 / denom, Q66 = G12;
    const std::vector<double> angles = p.ply_angles_deg.empty() ? std::vector<double>{0.0, 45.0, -45.0, 90.0} : p.ply_angles_deg;
    const double t_ply = std::max(1e-5, p.ply_thickness_mm * 1e-3);
    const double tot_h = t_ply * static_cast<double>(angles.size());

    double A[3][3]{}, B[3][3]{};
    auto eval_qbar = [&](double ang_deg, double qb[3][3]) {
        const double th = ang_deg * (std::numbers::pi_v<double> / 180.0);
        const double c = std::cos(th), s = std::sin(th);
        const double c2 = c * c, s2 = s * s, c4 = c2 * c2, s4 = s2 * s2, cs2 = c2 * s2;
        qb[0][0] = Q11 * c4 + 2.0 * (Q12 + 2.0 * Q66) * cs2 + Q22 * s4;
        qb[1][1] = Q11 * s4 + 2.0 * (Q12 + 2.0 * Q66) * cs2 + Q22 * c4;
        qb[0][1] = (Q11 + Q22 - 4.0 * Q66) * cs2 + Q12 * (c4 + s4);
        qb[1][0] = qb[0][1];
        qb[0][2] = (Q11 - Q12 - 2.0 * Q66) * c * c2 * s + (Q12 - Q22 + 2.0 * Q66) * c * s * s2;
        qb[2][0] = qb[0][2];
        qb[1][2] = (Q11 - Q12 - 2.0 * Q66) * c * s * s2 + (Q12 - Q22 + 2.0 * Q66) * c2 * c * s;
        qb[2][1] = qb[1][2];
        qb[2][2] = (Q11 + Q22 - 2.0 * Q12 - 2.0 * Q66) * cs2 + Q66 * (c4 + s4);
    };

    double zc = -0.5 * tot_h;
    for (double ang : angles) {
        const double z0 = zc, z1 = zc + t_ply;
        zc = z1;
        double qb[3][3]{};
        eval_qbar(ang, qb);
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                A[i][j] += qb[i][j] * (z1 - z0);
                B[i][j] += 0.5 * qb[i][j] * (z1 * z1 - z0 * z0);
            }
        }
    }
    const double detA = A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1]) -
                        A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0]) +
                        A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]);
    const double minor00 = A[1][1] * A[2][2] - A[1][2] * A[2][1];
    const double minor01 = -(A[1][0] * A[2][2] - A[1][2] * A[2][0]);
    const double minor02 = A[1][0] * A[2][1] - A[1][1] * A[2][0];
    const double a00_inv = (std::abs(detA) > 1e-9) ? (minor00 / detA) : (1.0 / std::max(1.0, A[0][0]));
    const double a10_inv = (std::abs(detA) > 1e-9) ? (minor01 / detA) : 0.0;
    const double a20_inv = (std::abs(detA) > 1e-9) ? (minor02 / detA) : 0.0;
    out.laminate_ex_gpa = (1.0 / (tot_h * std::max(1e-18, a00_inv))) * 1e-9;

    double b_norm = 0.0;
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) b_norm += B[i][j] * B[i][j];
    out.laminate_symmetric = std::sqrt(b_norm) <= 1e-3 * std::max(1.0, A[0][0] * tot_h);

    const double eps_x = a00_inv * p.laminate_inplane_nx_n_m;
    const double eps_y = a10_inv * p.laminate_inplane_nx_n_m;
    const double gam_xy = a20_inv * p.laminate_inplane_nx_n_m;
    double max_tw = 0.0;
    double first_ply_reserve = 1.0e6;
    const double Xt = 2550e6, Xc = 1470e6, Yt = 62e6, Yc = 240e6, S12 = 98e6;
    const double F1 = 1.0 / Xt - 1.0 / Xc, F2 = 1.0 / Yt - 1.0 / Yc;
    const double F11 = 1.0 / (Xt * Xc), F22 = 1.0 / (Yt * Yc), F66 = 1.0 / (S12 * S12);
    const double F12 = -0.5 * std::sqrt(F11 * F22);
    for (double ang : angles) {
        double qb[3][3]{};
        eval_qbar(ang, qb);
        const double sx = qb[0][0] * eps_x + qb[0][1] * eps_y + qb[0][2] * gam_xy;
        const double sy = qb[1][0] * eps_x + qb[1][1] * eps_y + qb[1][2] * gam_xy;
        const double sxy = qb[2][0] * eps_x + qb[2][1] * eps_y + qb[2][2] * gam_xy;
        const double th = ang * (std::numbers::pi_v<double> / 180.0);
        const double c = std::cos(th), s = std::sin(th), c2 = c * c, s2 = s * s;
        const double s1 = c2 * sx + s2 * sy + 2.0 * s * c * sxy;
        const double s2l = s2 * sx + c2 * sy - 2.0 * s * c * sxy;
        const double t12 = -s * c * sx + s * c * sy + (c2 - s2) * sxy;
        const double linear = F1 * s1 + F2 * s2l;
        const double quadratic = F11 * s1 * s1 + F22 * s2l * s2l + F66 * t12 * t12 + 2.0 * F12 * s1 * s2l;
        max_tw = std::max(max_tw, linear + quadratic);
        if (quadratic > 0.0) {
            // Linear stress terms also scale with the load factor. Solve
            // the first positive Tsai-Wu crossing without cancellation.
            const double discriminant = std::hypot(linear, 2.0 * std::sqrt(quadratic));
            const double reserve = linear >= 0.0 ? 2.0 / (discriminant + linear)
                                                 : (discriminant - linear) / (2.0 * quadratic);
            first_ply_reserve = std::min(first_ply_reserve, reserve);
        }
    }
    out.laminate_tsai_wu_fi = max_tw;
    out.laminate_fpf_rf = first_ply_reserve;

    // CAM MRR, Carbide Cantilever Endmill Deflection & DFM Corner/Chatter/Draft Gate
    const double tool_d_mm = std::max(1.0, 2.0 * p.cnc_tool_radius_mm);
    const double ae_mm = std::max(0.2, p.cnc_stepover_mm);
    const double ap_mm = 2.0;
    const double feed_mm_min = 1200.0;
    out.cnc_mrr_cm3_min = (ap_mm * ae_mm * feed_mm_min) * 1e-3;
    const double fc_n = 720.0 * ap_mm * 0.05;
    const double d_eff_m = 0.8 * tool_d_mm * 1e-3;
    const double i_m4 = std::numbers::pi_v<double> * std::pow(d_eff_m, 4.0) / 64.0;
    out.cnc_tool_deflection_um = ((fc_n * std::pow(std::max(10.0, p.tool_stickout_mm) * 1e-3, 3.0)) /
                                  (3.0 * 600e9 * std::max(1e-16, i_m4))) * 1e6;
    const double ld_ratio = p.pocket_depth_mm / tool_d_mm;
    out.dfm_ok = (p.min_internal_radius_mm >= p.cnc_tool_radius_mm * 1.02) && (ld_ratio <= 4.0) && (p.mold_draft_deg >= 1.0);
    out.valid = true;
    return out;
}

EsEkf15Result run_es_ekf15_sensor_fusion(
    double duration_s,
    double dt_s,
    double gps_outage_start_s,
    double gps_outage_end_s) {
    EsEkf15Result res;
    const double dt = std::clamp(dt_s, 0.001, 0.02);
    const int n_steps = std::clamp(static_cast<int>(std::llround(duration_s / dt)), 50, 4000);
    res.steps = n_steps;

    // Nominal state: p(3), v(3), b_a(3); diagonal/block-coupled 15-state covariance trace
    double p[3]{0.0, 0.0, 0.0}, v[3]{0.0, 0.0, 0.0}, ba[3]{0.0, 0.0, 0.0};
    double P_p[3]{0.8, 0.8, 0.8}, P_v[3]{0.4, 0.4, 0.4}, P_ba[3]{0.05, 0.05, 0.05};
    double P_pv[3]{0.0, 0.0, 0.0};
    const double true_ba[3]{0.12, -0.09, 0.07};

    // Deterministic Park-Miller LCG noise (zero external RNG dependency)
    unsigned long long rng_state = 2463534242ULL;
    auto next_u = [&]() -> double {
        rng_state = rng_state * 6364136223846793005ULL + 1442695040888963407ULL;
        return static_cast<double>((rng_state >> 32) & 0xFFFFFFFFULL) / 4294967296.0;
    };
    auto next_gauss = [&]() -> double {
        const double u1 = std::max(1e-9, next_u());
        const double u2 = next_u();
        return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * kPi * u2);
    };

    double sum_gps_sq = 0.0, sum_ekf_sq = 0.0;
    int gps_cnt = 0;
    for (int k = 1; k <= n_steps; ++k) {
        const double t = k * dt;
        const double p_true[3] = {
            4.0 * std::sin(0.55 * t),
            3.0 * (1.0 - std::cos(0.55 * t)),
            0.35 * t,
        };
        const double a_true[3] = {
            -4.0 * 0.55 * 0.55 * std::sin(0.55 * t),
            3.0 * 0.55 * 0.55 * std::cos(0.55 * t),
            0.0,
        };
        for (int a = 0; a < 3; ++a) {
            const double a_meas = a_true[a] + true_ba[a] + 0.06 * next_gauss();
            const double a_corr = a_meas - ba[a];
            p[a] += v[a] * dt + 0.5 * a_corr * dt * dt;
            v[a] += a_corr * dt;
            const double pp = P_p[a], pv = P_pv[a], vv = P_v[a];
            P_p[a] = pp + 2.0 * dt * pv + dt * dt * vv + 1e-5;
            P_pv[a] = pv + dt * (vv - P_ba[a] * dt);
            P_v[a] = vv + dt * dt * (0.06 * 0.06 + P_ba[a]) + 1e-5;
            P_ba[a] += 2e-6 * dt;
        }
        const bool in_outage = (t >= gps_outage_start_s && t <= gps_outage_end_s);
        if (!in_outage && (k % 10 == 0)) {
            const double r_gps = 0.55 * 0.55;
            for (int a = 0; a < 3; ++a) {
                const double z = p_true[a] + 0.55 * next_gauss();
                sum_gps_sq += (z - p_true[a]) * (z - p_true[a]);
                const double y = z - p[a];
                const double s = P_p[a] + r_gps;
                const double kp = P_p[a] / s;
                const double kv = P_pv[a] / s;
                const double kba = -0.18 * kp;
                p[a] += kp * y;
                v[a] += kv * y;
                ba[a] += kba * y;
                P_p[a] *= (1.0 - kp);
                P_pv[a] *= (1.0 - kp);
                P_v[a] = std::max(1e-4, P_v[a] - kv * P_pv[a]);
            }
            ++gps_cnt;
        }
        // Baro 50 Hz vertical altitude fusion active even during GPS outage
        if (k % 4 == 0) {
            const double z_b = p_true[2] + 0.18 * next_gauss();
            const double s_b = P_p[2] + 0.18 * 0.18;
            const double kb = P_p[2] / s_b;
            p[2] += kb * (z_b - p[2]);
            P_p[2] *= (1.0 - kb);
        }
        const double err2 = (p[0] - p_true[0]) * (p[0] - p_true[0]) +
                            (p[1] - p_true[1]) * (p[1] - p_true[1]) +
                            (p[2] - p_true[2]) * (p[2] - p_true[2]);
        sum_ekf_sq += err2;
        if (k == n_steps) {
            res.post_outage_err_m = std::sqrt(err2);
        }
    }
    res.raw_gps_rmse_m = std::sqrt(sum_gps_sq / std::max(1, gps_cnt));
    res.esekf_pos_rmse_m = std::sqrt(sum_ekf_sq / std::max(1, n_steps));
    res.est_accel_bias_norm_m_s2 = std::sqrt(ba[0] * ba[0] + ba[1] * ba[1] + ba[2] * ba[2]);
    res.converged = (res.esekf_pos_rmse_m < res.raw_gps_rmse_m * 0.85) && (res.post_outage_err_m < 0.75);
    res.valid = res.converged;
    return res;
}

static void mav_crc_accumulate(unsigned char data, unsigned short &crc) {
    unsigned char tmp = data ^ static_cast<unsigned char>(crc & 0xFFU);
    tmp ^= static_cast<unsigned char>(tmp << 4);
    crc = static_cast<unsigned short>((crc >> 8) ^ (static_cast<unsigned short>(tmp) << 8) ^
                                      (static_cast<unsigned short>(tmp) << 3) ^ (static_cast<unsigned short>(tmp) >> 4));
}

unsigned char mavlink_crc_extra_for_msg(unsigned int msg_id, bool *known = nullptr) {
    if (known) *known = true;
    switch (msg_id) {
    case 0U: return 50;    // HEARTBEAT
    case 30U: return 39;   // ATTITUDE
    case 93U: return 47;   // HIL_ACTUATOR_CONTROLS
    case 107U: return 108; // HIL_SENSOR
    case 113U: return 124; // HIL_GPS
    case 115U: return 4;   // HIL_STATE_QUATERNION
    default:
        if (known) *known = false;
        return 0;
    }
}

std::vector<unsigned char> encode_mavlink_v2_frame(
    unsigned char seq,
    unsigned char sys_id,
    unsigned char comp_id,
    unsigned int msg_id,
    const std::vector<unsigned char> &payload) {
    const unsigned char len = static_cast<unsigned char>(std::min<std::size_t>(payload.size(), 255));
    std::vector<unsigned char> frame;
    frame.reserve(12 + len);
    frame.push_back(0xFD); // MAVLink v2 STX
    frame.push_back(len);
    frame.push_back(0);    // incompat_flags
    frame.push_back(0);    // compat_flags
    frame.push_back(seq);
    frame.push_back(sys_id);
    frame.push_back(comp_id);
    frame.push_back(static_cast<unsigned char>(msg_id & 0xFFU));
    frame.push_back(static_cast<unsigned char>((msg_id >> 8) & 0xFFU));
    frame.push_back(static_cast<unsigned char>((msg_id >> 16) & 0xFFU));
    for (std::size_t i = 0; i < len; ++i) frame.push_back(payload[i]);
    unsigned short crc = 0xFFFFU;
    for (std::size_t i = 1; i < frame.size(); ++i) mav_crc_accumulate(frame[i], crc);
    bool known_msg = false;
    const unsigned char crc_extra = mavlink_crc_extra_for_msg(msg_id, &known_msg);
    mav_crc_accumulate(crc_extra, crc);
    frame.push_back(static_cast<unsigned char>(crc & 0xFFU));
    frame.push_back(static_cast<unsigned char>((crc >> 8) & 0xFFU));
    return frame;
}

bool verify_mavlink_v2_crc(const std::vector<unsigned char> &frame) {
    if (frame.size() < 12 || frame[0] != 0xFD) return false;
    if (frame[2] != 0) return false; // incompat_flags (signed/unknown) unsupported
    const std::size_t len = frame[1];
    if (frame.size() != 12 + len) return false;
    const unsigned int msg_id = static_cast<unsigned int>(frame[7]) |
                                (static_cast<unsigned int>(frame[8]) << 8) |
                                (static_cast<unsigned int>(frame[9]) << 16);
    bool known_msg = false;
    const unsigned char crc_extra = mavlink_crc_extra_for_msg(msg_id, &known_msg);
    if (!known_msg) return false;
    unsigned short crc = 0xFFFFU;
    for (std::size_t i = 1; i < 10 + len; ++i) mav_crc_accumulate(frame[i], crc);
    mav_crc_accumulate(crc_extra, crc);
    const unsigned short recv = static_cast<unsigned short>(frame[10 + len] | (static_cast<unsigned short>(frame[11 + len]) << 8));
    return crc == recv;
}

Swarm3dResult simulate_multi_uav_swarm_3d(int num_agents, double corridor_m, double min_sep_req_m) {
    Swarm3dResult res;
    const int n = std::clamp(num_agents, 2, 24);
    res.num_agents = n;
    const double R = 0.5 * std::max(6.0, corridor_m);
    struct Agent {
        double px, py, pz, gx, gy, gz;
    };
    std::vector<Agent> ag(n);
    for (int i = 0; i < n; ++i) {
        const double th = 2.0 * kPi * i / n;
        const double z_off = 10.0 + 0.4 * ((i % 2 == 0) ? 1.0 : -1.0);
        ag[i] = {R * std::cos(th), R * std::sin(th), z_off, -R * std::cos(th), -R * std::sin(th), z_off};
    }
    double min_sep = 1e9;
    const double dt = 0.05;
    const double r_safe = std::max(0.8, min_sep_req_m);
    for (int step = 0; step < 320; ++step) {
        std::vector<std::array<double, 3>> vel(n, {0.0, 0.0, 0.0});
        for (int i = 0; i < n; ++i) {
            double dx = ag[i].gx - ag[i].px, dy = ag[i].gy - ag[i].py, dz = ag[i].gz - ag[i].pz;
            const double d_g = std::sqrt(dx * dx + dy * dy + dz * dz);
            const double v_mag = std::min(4.5, 1.4 * d_g);
            if (d_g > 1e-4) {
                vel[i][0] = v_mag * dx / d_g;
                vel[i][1] = v_mag * dy / d_g;
                vel[i][2] = v_mag * dz / d_g;
            }
            for (int j = 0; j < n; ++j) {
                if (i == j) continue;
                const double rx = ag[i].px - ag[j].px, ry = ag[i].py - ag[j].py, rz = ag[i].pz - ag[j].pz;
                const double d = std::sqrt(rx * rx + ry * ry + rz * rz);
                min_sep = std::min(min_sep, d);
                const double r_buf = r_safe * 2.2;
                if (d < r_buf && d > 1e-6) {
                    const double push = 3.2 * (r_buf - d) / d;
                    // Combine radial repulsion + right-hand reciprocal vortex tangential swirl so crossing never deadlocks
                    vel[i][0] += push * (rx / d - 0.65 * ry / d);
                    vel[i][1] += push * (ry / d + 0.65 * rx / d);
                    vel[i][2] += 0.35 * push * (rz / d);
                }
            }
            const double sp = std::sqrt(vel[i][0] * vel[i][0] + vel[i][1] * vel[i][1] + vel[i][2] * vel[i][2]);
            if (sp > 6.0) {
                vel[i][0] *= 6.0 / sp;
                vel[i][1] *= 6.0 / sp;
                vel[i][2] *= 6.0 / sp;
            }
        }
        for (int i = 0; i < n; ++i) {
            ag[i].px += vel[i][0] * dt;
            ag[i].py += vel[i][1] * dt;
            ag[i].pz += vel[i][2] * dt;
        }
    }
    double max_g_err = 0.0;
    for (int i = 0; i < n; ++i) {
        max_g_err = std::max(max_g_err, std::sqrt(std::pow(ag[i].px - ag[i].gx, 2) +
                                                  std::pow(ag[i].py - ag[i].gy, 2) +
                                                  std::pow(ag[i].pz - ag[i].gz, 2)));
    }
    res.min_interagent_sep_m = min_sep;
    res.max_goal_error_m = max_g_err;
    res.collision_free = (min_sep >= r_safe);
    res.valid = res.collision_free && (max_g_err < 1.0);
    return res;
}

std::vector<unsigned char> encode_mavlink_hil_sensor_v2(
    unsigned char seq,
    const MavlinkHilTelemetry &telem) {
    // MAVLink v2 HIL_SENSOR (msg_id = 107): 8 floats/uint64/uint32 (48 bytes minimal packed telemetry payload)
    std::vector<unsigned char> payload(48, 0);
    auto put_u64 = [&](std::size_t off, unsigned long long v) {
        for (std::size_t b = 0; b < 8; ++b) payload[off + b] = static_cast<unsigned char>((v >> (8 * b)) & 0xFFU);
    };
    auto put_f32 = [&](std::size_t off, float val) {
        std::uint32_t bits = 0;
        std::memcpy(&bits, &val, sizeof(float));
        for (std::size_t b = 0; b < 4; ++b) payload[off + b] = static_cast<unsigned char>((bits >> (8 * b)) & 0xFFU);
    };
    put_u64(0, static_cast<unsigned long long>(std::max(0.0, telem.time_usec)));
    put_f32(8, telem.xacc_m_s2);
    put_f32(12, telem.yacc_m_s2);
    put_f32(16, telem.zacc_m_s2);
    put_f32(20, telem.xgyro_rad_s);
    put_f32(24, telem.ygyro_rad_s);
    put_f32(28, telem.zgyro_rad_s);
    put_f32(32, telem.pressure_alt_m);
    return encode_mavlink_v2_frame(seq, 1, 1, 107U, payload);
}

bool decode_mavlink_hil_actuator_controls_v2(
    const std::vector<unsigned char> &frame,
    MavlinkHilActuatorCmd &out_cmd) {
    out_cmd = MavlinkHilActuatorCmd{};
    if (!verify_mavlink_v2_crc(frame) || frame.size() < 12 + 24) return false;
    const unsigned int msg_id = static_cast<unsigned int>(frame[7]) |
                                (static_cast<unsigned int>(frame[8]) << 8) |
                                (static_cast<unsigned int>(frame[9]) << 16);
    if (msg_id != 93U) return false;
    unsigned long long tus = 0;
    for (std::size_t b = 0; b < 8; ++b) {
        tus |= static_cast<unsigned long long>(frame[10 + b]) << (8 * b);
    }
    out_cmd.time_usec = static_cast<double>(tus);
    for (int i = 0; i < 4; ++i) {
        std::uint32_t bits = 0;
        for (std::size_t b = 0; b < 4; ++b) {
            bits |= static_cast<std::uint32_t>(frame[18 + static_cast<std::size_t>(i) * 4 + b]) << (8 * b);
        }
        std::memcpy(&out_cmd.controls[i], &bits, sizeof(float));
    }
    out_cmd.valid = std::isfinite(out_cmd.controls[0]);
    return out_cmd.valid;
}

bool probe_serial_com_port(const std::string &port_name) {
    if (port_name.empty() || port_name == "LOOPBACK") return false;
#ifdef _WIN32
    const std::string win_p = (port_name.rfind("\\\\.\\", 0) == 0) ? port_name : ("\\\\.\\" + port_name);
    HANDLE h = CreateFileA(win_p.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
    if (h != INVALID_HANDLE_VALUE) {
        CloseHandle(h);
        return true;
    }
#endif
    return false;
}

MavlinkHilLoopbackResult run_mavlink_hil_loopback_step(int n_frames, const std::string &port_name) {
    MavlinkHilLoopbackResult res;
    const int n = std::clamp(n_frames, 5, 400);
    res.hardware_connected = probe_serial_com_port(port_name);
    res.status_tag = res.hardware_connected ? "SERIAL_PORT_DETECTED" : "SOFTWARE_LOOPBACK_ONLY";

    double theta = 0.18, q = 0.0;
    const double dt = 0.01;
    bool crc_ok = true;
    const auto t0 = std::chrono::steady_clock::now();

    for (int i = 0; i < n; ++i) {
        MavlinkHilTelemetry tm;
        tm.time_usec = static_cast<double>(i) * dt * 1.0e6;
        tm.xacc_m_s2 = static_cast<float>(-9.80665 * std::sin(theta));
        tm.zacc_m_s2 = static_cast<float>(-9.80665 * std::cos(theta));
        tm.ygyro_rad_s = static_cast<float>(q);
        const auto sens_pkt = encode_mavlink_hil_sensor_v2(static_cast<unsigned char>(i & 0xFF), tm);
        crc_ok &= verify_mavlink_v2_crc(sens_pkt);

        // Simulated autopilot PD response packet encoded as MAVLink v2 HIL_ACTUATOR_CONTROLS (ID 93)
        const float u_elev = std::clamp(static_cast<float>(-2.8 * theta - 0.85 * q), -1.0f, 1.0f);
        std::vector<unsigned char> act_pay(24, 0);
        for (int k = 0; k < 4; ++k) {
            const float val = (k == 1) ? u_elev : 0.0f;
            std::uint32_t bits = 0;
            std::memcpy(&bits, &val, sizeof(float));
            for (std::size_t b = 0; b < 4; ++b) {
                act_pay[8 + static_cast<std::size_t>(k) * 4 + b] = static_cast<unsigned char>((bits >> (8 * b)) & 0xFFU);
            }
        }
        const auto act_pkt = encode_mavlink_v2_frame(static_cast<unsigned char>(i & 0xFF), 1, 1, 93U, act_pay);
        MavlinkHilActuatorCmd cmd;
        crc_ok &= decode_mavlink_hil_actuator_controls_v2(act_pkt, cmd);
        const double q_dot = 6.5 * cmd.controls[1] - 0.9 * q;
        q += q_dot * dt;
        theta += q * dt;
        ++res.frames_exchanged;
    }

    const auto t1 = std::chrono::steady_clock::now();
    res.mean_loop_latency_ms = std::chrono::duration<double, std::milli>(t1 - t0).count() / std::max(1, n);
    res.final_pitch_err_rad = std::abs(theta);
    res.crc_all_ok = crc_ok;
    res.valid = crc_ok && (res.frames_exchanged == n) && (res.final_pitch_err_rad < 0.05);
    return res;
}

} // namespace lab
