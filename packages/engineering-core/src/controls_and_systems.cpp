#include "lab/controls_and_systems.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace lab {
namespace {
constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kGravity = 9.80665;
} // namespace

FlightDynamicsControlResult evaluate_flight_dynamics_and_control(const FlightDynamicsControlParams &p) {
    FlightDynamicsControlResult out{};
    if (p.airspeed_m_s <= 1.0 || p.mass_kg <= 0.05 || p.wing_area_m2 <= 0.01 || p.iyy_kg_m2 <= 1e-5) {
        return out;
    }
    const double v = p.airspeed_m_s;
    const double q_bar = 0.5 * 1.225 * v * v;
    const double cm_alpha = -std::max(0.05, p.cl_alpha * p.static_margin_frac);

    // Longitudinal Short-Period & Phugoid dimensional approximations
    const double m_alpha = (q_bar * p.wing_area_m2 * p.mean_chord_m * cm_alpha) / p.iyy_kg_m2;
    const double m_q = (q_bar * p.wing_area_m2 * p.mean_chord_m * p.mean_chord_m * p.cm_q) / (2.0 * v * p.iyy_kg_m2);
    const double z_w = -(q_bar * p.wing_area_m2 * p.cl_alpha) / (p.mass_kg * v);
    const double sp_wn2 = std::max(0.5, z_w * m_q - m_alpha);
    out.short_period_wn_rad_s = std::sqrt(sp_wn2);
    out.short_period_zeta = std::max(0.05, -(z_w + m_q) / (2.0 * out.short_period_wn_rad_s));

    out.phugoid_wn_rad_s = (std::sqrt(2.0) * kGravity) / v;
    out.phugoid_zeta = 0.055; // Lightly damped L/D ~ 13 phugoid baseline

    // Lateral-Directional Dutch Roll, Roll Subsidence, Spiral Mode
    const double n_beta = (q_bar * p.wing_area_m2 * p.wingspan_m * std::max(0.02, p.cn_beta)) / std::max(1e-4, p.izz_kg_m2);
    const double n_r = -(q_bar * p.wing_area_m2 * p.wingspan_m * p.wingspan_m * 0.14) / (2.0 * v * std::max(1e-4, p.izz_kg_m2));
    out.dutch_roll_wn_rad_s = std::sqrt(std::max(0.2, n_beta));
    out.dutch_roll_zeta = std::clamp(-n_r / (2.0 * out.dutch_roll_wn_rad_s) + 0.08, 0.02, 0.9);
    const double l_p = -(q_bar * p.wing_area_m2 * p.wingspan_m * p.wingspan_m * 0.45) / (2.0 * v * std::max(1e-4, p.ixx_kg_m2));
    out.roll_tau_s = 1.0 / std::max(0.2, -l_p);
    out.spiral_pole_1_s = -0.02 + 0.04 * (0.04 + p.cl_beta); // Dihedral < 0 stabilizes spiral mode

    // 2-state Algebraic Riccati (CARE) iterative solver for pitch loop x=[theta, q], u=delta_e
    const double b_ctrl = std::abs((q_bar * p.wing_area_m2 * p.mean_chord_m * p.cm_de) / p.iyy_kg_m2);
    const double r_inv = 1.0 / std::max(0.01, p.lqr_r_weight);
    double p00 = 1.0, p01 = 0.1, p11 = 1.0;
    const double a01 = 1.0, a10 = m_alpha, a11 = m_q + z_w;
    for (int it = 0; it < 200; ++it) {
        const double b2r = b_ctrl * b_ctrl * r_inv;
        const double dp00 = 2.0 * a10 * p01 + p.lqr_q_weight - b2r * p01 * p01;
        const double dp01 = a01 * p00 + a11 * p01 + a10 * p11 - b2r * p01 * p11;
        const double dp11 = 2.0 * (a01 * p01 + a11 * p11) + 0.25 * p.lqr_q_weight - b2r * p11 * p11;
        p00 = std::max(1e-4, p00 + 0.005 * dp00);
        p01 += 0.005 * dp01;
        p11 = std::max(1e-4, p11 + 0.005 * dp11);
    }
    out.lqr_k_theta = b_ctrl * r_inv * p01;
    out.lqr_k_q = b_ctrl * r_inv * p11;

    // Bode frequency sweep on PID + Pitch Plant with 15 ms actuator lag
    out.bode_freq_rad_s.clear();
    out.bode_mag_db.clear();
    out.bode_phase_deg.clear();
    double gm_db = 24.0;
    double pm_deg = 75.0;
    for (int k = 0; k < 20; ++k) {
        const double w = 0.4 * std::pow(1.45, k);
        // Open-loop G(jw) ~ (kp + kd*jw + ki/(jw)) * b_ctrl / (-w^2 + j*w*(-a11) + sp_wn2) * exp(-j*w*0.015)
        const double num_re = p.pid_kp * b_ctrl;
        const double num_im = (p.pid_kd * w - p.pid_ki / w) * b_ctrl;
        const double den_re = sp_wn2 - w * w;
        const double den_im = w * std::max(0.5, -a11);
        const double mag = std::hypot(num_re, num_im) / std::max(1e-4, std::hypot(den_re, den_im));
        double phase = (std::atan2(num_im, num_re) - std::atan2(den_im, den_re) - w * 0.015) * (180.0 / kPi);
        while (phase > 0.0) phase -= 360.0;
        const double mag_db = 20.0 * std::log10(std::max(1e-4, mag));
        out.bode_freq_rad_s.push_back(w);
        out.bode_mag_db.push_back(mag_db);
        out.bode_phase_deg.push_back(phase);
        if (std::abs(mag_db) < 3.5) {
            pm_deg = std::min(pm_deg, 180.0 + phase);
        }
        if (phase <= -175.0 && phase >= -195.0) {
            gm_db = std::min(gm_db, -mag_db);
        }
    }
    out.bode_gain_margin_db = gm_db;
    out.bode_phase_margin_deg = std::max(0.0, pm_deg);

    // Avionics Data Buses: ARINC 429 (100 kbps, 32-bit/word) & MIL-STD-1553B (1 Mbps, 20-bit words)
    out.arinc429_bus_util_pct = (static_cast<double>(p.arinc429_rate_hz) * 18.0 * 32.0 / 100000.0) * 100.0;
    out.mil1553_bus_util_pct = (static_cast<double>(p.mil1553_msgs_per_frame) * 50.0 * 640.0 / 1000000.0) * 100.0;
    out.modes_stable = (out.short_period_zeta >= 0.30) && (out.dutch_roll_zeta >= 0.08) && (out.spiral_pole_1_s <= 0.05);
    out.control_margins_ok = (out.bode_gain_margin_db >= 6.0) && (out.bode_phase_margin_deg >= 35.0) &&
                             (out.arinc429_bus_util_pct <= 70.0) && (out.mil1553_bus_util_pct <= 70.0);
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
    out.valid = true;
    return out;
}

} // namespace lab
