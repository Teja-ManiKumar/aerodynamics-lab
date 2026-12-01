#pragma once

#include <vector>

namespace lab {

struct FlightDynamicsControlParams {
    double airspeed_m_s = 28.0;
    double mass_kg = 4.2;
    double wing_area_m2 = 0.48;
    double wingspan_m = 2.1;
    double mean_chord_m = 0.24;
    double ixx_kg_m2 = 0.18;
    double iyy_kg_m2 = 0.34;
    double izz_kg_m2 = 0.48;
    double static_margin_frac = 0.12;
    double cl_alpha = 4.9;
    double cm_q = -12.0;
    double cm_de = -1.10;
    double cn_beta = 0.10;
    double cl_beta = -0.08;
    double pid_kp = 1.8;
    double pid_ki = 0.35;
    double pid_kd = 0.22;
    double lqr_q_weight = 10.0;
    double lqr_r_weight = 1.0;
    int arinc429_rate_hz = 100;
    int mil1553_msgs_per_frame = 16;
};

struct FlightDynamicsControlResult {
    bool valid = false;
    double short_period_wn_rad_s = 0.0;
    double short_period_zeta = 0.0;
    double phugoid_wn_rad_s = 0.0;
    double phugoid_zeta = 0.0;
    double dutch_roll_wn_rad_s = 0.0;
    double dutch_roll_zeta = 0.0;
    double roll_tau_s = 0.0;
    double spiral_pole_1_s = 0.0;
    double lqr_k_theta = 0.0;
    double lqr_k_q = 0.0;
    double bode_gain_margin_db = 0.0;
    double bode_phase_margin_deg = 0.0;
    double arinc429_bus_util_pct = 0.0;
    double mil1553_bus_util_pct = 0.0;
    std::vector<double> bode_freq_rad_s;
    std::vector<double> bode_mag_db;
    std::vector<double> bode_phase_deg;
    bool modes_stable = true;
    bool control_margins_ok = true;
    int flying_qualities_level = 1;
    double tecs_crossover_hz = 0.0;
    double l1_lookahead_m = 0.0;
    double ekf15_pos_std_m = 0.0;
    bool hil_mavlink_ready = true;
};

struct CarpetSizingSafetyParams {
    double mass_kg = 4.5;
    double wing_area_m2 = 0.45;
    double max_thrust_n = 18.0;
    double cl_max = 1.45;
    double cd0 = 0.026;
    double aspect_ratio = 9.0;
    double e_oswald = 0.82;
    double stall_speed_req_m_s = 12.0;
    double cruise_speed_m_s = 26.0;
    double takeoff_dist_req_m = 60.0;
    double turn_load_factor_n = 2.0;
    double climb_gradient_req = 0.12;
    double rho_kg_m3 = 1.225;
    double component_base_fail_per_hr = 1.2e-4;
    int redundant_channels = 3;
    int fmea_severity = 7;
    int fmea_occurrence = 3;
    int fmea_detection = 2;
    int reg_standard_idx = 0; // 0=UAS/BVLOS, 1=FAR23, 2=FAR25, 3=FAR27
    double payload_mass_kg = 1.5;
    double cruise_range_km = 55.0;
    double battery_wh_per_kg = 240.0;
    double propulsive_efficiency = 0.74;
    bool turbine_mode = false;
    double tsfc_1_hr = 0.65;
};

struct CarpetSizingSafetyResult {
    bool valid = false;
    double design_wing_loading_n_m2 = 0.0;
    double design_tw = 0.0;
    double ws_max_stall_n_m2 = 0.0;
    double min_tw_at_design_ws = 0.0;
    bool sizing_point_feasible = false;
    std::vector<double> sweep_ws_n_m2;
    std::vector<double> tw_cruise_curve;
    std::vector<double> tw_climb_curve;
    std::vector<double> tw_turn_curve;
    std::vector<double> tw_takeoff_curve;
    int fmea_rpn = 0;
    double fta_catastrophic_prob_hr = 0.0;
    bool arp4761_1e9_ok = false;
    double reg_compliance_score_pct = 0.0;
    bool design_assessment_only = true;
    double converged_mtow_kg = 0.0;
    double empty_weight_kg = 0.0;
    double energy_or_fuel_kg = 0.0;
    double cruise_ld = 0.0;
    double y_plus_1_cell_mm = 0.0;
    bool sizing_converged = false;
};

struct MfgVirtualTestParams {
    double stall_speed_m_s = 12.0;
    double cruise_speed_m_s = 28.0;
    double dive_speed_m_s = 44.0;
    double limit_load_pos_g = 3.8;
    double limit_load_neg_g = -1.52;
    double gust_vel_m_s = 15.24;
    double wing_loading_n_m2 = 450.0;
    double cl_alpha = 4.9;
    double cure_temp_c = 180.0;
    double cure_time_min = 120.0;
    double autoclave_bar = 6.5;
    double cnc_stepover_mm = 0.25;
    double cnc_tool_radius_mm = 3.0;
    std::vector<double> ply_angles_deg{0.0, 45.0, -45.0, 90.0, 90.0, -45.0, 45.0, 0.0};
    double ply_thickness_mm = 0.15;
    double laminate_inplane_nx_n_m = 45000.0;
    double min_internal_radius_mm = 3.5;
    double pocket_depth_mm = 12.0;
    double tool_stickout_mm = 24.0;
    double mold_draft_deg = 2.0;
};

struct MfgVirtualTestResult {
    bool valid = false;
    double maneuver_corner_va_m_s = 0.0;
    double gust_peak_load_g = 0.0;
    double gvt_mode_spacing_pct = 0.0;
    double resin_degree_of_cure = 0.0;
    double void_fraction_pct = 0.0;
    double cnc_scallop_ra_um = 0.0;
    bool cure_ok = true;
    bool vn_ok = true;
    double laminate_ex_gpa = 54.0;
    double laminate_tsai_wu_fi = 0.0;
    double laminate_fpf_rf = 5.0;
    bool laminate_symmetric = true;
    double cnc_mrr_cm3_min = 0.0;
    double cnc_tool_deflection_um = 0.0;
    bool dfm_ok = true;
};

FlightDynamicsControlResult evaluate_flight_dynamics_and_control(const FlightDynamicsControlParams &p);
CarpetSizingSafetyResult evaluate_carpet_sizing_and_safety(const CarpetSizingSafetyParams &p);
MfgVirtualTestResult evaluate_mfg_and_virtual_test(const MfgVirtualTestParams &p);

} // namespace lab
