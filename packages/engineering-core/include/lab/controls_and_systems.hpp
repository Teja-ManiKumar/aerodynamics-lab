#pragma once

#include <string>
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
    double cm_alpha = 0.0;
    double short_period_wn_rad_s = 0.0;
    double short_period_zeta = 0.0;
    double short_period_max_eig_real = 0.0;
    double short_period_eig_residual = 0.0;
    double phugoid_wn_rad_s = 0.0;
    double phugoid_zeta = 0.0;
    double dutch_roll_wn_rad_s = 0.0;
    double dutch_roll_zeta = 0.0;
    double roll_tau_s = 0.0;
    double spiral_pole_1_s = 0.0;
    double lqr_k_theta = 0.0;
    double lqr_k_q = 0.0;
    bool lqr_converged = false;
    double lqr_riccati_residual = 0.0;
    bool lqr_closed_loop_stable = false;
    double bode_gain_margin_db = 0.0;
    double bode_phase_margin_deg = 0.0;
    bool bode_gain_margin_finite = false;
    bool bode_phase_margin_finite = false;
    double arinc429_bus_util_pct = 0.0;
    double mil1553_bus_util_pct = 0.0;
    std::vector<double> bode_freq_rad_s;
    std::vector<double> bode_mag_db;
    std::vector<double> bode_phase_deg;
    bool modes_stable = false;
    bool control_margins_ok = false;
    int flying_qualities_level = 0; // 0 = unavailable/unstable screening only
    double tecs_crossover_hz = 0.0;
    double l1_lookahead_m = 0.0;
    double ekf15_pos_std_m = 0.0;
    bool ekf15_pos_std_available = false;
    bool hil_mavlink_ready = false;
    std::string hil_status = "UNVERIFIED_OPEN_LOOP_ANALYSIS_ONLY";
};

struct LinearSystem2x2Stability {
    bool valid = false;
    bool stable = false;
    double eig1_real = 0.0;
    double eig1_imag = 0.0;
    double eig2_real = 0.0;
    double eig2_imag = 0.0;
    double max_eig_real = 0.0;
    double wn_rad_s = 0.0;
    double zeta = 0.0;
    double eigenpair_residual = 0.0;
};

LinearSystem2x2Stability evaluate_linear_2x2_stability(double a00, double a01, double a10, double a11);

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

struct EsEkf15Result {
    bool valid = false;
    int steps = 0;
    double raw_gps_rmse_m = 0.0;
    double esekf_pos_rmse_m = 0.0;
    double post_outage_err_m = 0.0;
    double est_accel_bias_norm_m_s2 = 0.0;
    bool converged = false;
};

struct Swarm3dResult {
    bool valid = false;
    int num_agents = 0;
    double min_interagent_sep_m = 0.0;
    double max_goal_error_m = 0.0;
    bool collision_free = false;
};

// 15-state Error-State EKF fusing biased 200 Hz IMU, Baro, Mag & delayed GPS with outage window
EsEkf15Result run_es_ekf15_sensor_fusion(
    double duration_s = 6.0,
    double dt_s = 0.005,
    double gps_outage_start_s = 2.5,
    double gps_outage_end_s = 4.0);

// Binary MAVLink v2 (0xFD) serializer & X.25 CRC-16 validator
std::vector<unsigned char> encode_mavlink_v2_frame(
    unsigned char seq,
    unsigned char sys_id,
    unsigned char comp_id,
    unsigned int msg_id,
    const std::vector<unsigned char> &payload);
bool verify_mavlink_v2_crc(const std::vector<unsigned char> &frame);

// 3D reciprocal velocity-obstacle multi-UAV swarm crossing corridor simulation
Swarm3dResult simulate_multi_uav_swarm_3d(
    int num_agents = 8,
    double corridor_m = 22.0,
    double min_sep_req_m = 1.6);

struct MavlinkHilTelemetry {
    double time_usec = 0.0;
    float xacc_m_s2 = 0.0f, yacc_m_s2 = 0.0f, zacc_m_s2 = -9.80665f;
    float xgyro_rad_s = 0.0f, ygyro_rad_s = 0.0f, zgyro_rad_s = 0.0f;
    float pressure_alt_m = 100.0f;
};

struct MavlinkHilActuatorCmd {
    bool valid = false;
    double time_usec = 0.0;
    float controls[4]{0.0f, 0.0f, 0.0f, 0.0f};
};

struct MavlinkHilLoopbackResult {
    bool valid = false;
    bool crc_all_ok = false;
    bool hardware_connected = false;
    int frames_exchanged = 0;
    double mean_loop_latency_ms = 0.0;
    double final_pitch_err_rad = 0.0;
    std::string status_tag = "SOFTWARE_LOOPBACK_ONLY";
};

// Binary MAVLink v2 (0xFD) HIL_SENSOR (ID 107) serializer & HIL_ACTUATOR_CONTROLS (ID 93) parser
std::vector<unsigned char> encode_mavlink_hil_sensor_v2(
    unsigned char seq,
    const MavlinkHilTelemetry &telem);
bool decode_mavlink_hil_actuator_controls_v2(
    const std::vector<unsigned char> &frame,
    MavlinkHilActuatorCmd &out_cmd);
bool probe_serial_com_port(const std::string &port_name);
MavlinkHilLoopbackResult run_mavlink_hil_loopback_step(
    int n_frames = 50,
    const std::string &port_name = "LOOPBACK");

} // namespace lab
