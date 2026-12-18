#pragma once

#include <string>
#include <vector>

namespace lab {

struct OrbitalTransferParams {
    double r1_alt_km = 400.0;        // Initial circular orbit altitude (km)
    double r2_alt_km = 35786.0;      // Target GEO / transfer altitude (km)
    double r_inter_alt_km = 70000.0; // Bi-elliptic apogee intermediate altitude (km)
    double inclination_deg = 28.5;
    double rw_momentum_cap_nms = 12.0;
    double disturbance_torque_nm = 1.5e-4;
    double rw_max_torque_nm = 0.08;
    double sc_inertia_kg_m2 = 45.0;
    double shielding_al_mm = 4.0;
    double mission_days = 365.0;
};

struct OrbitalTransferResult {
    bool valid = false;
    double hohmann_dv1_m_s = 0.0;
    double hohmann_dv2_m_s = 0.0;
    double hohmann_total_dv_m_s = 0.0;
    double hohmann_time_hr = 0.0;
    double bielliptic_total_dv_m_s = 0.0;
    double bielliptic_advantage_m_s = 0.0;
    double orbital_period_r1_min = 0.0;
    double j2_raan_drift_deg_day = 0.0;
    double j2_perigee_drift_deg_day = 0.0;
    double rw_saturation_hours = 0.0;
    double rw_slew_rate_deg_s = 0.0;
    double radiation_dose_krad = 0.0;
    bool attitude_ok = true;
    bool radiation_ok = true;
};

struct AreaRuleRansParams {
    double camber_frac = 0.04;
    double thickness_frac = 0.12;
    double alpha_deg = 4.5;
    double mach = 0.72;
    double reynolds = 3.2e6;
    double area_rule_bump_ratio = 1.18; // Ratio of local bump over Sears-Haack ideal (1.0 = ideal)
    bool vortex_generators = false;
    int fvm_cells_chord = 32;
};

struct AreaRuleRansResult {
    bool valid = false;
    double zhukovsky_cl = 0.0;
    double area_rule_wave_mult = 1.0;
    double sears_haack_cd_wave = 0.0;
    double vg_stall_bonus_deg = 0.0;
    double rans_cl = 0.0;
    double rans_cd = 0.0;
    double rans_cf_skin = 0.0;
    double rans_sep_xc = 1.0;
    double rans_residual_l2 = 0.0;
    std::vector<double> cp_upper;
    std::vector<double> cp_lower;
    bool converged = false;
};

struct AdvancedPropulsionCycleParams {
    double compressor_pr = 22.0;
    double compressor_efficiency = 0.86;
    double mass_flow_kg_s = 28.0;
    double surge_pressure_limit = 27.5;
    double piston_compression_ratio = 10.5;
    double piston_displacement_l = 2.0;
    double piston_rpm = 5200.0;
    bool diesel_cycle = false;
    double scramjet_mach = 6.5;
    double pde_fill_mach = 0.45;
};

struct AdvancedPropulsionCycleResult {
    bool valid = false;
    double compressor_surge_margin_pct = 0.0;
    bool surge_safe = true;
    double piston_otto_diesel_eta = 0.0;
    double piston_power_kw = 0.0;
    double piston_bsfc_g_kwh = 0.0;
    double scramjet_isp_s = 0.0;
    double scramjet_combustor_mach = 0.0;
    bool scramjet_thermal_choked = false;
    double pde_humphrey_eta = 0.0;
};

struct FlutterFractureParams {
    double airspeed_m_s = 55.0;
    double air_density_kg_m3 = 1.225;
    double half_chord_m = 0.14;
    double span_m = 1.8;
    double plunging_freq_hz = 14.0;
    double torsional_freq_hz = 34.0;
    double elastic_axis_a = -0.20; // Normalized half-chords aft of midchord
    double cg_offset_x_alpha = 0.18;
    double mass_ratio_mu = 24.0;
    double initial_crack_mm = 1.2;
    double fracture_toughness_mpa_sqrt_m = 32.0; // Al 7075-T6 default
    double stress_range_mpa = 85.0;
    double paris_c = 1.8e-11;
    double paris_m = 3.1;
    double torque_nm = 240.0;
    double closed_cell_area_m2 = 0.012;
    double web_thickness_m = 0.002;
    double web_shear_n = 4500.0;
    double web_height_m = 0.14;
    double skin_thickness_m = 0.0018;
    double rib_pitch_m = 0.20;
    double e_modulus_pa = 7.1e10;
    double g_modulus_pa = 2.69e10;
    double sweep_deg = 12.0;
    double compressive_skin_mpa = 22.0;
};

struct FlutterFractureResult {
    bool valid = false;
    bool flutter_crossing_observed = false;
    std::string flutter_status = "UNCHECKED";
    double flutter_speed_m_s = 0.0;
    double divergence_speed_m_s = 0.0;
    double flutter_margin = 1.0;
    bool flutter_safe = true;
    double critical_crack_mm = 0.0;
    double cycles_to_critical = 0.0;
    double ndi_interval_cycles = 0.0;
    double shear_flow_n_m = 0.0;
    double shear_center_offset_m = 0.0;
    double diagonal_tension_k = 0.0;
    bool fracture_safe = true;
    double first_bending_hz = 0.0;
    double first_torsion_hz = 0.0;
    double buckling_load_factor = 1.0;
    bool buckling_safe = true;
    double aeroelastic_lift_ratio = 1.0;
    double aileron_effectiveness = 1.0;
};

OrbitalTransferResult evaluate_orbital_and_transfer(const OrbitalTransferParams &p);
AreaRuleRansResult evaluate_zhukovsky_and_rans_2d(const AreaRuleRansParams &p);
AdvancedPropulsionCycleResult evaluate_advanced_propulsion_cycles(const AdvancedPropulsionCycleParams &p);
FlutterFractureResult evaluate_flutter_and_fracture(const FlutterFractureParams &p);

struct AltPropulsionParams {
    int mode = 0; // 0=Conventional Prop, 1=Ion (EHD), 2=Cyclorotor Drum
    bool toroidal_prop = false;
    double rotor_count = 4.0;
    double prop_diameter_m = 0.35;
    double emitter_area_m2 = 0.85;
    double ehd_voltage_kv = 32.0;
    double ehd_gap_mm = 25.0;
    double cyclorotor_radius_m = 0.14;
    double cyclorotor_span_m = 0.32;
    double cyclorotor_rpm = 1650.0;
    double pitch_amp_deg = 24.0;
    double vehicle_mass_kg = 2.2;
    // Mode 0 compares power at an explicit installed rotor operating point.
    double rotor_thrust_n = 0.0;
    double required_hover_thrust_n = 0.0;
    double air_density_kg_m3 = 1.225;
};

struct AltPropulsionResult {
    bool valid = false;
    double thrust_n = 0.0;
    double power_w = 0.0;
    double thrust_to_power_n_kw = 0.0;
    double ehd_field_kv_mm = 0.0;
    double acoustic_delta_dba = 0.0;
    double toroidal_ki_factor = 1.0;
    double toroidal_cd0_factor = 1.0;
    double cyclorotor_vector_angle_deg = 360.0;
    bool breakdown_safe = true;
    bool hover_feasible = false;
};

AltPropulsionResult evaluate_alternative_propulsion(const AltPropulsionParams &p);

} // namespace lab
