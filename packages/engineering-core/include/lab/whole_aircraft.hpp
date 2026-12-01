#pragma once

namespace lab {

struct CoupledJetParams {
    double mach = 0.30;
    double altitude_m = 0.0;
    double oat_c = 25.0;
    double wing_area_m2 = 0.35;
    double sweep_deg = 26.0;
    double wing_tc_ratio = 0.09;
    double cl_incomp = 0.25;
    double intake_area_m2 = 0.0032;
    double nozzle_area_ratio = 1.15; // A_exit / A_throat
    double throttle_frac = 0.85;
    double static_thrust_n = 44.15;
    double max_egt_c = 720.0;
    double max_mach = 1.65;
    double fuel_mass_kg = 0.85;
    double fuel_flow_max_kg_min = 0.150;
    double total_mass_kg = 4.9;
    double mfg_tolerance_frac = 0.05;
    int cooling_grade = 1; // 0=poor, 1=med, 2=good
    bool is_turbine = true;
    bool afterburner_on = false;
    bool ramjet_mode = false;
    double skin_limit_c = 1100.0; // Inconel-X / Titanium high-Mach limit
};

struct CoupledJetResult {
    bool valid = false;
    double inlet_recovery_eta = 1.0;
    double spillage_cd = 0.0;
    double nozzle_thrust_n = 0.0;
    double mdot_kg_s = 0.0;
    double egt_c = 500.0;
    double skin_temp_c = 25.0;
    double mach_dd = 0.80;
    double cd_wave = 0.0;
    double mach_cone_half_angle_deg = 90.0;
    double fuel_endurance_min = 0.0;
    bool egt_ok = true;
    bool skin_ok = true;
    bool mach_ok = true;
    bool thrust_ok = true;
};

struct AirlinerPressurizationParams {
    double altitude_m = 12500.0;
    double mach = 0.85;
    double fuselage_radius_m = 2.85;
    double skin_thickness_m = 0.0022;
    double alloy_allowable_pa = 240.0e6;
    double cl_design = 0.50;
    double cd_total = 0.027;
};

struct AirlinerPressurizationResult {
    bool valid = false;
    double cabin_delta_p_kpa = 0.0;
    double hoop_stress_mpa = 0.0;
    double hoop_fos = 0.0;
    double lift_to_drag = 0.0;
    bool press_ok = true;
    bool crm_ld_ok = true;
};

struct CargoSlungLoadParams {
    double carrier_mass_kg = 4.2;
    double cargo_mass_kg = 1.8;
    double cable_length_m = 1.2;
    double box_area_m2 = 0.09;
    double box_cd = 1.35;
    double cg_offset_m = 0.02;
    double airspeed_m_s = 12.0;
    double rho_kg_m3 = 1.225;
    double max_thrust_n = 92.0;
    bool payload_released = false;
};

struct CargoSlungLoadResult {
    bool valid = false;
    double effective_mass_kg = 0.0;
    double pendulum_freq_hz = 0.0;
    double blowback_drag_n = 0.0;
    double trail_angle_deg = 0.0;
    double cg_offset_torque_nm = 0.0;
    double residual_tw = 0.0;
    bool stable_ok = false;
};

struct CreatorArchetypeParams {
    int mode = 0; // 0=Tailsitter, 1=FlyingWing
    double mass_kg = 1.4;
    double wingspan_m = 1.15;
    double wing_area_m2 = 0.28;
    double sweep_deg = 22.0;
    double max_thrust_n = 28.0;
    double airspeed_m_s = 14.0;
    double transition_pitch_deg = 70.0; // 90 = vertical hover, 0 = level cruise
    double elevon_deflect_deg = 12.0;
    double duct_area_ratio = 1.0;
    double rho_kg_m3 = 1.225;
};

struct CreatorArchetypeResult {
    bool valid = false;
    double propwash_slip_m_s = 0.0;
    double control_moment_nm = 0.0;
    double static_margin_pct = 0.0;
    double duct_thrust_gain = 1.0;
    double effective_lift_n = 0.0;
    bool authority_ok = false;
};

struct FastenerHarnessParams {
    int screw_size_idx = 2; // 0=M2, 1=M2.5, 2=M3, 3=M4, 4=M5, 5=M6
    bool titanium_grade5 = false;
    int fasteners_per_joint = 4;
    double joint_shear_load_n = 120.0;
    int wire_awg = 12; // 10,12,14,16,18,20,22
    double harness_length_m = 0.6;
    double continuous_current_a = 24.0;
    double axial_tension_load_n = 0.0;
    double joint_plate_thickness_m = 0.004;
    double plate_bearing_allow_mpa = 520.0;
    double nut_factor_k = 0.20;
    int harness_bundle_conductors = 4;
    double ambient_temp_c = 25.0;
    double altitude_m = 0.0;
};

struct FastenerHarnessResult {
    bool valid = false;
    double single_bolt_shear_n = 0.0;
    double joint_shear_fos = 0.0;
    double fastener_mass_kg = 0.0;
    double wire_drop_v = 0.0;
    double wire_mass_kg = 0.0;
    double wire_ampacity_a = 35.0;
    bool bolt_ok = false;
    bool wire_ok = false;
    double recommended_torque_nm = 0.0;
    double bolt_preload_n = 0.0;
    double bearing_fos = 10.0;
    double combined_interaction_ratio = 0.0;
    double bundle_derating_factor = 1.0;
};

struct ActiveFlowInventionParams {
    double airspeed_m_s = 120.0;
    double air_density_kg_m3 = 0.909;
    double wing_area_m2 = 3.8;
    double wingspan_m = 4.2;
    double sweep_deg = 32.0;
    int n_afc_slots = 14;
    double bleed_frac_pct = 4.6;
    double slot_jet_vel_m_s = 310.0;
    double core_mass_flow_kg_s = 14.0;
    bool backup_flaps_locked = true;
    int n_custom_effectors = 6;
};

struct ActiveFlowInventionResult {
    bool valid = false;
    double c_mu = 0.0;
    double delta_cl_afc = 0.0;
    double pitch_authority_cm = 0.0;
    double roll_authority_cl = 0.0;
    double thrust_penalty_pct = 0.0;
    double flapless_rcs_delta_dbsm = 0.0;
    int control_rank_6dof = 6;
    bool afc_authority_ok = false;
};

CoupledJetResult evaluate_coupled_jet_cycle(const CoupledJetParams &p);
AirlinerPressurizationResult evaluate_airliner_pressurization(const AirlinerPressurizationParams &p);
CargoSlungLoadResult evaluate_cargo_slung_load(const CargoSlungLoadParams &p);
CreatorArchetypeResult evaluate_creator_archetypes(const CreatorArchetypeParams &p);
FastenerHarnessResult evaluate_fastener_and_harness_safety(const FastenerHarnessParams &p);
ActiveFlowInventionResult evaluate_active_flow_and_invention(const ActiveFlowInventionParams &p);

} // namespace lab
