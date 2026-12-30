#pragma once

namespace lab {

struct AircraftSubsystemsParams {
    double hyd_pressure_bar = 207.0; // 3000 psi nominal
    double hyd_flow_l_min = 18.0;
    double actuator_hinge_moment_nm = 85.0;
    double actuator_area_cm2 = 6.5;
    double actuator_lever_m = 0.09;
    double cabin_alt_m = 2400.0;
    double flight_alt_m = 11000.0;
    double avionics_heat_kw = 4.5;
    double icing_area_m2 = 1.6;
    double fuel_mass_kg = 120.0;
    double tank_length_m = 0.85;
    double ullage_o2_pct = 9.5; // OBIGGS inerted < 12%
    int bms_series_cells = 14;
    double bms_max_cell_mv_delta = 18.0;
    double touchdown_mass_kg = 420.0;
    double touchdown_speed_m_s = 28.0;
    double sink_speed_m_s = 2.6;
    double oleo_stroke_m = 0.22;
};

struct AircraftSubsystemsResult {
    bool valid = false;
    double hyd_pump_power_kw = 0.0;
    double actuator_margin = 0.0;
    double ecs_cooling_margin_kw = 0.0;
    double deicing_power_kw = 0.0;
    double fuel_slosh_hz = 0.0;
    bool obiggs_inert_ok = true;
    bool bms_balance_ok = true;
    double oleo_load_factor_g = 0.0;
    double brake_energy_mj = 0.0;
    double landing_stop_dist_m = 0.0;
    bool subsystems_ok = true;
};

struct SignaturesEmcParams {
    double radar_freq_ghz = 10.0; // X-band
    double aspect_deg = 0.0;
    double frontal_area_m2 = 0.45;
    bool faceted_shaping = true;
    bool s_duct_intake = true;
    bool internal_bay = true;
    double ram_thickness_mm = 1.8;
    double exhaust_temp_c = 620.0;
    double nozzle_area_m2 = 0.09;
    bool ir_shielded_nozzle = true;
    double radar_erp_dbw = 82.0;
    double jammer_erp_dbw = 45.0;
    int chaff_flare_packs = 60;
    double lightning_ka = 200.0; // SAE ARP5412 Zone 1A peak
    double emf_mesh_g_m2 = 145.0; // Expanded copper foil
    double cable_shield_db = 52.0;
};

struct SignaturesEmcResult {
    bool valid = false;
    double rcs_m2 = 0.0;
    double rcs_dbsm = 0.0;
    double ir_intensity_w_sr = 0.0;
    double rwr_detect_km = 0.0;
    double burn_through_km = 0.0;
    double chaff_endurance_s = 0.0;
    double lightning_temp_rise_c = 0.0;
    double hirf_induced_v = 0.0;
    bool lightning_emc_ok = true;
};

struct FaultTolHmiMroParams {
    int voter_channels = 3; // 1=Simplex, 3=TMR, 4=QMR
    double ch1_val = 10.1;
    double ch2_val = 10.2;
    double ch3_val = 28.5; // Faulted sensor channel injected to verify voter isolation
    double ch4_val = 10.15;
    double fault_tol_threshold = 1.5;
    double frame_budget_ms = 20.0;
    double wcet_exec_ms = 12.4;
    double c2_latency_ms = 18.0;
    bool aes256_gcm_c2 = true;
    int gnss_sats_visible = 9;
    double seat_over_nose_fov_deg = 16.0;
    double eject_vel_m_s = 22.0;
    double fin_height_m = 2.4;
    double gsuit_max_gz = 9.0;
    bool cfrp_bare_al_contact = false;
    double lru_mtbf_hours = 1800.0;
    int series_lrus = 6;
    double lru_swap_min = 25.0;
    bool plm_checked_out = false;
    // Scenario inputs only. These fields carry no authenticated release evidence.
    bool plm_has_verification_digest = false;
    bool external_physical_signoff = false;
};

struct FaultTolHmiMroResult {
    bool valid = false;
    double voted_output = 0.0;
    bool faulted_channel_isolated = false;
    double wcet_margin_pct = 0.0;
    bool deterministic_wcet_ok = true;
    bool raim_spoof_ok = true;
    bool ejection_tail_clear = true;
    double system_mtbf_hours = 0.0;
    double mttr_minutes = 0.0;
    bool galvanic_corrosion_risk = false;
    double recyclability_pct = 0.0;
    bool plm_release_gate_ok = false;
    bool offline_release_parity_ok = false;
    bool physical_acceptance_ready = false;
    bool scenario_plm_prerequisites_met = false;
};

AircraftSubsystemsResult evaluate_aircraft_subsystems(const AircraftSubsystemsParams &p);
SignaturesEmcResult evaluate_signatures_and_emc(const SignaturesEmcParams &p);
FaultTolHmiMroResult evaluate_ft_hmi_and_mro(const FaultTolHmiMroParams &p);

} // namespace lab
