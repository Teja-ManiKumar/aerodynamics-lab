#pragma once

#include <array>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

namespace lab {

struct Coupled4WayParams {
    double airspeed_m_s = 32.0;
    double alpha_deg = 4.5;
    double wingspan_m = 2.10;
    double root_chord_m = 0.28;
    double structural_ei_nm2 = 95.0;
    double torsional_gj_nm2 = 62.0;
    double wall_heat_flux_w_m2 = 650.0;
    double battery_voc_v = 25.2;
    double battery_r0_ohm = 0.025;
    double prop_eta = 0.72;
    double mass_kg = 4.2;
    // Geometric MSL meters in [-500, 84852]. NaN overrides use the dry standard profile.
    double altitude_m = 0.0;
    double ambient_temp_k = std::numeric_limits<double>::quiet_NaN();
    double air_density_kg_m3 = std::numeric_limits<double>::quiet_NaN();
};

struct Coupled4WayResult {
    bool valid = false;
    bool converged = false;
    int fsi_iterations = 0;
    double rigid_lift_n = 0.0;
    double elastic_lift_n = 0.0;
    double tip_deflection_mm = 0.0;
    double tip_twist_deg = 0.0;
    double peak_wall_temp_k = 288.15;
    double required_elec_power_w = 0.0;
    double battery_bus_voltage_v = 25.2;
    double motor_current_a = 0.0;
    double final_residual_n = 1.0;
    bool structural_and_bus_ok = false;
    // Phase 8 multiphysics diagnostics & fail-closed flags
    double air_density_used_kg_m3 = 1.225;
    double ambient_temp_used_k = 288.15;
    double battery_max_power_w = 0.0;
    bool battery_voltage_collapse = false;
    bool twist_diverged = false;
    bool aitken_acceleration_used = true;
    bool aitken_scaled = true;
    double coupled_rel_residual = 1.0;
    double unscaled_displacement_residual_m = 0.0;
    double unscaled_twist_residual_rad = 0.0;
    std::string termination_reason = "NOT_RUN";
};

// Phase 8 End-to-End Coupled Aircraft Environmental Experiment
struct CoupledEnvExperimentCase {
    std::string case_name;
    // Geometric MSL meters in [-500, 84852]. The offset leaves standard pressure fixed.
    double altitude_m = 0.0;
    double temp_offset_k = 0.0;
    double steady_wind_x_m_s = 0.0;
    double gust_peak_w_m_s = 0.0;
    double lwc_g_m3 = 0.0;
    double exposure_min = 0.0;
    double duration_s = 1.0;
    // Optional continuous state/battery limits & segmentation parameters (backward compatible defaults)
    double battery_capacity_ah = 10.0;
    double battery_r0_ohm_override = std::numeric_limits<double>::quiet_NaN();
    double initial_soc_fraction = 1.0;
    double min_bus_voltage_v = 19.2;
    double max_pack_temp_c = 65.0;
    double pack_thermal_cap_j_k = 500.0;
    double pack_thermal_cond_w_k = 2.5;
    int n_segments = 4;
};

struct CoupledEnvExperimentResult {
    bool ok = false;
    bool aborted = false;
    bool terminated_early = false;
    bool voltage_cutoff_triggered = false;
    bool charge_exhausted = false;
    bool thermal_limit_exceeded = false;
    int completed_segments = 0;
    int sample_count = 0;
    double measurement_interval_s = 0.0;
    double final_time_s = 0.0;
    std::string sampling_method = "RK4_STEP_CONTINUOUS_INTEGRATION";
    std::string case_name;
    std::string qualification_status = "REDUCED_ORDER_COUPLED_SIMULATION_ONLY";
    std::string error_or_reason;
    double air_density_kg_m3 = 1.225;
    double air_temp_k = 288.15;
    double dynamic_viscosity_pa_s = 1.789e-5;
    double final_altitude_m = 0.0;
    double max_altitude_excursion_m = 0.0;
    double rms_altitude_error_m = 0.0;
    double min_bus_voltage_v = 0.0;
    double final_pack_temp_c = 25.0;
    double final_soc_pct = 100.0;
    double energy_consumed_j = 0.0;
    double arm_tip_deflection_mm = 0.0;
    double thermoelastic_strain_ppm = 0.0;
    double accreted_ice_mass_kg = 0.0;
};

struct CoupledEnvSuiteReport {
    bool valid = false;
    std::string summary;
    std::vector<CoupledEnvExperimentResult> cases;
};

struct DynamicMechanismResult {
    bool valid = false;
    int stations = 0;
    double peak_pin_force_n = 0.0;
    double peak_crank_torque_nm = 0.0;
    double peak_gear_lewis_mpa = 0.0;
    double mean_transmission_deg = 0.0;
    bool all_stations_closed = false;
};

struct Tier2EnduranceResult {
    bool valid = false;
    int cycles_completed = 0;
    int omp_threads = 1;
    double checksum = 0.0;
    double peak_scratch_kib = 0.0;
    bool zero_drift_ok = false;
};

// Fixed-point Aitken-accelerated 4-Way Aero <-> FEA Twist <-> Thermal <-> Propulsive Voltage Solver
Coupled4WayResult solve_coupled_4way_multiphysics(const Coupled4WayParams &p);

// End-to-End Aircraft Environmental Suite (ISA-1976 + 1-cos Gust + Coupled 6-DoF RK4 + Electrothermal + Arm Bending + Icing)
CoupledEnvExperimentResult run_coupled_aircraft_environment_case(const CoupledEnvExperimentCase &c);
CoupledEnvSuiteReport run_coupled_aircraft_environment_suite();

// Closed-loop 360-deg crank dynamic Newton-Euler 4-bar + involute gear bearing/pin load sweep
DynamicMechanismResult solve_dynamic_mechanism_trajectory(
    double crank_rpm = 180.0,
    double external_load_n = 380.0,
    int n_stations = 36);

// 10,000-cycle OpenMP batch + bounded-memory Tier-2 endurance stress test
Tier2EnduranceResult run_long_session_tier2_endurance(int cycles = 10000);

// Typed Multiphysics Interface Contracts, Checkpointing & Conservation Diagnostics (F6)
struct TwoBodyThermalConfig {
    double cap_a_j_k = 100.0;
    double cap_b_j_k = 200.0;
    double initial_temp_a_k = 330.0;
    double initial_temp_b_k = 300.0;
    double conductance_w_k = 2.0;
    double duration_s = 10.0;
    double macro_interval_h_s = 0.5;
    int substeps_per_macro = 1;
    bool implicit_coupling = true;
    int max_implicit_iters = 24;
    double tol_temp_k = 1e-10;
    int reject_trial_before_accept_step = -1; // If >= 0, simulates a rejected coupling trial + rollback
};

struct TwoBodyThermalResult {
    bool valid = false;
    bool converged = false;
    bool terminated_early = false;
    std::string termination_reason = "NOT_RUN";
    int accepted_steps = 0;
    int rejected_rollbacks = 0;
    int rejected_unconverged_intervals = 0;
    double final_time_s = 0.0;
    double final_temp_a_k = 0.0;
    double final_temp_b_k = 0.0;
    double analytical_eq_temp_k = 0.0;
    double analytical_temp_a_k = 0.0;
    double analytical_temp_b_k = 0.0;
    double max_state_err_k = 0.0;
    double total_energy_balance_err_j = 0.0;
    double interface_power_bond_residual_j = 0.0;
    std::vector<double> accepted_times_s;
    std::vector<double> accepted_temp_a_k;
    std::vector<double> accepted_temp_b_k;
};

struct ElectroThermalCouplingConfig {
    double source_voltage_v = 10.0;
    double resistor_ohm = 5.0;
    double thermal_cap_j_k = 200.0;
    double initial_temp_k = 298.15;
    double ambient_temp_k = 298.15;
    double thermal_cond_to_amb_w_k = 0.0;
    double duration_s = 10.0;
    double macro_interval_h_s = 1.0;
    // Optional finite battery capacity + earliest-event termination test (e.g., Q=0.01 Ah, z0=0.5, I=1 A -> t=18 s)
    bool use_finite_battery = false;
    double battery_capacity_ah = 0.01;
    double initial_soc_fraction = 0.5;
    int reject_trial_on_interval = -1; // For rollback invariance fixture
};

struct ElectroThermalCheckpoint {
    double time_s = 0.0;
    double soc_fraction = 1.0;
    double temp_k = 298.15;
    double cumulative_elec_energy_j = 0.0;
    double cumulative_heat_received_j = 0.0;
    std::size_t accepted_history_len = 0;
};

struct ElectroThermalCouplingResult {
    bool valid = false;
    bool aborted_early = false;
    std::string termination_reason = "NOT_RUN";
    int accepted_intervals = 0;
    int rollbacks_executed = 0;
    double computed_current_a = 0.0;
    double computed_resistor_power_w = 0.0;
    double final_time_s = 0.0;
    double final_soc_fraction = 1.0;
    double final_temp_k = 298.15;
    double delta_temp_k = 0.0;
    double cumulative_elec_energy_j = 0.0;
    double cumulative_heat_received_j = 0.0;
    double stored_thermal_energy_j = 0.0;
    double power_bond_residual_j = 0.0;
    std::vector<double> accepted_times_s;
    std::vector<double> accepted_temps_k;
    std::vector<double> accepted_socs;
};

struct InterfaceMappingReport {
    bool valid = false;
    bool row_sum_consistent = false;
    bool force_conserved = false;
    bool moment_conserved = false;
    bool virtual_work_conserved = false;
    double max_row_sum_err = 0.0;
    std::array<double, 3> source_force_n{0.0, 0.0, 0.0};
    std::array<double, 3> mapped_force_n{0.0, 0.0, 0.0};
    double force_err_n = 0.0;
    std::array<double, 3> source_moment_nm{0.0, 0.0, 0.0};
    std::array<double, 3> mapped_moment_nm{0.0, 0.0, 0.0};
    double moment_err_nm = 0.0;
    double source_virtual_work_j = 0.0;
    double mapped_virtual_work_j = 0.0;
    double virtual_work_err_j = 0.0;
    std::vector<std::array<double, 3>> mapped_displacements_m;
    std::vector<std::array<double, 3>> mapped_forces_n;
};

TwoBodyThermalResult solve_two_body_thermal_coupling(const TwoBodyThermalConfig &cfg);
ElectroThermalCouplingResult solve_dc_circuit_to_thermal_coupled(const ElectroThermalCouplingConfig &cfg);
InterfaceMappingReport evaluate_interface_mapping(
    const std::vector<std::array<double, 3>> &src_coords_m,
    const std::vector<std::array<double, 3>> &dst_coords_m,
    const std::vector<double> &H_rowmajor,
    const std::vector<std::array<double, 3>> &u_src_m,
    const std::vector<std::array<double, 3>> &f_dst_n,
    const std::array<double, 3> &moment_ref_m = {0.0, 0.0, 0.0});

} // namespace lab
