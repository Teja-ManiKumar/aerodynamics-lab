#pragma once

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

// Fixed-point Aitken-accelerated 4-Way CFD <-> FEA Twist <-> Thermal <-> Propulsive Voltage Solver
Coupled4WayResult solve_coupled_4way_multiphysics(const Coupled4WayParams &p);

// Closed-loop 360-deg crank dynamic Newton-Euler 4-bar + involute gear bearing/pin load sweep
DynamicMechanismResult solve_dynamic_mechanism_trajectory(
    double crank_rpm = 180.0,
    double external_load_n = 380.0,
    int n_stations = 36);

// 10,000-cycle OpenMP batch + bounded-memory Tier-2 endurance stress test
Tier2EnduranceResult run_long_session_tier2_endurance(int cycles = 10000);

} // namespace lab
