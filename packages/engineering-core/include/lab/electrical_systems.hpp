#pragma once

#include <limits>
#include <map>
#include <string>
#include <vector>

namespace lab {

struct DcConductorSpec {
    std::string segment_id;
    std::string from_node;
    std::string to_node;
    double length_m = 0.0;
    double area_m2 = 0.0;
    double resistivity_ohm_m = 1.68e-8;
    double temp_c = 20.0;
    double temp_coeff_per_k = 0.00393;
    double ref_temp_c = 20.0;
    double max_current_a = -1.0; // <= 0 => no current rating specified
};

struct DcSourceSpec {
    std::string node;
    double voltage_v = 0.0;
    double min_compatible_voltage_v = 0.0;
    double max_compatible_voltage_v = 1e6;
};

struct DcLoadSpec {
    std::string load_id;
    std::string node;
    double current_draw_a = 0.0;
    double min_voltage_v = 0.0;
    double max_voltage_v = 1e6;
};

struct DcBranchResult {
    std::string segment_id;
    std::string from_node;
    std::string to_node;
    double resistance_ohm = 0.0;
    double current_a = 0.0;
    double voltage_drop_v = 0.0;
    double power_loss_w = 0.0;
};

struct DcNetworkResult {
    bool valid = false;
    bool network_solved = false;
    bool compatible = false;
    std::string error_or_status = "NOT_RUN";
    std::vector<std::string> compatibility_issues;
    std::map<std::string, double> node_voltages_v;
    std::vector<DcBranchResult> branches;
    double p_sources_w = 0.0;
    double p_loads_w = 0.0;
    double p_wiring_loss_w = 0.0;
    double power_balance_err_w = std::numeric_limits<double>::quiet_NaN();
    double max_kcl_residual_a = std::numeric_limits<double>::quiet_NaN();
};

DcNetworkResult solve_dc_electrical_network(
    const std::vector<DcSourceSpec> &sources,
    const std::vector<DcConductorSpec> &conductors,
    const std::vector<DcLoadSpec> &loads);

struct RcTransientResult {
    bool valid = false;
    std::string error_or_status = "NOT_RUN";
    double tau_s = 0.0;
    double final_time_s = 0.0;
    double final_vc_v = 0.0;
    double final_current_a = 0.0;
    double capacitor_energy_j = 0.0;
    double cumulative_resistor_loss_j = 0.0;
    double cumulative_source_energy_j = 0.0;
    double energy_balance_err_j = std::numeric_limits<double>::quiet_NaN();
    std::vector<double> times_s;
    std::vector<double> vc_v;
    std::vector<double> current_a;
};

// Exact ZOH step solution for series ideal V_src - R - C network with initial capacitor voltage initial_vc_v.
RcTransientResult solve_rc_series_transient(
    double source_voltage_v,
    double r_ohm,
    double c_f,
    double duration_s,
    double dt_s,
    double initial_vc_v = 0.0);

struct LumpedThermalBodyResult {
    bool valid = false;
    std::string error_or_status = "NOT_RUN";
    std::string heat_source_provenance = "PRESCRIBED_CONSTANT_POWER";
    double final_time_s = 0.0;
    double final_temp_c = 0.0;
    double delta_temp_c = 0.0;
    double total_heat_in_j = 0.0;
    double stored_energy_change_j = 0.0;
    double heat_rejected_j = 0.0;
    double energy_balance_err_j = std::numeric_limits<double>::quiet_NaN();
};

// Integrate C_th * dT/dt = P_heat - G_th * (T - T_amb) analytically over constant-power steps.
LumpedThermalBodyResult integrate_lumped_thermal_body(
    double thermal_cap_j_k,
    double thermal_cond_w_k,
    double initial_temp_c,
    double ambient_temp_c,
    double p_heat_w,
    double duration_s,
    const std::string &heat_source_provenance = "PRESCRIBED_CONSTANT_POWER");

} // namespace lab
