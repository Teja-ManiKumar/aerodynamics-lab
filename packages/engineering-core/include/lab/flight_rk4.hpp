#pragma once

#include <array>
#include <string>
#include <vector>

namespace lab {

struct MultirotorSimConfig {
    double mass_kg = 1.5;
    std::array<double, 3> inertia_diag_kg_m2 = {0.03, 0.03, 0.05};
    int n_rotors = 4;
    double max_total_thrust_n = 56.0;
    double cd_a_m2 = 0.05;
    double air_density_kg_m3 = 1.225;
    std::array<double, 3> wind_world_m_s = {0.0, 0.0, 0.0};
    double initial_altitude_m = 2.0;
    double target_altitude_m = 2.0;
    double dt_s = 0.004;
    double duration_s = 0.4;
    double min_bus_voltage_v = 19.2;
    double nominal_bus_voltage_v = 25.2;
    double pack_r0_ohm = 0.05;
    double current_per_n_a = 1.4;
};

struct FixedWingSimConfig {
    double mass_kg = 2.4;
    std::array<double, 3> inertia_diag_kg_m2 = {0.08, 0.11, 0.17};
    double wing_area_m2 = 0.40;
    double wingspan_m = 1.65;
    double mean_chord_m = 0.24;
    double aspect_ratio = 6.8;
    double span_efficiency = 0.82;
    double cl0 = 0.26;
    double cl_alpha = 4.9;
    double cd0 = 0.028;
    double cm0 = 0.015;
    double cm_alpha = -0.65;
    double cm_q = -12.0;
    double cm_de = -1.10;
    double alpha_stall_deg = 15.0;
    double max_thrust_n = 28.0;
    double air_density_kg_m3 = 1.225;
    std::array<double, 3> wind_world_m_s = {0.0, 0.0, 0.0};
    double initial_airspeed_m_s = 18.0;
    double target_airspeed_m_s = 18.0;
    double initial_altitude_m = 1.5;
    double target_altitude_m = 4.5;
    double dt_s = 0.01;
    double duration_s = 3.2;
    double min_bus_voltage_v = 12.8;
    double nominal_bus_voltage_v = 15.4;
    double pack_r0_ohm = 0.018;
    double current_per_n_a = 1.1;
};

struct MultirotorSimStepResult {
    bool ok = false;
    bool aborted = false;
    std::string error_or_reason;
    int step_count = 0;
    double final_time_s = 0.0;
    double max_altitude_m = 0.0;
    double min_bus_voltage_v = 25.2;
    std::array<double, 3> final_position_m = {0.0, 0.0, 0.0};
    std::array<double, 4> final_quaternion_wxyz = {1.0, 0.0, 0.0, 0.0};
    std::vector<double> times_s;
    std::vector<std::array<double, 3>> positions_m;
    std::vector<std::array<double, 4>> quaternions_wxyz;
};

MultirotorSimStepResult run_multirotor_rk4(const MultirotorSimConfig &cfg);
MultirotorSimStepResult run_fixed_wing_rk4(const FixedWingSimConfig &cfg);

} // namespace lab
