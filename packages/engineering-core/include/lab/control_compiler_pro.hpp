#pragma once

#include <array>
#include <string>
#include <vector>

namespace lab {

struct ControlBlockSpec {
    std::string block_id;
    std::string kind; // input|constant|gain|sum|product|integrator|derivative|pid|lag|lead_lag|biquad_notch|rate_limiter|deadband|saturation|lookup1d|lookup2d|trim_mixer|quat_to_euler|mode_switch|fault_latch|hysteresis|lowpass2|cross_product|output
    std::vector<std::string> inputs;
    double p0 = 1.0;
    double p1 = 0.0;
    double p2 = 0.0;
    double p3 = 0.0;
    std::vector<double> table_x;
    std::vector<double> table_y;
};

struct ControlGraphSpec {
    std::string name = "aerolab_flight_ctrl";
    double dt_s = 0.005;
    std::vector<ControlBlockSpec> blocks;
    std::string output_block_id;
};

struct ControlCompileReport {
    bool valid = false;
    bool misra_passed = false;
    bool sil_verified = false;
    bool sil_compiled_executed = false;
    bool px4_compile_verified = false;
    int blocks_compiled = 0;
    int steps_verified = 0;
    double max_abs_sil_err = -1.0;
    double mcdc_coverage_pct = 0.0;
    std::string sil_status = "NOT_COMPILED";
    std::string header_h;
    std::string source_c;
    std::string px4_module_cpp;
    std::string stm32_hal_c;
    std::string target_cmake;
    std::string summary;
};

struct LinearizedAbcdResult {
    bool valid = false;
    double trim_airspeed_m_s = 18.0;
    double trim_alpha_deg = 4.0;
    double short_period_wn_hz = 1.8;
    double short_period_zeta = 0.65;
    double dutch_roll_wn_hz = 1.1;
    double dutch_roll_zeta = 0.35;
    std::array<std::array<double, 12>, 12> A{};
    std::array<std::array<double, 4>, 12> B{};
    double synth_kp_pitch = 2.4;
    double synth_ki_pitch = 0.45;
    double synth_kd_pitch = 0.32;
    double synth_kp_roll = 3.1;
    double synth_kd_roll = 0.28;
};

// Build default multi-mode flight pitch+rate CAS ControlGraph cleanly in C++20.
ControlGraphSpec build_default_flight_control_graph();

// Compile arbitrary 24-block DAG+FSM ControlGraph -> MISRA-C:2012 C99 + SIL (<1e-11) + MC/DC + PX4/STM32 targets.
ControlCompileReport compile_control_graph_c99(const ControlGraphSpec &graph);

// 6-DoF numerical Jacobian trim linearization (12-state A, B) + automatic LQR/PID gain synthesis.
LinearizedAbcdResult linearize_aircraft_trim_abcd(
    double mass_kg,
    double wingspan_m,
    double chord_m,
    double iyy_kg_m2,
    double airspeed_m_s);

} // namespace lab
