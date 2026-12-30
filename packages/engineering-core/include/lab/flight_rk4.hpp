#pragma once

#include "lab/mass_properties.hpp"

#include <array>
#include <limits>
#include <optional>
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

struct RotorComponentSpec {
    std::array<double, 3> position_body_m = {0.0, 0.0, 0.0};   // Relative to CoG
    std::array<double, 3> thrust_axis_body = {0.0, 0.0, 1.0};  // Unit axis
    int spin_direction = 1;                                    // +1 or -1
    double torque_per_thrust_nm_n = 0.015;
    double max_thrust_n = 30.0;
};

struct CoupledMultirotorConfig {
    double mass_kg = 2.0;
    // Row-major 3x3 body inertia tensor about CoG [kg*m^2]
    std::array<double, 9> inertia_tensor_kg_m2 = {
        0.03, 0.0, 0.0,
        0.0, 0.03, 0.0,
        0.0, 0.0, 0.05
    };
    std::vector<RotorComponentSpec> rotors;
    std::vector<double> rotor_thrust_cmds_n; // Fixed open-loop per-rotor commands if closed_loop=false
    bool closed_loop_altitude_hold = true;
    double target_altitude_m = 2.0;
    double cd_a_m2 = 0.05;
    double air_density_kg_m3 = 1.225;
    std::array<double, 3> wind_world_m_s = {0.0, 0.0, 0.0};
    std::array<double, 3> initial_position_m = {0.0, 0.0, 2.0};
    std::array<double, 3> initial_velocity_m_s = {0.0, 0.0, 0.0};
    std::array<double, 4> initial_quaternion_wxyz = {1.0, 0.0, 0.0, 0.0};
    std::array<double, 3> initial_omega_body_rad_s = {0.0, 0.0, 0.0};
    bool enable_gravity = true;
    // Coupled lumped electro-thermal battery bus (single R0 + OCV(SOC) + thermal capacity)
    double battery_ocv_full_v = 25.2;
    double battery_ocv_empty_v = 19.2;
    double battery_capacity_ah = 10.0;
    double battery_r0_ohm = 0.025;
    double min_bus_voltage_v = 19.2;
    double ambient_temp_c = 25.0;
    double pack_thermal_cap_j_k = 500.0;
    double pack_thermal_cond_w_k = 2.5;
    double max_pack_temp_c = 65.0;
    double rotor_current_per_n_a = 1.4;
    double dt_s = 0.005;
    double duration_s = 0.5;
    // Continuous/resumable initial state for segmented or chained simulation
    double initial_time_s = 0.0;
    double initial_soc_fraction = 1.0;
    double initial_pack_temp_c = std::numeric_limits<double>::quiet_NaN();
    double initial_energy_consumed_j = 0.0;
    // Provenance label describing mass/inertia origin (explicit tensor vs category screening estimate)
    std::string inertia_provenance = "UNSPECIFIED";
};

struct CoupledMultirotorResult {
    bool ok = false;
    bool aborted = false;
    std::string error_or_reason;
    std::string model_fidelity = "COUPLED_6DOF_COMPONENT_ROTOR_ELECTROTHERMAL";
    int step_count = 0;
    double final_time_s = 0.0;
    double min_bus_voltage_v = 0.0;
    double final_pack_temp_c = 25.0;
    double final_soc_pct = 100.0;
    double final_soc_fraction = 1.0;
    double energy_consumed_j = 0.0;
    std::array<double, 3> final_position_m = {0.0, 0.0, 0.0};
    std::array<double, 3> final_velocity_m_s = {0.0, 0.0, 0.0};
    std::array<double, 4> final_quaternion_wxyz = {1.0, 0.0, 0.0, 0.0};
    std::array<double, 3> final_omega_body_rad_s = {0.0, 0.0, 0.0};
    std::array<double, 3> initial_angular_momentum_world_nms = {0.0, 0.0, 0.0};
    std::array<double, 3> final_angular_momentum_world_nms = {0.0, 0.0, 0.0};
    double initial_rot_ke_j = 0.0;
    double final_rot_ke_j = 0.0;
    std::array<double, 3> net_force_body_n = {0.0, 0.0, 0.0};
    std::array<double, 3> net_torque_body_nm = {0.0, 0.0, 0.0};
    bool saturated = false;
    bool voltage_cutoff_triggered = false;
    bool charge_exhausted = false;
    bool thermal_limit_exceeded = false;
    std::string earliest_event_kind = "NONE";
    std::vector<double> times_s;
    std::vector<double> altitudes_m;
    std::vector<std::array<double, 3>> positions_m;
    std::vector<std::array<double, 3>> velocities_m_s;
    std::vector<std::array<double, 4>> quaternions_wxyz;
    std::vector<std::array<double, 3>> omegas_body_rad_s;
    std::vector<double> soc_fractions;
    std::vector<double> pack_temperatures_c;
    std::vector<double> cumulative_energy_j;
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
    // Full row-major inertia about the CoG in the engineering body frame.
    // When supplied, it supersedes the legacy diagonal estimate.
    std::optional<std::array<double, 9>> inertia_tensor_kg_m2;
};

struct FixedWingAeroEval {
    bool applicable = false;
    std::string applicability_reason;
    double airspeed_m_s = 0.0;
    double u_frd_m_s = 0.0;
    double alpha_rad = 0.0;
    double beta_rad = 0.0;
    double cl = 0.0;
    double cd = 0.0;
    std::array<double, 3> force_body_n = {0.0, 0.0, 0.0};
    std::array<double, 3> torque_body_nm = {0.0, 0.0, 0.0};
};

struct MultirotorSimStepResult {
    bool ok = false;
    bool aborted = false;
    std::string error_or_reason;
    std::string model_fidelity = "SCREENING_FIXED_CURRENT_AND_SAG";
    int step_count = 0;
    double final_time_s = 0.0;
    double max_altitude_m = 0.0;
    double min_bus_voltage_v = 25.2;
    std::array<double, 3> final_position_m = {0.0, 0.0, 0.0};
    std::array<double, 4> final_quaternion_wxyz = {1.0, 0.0, 0.0, 0.0};
    std::vector<double> times_s;
    std::vector<std::array<double, 3>> positions_m;
    std::vector<std::array<double, 4>> quaternions_wxyz;
    std::vector<std::array<double, 3>> velocities_m_s;
    std::vector<std::array<double, 3>> omegas_body_rad_s;
};

MultirotorSimStepResult run_multirotor_rk4(const MultirotorSimConfig &cfg);
// Bound the desktop controller interval using the linearized pitch damping at launch.
double fixed_wing_screening_step_s(const FixedWingSimConfig &cfg);
MultirotorSimStepResult run_fixed_wing_rk4(const FixedWingSimConfig &cfg);
CoupledMultirotorResult run_coupled_multirotor_rk4(const CoupledMultirotorConfig &cfg);
FixedWingAeroEval evaluate_fixed_wing_aero_frd(
    const FixedWingSimConfig &cfg,
    const std::array<double, 3> &vel_body_m_s,
    const std::array<double, 3> &omega_body_rad_s,
    double de_rad,
    double da_rad,
    double dr_rad,
    double thrust_n);

enum class ForceFrame {
    World = 0,
    Body = 1,
};

struct AppliedForcePoint {
    std::array<double, 3> force_n = {0.0, 0.0, 0.0};
    std::array<double, 3> pure_torque_nm = {0.0, 0.0, 0.0};
    // If point_is_relative_to_cog=true, expressed directly as (r_P - r_C) in `frame`.
    // If false and ForceFrame::World, treated as world position r_P so moment arm is (r_P - x_C_world).
    // If false and ForceFrame::Body, treated as body-frame coordinates relative to body origin
    // so moment arm is (r_P_body - mass_props.center_of_mass_m).
    std::array<double, 3> application_point_m = {0.0, 0.0, 0.0};
    bool point_is_relative_to_cog = true;
    ForceFrame frame = ForceFrame::World;
};

struct RigidBodyDynamicsConfig {
    AssemblyMassProperties mass_props{};
    std::array<double, 3> initial_cog_position_world_m = {0.0, 0.0, 0.0};
    std::array<double, 3> initial_vel_world_m_s = {0.0, 0.0, 0.0};
    std::array<double, 4> initial_quaternion_wxyz = {1.0, 0.0, 0.0, 0.0}; // Active Hamilton wxyz
    std::array<double, 3> initial_omega_body_rad_s = {0.0, 0.0, 0.0};
    std::vector<AppliedForcePoint> applied_loads;
    bool enable_gravity = false;
    double gravity_m_s2 = 9.80665;
    double dt_s = 0.002;
    double duration_s = 1.0;
};

struct RigidBodyDynamicsResult {
    bool ok = false;
    std::string error_or_reason;
    int step_count = 0;
    double final_time_s = 0.0;
    std::array<double, 3> final_cog_position_world_m = {0.0, 0.0, 0.0};
    std::array<double, 3> final_vel_world_m_s = {0.0, 0.0, 0.0};
    std::array<double, 4> final_quaternion_wxyz = {1.0, 0.0, 0.0, 0.0};
    std::array<double, 3> final_omega_body_rad_s = {0.0, 0.0, 0.0};
    std::array<double, 3> initial_linear_momentum_world_ns = {0.0, 0.0, 0.0};
    std::array<double, 3> final_linear_momentum_world_ns = {0.0, 0.0, 0.0};
    std::array<double, 3> initial_angular_momentum_world_nms = {0.0, 0.0, 0.0};
    std::array<double, 3> final_angular_momentum_world_nms = {0.0, 0.0, 0.0};
    double initial_kinetic_energy_j = 0.0;
    double final_kinetic_energy_j = 0.0;
    double initial_potential_energy_j = 0.0;
    double final_potential_energy_j = 0.0;
    double initial_total_mechanical_energy_j = 0.0;
    double final_total_mechanical_energy_j = 0.0;
    double cumulative_external_work_j = 0.0;
    double work_energy_balance_err_j = 0.0;
    std::array<double, 3> net_force_world_n = {0.0, 0.0, 0.0};
    std::array<double, 3> net_torque_about_cog_body_nm = {0.0, 0.0, 0.0};
    std::array<double, 3> final_accel_world_m_s2 = {0.0, 0.0, 0.0};
    std::array<double, 3> final_alpha_body_rad_s2 = {0.0, 0.0, 0.0};
    double max_quat_norm_drift = 0.0;
    std::vector<double> times_s;
    std::vector<std::array<double, 3>> positions_m;
    std::vector<std::array<double, 4>> quaternions_wxyz;
    std::vector<std::array<double, 3>> velocities_m_s;
    std::vector<std::array<double, 3>> omegas_body_rad_s;
    std::vector<double> external_work_j;
};

struct FrictionContactCheck {
    int normal_multiplier_index = -1;
    std::vector<int> tangential_multiplier_indices;
    double mu_static = 0.0;
    double mu_kinetic = 0.0;
};

struct ConstrainedMultibodyStepInput {
    int n_dof = 0;
    int n_constraints = 0;
    std::vector<double> mass_matrix_rowmajor;   // n_dof x n_dof SPD
    std::vector<double> jacobian_rowmajor;      // n_constraints x n_dof
    std::vector<double> generalized_forces;     // n_dof
    std::vector<double> jdot_times_v;           // n_constraints (optional, default 0)
    std::vector<double> constraint_g;           // n_constraints (optional position error)
    std::vector<double> current_vel;            // n_dof (optional generalized velocity v)
    double baumgarte_kp = 0.0;
    double baumgarte_kd = 0.0;
    std::vector<FrictionContactCheck> friction_checks;
};

struct ConstrainedMultibodyStepResult {
    bool ok = false;
    bool redundant_or_singular_constraints = false;
    std::string error_or_status;
    int constraint_rank = 0;
    std::vector<double> qddot;
    std::vector<double> lambda;
    double max_accel_constraint_residual = 0.0;
    double max_kkt_residual = 0.0;
    double max_constraint_vel_norm_inf = 0.0;
    double constraint_virtual_power_w = 0.0;
    double kkt_condition_inf = 0.0;
    std::vector<bool> contact_static_sticking;
    std::vector<bool> contact_slip_exceeded;
};

// Integrate unconstrained 6-DoF rigid body with full 3x3 inertia tensor, offset point forces,
// active Hamilton wxyz kinematics, and conservation / work-energy ledger.
RigidBodyDynamicsResult integrate_rigid_body_rk4(const RigidBodyDynamicsConfig &cfg);

// Solve equality-constrained multibody DAE acceleration + Lagrange multipliers:
// [M, -J^T; J, 0] * [qddot; lambda] = [f; -(Jdot*v + kd*(J*v) + kp*g)].
ConstrainedMultibodyStepResult solve_constrained_multibody_step(const ConstrainedMultibodyStepInput &in);

} // namespace lab
