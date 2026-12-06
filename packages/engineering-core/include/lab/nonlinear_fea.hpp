#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace lab {

enum class NonlinearFeaMode {
    TotalLagrangianElastic = 0,
    J2ElastoPlastic = 1,
    ProgressiveCompositeCDM = 2,
    ExplicitBirdStrikeContact = 3,
};

struct CompositePlySpec {
    std::string material = "T700_EPOXY_UD"; // T700_EPOXY_UD | T300_3K_TWILL | EGLASS_EPOXY_UD | NOMEX_HRH10_CORE
    double angle_deg = 0.0;
    double thickness_mm = 0.15;
};

struct NonlinearFeaConfig {
    NonlinearFeaMode mode = NonlinearFeaMode::ProgressiveCompositeCDM;
    int nx = 6;
    int ny = 12;
    int nz = 3;
    int load_steps = 8;
    int explicit_steps = 80;
    double youngs_modulus_pa = 68.0e9;
    double poisson_ratio = 0.30;
    double density_kg_m3 = 1600.0;
    double yield_strength_mpa = 280.0;
    double hardening_modulus_mpa = 1800.0;
    double load_factor_g = 4.5;
    double aero_lift_n = 120.0;
    double thermal_delta_c = 0.0;       // thermo-elastic strain & cure cool-down
    double impact_velocity_m_s = 45.0;  // bird-strike / drop velocity
    double impactor_mass_kg = 0.45;     // 0.45 kg - 1.8 kg projectile
    double wall_temp_k = 288.15;
    bool enforce_default_root_y_mid_bc = true;
    std::vector<int> fixed_node_indices{};
    std::vector<CompositePlySpec> plies{};
    std::vector<float> tri_cp{};        // optional CFD pressure mapping
};

struct PlyFailureSummary {
    int ply_index = 1;
    std::string material;
    double angle_deg = 0.0;
    double sigma1_mpa = 0.0;
    double sigma2_mpa = 0.0;
    double tau12_mpa = 0.0;
    double tsai_wu_fi = 0.0;
    double hashin_fi = 0.0;
    double damage_fiber = 0.0;
    double damage_matrix = 0.0;
    std::string controlling_mode = "None";
};

struct NonlinearFeaResult {
    bool valid = false;
    bool converged = false;
    std::string solver_name = "Progressive_Composite_CDM_TL";
    int n_elements = 0;
    int n_nodes = 0;
    int inverted_elements = 0;
    double min_jacobian = 0.0;
    int clamp_activations = 0;
    bool used_default_root_fixture = false;
    bool nonfinite_detected = false;
    std::string termination_reason = "NOT_RUN";
    int load_steps_completed = 0;
    double newton_final_residual = 0.0;

    // Key Structural Metrics
    double max_disp_mm = 0.0;
    double geometric_nonlinear_ratio = 1.0; // Total Lagrangian disp / linearized disp
    double peak_von_mises_mpa = 0.0;
    double peak_eq_plastic_strain = 0.0;
    double structural_fos = 1.0;
    double fpf_load_factor = 1.0;           // First-Ply Failure factor
    double lpf_ultimate_factor = 1.0;       // Last-Ply Ultimate collapse factor
    double peak_interlaminar_tau_mpa = 0.0;
    double peak_impact_accel_g = 0.0;
    double peak_contact_force_n = 0.0;
    double residual_dent_mm = 0.0;
    double eff_ex_gpa = 0.0;
    double eff_ey_gpa = 0.0;
    double eff_gxy_gpa = 0.0;

    std::vector<PlyFailureSummary> ply_report;
    std::vector<float> tri_vm_mpa;
    std::vector<float> tri_plastic_strain;
    std::vector<float> tri_damage_fi; // Hashin / CDM damage index per surface triangle
};

NonlinearFeaResult solve_nonlinear_fea_and_composites(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const NonlinearFeaConfig &cfg);

} // namespace lab
