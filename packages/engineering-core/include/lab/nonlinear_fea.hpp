#pragma once

#include "lab/conformal_volume_mesher.hpp"

#include <array>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace lab {

enum class NonlinearFeaMode {
    TotalLagrangianElastic = 0,
    J2ElastoPlastic = 1,
    ProgressiveCompositeCDM = 2,
    ExplicitBirdStrikeContact = 3,
};

struct SolidRegionMaterialSpec {
    int solid_id = -1;
    std::string material_id{};
    double density_kg_m3 = 0.0;
    double youngs_modulus_pa = 0.0;
    double thermal_expansion_per_k = std::numeric_limits<double>::quiet_NaN();
    double thermal_delta_c = std::numeric_limits<double>::quiet_NaN();
    bool participate_structural = true;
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
    double participating_structural_mass_kg = 0.0;
    double expected_assembly_mass_kg = 0.0; // Optional reference structural mass for voxel-mass consistency audit (N08)
    double complete_assembly_mass_kg = 0.0;
    double nonstructural_lumped_mass_kg = 0.0;
    double aero_lift_n = 120.0;
    double reference_temp_c = 25.0;
    double thermal_delta_c = 0.0;       // thermo-elastic DeltaT = T - T_ref
    double thermal_expansion_per_k = std::numeric_limits<double>::quiet_NaN(); // Explicit CTE [1/K] or resolved from material_id
    std::string material_id{};          // Optional material catalog ID for CTE/provenance & service-temp limits
    bool enforce_material_temp_limits = true;
    bool ramp_thermal_with_load = true;
    std::vector<double> elem_youngs_modulus_pa{};
    std::vector<double> elem_density_kg_m3{};
    std::vector<std::string> elem_material_ids{};
    std::vector<int> tri_solid_ids{};
    std::vector<SolidRegionMaterialSpec> region_materials{};
    std::vector<double> elem_thermal_expansion_per_k{};
    std::vector<double> elem_thermal_delta_c{};
    std::vector<double> load_history_factors{}; // Optional non-monotone step sequence (e.g. load -> unload -> reload)
    double impact_velocity_m_s = 45.0;  // bird-strike / drop velocity
    double impactor_mass_kg = 0.45;     // 0.45 kg - 1.8 kg projectile
    double wall_temp_k = 288.15;
    double newton_tol = 1e-5;
    bool enforce_default_root_y_mid_bc = true;
    bool enable_gravity_inertia = true;
    bool allow_displacement_clamp = false;
    bool allow_large_displacement_linear_fallback = false;
    StructuralLoadSource load_source = StructuralLoadSource::AutoExplicitOrIntegrated;
    CfdLoadProvenance cfd_provenance{};
    std::array<double, 3> body_accel_m_s2{0.0, 0.0, -9.80665};
    std::array<double, 3> moment_ref_m{0.0, 0.0, 0.0};
    std::vector<int> fixed_node_indices{};
    std::vector<StructuralPrescribedDof> prescribed_dofs{};
    std::vector<std::pair<int, std::array<double, 3>>> nodal_forces_n{};
    std::vector<CompositePlySpec> plies{};
    std::vector<float> tri_cp{};        // optional CFD pressure mapping
    bool integrate_single_solid_mass = false; // Clipped mass for elastic screening on an exact single solid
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
    std::string computational_mesh_sha256;
    bool valid = false;
    bool converged = false;
    bool linear_solve_converged = false;
    bool model_within_applicability = false;
    bool authoritative_result_accepted = false;
    bool exploratory_unqualified_cfd_load = false;
    bool used_synthetic_teaching_load = false;
    bool fabricated_pressure_detected = false;
    std::string solver_name = "Progressive_Composite_CDM_TL";
    std::string element_type_label = "C3D8_TotalLagrangian_8GP";
    std::string material_model_label = "Unspecified";
    std::string load_source_label = "Unspecified";
    std::string boundary_condition_label = "Unspecified";
    std::string constitutive_applicability_status = "Unspecified";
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
    double final_post_update_res_ratio = std::numeric_limits<double>::quiet_NaN();

    // Key Structural Metrics (NaN when unavailable or outside applicability)
    double max_disp_mm = 0.0;
    double geometric_nonlinear_ratio = 1.0; // Total Lagrangian disp / linearized disp
    double peak_von_mises_mpa = 0.0;
    double peak_eq_plastic_strain = 0.0;
    bool structural_fos_available = false;
    std::string structural_fos_status = "UNAVAILABLE";
    double structural_fos = std::numeric_limits<double>::quiet_NaN();
    bool fpf_observed = false;
    bool lpf_observed = false;
    std::string fpf_status = "NOT_EVALUATED";
    std::string lpf_status = "NOT_EVALUATED";
    double fpf_load_factor = std::numeric_limits<double>::quiet_NaN();
    double lpf_ultimate_factor = std::numeric_limits<double>::quiet_NaN();
    bool interlaminar_shear_available = false;
    std::string interlaminar_shear_status = "NOT_APPLICABLE";
    double peak_interlaminar_tau_mpa = std::numeric_limits<double>::quiet_NaN();
    double peak_impact_accel_g = 0.0;
    double peak_contact_force_n = 0.0;
    double residual_dent_mm = std::numeric_limits<double>::quiet_NaN();
    double eff_ex_gpa = 0.0;
    double eff_ey_gpa = 0.0;
    double eff_gxy_gpa = 0.0;
    double recoverable_elastic_energy_j = 0.0;
    double plastic_dissipation_j = 0.0;
    double thermal_strain_energy_j = 0.0;
    double max_yield_consistency_err_mpa = 0.0;
    int plastic_gauss_points_active = 0;
    int rejected_newton_rollbacks = 0;
    StructuralEquilibriumReport equilibrium{};
    std::vector<std::string> warnings;

    std::vector<double> nodal_disp_m;
    std::vector<double> elem_von_mises_mpa;
    std::vector<std::array<double, 6>> elem_stress_avg_pa;
    std::vector<std::array<double, 6>> elem_strain_avg;
    std::vector<double> elem_eq_plastic_strain;
    std::vector<PlyFailureSummary> ply_report;
    std::string ply_strain_source = "NOT_EVALUATED";
    bool ply_local_stress_verified = false;
    bool spatial_damage_field_available = false;
    std::string damage_field_status = "NOT_EVALUATED";
    bool f12_assumed_hoffman = false;
    double global_worst_ply_hashin_fi = 0.0;
    std::vector<float> tri_vm_mpa;
    std::vector<float> tri_plastic_strain;
    std::vector<float> tri_damage_fi; // Populated ONLY when genuine local spatial damage exists; empty for global-only summaries
};

NonlinearFeaResult solve_nonlinear_fea_and_composites(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const NonlinearFeaConfig &cfg);

} // namespace lab
