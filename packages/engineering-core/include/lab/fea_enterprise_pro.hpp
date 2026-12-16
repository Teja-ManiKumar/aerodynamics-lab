#pragma once

#include "lab/conformal_volume_mesher.hpp"

#include <array>
#include <vector>

namespace lab {

struct BoltPretensionResult {
    bool valid = false;
    int nodes = 0;
    int elements = 0;
    double step1_clamp_force_n = 0.0;
    double step2_residual_clamp_n = 0.0;
    double joint_separation_mm = 0.0;
    bool joint_sealed = false;
};

struct CzmDcbResult {
    bool valid = false;
    int cohesive_facets = 0;
    double g_ic_crit_j_m2 = 0.0;
    double peak_peel_load_n = 0.0;
    double final_crack_len_mm = 0.0;
    double analytical_g_ic_err_pct = 100.0;
    bool converged = false;
};

struct CyclicSectorResult {
    bool valid = false;
    int sector_count = 0;
    int sector_dofs = 0;
    std::vector<double> nd_freq_hz; // nodal diameters Nd = 0..4 solved via 3D Hermitian Bloch-Floquet
    double standing_nd0_hz = 0.0;
    double traveling_nd2_hz = 0.0;
    bool bloch_verified = false;
};

struct MullinsViscoResult {
    bool valid = false;
    int elements = 0;
    double peak_stress_cycle1_mpa = 0.0;
    double softened_stress_cycle2_mpa = 0.0;
    double prony_relaxed_ratio = 1.0;
    bool hysteresis_observed = false;
};

struct ExplicitSelfContactResult {
    bool valid = false;
    int nodes = 0;
    int bvh_contact_events = 0;
    int fold_lobes = 0;
    double crush_stroke_mm = 0.0;
    double peak_crush_force_kn = 0.0;
    double absorbed_energy_j = 0.0;
    bool self_contact_prevented_pass = false;
};

struct CraigBamptonCmsResult {
    bool valid = false;
    int full_dofs = 0;
    int reduced_cms_dofs = 0;
    double full_f1_hz = 0.0;
    double cms_f1_hz = 0.0;
    double cms_rel_error_pct = 100.0;
    double cavity_spl_db = 0.0;
    bool reduced_accurate = false;
};

struct ArbitraryMeshFeaResult {
    bool valid = false;
    bool converged = false;
    int n_nodes = 0;
    int n_elements = 0;
    int fixed_dofs = 0;
    int active_gap_closed = 0;
    int inverted_elements = 0;
    double min_jacobian = 0.0;
    bool used_default_cantilever_bc = false;
    bool nonfinite_detected = false;
    std::string termination_reason = "NOT_RUN";
    std::string element_type_label = "Unspecified";
    std::string material_model_label = "Unspecified";
    std::string load_source_label = "Unspecified";
    std::string boundary_condition_label = "Unspecified";
    bool creep_model_evaluated = false;
    bool creep_within_small_strain_regime = true;
    std::string creep_applicability_status = "NOT_APPLICABLE";
    bool structural_fos_available = false;
    std::string structural_fos_status = "UNAVAILABLE";
    double structural_fos = std::numeric_limits<double>::quiet_NaN();
    bool model_within_applicability = false;
    bool authoritative_result_accepted = false;
    bool exploratory_unqualified_cfd_load = false;
    std::vector<std::string> warnings;
    double creep_strain_pct = 0.0;
    double max_disp_mm = 0.0;
    double peak_von_mises_mpa = 0.0;
    StructuralEquilibriumReport equilibrium{};
    std::vector<double> nodal_disp_m;      // 3 * n_nodes
    std::vector<double> elem_vm_mpa;       // per element averaged VM [MPa]
    std::vector<double> elem_gauss_vm_max_mpa; // per element max Gauss-point VM [MPa]
    std::vector<float> quad_vm_mpa;        // per mesh.quad_faces stress
    std::vector<float> node_vm_mpa;        // per mesh.nodes_m extrapolated contour stress
};

struct Quad8ShellResult {
    bool valid = false;
    bool converged = false;
    int n_nodes = 0;
    int n_cquad8 = 0;
    int inverted_elements = 0;
    double min_jacobian = 0.0;
    std::string element_type_label = "CQUAD8_MindlinReissner_8Node";
    std::string support_condition_label = "SS_HardSimplySupported_u_v_w_zero";
    std::string termination_reason = "NOT_RUN";
    double max_deflection_mm = 0.0;
    double navier_plate_analytical_mm = 0.0;
    double navier_series_truncation_diff_mm = 0.0;
    double relative_error_pct = 100.0;
    double total_applied_force_z_n = 0.0;
    double reaction_force_z_n = 0.0;
    double force_balance_discrepancy_n = 0.0;
    double free_dof_rel_residual = 0.0;
    double strain_energy_global_j = 0.0;
    double external_work_j = 0.0;
    double energy_discrepancy_j = 0.0;
    bool equilibrium_verified = false;
};

// Solve arbitrary conformal 3D solid FEA mesh with face-picked Dirichlet SPC and surface force loads via SPD PCG.
ArbitraryMeshFeaResult solve_fea_on_conformal_mesh(
    const ConformalFeaMesh &mesh,
    const std::vector<int> &fixed_face_ids,
    const std::vector<int> &loaded_face_ids,
    const std::array<double, 3> &total_force_n,
    double youngs_modulus_pa = 70.0e9,
    double poisson_ratio = 0.33);

// Full-featured conformal 3D linear-elastic FEA entry point supporting per-DOF BCs, uniform pressures, body forces, multi-material regions & CFD provenance.
ArbitraryMeshFeaResult solve_fea_on_conformal_mesh_ext(
    const ConformalFeaMesh &mesh,
    const ConformalFeaLoadConfig &cfg);

// Solve external Nastran .bdf or CalculiX .inp deck natively with sparse Krylov verification.
ArbitraryMeshFeaResult solve_external_fea_deck(const ExternalFeaDeck &deck);

// 8-node quadratic serendipity curved Mindlin-Reissner shell (CQUAD8 / S8R) verified against analytical Navier plate.
Quad8ShellResult solve_cquad8_shell_mesh(
    double len_m = 0.6,
    double width_m = 0.4,
    double thickness_m = 0.012,
    double pressure_pa = 2500.0,
    double E_pa = 70.0e9,
    double nu = 0.33);

Quad8ShellResult solve_cquad8_shell_mesh_refined(
    double len_m,
    double width_m,
    double thickness_m,
    double pressure_pa,
    double E_pa,
    double nu,
    int ex,
    int ey);

// 2-Stage 3D H8 Bolt Pretension Step (Clamp Load -> External Separation + Unilateral Flange Contact).
BoltPretensionResult solve_bolt_pretension_joint_3d(double preload_n = 6500.0, double external_pull_n = 2800.0);
inline BoltPretensionResult solve_bolt_pretension_joint(double preload_n = 6500.0, double external_pull_n = 2800.0) {
    return solve_bolt_pretension_joint_3d(preload_n, external_pull_n);
}

// 3D H8 + Cohesive Interface Newton-Raphson Mode-I DCB Delamination vs Analytical Compliance.
CzmDcbResult solve_czm_dcb_delamination_3d(double g_ic_j_m2 = 280.0, double init_crack_mm = 30.0);
inline CzmDcbResult solve_czm_dcb_delamination(double g_ic_j_m2 = 280.0, double init_crack_mm = 30.0) {
    return solve_czm_dcb_delamination_3d(g_ic_j_m2, init_crack_mm);
}

// 3D H8 Hermitian Bloch-Floquet Cyclic Symmetry Sector Modal Eigen-Analysis across Nodal Diameters Nd=0..4.
CyclicSectorResult solve_cyclic_sector_modes_3d(int n_sectors = 18);
inline CyclicSectorResult solve_cyclic_sector_modes(int n_sectors = 18) {
    return solve_cyclic_sector_modes_3d(n_sectors);
}

// 3D H8 Gauss-Point Ogden-Mullins Elastomeric Softening + Prony Viscoelastic Stress Relaxation.
MullinsViscoResult solve_mullins_viscoelastic_3d(double max_stretch = 1.45, double hold_time_s = 12.0);
inline MullinsViscoResult solve_mullins_viscoelastic(double max_stretch = 1.45, double hold_time_s = 12.0) {
    return solve_mullins_viscoelastic_3d(max_stretch, hold_time_s);
}

// 3D Lumped-Mass Explicit Central-Difference Tube Crush with SpatialBVH Self-Contact Penalty.
ExplicitSelfContactResult solve_explicit_self_contact_crush_3d(double impact_speed_m_s = 12.0, double impact_mass_kg = 42.0);
inline ExplicitSelfContactResult solve_explicit_self_contact_crush(double impact_speed_m_s = 12.0, double impact_mass_kg = 42.0) {
    return solve_explicit_self_contact_crush_3d(impact_speed_m_s, impact_mass_kg);
}

struct MultiStepNonlinearResult {
    bool valid = false;
    bool converged = false;
    int steps_completed = 0;
    double step1_bolt_clamp_n = 0.0;
    double step2_creep_strain_pct = 0.0;
    double step3_max_mortar_penetration_mm = 0.0;
    double step3_peak_vm_mpa = 0.0;
    double step4_buckling_load_factor = std::numeric_limits<double>::quiet_NaN();
    std::string creep_provenance = "UNVERIFIED_ESTIMATE_AL_NORTON_BENCHMARK";
    std::string buckling_method_label = "Consistent_3D_GeometricStiffness_Rayleigh";
    std::string termination_reason = "NOT_RUN";
};

struct QuadraticC3d10Mesh {
    bool valid = false;
    int n_nodes = 0;
    int n_c3d10_elements = 0;
    std::vector<std::array<double, 3>> nodes_m;
    std::vector<std::array<int, 10>> c3d10_elements;
};

// Arbitrary-3D-Mesh Craig-Bampton CMS Substructuring (Guyan Phi_c + Fixed-Interface Interior Modes Phi_k) vs Full Eigensolve.
CraigBamptonCmsResult solve_craig_bampton_cms_3d(const ConformalFeaMesh &mesh, const std::vector<int> &boundary_nodes);
CraigBamptonCmsResult solve_craig_bampton_and_vibroacoustic(int n_full_dof = 10);

// Unified Multi-Step Nonlinear *STEP Engine (Step1 Bolt -> Step2 Thermal/Creep -> Step3 Augmented-Lagrangian Contact/J2 -> Step4 Buckling).
MultiStepNonlinearResult solve_multistep_nonlinear_fea(
    double bolt_preload_n = 6500.0,
    double delta_t_k = 65.0,
    double ext_load_n = 3200.0);

// Generate 10-node quadratic tetrahedral mesh (C3D10) from arbitrary conformal CAD H8 mesh (6 tets/hex + mid-edge nodes).
QuadraticC3d10Mesh generate_quadratic_c3d10_mesh(const ConformalFeaMesh &hex_mesh);

struct GeneralizedModalResult {
    bool valid = false;
    bool converged = false;
    std::string termination_reason = "NOT_RUN";
    std::vector<double> eigenvalues{};
    std::vector<double> frequencies_hz{};
    std::vector<std::vector<double>> mode_shapes{};
    double max_residual_norm2 = std::numeric_limits<double>::quiet_NaN();
    double max_m_orthogonality_error = std::numeric_limits<double>::quiet_NaN();
};

GeneralizedModalResult solve_dense_gen_eig_checked(
    const std::vector<double> &K,
    const std::vector<double> &M,
    int n);

} // namespace lab
