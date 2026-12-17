#pragma once

#include "lab/viscous_3d_cfd.hpp"

#include <array>
#include <cstdint>
#include <limits>
#include <stop_token>
#include <string>
#include <vector>

namespace lab {

struct RichardsonOrderAssessment {
    double observed_order_p = std::numeric_limits<double>::quiet_NaN();
    bool monotone_convergent = false;
    bool oscillatory = false;
    bool divergent = false;
    std::string regime = "unknown";
};

RichardsonOrderAssessment assess_richardson_order(double f_fine, double f_med, double f_coarse, double r = 1.5);
RichardsonOrderAssessment assess_richardson_order_unequal(double f_fine, double f_med, double f_coarse, double r21, double r32);

struct MmsGridLevel {
    int nx = 0;
    double h = 0.0;
    double l2_error = 0.0;
    double linf_error = 0.0;
};

struct MmsOrderReport {
    bool valid = false;
    bool passed = false;
    bool scalar_linear_solver_only = false;
    bool observed_order_indeterminate = false;
    std::string equation_family;
    std::string observed_order_note{};
    double observed_order_l2 = 0.0;
    double theoretical_order = 2.0;
    std::vector<MmsGridLevel> levels;
};

struct GciStudyReport {
    bool valid = false;
    bool passed = false;
    bool iterative_converged = true;
    std::string benchmark_name;
    double qoi_coarse = 0.0;
    double qoi_medium = 0.0;
    double qoi_fine = 0.0;
    double extrapolated_value = 0.0;
    double observed_order_p = 0.0;
    double r21 = 1.5;
    double r32 = 1.5;
    double gci_fine_pct = 0.0;
    double asymptotic_ratio = 1.0;
    bool mass_imbalance_available = true;
    bool momentum_imbalance_available = true;
    double mass_imbalance_pct = 0.0;
    double raw_mass_imbalance_pct = 0.0;
    double momentum_imbalance_pct = std::numeric_limits<double>::quiet_NaN();
    double momentum_imbalance_vec_pct = std::numeric_limits<double>::quiet_NaN();
    std::string mesh_type_label = "Unspecified";
    double volume_error_rel = std::numeric_limits<double>::quiet_NaN();
    double area_error_rel = std::numeric_limits<double>::quiet_NaN();
    double wall_y_plus_min = std::numeric_limits<double>::quiet_NaN();
    double wall_y_plus_mean = std::numeric_limits<double>::quiet_NaN();
    double wall_y_plus_max = std::numeric_limits<double>::quiet_NaN();
    double wall_y_plus_p95 = std::numeric_limits<double>::quiet_NaN();
    std::string convergence_regime = "unknown";
    std::string blocker_reason{};
    std::string reference_compatibility = "NONE"; // e.g. NONE, COMPARABLE, INCOMPATIBLE_REFERENCE_3D_AR3_VS_2D_AIRFOIL
    bool monotone_convergent = false;
    bool solver_gci_valid = false;
    bool has_independent_reference = false;
    bool discretization_only = true;
    double reference_value = 0.0;
    double error_vs_reference_pct = -1.0;

    // Authoritative multi-predicate qualification contract (never bypassed by callers)
    bool geometry_ok = false;
    bool model_applicability_ok = false;
    bool numerical_admissibility_ok = false;
    bool conservation_ok = false;
    bool spatial_requirements_ok = false;
    bool reference_compatibility_ok = false;
    bool reference_comparison_ok = false;
    bool required_diagnostics_available = false;
    bool partial_iterative_convergence_detected = false;
    bool force_balance_consistent = false;
    bool asymptotic_range_verified = true;
    std::string asymptotic_applicability_note{};
    DiagnosticState force_balance_status = DiagnosticState::Unavailable;
    DiagnosticState geometry_diag_status = DiagnosticState::Unavailable;
    DiagnosticState mass_cons_diag_status = DiagnosticState::Unavailable;
    DiagnosticState momentum_cons_diag_status = DiagnosticState::Unavailable;
    DiagnosticState wall_y_plus_diag_status = DiagnosticState::Unavailable;
    double fine_cv_vs_surface_eps_star_phys = std::numeric_limits<double>::quiet_NaN();
    double fine_cv_vs_surface_eps_star_disc = std::numeric_limits<double>::quiet_NaN();
};

struct QualificationThresholds {
    double max_gci_pct = 15.0;
    double max_ref_err_pct = 10.0;
    double max_mass_imbalance_pct = 1.0;
    double max_momentum_imbalance_pct = 5.0;
    bool require_spatial_gci = true;
    bool require_reference_comparison = false;
    bool require_force_balance_consistency = true;
    double max_force_balance_eps_star = 0.05;
    bool require_fluid_conservation = true;
};

/// Evaluates the mandatory qualification contract on a production report.
/// Any single failed predicate forces report.passed = false and populates report.blocker_reason.
bool evaluate_production_qualification(
    GciStudyReport &report,
    const QualificationThresholds &thresh = QualificationThresholds{});

/// Applies all 3-grid geometry, residual, conservation, y+, force-balance, and asymptotic-range gates across rc/rm/rf.
void qualify_3grid_viscous_study(
    GciStudyReport &report,
    const ViscousCfdResult &rc,
    const ViscousCfdResult &rm,
    const ViscousCfdResult &rf,
    double max_gci_pct,
    double max_ref_err_pct,
    bool require_ref_cmp);

struct GeometryMeshingVvSummary {
    bool all_passed = false;
    bool box_aligned_and_rotated_ok = false;
    bool sphere_tessellation_convergent_ok = false;
    bool cylinder_closed_vs_open_ok = false;
    bool thin_plate_resolved_vs_underresolved_ok = false;
    bool rigid_invariance_ok = false;
    int invalid_geometries_rejected_count = 0;
    bool invalid_geometries_all_rejected = false;
    bool wall_distance_bvh_ok = false;
    bool vtu_polyhedral_roundtrip_ok = false;
    std::string detail{};
};

struct ForceIntegrationVvSummary {
    bool all_passed = false;
    bool uniform_pressure_zero_ok = false;
    bool linear_pressure_grad_ok = false;
    bool moment_shift_invariance_ok = false;
    bool wind_axis_sign_invariance_ok = false;
    bool invalid_ref_area_and_zero_q_refused_ok = false;
    bool couette_shear_direction_ok = false;
    bool poiseuille_flow_rate_and_shear_ok = false;
    // Control-volume analytical & negative Tests A-F (Section 11)
    bool cv_uniform_flow_zero_ok = false;
    bool cv_gauge_offset_invariant_ok = false;
    bool cv_hydrostatic_nonuniform_ok = false;
    bool cv_couette_face_tractions_ok = false;
    bool cv_poiseuille_balance_ok = false;
    int cv_invalid_surfaces_rejected_count = 0;
    bool cv_invalid_surfaces_all_rejected_ok = false;
    std::string detail{};
};

struct CutCellOperatorVvSummary {
    bool all_passed = false;
    bool test_a_overlap_fixture_and_matrix_ok = false;
    bool test_b_constant_preservation_ok = false;
    bool test_c_compatible_uniform_flow_ok = false;
    double test_d_linear_field_dev_l2 = 0.0;
    bool test_d_p0_linear_deviation_measured_ok = false;
    bool test_e_sphere_stability_conservation_ok = false;
    int test_f_failures_rejected_count = 0;
    int test_f_failures_total = 0;
    bool test_f_all_failures_rejected_ok = false;
    bool rans_flux_pair_and_modes_ok = false;
    MmsOrderReport cutcell_immersed_mms_refinement;
    MmsOrderReport cutcell_steady_no_redist_mms;
    double cutmms_postpp_phys_mom_n24 = 0.0;
    double cutmms_steady_phys_mom_n24 = 0.0;
    bool small_cell_regime_matrix_ok = false;
    std::string detail{};
};

struct DirectCfdVerificationSuite {
    bool all_passed = false;
    bool prod_cutcell_momentum_fixture_ok = false;
    bool prod_pressure_correction_pair_ok = false;
    bool hydrostatic_closed_box_regular_ok = false;
    bool hydrostatic_closed_box_stretched_ok = false;
    bool hydrostatic_closed_box_cutcell_ok = false;
    bool hydrostatic_multi_direction_ok = false;
    double hydrostatic_regular_umax = 0.0;
    double hydrostatic_stretched_umax = 0.0;
    double hydrostatic_cutcell_umax = 0.0;
    double hydrostatic_cutcell_buoyancy_err_pct = 0.0;
    MmsOrderReport viscous_uniform_flow;
    MmsOrderReport viscous_couette_flow;
    MmsOrderReport viscous_poiseuille_flow;
    MmsOrderReport viscous_3d_ns_mms;
    MmsOrderReport viscous_3d_ns_mms_upwind;
    MmsOrderReport rans_uniform_flow;
    MmsOrderReport rans_1d_sod_shock_tube;
    MmsOrderReport cutcell_srd_freestream_preservation;
    // Componentwise & interior vs boundary-adjacent MMS diagnostics
    double mms_central_u_l2 = 0.0, mms_central_v_l2 = 0.0, mms_central_w_l2 = 0.0, mms_central_p_l2 = 0.0;
    double mms_central_interior_u_l2 = 0.0, mms_central_bndry_u_l2 = 0.0;
    double mms_upwind_u_l2 = 0.0, mms_upwind_v_l2 = 0.0, mms_upwind_w_l2 = 0.0, mms_upwind_p_l2 = 0.0;
};

struct StructuralPhase6aVvReport {
    bool all_passed = false;
    // Analytical & mathematical benchmarks (Sections 14, 18.1-18.6, 19)
    bool axial_bar_exact_ok = false;
    double axial_bar_disp_mm = 0.0;
    double axial_bar_vm_mpa = 0.0;
    double axial_bar_reaction_x_n = 0.0;
    double axial_bar_energy_err_j = 0.0;
    bool affine_patch_test_ok = false;
    double affine_patch_max_err = 0.0;
    bool cantilever_refinement_ok = false;
    double cantilever_eb_analytical_mm = 0.0;
    double cantilever_timo_analytical_mm = 0.0;
    double cantilever_coarse_mm = 0.0, cantilever_med_mm = 0.0, cantilever_fine_mm = 0.0;
    double cantilever_err_eb_coarse_pct = 0.0, cantilever_err_eb_med_pct = 0.0, cantilever_err_eb_fine_pct = 0.0;
    double cantilever_err_timo_coarse_pct = 0.0, cantilever_err_timo_med_pct = 0.0, cantilever_err_timo_fine_pct = 0.0;
    bool gravity_rotation_hetero_ok = false;
    double gravity_mass_err_kg = 0.0;
    double gravity_reaction_err_n = 0.0;
    double rotation_disp_diff_pct = 0.0;
    bool uniform_pressure_closed_ok = false;
    double uniform_pressure_box_fres_n = 0.0;
    double uniform_pressure_wing_fres_n = 0.0;
    bool cfd_load_transfer_moment_ok = false;
    double cfd_transfer_force_err_n = 0.0;
    double cfd_transfer_moment_err_nm = 0.0;
    bool stress_invariant_states_ok = false;
    bool cquad8_navier_refinement_ok = false;
    double cquad8_err_3x2_pct = 0.0, cquad8_err_6x4_pct = 0.0, cquad8_err_12x8_pct = 0.0;
    double cquad8_navier_trunc_diff_mm = 0.0;
    // 14 negative fail-closed checks (Section 18.7)
    int negative_tests_passed = 0;
    int negative_tests_total = 14;
    bool neg_invalid_youngs_rejected = false;
    bool neg_invalid_poisson_rejected = false;
    bool neg_inverted_hex_rejected = false;
    bool neg_degenerate_geom_rejected = false;
    bool neg_unconstrained_rbm_rejected = false;
    bool neg_conflicting_bc_rejected = false;
    bool neg_missing_cfd_cp_rejected = false;
    bool neg_stale_cfd_hash_rejected = false;
    bool neg_nonfinite_load_rejected = false;
    bool neg_failed_linear_solve_rejected = false;
    bool neg_disp_clamp_rejected = false;
    bool neg_missing_yield_fos_unavail = false;
    bool neg_large_creep_unqualified = false;
    bool neg_unobserved_fpf_not_fabricated = false;
    std::string detail{};
};

struct CanonicalVvDossier {
    bool all_passed = false;
    bool core_math_and_conservation_passed = false;
    MmsOrderReport cfd_poisson_mms;
    MmsOrderReport fea_elastic_mms;
    DirectCfdVerificationSuite direct_cfd_checks;
    GeometryMeshingVvSummary geometry_meshing_checks;
    ForceIntegrationVvSummary force_integration_checks;
    CutCellOperatorVvSummary cutcell_operator_checks;
    GciStudyReport nasa_tmr_flat_plate;
    GciStudyReport nasa_tm4074_naca0012;       // Historical Subsonic Wing FVM 3-Grid (Cut-Cell, chord=0.34, S=0.60)
    GciStudyReport subsonic_wing_staircase;    // Explicit Staircase comparison (chord=0.36, S=0.648)
    GciStudyReport subsonic_wing_controlled_cutcell;   // Controlled single-factor Cut-Cell Lift C_L (steady consistent vol, chord=0.36, S=0.648)
    GciStudyReport subsonic_wing_controlled_cd;        // Quantity-specific Drag C_D 3-grid assessment on controlled cut-cell wing
    GciStudyReport subsonic_wing_controlled_cm;        // Quantity-specific Pitching Moment C_My 3-grid assessment on controlled cut-cell wing
    GciStudyReport subsonic_wing_postpp_cutcell;      // Controlled single-factor Cut-Cell with post-PP redistribution (comparison)
    GciStudyReport subsonic_wing_controlled_staircase; // Controlled single-factor Staircase (chord=0.36, S=0.648, same iters/bounds)
    GciStudyReport subsonic_wing_true_ref;     // Cut-Cell with true chord=0.36, S_ref=0.648, stretched farfield
    GciStudyReport sphere_re100_laminar;       // Johnson & Patel (1999) Re_D=100 steady 3D laminar sphere (C_D=1.08)
    GciStudyReport nasa_tmr_naca0012_val;      // NASA TMR Re=6e6 M=0.15 T=300K alpha=10 deg NACA 0012 (AR=3, INCOMPATIBLE_REFERENCE vs 2D)
    GciStudyReport onera_m6_wing;              // Swept Transonic M=0.8395 3-Grid Comp-RANS
    GciStudyReport nafems_le1_membrane;
    StructuralPhase6aVvReport structural_phase6a;
    double domain_sensitivity_cl_spread = 0.0;
    double domain_sensitivity_cd_spread = 0.0;
    double sphere_domain_sensitivity_cd_diff_pct = 0.0;
    double sphere_gauge_invariance_dcd = 0.0;
    double sphere_tessellation_sensitivity_dcd = 0.0;
    double sphere_grid_offset_sensitivity_dcd = 0.0;
    bool sphere_pressure_gauge_invariance_ok = false;
    bool laminar_metadata_verified_ok = false;
    double ablation_cl_post_pp = 0.0;
    double ablation_cl_pre_pp = 0.0;
    double ablation_cl_no_redist = 0.0;
    double ablation_cont_final_post_pp = 0.0;
    double ablation_cont_final_pre_pp = 0.0;
    double ablation_cont_final_no_redist = 0.0;
    double conservation_mass_error_pct = 0.0;
    double conservation_momentum_error_pct = 0.0;
    bool conservation_ok = false;
    bool restart_bit_exact_ok = false;
    bool rans_restart_bit_exact_ok = false;
    bool negative_ckpt_rejected_ok = false;
    std::string markdown_summary;
    std::string json_summary;
};

// Build exact closed watertight NASA TMR sharp-TE NACA 0012 3D finite wing surface.
void build_nasa_tmr_naca0012_wing_mesh(
    double span_m,
    double chord_m,
    int n_chord,
    int n_span,
    std::vector<std::array<float, 3>> &out_verts,
    std::vector<std::uint32_t> &out_indices);

// Section 12 Geometry Integrity, Cut-Cell Meshing, BVH Wall Distance & VTU Polyhedral Verification
GeometryMeshingVvSummary run_geometry_and_meshing_verification();

// Section 13 Force/Moment Integration, Wind Axes, Refusal & Couette/Poiseuille Shear/Flow-Rate Verification
ForceIntegrationVvSummary run_force_and_channel_verification();

// Section 8/13/14 Cut-Cell Operator Mathematical Tests A-F, Embedded-Sphere MMS Refinement & RANS Conservation Checks
CutCellOperatorVvSummary run_cutcell_operator_and_refinement_verification();

// Formal 4-grid MMS verification of linear scalar convection-diffusion Poisson solver (BiCGSTAB only).
MmsOrderReport run_cfd_mms_order_verification();

// Direct mathematical & analytical verification through production fluid solvers (viscous_3d_cfd & unstructured_compressible_rans).
DirectCfdVerificationSuite run_direct_cfd_solver_verification(std::stop_token stop = {});

// Formal multi-grid MMS verification of 3D elasticity discretization (H8 & C3D10).
MmsOrderReport run_fea_mms_order_verification();

struct StructuralPhase6ThermalVvReport {
    bool all_passed = false;
    // Thermoelasticity Fixtures A-E (NonlinearFea + ConformalFea)
    bool thermo_A_free_exp_ok = false;
    double thermo_A_free_disp_x_mm = 0.0;
    double thermo_A_free_vm_mpa = 0.0;
    double thermo_A_conformal_disp_x_mm = 0.0;
    bool thermo_B_uniaxial_restrained_ok = false;
    double thermo_B_sigma_xx_mpa = 0.0;
    bool thermo_B2_fixed_3d_ok = false;
    double thermo_B2_sigma_xx_mpa = 0.0;
    bool thermo_C_small_0_5k_ok = false;
    double thermo_C_disp_x_mm = 0.0;
    bool thermo_D_cooling_ok = false;
    double thermo_D_disp_x_mm = 0.0;
    bool thermo_E_two_materials_ok = false;
    double thermo_E_disp_x_mm = 0.0;
    bool thermo_missing_cte_rejected_ok = false;
    // Heat Transfer & Energy Balance
    bool heat_steady_1d_slab_ok = false;
    double heat_steady_flux_err_w_m2 = 0.0;
    bool heat_temp_dependent_robin_ok = false;
    double heat_robin_balance_err_w_m2 = 0.0;
    bool heat_radiation_kelvin_ok = false;
    double heat_rad_balance_err_w_m2 = 0.0;
    bool heat_lumped_cooling_ok = false;
    double heat_lumped_rel_err_pct = 0.0;
    double heat_lumped_energy_err_j_m2 = 0.0;
    bool heat_insulated_heating_ok = false;
    double heat_insulated_err_k = 0.0;
    bool heat_3d_conformal_ok = false;
    double heat_3d_max_temp_err_k = 0.0;
    bool heat_negative_tests_ok = false;
    // J2 Plasticity Path-History, Tangent & Rollback
    bool j2_elastic_below_yield_ok = false;
    bool j2_hardening_tangent_and_consistency_ok = false;
    double j2_yield_consistency_err_mpa = 0.0;
    bool j2_load_unload_reload_hysteresis_ok = false;
    double j2_unload_perm_disp_mm = 0.0;
    double j2_plastic_diss_j = 0.0;
    bool j2_perfect_plasticity_and_rollback_ok = false;
    // Composite CLT, Buckling, Creep, Fatigue, Modal/SDOF, Material Bounds
    bool clt_symmetric_and_ilss_ok = false;
    double clt_b_norm = 0.0;
    bool buckling_euler_and_multistep_ok = false;
    double buckling_euler_rel_err_pct = 0.0;
    double multistep_zero_creep_pct = 0.0;
    double multistep_nom_buckle_lf = 0.0;
    bool fatigue_missing_sn_refused_ok = false;
    bool sdof_and_cms_dynamics_ok = false;
    double sdof_energy_rel_err = 0.0;
    bool material_provenance_temp_bounds_ok = false;
    std::string detail{};
};

// Phase 6A Structural Load Integrity, Elastic Equilibrium & 14-Case Negative Verification Suite
StructuralPhase6aVvReport run_structural_phase6a_verification();

// Export machine-readable Phase 6A structural verification dossier JSON.
bool export_vv_structural_phase6a_json(const std::string &out_path);

// Phase 6 Thermoelastic, Heat Transfer, J2 Path-History, Composite CLT, Buckling/Creep/Fatigue & SDOF Suite
StructuralPhase6ThermalVvReport run_structural_phase6_thermal_verification();

// Export separate machine-readable Phase 6 structural, material & thermal JSON evidence.
bool export_vv_structural_phase6_thermal_json(const std::string &out_path);

struct Phase7PropulsionFlightControlVvReport {
    bool all_passed = false;
    bool hover_trim_ok = false;
    double hover_force_err_n = 0.0;
    double hover_torque_err_nm = 0.0;
    bool asym_moment_map_ok = false;
    double asym_torque_err_nm = 0.0;
    bool torque_free_conservation_ok = false;
    double torque_free_angmom_rel_err = 0.0;
    double torque_free_ke_rel_err = 0.0;
    bool const_accel_and_partial_dt_ok = false;
    double const_accel_pos_err_m = 0.0;
    bool nonfinite_quat_rejected_ok = false;
    bool fixed_wing_reversed_rejected_ok = false;
    bool control_diag_stable_vs_unstable_ok = false;
    bool control_neg_sm_unmasked_ok = false;
    bool control_no_crossover_honest_ok = false;
    bool control_care_riccati_ok = false;
    double control_care_riccati_res = 0.0;
    bool integrated_system_coupling_ok = false;
    double coupled_nom_min_v = 0.0;
    double coupled_high_r0_min_v = 0.0;
    double coupled_nom_temp_c = 0.0;
    double coupled_high_r0_temp_c = 0.0;
    std::string detail{};
};

// Phase 7 Propulsion, Flight Dynamics, Fixed-Wing Envelope, Controls & Coupled Aircraft Suite
Phase7PropulsionFlightControlVvReport run_phase7_propulsion_flight_control_verification();

// Export separate machine-readable Phase 7 numerical verification JSON.
bool export_vv_phase7_json(const std::string &out_path);

struct Phase8MultiphysicsEnvVvReport {
    bool all_passed = false;
    bool fourway_nominal_converged_ok = false;
    bool fourway_altitude_density_sensitivity_ok = false;
    bool fourway_battery_collapse_refused_ok = false;
    bool fourway_torsional_divergence_unclipped_ok = false;
    bool messinger_icing_unclamped_ok = false;
    bool messinger_invalid_rejected_ok = false;
    bool flutter_crossing_vs_uncrossed_ok = false;
    bool coupled_env_4case_suite_ok = false;
    double nom_rho_kg_m3 = 0.0;
    double alt4km_rho_kg_m3 = 0.0;
    int nom_aitken_iters = 0;
    double collapse_pmax_w = 0.0;
    double collapse_preq_w = 0.0;
    double glaze_near0_n0 = 0.0;
    double flutter_nom_v_m_s = 0.0;
    std::string detail{};
};

// Phase 8 Multiphysics, Atmospheric Environment, Icing & Aeroelasticity Suite
Phase8MultiphysicsEnvVvReport run_phase8_multiphysics_env_verification();

// Export separate machine-readable Phase 8 verification JSON.
bool export_vv_phase8_json(const std::string &out_path);

struct Phase9InventionExperimentationVvReport {
    bool all_passed = false;
    bool cont_vs_segmented_parity_ok = false;
    bool early_voltage_cutoff_aborts_ok = false;
    bool early_charge_exhaustion_aborts_ok = false;
    bool early_thermal_limit_aborts_ok = false;
    bool continuous_rk4_trajectory_metrics_ok = false;
    double cont_energy_j = 0.0;
    double seg_energy_j = 0.0;
    double cont_soc_pct = 0.0;
    double seg_soc_pct = 0.0;
    int gust_sample_count = 0;
    double gust_max_exc_m = 0.0;
    double gust_rms_err_m = 0.0;
    std::string detail{};
};

// Phase 9 Narrow Phase 8 Safeguards (State Continuity, Abort Propagation & RK4 Sampling)
Phase9InventionExperimentationVvReport run_phase9_invention_experimentation_verification();

// Export separate machine-readable Phase 9 & corrected Phase 8 safeguard JSON evidence.
bool export_vv_phase9_json(const std::string &out_path);

struct Phase10ScientificEvidenceVvReport {
    bool all_passed = false;
    bool negative_thresholds_and_imbalances_rejected_ok = false;
    bool mavlink_independent_golden_crc_ok = false;
    bool upstream_limitation_honesty_ok = false;
    bool multi_axis_distinction_verified_ok = false;
    int verified_negative_gate_count = 0;
    std::string detail{};
};

// Phase 10 Scientific Evidence, Qualification Predicate Hardening & Independent MAVLink CRC Checks
Phase10ScientificEvidenceVvReport run_phase10_scientific_evidence_verification();

// Export separate machine-readable Phase 10 scientific evidence JSON.
bool export_vv_phase10_json(const std::string &out_path);

// Evaluates a 3-grid spatial refinement & GCI study with strict admissibility guards (§25-27).
GciStudyReport evaluate_spatial_gci_study(
    const std::string &name,
    double q_coarse,
    double q_med,
    double q_fine,
    double r21,
    double r32,
    bool iterative_converged = true,
    double ref_val = std::numeric_limits<double>::quiet_NaN(),
    double max_err_pct = 15.0);

struct Phase7CredibilityUncertaintyVvReport {
    bool all_passed = false;
    bool gci_quadratic_fixture_ok = false;
    bool gci_negative_cases_ok = false;
    bool channel_measured_order_ok = false;
    bool failed_coupling_rollback_ok = false;
    bool n04_quad_cfd_reconciliation_ok = false;
    bool n08_quad_fea_mass_reconciliation_ok = false;
    double fixture_p_obs = 0.0;
    double fixture_phi_ext = 0.0;
    double fixture_gci_pct = 0.0;
    double n04_cad_vol_m3 = 0.0;
    double n04_cfd_rep_vol_m3 = 0.0;
    double n08_cad_mass_kg = 0.0;
    double n08_fea_mesh_mass_kg = 0.0;
    std::string detail{};
};

Phase7CredibilityUncertaintyVvReport run_phase7_credibility_uncertainty_verification();

struct PhaseF8VerificationReport {
    bool all_passed = false;
    bool overlapping_two_box_union_ok = false;
    double two_box_sum_vol_m3 = 0.0;
    double two_box_union_vol_m3 = 0.0;
    double two_box_union_area_m2 = 0.0;
    bool domain_ten_shapes_ok = false;
    int domain_shapes_passed = 0;
    int domain_shapes_total = 10;
    bool thin_xframe_aligned_resolved_ok = false;
    double frame_volume_m3 = 0.0;
    double frame_wall_area_m2 = 0.0;
    bool frame_flow_converged = false;
    bool coarse_xframe_unaligned_fails_closed_ok = false;
    bool c3d8i_cantilever_2pct_ok = false;
    double c3d8i_cantilever_fine_err_pct = 0.0;
    bool c3d8i_distorted_and_thermal_patch_ok = false;
    bool n08_resolved_vs_sparse_mass_ok = false;
    std::string detail{};
};

PhaseF8VerificationReport run_phase_f8_verification();

// Run complete mathematical + canonical benchmark verification dossier (MMS + 3-grid GCI + NAFEMS + NASA/ONERA).
// Cancellation throws std::system_error(operation_canceled). Never publish partial results.
CanonicalVvDossier run_canonical_vv_dossiers(std::stop_token stop = {});

// Export full machine-readable JSON diagnostics (domain, grid spacing, forces, residuals, clamps, conservation) for both wing GCI studies.
bool export_vv_wing_studies_json(const std::string &out_path);

// Export dedicated Aerodynamic Force-Balance Integrity & Final CFD Handoff JSON evidence.
bool export_vv_force_balance_json(const std::string &out_path);

} // namespace lab
