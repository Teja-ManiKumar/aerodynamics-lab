#pragma once

#include "lab/conformal_volume_mesher.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

namespace lab {

enum class ViscousClosureMode {
    Laminar = 0,
    RANS_KW_SST = 1,
    DDES_SST = 2,
    LES_Smagorinsky = 3,
};

enum class ViscousThermalBc {
    Adiabatic = 0,
    Isothermal = 1,
    PrescribedHeatFlux = 2,
};

enum class ViscousBoundaryMode {
    ExternalAeroSlipFarfield = 0, // +X inlet, -X outlet, Y/Z zero-shear slip farfield
    BoxDirichletFarfield = 1,     // all outer box faces fixed to freestream/MMS Dirichlet
    ChannelCouette = 2,           // -X/+X inlet/outlet or periodic, Z=dom_min no-slip, Z=dom_max moving couette_top_u_m_s
    ChannelPoiseuille = 3,        // Z=dom_min & Z=dom_max no-slip walls, X driven by body_force_x_n_m3
    HydrostaticClosedBox = 4,     // all outer faces impermeable walls (u=0) with hydrostatic Neumann dp/dn = rho*b.n
};

struct RotorActuatorDisk {
    std::array<double, 3> center_m{0.0, 0.0, 0.0};
    std::array<double, 3> axis{0.0, 0.0, 1.0};
    double radius_m = 0.19;
    double thrust_n = 8.0;
    double torque_nm = 0.25;
};

struct ViscousCfdConfig {
    ViscousClosureMode closure = ViscousClosureMode::RANS_KW_SST;
    int nx = 32;
    int ny = 20;
    int nz = 18;
    int max_outer_iters = 70;
    int transient_steps = 8; // used when closure is DDES_SST or LES_Smagorinsky
    double dt_s = 0.0025;
    double airspeed_m_s = 28.0;
    double alpha_deg = 4.0;
    double beta_deg = 0.0;
    double air_density_kg_m3 = 1.225;
    double temperature_k = 288.15;
    double wall_heat_flux_w_m2 = 0.0; // non-zero activates CHT wall heating
    double turbulence_intensity = 0.015;
    double wall_roughness_m = 0.0;        // sand-grain roughness height k_s [m]
    double outlet_gauge_pressure_pa = 0.0; // exit reference gauge pressure [Pa]
    double chord_ref_m = 0.28;
    double ref_area_m2 = 0.45;
    bool enable_cht_thermal = false; // false = isothermal incompressible by default; true solves energy/temperature equation
    ViscousThermalBc thermal_bc = ViscousThermalBc::Adiabatic;
    double wall_temperature_k = 300.0;
    int slice_axis = 1;      // 0=X, 1=Y, 2=Z volumetric cut slice export
    double slice_norm = 0.5; // normalized position [0..1] along slice axis
    std::vector<RotorActuatorDisk> rotor_disks{};
    std::string save_checkpoint_path; // binary .aerorst state export when non-empty
    std::string load_checkpoint_path; // binary .aerorst state resume when non-empty

    // Geometry representation, farfield domain & numerical rigor hooks
    bool use_cut_cells = true;                  // Path B conservative embedded-boundary cut-cell discretization
    bool allow_overlapping_multi_part = false;  // Explicit opt-in ONLY for verified closed multi-component assemblies
    bool use_staircase_legacy = false;          // explicit approximate staircase mode for comparison experiments
    bool enable_cut_cell_redistribution = false; // disabled by default for steady SIMPLE (implicit preconditioner stabilizes small cells)
    bool enable_transient_cut_cell_redistribution = true; // preserve stabilization for transient / DDES_SST / LES_Smagorinsky
    bool redistribute_before_pressure_correction = false; // optional diagnostic toggle when redistribution is enabled
    bool use_consistent_volume_preconditioning = true; // assemble extensive R on V_fluid and isolate V_stab strictly in preconditioner denominator
    double small_cell_precond_floor_frac = 0.25;       // stabilization fraction in iterative preconditioner denominator (never alters steady residual R)
    bool pin_neumann_pressure_reference = true;        // zero-mean nullspace projection when all boundaries are Neumann for p'
    bool apply_subsonic_prandtl_glauert = false;       // false enforces pure constant-density incompressible forces L=F.e_L, D=F.e_D for M<=0.30
    bool stretch_farfield_grid = false;         // smooth hyperbolic clustering near body with expanded farfield
    double dom_pad_upstream_x_mult = 0.9;       // domain padding upstream (+X nose) in body X-spans
    double dom_pad_downstream_x_mult = 1.6;     // domain padding downstream (-X wake) in body X-spans
    double dom_pad_y_mult = 0.55;               // spanwise padding
    double dom_pad_z_mult = 0.70;               // vertical padding (clamped >= 1.25*lz_b when uniform default)
    bool use_rhie_chow = true;
    bool enable_outlet_flux_correction = false; // false by default: never hide continuity error behind exit scaling
    bool disable_immersed_solid = false;        // empty-box uniform/channel/MMS flows
    bool use_central_advection = false;         // 2nd-order central advection (recommended for low-Re laminar MMS)
    bool integrate_forces_on_cad_surface = false; // opt-in legacy CAD probe quadrature (staircase only; cut-cell integrates directly on wall faces)
    bool custom_domain_bounds = false;
    std::array<double, 3> custom_dom_min_m{0.0, 0.0, 0.0};
    std::array<double, 3> custom_dom_max_m{1.0, 1.0, 1.0};
    bool use_custom_axis_coords = false;
    std::vector<double> custom_x_coords_m{};
    std::vector<double> custom_y_coords_m{};
    std::vector<double> custom_z_coords_m{};
    bool align_axes_to_thin_features = false;
    std::vector<int> tri_solid_ids{};
    std::array<double, 3> moment_ref_m{0.0, 0.0, 0.0};
    std::array<double, 3> hydrostatic_ref_point_m{0.0, 0.0, 0.0};
    double hydrostatic_ref_p_pa = 0.0;
    ViscousBoundaryMode boundary_mode = ViscousBoundaryMode::ExternalAeroSlipFarfield;
    double couette_top_u_m_s = 0.0;
    double body_force_x_n_m3 = 0.0;
    double body_force_y_n_m3 = 0.0;
    double body_force_z_n_m3 = 0.0;
    double dynamic_viscosity_override_pa_s = -1.0; // >0 forces constant viscosity (e.g. exact Couette/Poiseuille/MMS)
    double convergence_cont_tol = 1e-3;
    double convergence_mom_tol = 1e-3;
    double convergence_qoi_tol = 5e-3;
    std::function<void(double x, double y, double z, double &bx, double &by, double &bz)> body_accel_cb{};
    std::function<void(double x, double y, double z, double &fx, double &fy, double &fz, double &s_mass)> mms_source_cb{};
    std::function<void(double x, double y, double z, double &u_ex, double &v_ex, double &w_ex, double &p_ex)> mms_dirichlet_cb{};
    std::function<bool(const struct ViscousIterDiag &)> progress_cb{};
};

struct ViscousSliceCell {
    std::array<float, 3> center_m{0.0f, 0.0f, 0.0f};
    std::array<float, 3> vel_m_s{0.0f, 0.0f, 0.0f};
    float cp = 0.0f;
    float mach = 0.0f;
    float temp_k = 288.15f;
    float mut_ratio = 0.0f;
    float q_criterion = 0.0f;
    bool solid = false;
};

struct ViscousIterDiag {
    int iter = 0;
    double continuity_residual = 0.0;
    double momentum_residual = 0.0;
    double raw_mass_imbalance_pct = 0.0;
    double corrected_mass_imbalance_pct = 0.0;
    double outlet_m_scale = 1.0;
    double cl_est = 0.0;
    double cd_est = 0.0;
};

struct ContinuityStageNorm {
    double l1_1_s = 0.0;
    double l2_1_s = 0.0;
    double linf_1_s = 0.0;
    double l1_norm = 0.0;
    double l2_norm = 0.0;
    double linf_norm = 0.0;
};

struct ViscousClampCounts {
    int velocity = 0;
    int pressure = 0;
    int density = 0;
    int turbulence_k = 0;
    int turbulence_omega = 0;
    int eddy_viscosity = 0;
    int temperature = 0;
    int outlet_scale = 0;
};

enum class DiagnosticState {
    Available = 0,
    Unavailable = 1,
    NotApplicable = 2,
    Invalid = 3,
};

inline const char *diagnostic_state_str(DiagnosticState st) {
    switch (st) {
    case DiagnosticState::Available: return "Available";
    case DiagnosticState::Unavailable: return "Unavailable";
    case DiagnosticState::NotApplicable: return "NotApplicable";
    case DiagnosticState::Invalid: return "Invalid";
    }
    return "Unavailable";
}

struct ControlVolumeBox {
    int i0 = 0, i1 = 0; // cell-index half-open [i0, i1) => bounded by faces x_s[i0], x_s[i1]
    int j0 = 0, j1 = 0;
    int k0 = 0, k1 = 0;
};

struct ControlVolumeForceReport {
    DiagnosticState status = DiagnosticState::Unavailable;
    std::string status_reason{};
    bool surface_closed = false;
    bool body_fully_enclosed = false;
    bool intersects_solid = false;
    bool source_region_consistent = true;
    bool has_discrete_fluxes = false;
    ControlVolumeBox box{};
    std::array<double, 3> bounds_min_m{0.0, 0.0, 0.0};
    std::array<double, 3> bounds_max_m{0.0, 0.0, 0.0};
    std::array<double, 3> surface_closure_vector_m2{0.0, 0.0, 0.0};
    double total_surface_area_m2 = 0.0;
    double mass_flux_net_phys_kg_s = std::numeric_limits<double>::quiet_NaN();
    double mass_flux_in_phys_kg_s = std::numeric_limits<double>::quiet_NaN();
    double mass_flux_net_disc_kg_s = std::numeric_limits<double>::quiet_NaN();
    double mass_flux_in_disc_kg_s = std::numeric_limits<double>::quiet_NaN();

    // 6.2 Independently reconstructed physical control-volume surface integral
    std::array<double, 3> phys_convective_flux_n{0.0, 0.0, 0.0}; // sum_f mdot_f u_f
    std::array<double, 3> phys_pressure_force_n{0.0, 0.0, 0.0};  // sum_f p_f S_f
    std::array<double, 3> phys_viscous_traction_n{0.0, 0.0, 0.0}; // sum_f tau_f . S_f
    std::array<double, 3> included_body_force_n{0.0, 0.0, 0.0};  // B = int_V rho b dV
    std::array<double, 3> phys_cv_force_n{0.0, 0.0, 0.0};        // B - conv - press + visc
    double phys_cv_drag_n = std::numeric_limits<double>::quiet_NaN();
    double phys_cv_cd = std::numeric_limits<double>::quiet_NaN();

    // 6.1 Authoritative discrete FVM balance (uses projected Rhie-Chow m_dot_RC + scheme velocity)
    std::array<double, 3> disc_convective_flux_n{0.0, 0.0, 0.0};
    std::array<double, 3> disc_pressure_force_n{0.0, 0.0, 0.0};
    std::array<double, 3> disc_viscous_traction_n{0.0, 0.0, 0.0};
    std::array<double, 3> disc_cv_force_n{0.0, 0.0, 0.0};
    double disc_cv_drag_n = std::numeric_limits<double>::quiet_NaN();
    double disc_cv_cd = std::numeric_limits<double>::quiet_NaN();

    // Individual outer-face viscous tractions int_{Gamma_m} (tau . n) dA: 0:-X, 1:+X, 2:-Y, 3:+Y, 4:-Z, 5:+Z
    std::array<std::array<double, 3>, 6> face_viscous_traction_n{};

    // Section 13 discrepancy metrics vs surface-integrated force
    std::array<double, 3> delta_f_phys_n{std::numeric_limits<double>::quiet_NaN(),
                                         std::numeric_limits<double>::quiet_NaN(),
                                         std::numeric_limits<double>::quiet_NaN()};
    std::array<double, 3> delta_f_disc_n{std::numeric_limits<double>::quiet_NaN(),
                                         std::numeric_limits<double>::quiet_NaN(),
                                         std::numeric_limits<double>::quiet_NaN()};
    double eps_f_phys_n = std::numeric_limits<double>::quiet_NaN();
    double eps_f_disc_n = std::numeric_limits<double>::quiet_NaN();
    double eps_f_star_phys = std::numeric_limits<double>::quiet_NaN();
    double eps_f_star_disc = std::numeric_limits<double>::quiet_NaN();
    double rel_drag_diff_phys_pct = std::numeric_limits<double>::quiet_NaN();
    double rel_drag_diff_disc_pct = std::numeric_limits<double>::quiet_NaN();
    DiagnosticState coeff_diff_status = DiagnosticState::NotApplicable;
    DiagnosticState rel_drag_diff_status = DiagnosticState::NotApplicable;
};

struct ViscousCfdResult {
    std::string computational_mesh_sha256;
    bool valid = false;
    bool converged = false;
    bool numerical_admissibility_ok = false;
    bool spatial_convergence_qualified = false;
    bool model_applicability_ok = false;
    bool physical_validation_ok = false;
    std::string closure_name = "Unspecified";
    std::string requested_closure = "Unspecified";
    std::string executed_closure = "Unspecified";
    std::string turbulence_model_label = "Unspecified";
    std::string turbulence_equation_status = "Unspecified";
    std::string turbulence_caveat{};
    bool eddy_viscosity_enabled = false;
    double molecular_viscosity_pa_s = std::numeric_limits<double>::quiet_NaN();
    std::string effective_viscosity_model = "Unspecified";
    std::string mesh_type_label = "Unspecified";
    std::string wall_treatment_label = "Unspecified";
    bool wall_function_active = false;
    bool y_plus_applicable = false;
    std::string compressibility_treatment_label = "Unspecified";
    std::string boundary_condition_label = "Unspecified";
    bool fallback_occurred = false;
    std::string fallback_reason{};
    std::string redistribution_method_label = "None";
    std::string stabilization_policy_label = "SteadyImplicitVolumePrecond";
    std::string volume_treatment_label = "ConsistentFluidVol_PrecondOnly";
    std::string advection_form_label = "Conservative_UpwindFluxDiv";
    std::string residual_equation_spec =
        "R_cons = -sum_f(mdot_f u_f) - sum_f(p_f S_f) + sum_f(tau_f.S_f) - F_wall + rho*V_fluid*b [N], normalized by L_ref / (rho*V_fluid*U_ref^2)";
    MeshStatus mesh_status = MeshStatus::OK;
    SurfaceIntegrityReport surface_diag{};
    int nx = 0;
    int ny = 0;
    int nz = 0;
    int total_cells = 0;
    int solid_cells = 0;
    int fluid_cells = 0;
    int cut_cells = 0;
    int actual_bl_prism_cells = 0;
    int wall_face_count = 0;
    int iterations_run = 0;
    bool canceled_by_user = false;
    bool incompatible_checkpoint = false;
    bool corrupted_checkpoint = false;
    double dx_m = 0.0;
    double dy_m = 0.0;
    double dz_m = 0.0;
    double min_dx_m = 0.0, max_dx_m = 0.0, avg_dx_m = 0.0;
    double min_dy_m = 0.0, max_dy_m = 0.0, avg_dy_m = 0.0;
    double min_dz_m = 0.0, max_dz_m = 0.0, avg_dz_m = 0.0;
    std::vector<double> x_coords_m, y_coords_m, z_coords_m;
    bool axis_bounds_valid = false;
    bool mesh_mapping_verified = false;
    std::string mesh_mapping_error{};
    double bg_total_vol_m3 = 0.0;
    double mapped_fluid_vol_m3 = 0.0;
    double volume_partition_residual_rel = std::numeric_limits<double>::quiet_NaN();
    bool solid_contained_in_domain = false;
    bool redistribution_conservation_ok = true;
    double redistribution_last_abs_err = 0.0;
    double redistribution_max_abs_err = 0.0;
    ContinuityStageNorm cont_before_pp{};
    ContinuityStageNorm cont_after_pp_pre_redist{};
    ContinuityStageNorm cont_after_redist{};
    ContinuityStageNorm cont_after_bc{};
    ContinuityStageNorm cont_final{};
    ContinuityStageNorm cont_flux_projected{};
    bool neumann_pressure_nullspace_handled = false;
    double neumann_div_compatibility_sum_m3_s = 0.0;
    double neumann_pp_mean_pa = 0.0;
    double last_max_pp_pa = 0.0;
    bool effective_volume_consistent = true;
    int small_cut_cells_alpha_lt_025 = 0;
    double min_cut_alpha = 1.0;
    double represented_solid_volume_m3 = 0.0;
    double represented_fluid_volume_m3 = 0.0;
    double represented_wall_area_m2 = 0.0;
    double discretized_cutcell_solid_volume_m3 = 0.0;
    double subcell_solid_volume_m3 = 0.0;
    int total_component_count = 0;
    int unresolved_component_count = 0;
    int fluid_region_count = 0;
    std::vector<int> source_solid_ids{};
    std::vector<int> unresolved_solid_ids;
    int split_cell_fragments_detected = 0;
    std::vector<std::array<int, 3>> split_grid_bricks_sample;
    std::string geometry_accuracy_status = "UNINITIALIZED";
    bool gross_volume_guard_passed = false;
    bool domain_geometry_resolved = false;
    double volume_error_rel = std::numeric_limits<double>::quiet_NaN();
    double area_error_rel = std::numeric_limits<double>::quiet_NaN();
    double max_closure_error = 0.0;
    double continuity_residual = std::numeric_limits<double>::quiet_NaN();
    double continuity_residual_initial = std::numeric_limits<double>::quiet_NaN();
    double continuity_reduction_ratio = std::numeric_limits<double>::quiet_NaN();
    double domain_continuity_residual = std::numeric_limits<double>::quiet_NaN();
    double momentum_residual = std::numeric_limits<double>::quiet_NaN();
    double momentum_residual_initial = std::numeric_limits<double>::quiet_NaN();
    double momentum_reduction_ratio = std::numeric_limits<double>::quiet_NaN();
    double momentum_residual_raw_m_s2 = std::numeric_limits<double>::quiet_NaN();
    double recomputed_final_momentum_residual = std::numeric_limits<double>::quiet_NaN();
    double recomputed_final_cont_residual = std::numeric_limits<double>::quiet_NaN();
    double phys_mom_ext_l2_n = std::numeric_limits<double>::quiet_NaN();
    double phys_mom_ext_linf_n = std::numeric_limits<double>::quiet_NaN();
    double phys_mom_accel_l2_m_s2 = std::numeric_limits<double>::quiet_NaN();
    double phys_mom_accel_linf_m_s2 = std::numeric_limits<double>::quiet_NaN();
    double phys_mom_norm_l2 = std::numeric_limits<double>::quiet_NaN();
    double phys_mom_near_wall_l2 = std::numeric_limits<double>::quiet_NaN();
    double phys_mom_cut_cell_l2 = std::numeric_limits<double>::quiet_NaN();
    double phys_mom_regular_cell_l2 = std::numeric_limits<double>::quiet_NaN();
    double phys_mom_cut_cell_max_n = std::numeric_limits<double>::quiet_NaN();
    double phys_mom_cut_cell_max_m_s2 = std::numeric_limits<double>::quiet_NaN();
    double phys_mom_cons_ext_l2_n = std::numeric_limits<double>::quiet_NaN();
    double cl_tail_delta = std::numeric_limits<double>::quiet_NaN();
    double cd_tail_delta = std::numeric_limits<double>::quiet_NaN();

    // Aerodynamic & Thermal Forces / Moments / Coefficients
    double reynolds = 0.0;
    double mach_inf = 0.0;
    double peak_local_mach = 0.0;
    bool coeffs_available = false;
    double cl = 0.0;
    double cd_total = 0.0;
    double cd_pressure = 0.0;
    double cd_friction = 0.0;
    double cd_wave = 0.0;
    double cy = 0.0;
    double lift_n = 0.0;
    double drag_n = 0.0;
    double side_force_n = 0.0;
    std::array<double, 3> moment_nm{0.0, 0.0, 0.0};
    std::array<double, 3> cm{0.0, 0.0, 0.0};
    double wall_shear_bottom_pa = std::numeric_limits<double>::quiet_NaN();
    double wall_shear_top_pa = std::numeric_limits<double>::quiet_NaN();
    double channel_flow_rate_m2_s = std::numeric_limits<double>::quiet_NaN();
    double mean_cf = 0.0;
    bool wall_y_plus_available = false;
    double min_wall_distance_m = std::numeric_limits<double>::quiet_NaN();
    double min_y_plus = std::numeric_limits<double>::quiet_NaN();
    double mean_y_plus = std::numeric_limits<double>::quiet_NaN();
    double max_y_plus = std::numeric_limits<double>::quiet_NaN();
    double median_y_plus = std::numeric_limits<double>::quiet_NaN();
    double p95_y_plus = std::numeric_limits<double>::quiet_NaN();
    double separation_frac = 0.0;
    double wake_recirculation_length_m = std::numeric_limits<double>::quiet_NaN();
    double wake_recirculation_length_d = std::numeric_limits<double>::quiet_NaN();
    bool wake_recirculation_resolved = false;
    double outer_cv_drag_n = std::numeric_limits<double>::quiet_NaN();
    double outer_cv_cd = std::numeric_limits<double>::quiet_NaN();
    double outer_cv_vs_surface_drag_diff_pct = std::numeric_limits<double>::quiet_NaN();
    ControlVolumeForceReport outer_cv_report{};
    ControlVolumeForceReport tight_cv_report{};
    std::array<double, 3> interior_cell_mom_residual_sum_n{std::numeric_limits<double>::quiet_NaN(),
                                                           std::numeric_limits<double>::quiet_NaN(),
                                                           std::numeric_limits<double>::quiet_NaN()};
    std::array<double, 3> interior_noncons_mom_defect_n{std::numeric_limits<double>::quiet_NaN(),
                                                        std::numeric_limits<double>::quiet_NaN(),
                                                        std::numeric_limits<double>::quiet_NaN()};
    std::array<double, 3> interior_cons_phys_mom_residual_sum_n{std::numeric_limits<double>::quiet_NaN(),
                                                                std::numeric_limits<double>::quiet_NaN(),
                                                                std::numeric_limits<double>::quiet_NaN()};
    std::array<double, 3> interior_cons_phys_defect_n{std::numeric_limits<double>::quiet_NaN(),
                                                      std::numeric_limits<double>::quiet_NaN(),
                                                      std::numeric_limits<double>::quiet_NaN()};
    DiagnosticState geometry_diag_status = DiagnosticState::Unavailable;
    DiagnosticState mass_cons_diag_status = DiagnosticState::Unavailable;
    DiagnosticState momentum_cons_diag_status = DiagnosticState::Unavailable;
    DiagnosticState wall_y_plus_diag_status = DiagnosticState::Unavailable;
    DiagnosticState force_balance_diag_status = DiagnosticState::Unavailable;
    double max_wall_temp_k = 288.15;
    double strouhal_estimate = 0.0;
    double prism_resolved_y_plus = std::numeric_limits<double>::quiet_NaN();
    bool energy_equation_solved = false;
    bool mass_conservation_available = false;
    bool momentum_conservation_available = false;
    bool energy_conservation_available = false;
    double mass_imbalance_pct = 0.0;
    double raw_mass_imbalance_pct = 0.0;
    double raw_mass_in_kg_s = 0.0;
    double raw_mass_out_kg_s = 0.0;
    double corrected_mass_out_kg_s = 0.0;
    double momentum_imbalance_pct = 0.0;
    std::array<double, 3> momentum_imbalance_xyz_pct{0.0, 0.0, 0.0};
    double momentum_imbalance_vec_pct = 0.0;
    double energy_imbalance_pct = std::numeric_limits<double>::quiet_NaN();
    std::array<double, 3> force_pressure_n{0.0, 0.0, 0.0};
    std::array<double, 3> force_viscous_n{0.0, 0.0, 0.0};
    bool conservation_ok = false;
    bool outlet_flux_correction_applied = false;
    double last_outlet_m_scale = 1.0;
    bool nonfinite_detected = false;
    int clamp_activations = 0;
    int mut_cap_activations = 0;
    ViscousClampCounts clamp_counts{};
    double corr_delta_vel_sum_m3_s = 0.0;
    double corr_delta_p_sum_pa_m3 = 0.0;
    double corr_delta_rho_sum_kg = 0.0;
    double corr_delta_k_sum_m5_s2 = 0.0;
    double corr_delta_omega_sum_m3_s = 0.0;
    double corr_delta_srd_vel_sum_m4_s = 0.0;
    double elapsed_ms = 0.0;
    std::string termination_reason = "NOT_RUN";
    std::vector<std::string> warnings;
    std::vector<ViscousIterDiag> residual_history;
    bool checkpoint_saved = false;
    bool checkpoint_loaded = false;
    int omp_threads_used = 1;

    // Surface Triangle Fields + 3D Streamlines + Vortex Cores + Slice Grid
    std::vector<float> tri_cp;
    std::vector<float> tri_cf;
    std::vector<float> tri_y_plus;
    std::vector<float> tri_temp_k;
    std::vector<std::vector<std::array<float, 3>>> streamlines_3d;
    std::vector<std::array<float, 3>> q_vortex_cores;
    std::vector<ViscousSliceCell> slice_cells;

    // Optional volumetric box bounds + normalized scalar grid for live 3D Iso-Surfaces & Point/Line Probes
    std::array<float, 3> domain_min_m{0.0f, 0.0f, 0.0f};
    std::array<float, 3> domain_max_m{0.0f, 0.0f, 0.0f};
    std::vector<float> field_cp;
    std::vector<float> field_p_pa;
    std::vector<float> field_mach;
    std::vector<float> field_u;
    std::vector<float> field_v;
    std::vector<float> field_w;
    std::vector<float> field_temp_k;
    std::vector<std::uint8_t> field_solid;
    std::vector<std::array<double, 3>> cell_centroids_m;
};

struct ControlVolumeForceInput {
    int nx = 0, ny = 0, nz = 0;
    const std::vector<double> *xs = nullptr;
    const std::vector<double> *ys = nullptr;
    const std::vector<double> *zs = nullptr;
    const std::vector<double> *u = nullptr;
    const std::vector<double> *v = nullptr;
    const std::vector<double> *w = nullptr;
    const std::vector<double> *p = nullptr;
    const std::vector<double> *rho = nullptr;
    const std::vector<std::uint8_t> *solid = nullptr;
    const std::vector<double> *alpha_cell = nullptr;
    const std::vector<double> *cell_vfluid = nullptr;
    // Optional projected Rhie-Chow face volume fluxes (for authoritative discrete balance)
    const std::vector<double> *phi_xp = nullptr;
    const std::vector<double> *phi_xm = nullptr;
    const std::vector<double> *phi_yp = nullptr;
    const std::vector<double> *phi_ym = nullptr;
    const std::vector<double> *phi_zp = nullptr;
    const std::vector<double> *phi_zm = nullptr;
    // Optional volumetric body force densities [N/m^3]
    const std::vector<double> *fx_body = nullptr;
    const std::vector<double> *fy_body = nullptr;
    const std::vector<double> *fz_body = nullptr;
    double mu_mol_pa_s = 0.0;
    const std::vector<double> *mu_eff_cell = nullptr;
    ControlVolumeBox cv_box{};
    ControlVolumeBox source_box{}; // default zero-sized => matches cv_box; mismatch triggers Invalid
    bool has_explicit_source_box = false;
    bool expect_immersed_body = false;
    std::array<double, 3> body_bbox_min_m{0.0, 0.0, 0.0};
    std::array<double, 3> body_bbox_max_m{0.0, 0.0, 0.0};
    std::array<double, 3> v_inf_hat{-1.0, 0.0, 0.0};
    double q_dyn_pa = 0.0;
    double s_ref_m2 = 0.0;
    bool use_central_advection = false;
    // Negative-test hooks (Test F): bitmask 0..5 to omit a face or invert a face normal
    int omit_face_mask = 0;
    int invert_face_normal_mask = 0;
};

/// Shared production control-volume momentum-balance evaluator (6.1 discrete + 6.2 reconstructed physical).
ControlVolumeForceReport evaluate_control_volume_force_balance(
    const ControlVolumeForceInput &in,
    const std::array<double, 3> &surface_force_n = {std::numeric_limits<double>::quiet_NaN(),
                                                    std::numeric_limits<double>::quiet_NaN(),
                                                    std::numeric_limits<double>::quiet_NaN()},
    double surface_drag_n = std::numeric_limits<double>::quiet_NaN());

struct CutCellForceBalanceCheck {
    double v_full_m3 = 1.0;
    double v_fluid_m3 = 1.0;
    double extensive_residual_n = 0.0;
    double accel_residual_m_s2 = 0.0;
    double precond_update_m_s = 0.0;
    double d_p_coeff = 0.0;
    bool fixed_point_preserved = false;
};

/// Evaluates an isolated cut cell using the shared production momentum-preconditioner assembly.
CutCellForceBalanceCheck evaluate_production_cutcell_momentum_fixture(
    double v_full_m3,
    double v_fluid_m3,
    double rho_kg_m3,
    double f_other_n,
    double f_press_n,
    double b_m_s2,
    double diag_ext_m3_s,
    bool use_consistent_volume_precond,
    double dt_pseudo_s = 0.01,
    double small_cell_floor_frac = 0.25);

struct PressureCorrectionPairCheck {
    double phi_star_m3_s = 0.0;
    double d_f_m3_pa_s = 0.0;
    double dp_prime_pa = 0.0;
    double phi_prime_m3_s = 0.0;
    double phi_corrected_m3_s = 0.0;
};

/// Evaluates the production SIMPLE face pressure-correction balance on a two-cell shared face.
PressureCorrectionPairCheck evaluate_production_pressure_correction_pair(
    double phi_star_m3_s,
    double d_f_m3_pa_s);

/// Shared DDES shielding delay parameter r_d using the full 9-component Frobenius velocity-gradient norm.
inline double compute_ddes_delay_rd(
    double mut_kinematic_m2_s,
    double nu_m2_s,
    double dudx, double dudy, double dudz,
    double dvdx, double dvdy, double dvdz,
    double dwdx, double dwdy, double dwdz,
    double wall_dist_m,
    double kappa = 0.41) {
    const double grad_u_frob2 =
        dudx * dudx + dudy * dudy + dudz * dudz +
        dvdx * dvdx + dvdy * dvdy + dvdz * dvdz +
        dwdx * dwdx + dwdy * dwdy + dwdz * dwdz;
    const double grad_u_norm = std::sqrt(grad_u_frob2 + 1e-12);
    const double yw = std::max(1e-7, wall_dist_m);
    return (std::max(0.0, mut_kinematic_m2_s) + std::max(0.0, nu_m2_s)) /
           std::max(1e-9, grad_u_norm * kappa * kappa * yw * yw);
}

// Solve 3D finite-volume immersed-boundary Navier-Stokes (SIMPLE/RANS k-omega SST / DDES / LES + CHT).
ViscousCfdResult solve_viscous_3d_cfd(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const ViscousCfdConfig &cfg);

// Build standard analytical 3D NACA-like wing mesh for standalone verification tests.
void build_verification_wing_mesh(
    double span_m,
    double root_chord_m,
    double tip_chord_m,
    double sweep_deg,
    double thickness_ratio,
    std::vector<std::array<float, 3>> &out_verts,
    std::vector<std::uint32_t> &out_indices);

// Build standard 3D finite circular cylinder mesh for Karman wake / drag verification.
void build_verification_cylinder_mesh(
    double radius_m,
    double span_m,
    std::vector<std::array<float, 3>> &out_verts,
    std::vector<std::uint32_t> &out_indices);

// Cell-centred solver samples in metres, with explicit coordinates and solid mask.
struct ViscousFieldExportIdentity {
    std::string_view study_id;
    std::string_view engineering_input_sha256;
    std::string_view result_sha256;
};

bool has_complete_viscous_field(const ViscousCfdResult &res);
bool export_viscous_vtk_legacy(const ViscousCfdResult &res, const std::filesystem::path &path,
                              ViscousFieldExportIdentity identity = {});
bool export_viscous_vts(const ViscousCfdResult &res, const std::filesystem::path &path,
                        ViscousFieldExportIdentity identity = {});

struct PoiseuilleValidationResult {
    bool valid = false;
    int ny = 0;
    double u_bulk_m_s = 0.0;
    double u_centerline_num_m_s = 0.0;
    double u_centerline_analytic_m_s = 0.0;
    double l2_profile_error_pct = 100.0;
    bool passed = false;
};

// Analytical Poiseuille laminar channel-flow boundary condition validation (no-slip top/bottom walls)
PoiseuilleValidationResult validate_poiseuille_channel_bc(
    int ny = 33,
    double channel_height_m = 0.04,
    double u_bulk_m_s = 0.5);

} // namespace lab
