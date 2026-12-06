#pragma once

#include "lab/conformal_volume_mesher.hpp"

#include <array>
#include <cstdint>
#include <functional>
#include <limits>
#include <string>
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
    bool use_staircase_legacy = false;          // explicit approximate staircase mode for comparison experiments
    bool enable_cut_cell_redistribution = true; // enable/disable small cut-cell velocity-increment redistribution
    bool redistribute_before_pressure_correction = false; // true stabilizes u* prior to Poisson projection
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
    std::array<double, 3> moment_ref_m{0.0, 0.0, 0.0};
    ViscousBoundaryMode boundary_mode = ViscousBoundaryMode::ExternalAeroSlipFarfield;
    double couette_top_u_m_s = 0.0;
    double body_force_x_n_m3 = 0.0;
    double dynamic_viscosity_override_pa_s = -1.0; // >0 forces constant viscosity (e.g. exact Couette/Poiseuille/MMS)
    double convergence_cont_tol = 1e-3;
    double convergence_mom_tol = 1e-3;
    double convergence_qoi_tol = 5e-3;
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

struct ViscousCfdResult {
    bool valid = false;
    bool converged = false;
    std::string closure_name = "RANS_KW_SST";
    std::string turbulence_model_label = "Menter_SST_2003_WallFunc";
    std::string mesh_type_label = "Conservative_CutCell";
    std::string wall_treatment_label = "Spalding_Wall_Function";
    std::string redistribution_method_label = "None";
    std::string residual_equation_spec =
        "R_m = (u.grad)u + (1/rho)grad(p) - nu_eff*lap(u) - b [m/s^2], normalized by L_ref / U_ref^2";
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
    double represented_solid_volume_m3 = 0.0;
    double represented_fluid_volume_m3 = 0.0;
    double represented_wall_area_m2 = 0.0;
    double volume_error_rel = std::numeric_limits<double>::quiet_NaN();
    double area_error_rel = std::numeric_limits<double>::quiet_NaN();
    double max_closure_error = 0.0;
    double continuity_residual = 1.0;
    double continuity_residual_initial = 1.0;
    double continuity_reduction_ratio = 1.0;
    double domain_continuity_residual = 1.0;
    double momentum_residual = 1.0;
    double momentum_residual_initial = 1.0;
    double momentum_reduction_ratio = 1.0;
    double momentum_residual_raw_m_s2 = 0.0;
    double recomputed_final_momentum_residual = 0.0;
    double recomputed_final_cont_residual = 0.0;
    double cl_tail_delta = 0.0;
    double cd_tail_delta = 0.0;

    // Aerodynamic & Thermal Forces / Moments / Coefficients
    double reynolds = 0.0;
    double mach_inf = 0.0;
    double peak_local_mach = 0.0;
    bool coeffs_available = true;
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
    std::vector<float> field_mach;
    std::vector<float> field_u;
    std::vector<float> field_v;
    std::vector<float> field_w;
    std::vector<float> field_temp_k;
    std::vector<std::uint8_t> field_solid;
};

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

// Export 3D volumetric FVM CFD field (Cp, Mach, Temperature_K, Velocity) to ParaView Legacy ASCII .vtk
bool export_viscous_vtk_legacy(const ViscousCfdResult &res, const std::string &vtk_path);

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
