#pragma once

#include "lab/conformal_volume_mesher.hpp"

#include <array>
#include <cstdint>
#include <functional>
#include <limits>
#include <string>
#include <vector>

namespace lab {

enum class RansLinearSolver {
    PointImplicit = 0,
    BlockLusgs = 1,
    Gmres = 2, // Reserved. Unsupported by the current RANS solver.
};

enum class CompThermalBc {
    AdiabaticWall = 0,
    IsothermalWall = 1,
    PrescribedHeatFlux = 2,
};

struct LiveRansProgress {
    int iter = 0;
    double log10_mass_res = 0.0;
    double log10_mom_res = 0.0;
    double log10_energy_res = 0.0;
    double raw_mass_res = 0.0;
    double raw_mom_res = 0.0;
    double raw_energy_res = 0.0;
    double cl = 0.0;
    double cd = 0.0;
};

enum class RansRedistributionMode {
    PairwiseIncrementSmoother = 0,
    FirstOrderOverlapWeighted = 1,
    None = 2,
};

struct VariableCorrectionStats {
    int count = 0;
    int affected_cells = 0;
    double signed_net = 0.0;
    double abs_sum = 0.0;
    double max_local = 0.0;
    int first_iter = -1;
    int last_iter = -1;
    std::array<double, 3> max_loc_m{0.0, 0.0, 0.0};
};

struct RansCorrectionBreakdown {
    VariableCorrectionStats rho{};
    VariableCorrectionStats rhoE{};
    VariableCorrectionStats k{};
    VariableCorrectionStats omega{};
    VariableCorrectionStats muscl_limiter{};
    VariableCorrectionStats mut_cap{};
    VariableCorrectionStats cons_to_prim_floor{};
};

struct RansClampCounts {
    int input = 0;
    int rho = 0;
    int mom = 0;
    int rhoE = 0;
    int k = 0;
    int omega = 0;
    int muscl_limiter = 0;

    int total() const {
        return input + rho + mom + rhoE + k + omega + muscl_limiter;
    }
};

struct ShrinkWrapResult {
    bool valid = false;
    int watertight_tris = 0;
    std::vector<std::array<float, 3>> verts;
    std::vector<std::uint32_t> indices;
    std::vector<int> tri_face_ids;
};

struct UnstructuredCompRansConfig {
    double mach_freestream = 0.65;
    double static_pressure_pa = 101325.0;
    double static_temp_k = 288.15;
    double alpha_deg = 4.0;
    double beta_deg = 0.0;
    bool flow_from_pos_x = true; // Canonical repository convention: aircraft nose +X, relative wind toward -X
    double turbulence_intensity = 0.015;
    double bl_growth_rate = 1.20;
    int max_iters = 55;
    bool implicit_block_jacobi = true;
    RansLinearSolver linear_solver = RansLinearSolver::BlockLusgs;
    bool second_order_muscl = true;
    bool use_wall_functions = true;
    bool enable_reacting_species = false;
    double fuel_equivalence_ratio = 0.6;
    bool enable_mrf = false;
    double mrf_omega_rad_s = 0.0;
    double mrf_radius_m = 0.35;
    double mass_res_tol = 1e-3;
    double mom_res_tol = 1e-3;
    double energy_res_tol = 5e-3;
    double ref_area_m2 = -1.0;
    double chord_ref_m = 1.0;
    std::array<double, 3> moment_ref_m{0.0, 0.0, 0.0};
    CompThermalBc thermal_bc = CompThermalBc::AdiabaticWall;
    double wall_temperature_k = 300.0;
    double wall_heat_flux_w_m2 = 0.0;
    bool enable_srd_cut_cells = true; // Enables small cut-cell stabilization (algorithm selected via redistribution_mode)
    RansRedistributionMode redistribution_mode = RansRedistributionMode::PairwiseIncrementSmoother;
    bool verify_interior_face_flux_balance = true;
    double dynamic_viscosity_override_pa_s = -1.0;
    bool inviscid_euler_only = false;
    bool enable_positivity_floors = true;
    bool unsteady_global_dt = false;
    double fixed_dt_s = 0.0;
    int transient_sample_stride = 0; // Retain completed global time steps for export. Zero disables sampling.
    double cfl_override = -1.0;
    // Continuation requires the same mesh, surface and numerical configuration.
    // Iteration limits, residual stopping criteria and write cadence may change.
    std::string checkpoint_in_path{};
    std::string checkpoint_out_path{};
    int checkpoint_every_iters = 0;
    std::function<std::array<double, 7>(const std::array<double, 3> &pos, double sim_time_s)> initial_state_cb{};
    std::function<std::array<double, 5>(const std::array<double, 3> &pos)> mms_source_cb{};
    std::function<bool(const LiveRansProgress &)> progress_cb{};
};

struct PrismLayerSpec {
    int n_layers = 8;
    double first_layer_height_m = 2.5e-5;
    double growth_ratio = 1.22;
};

struct CurvedPrismMeshResult {
    bool valid = false;
    int n_surface_tris = 0;
    int n_prism_layers = 0;
    int n_prism_cells = 0;
    double min_jacobian = 0.0;
    double total_bl_thickness_m = 0.0;
    double estimated_y_plus = 1.0;
    double initial_y_plus_design_estimate = 1.0;
    ConformalCfdMesh mesh;
};

struct RansTransientSample {
    int step = 0;
    double time_s = 0.0;
    std::vector<double> pressure_pa;
    std::vector<double> density_kg_m3;
    std::vector<double> temperature_k;
    std::vector<double> mach;
    std::vector<std::array<double, 3>> velocity_m_s;
};

struct UnstructuredCompRansResult {
    bool valid = false;
    bool converged = false;
    bool used_muscl = false;
    bool used_implicit = false;
    bool used_wall_functions = false;
    bool used_reacting_species = false;
    bool used_lusgs = false;
    bool used_mrf = false;
    bool canceled_by_user = false;
    bool nonfinite_detected = false;
    int clamp_activations = 0;
    int mut_cap_activations = 0;
    int srd_redistributed_cells = 0;
    RansClampCounts clamp_counts{};
    int iters_completed = 0;
    std::string termination_reason = "NOT_RUN";
    std::string mesh_type_label = "Unspecified";
    std::string turbulence_model_label = "Unspecified";
    std::string wall_treatment_label = "Unspecified";
    std::string redistribution_method_label = "Pairwise_Conservative_Increment_Smoother";
    std::string energy_convention_spec =
        "rhoE = rho*e + 0.5*rho*(u^2+v^2+w^2); p = (gamma-1)*(rhoE - 0.5*rho*|u|^2); k transported independently";
    std::array<double, 7> interior_face_flux_pair_max_err{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    bool interior_face_conservation_verified = false;
    bool redistribution_conservation_verified = false;
    std::array<double, 7> redistribution_abs_err{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    RansCorrectionBreakdown correction_breakdown{};
    int n_cells = 0;
    int n_faces = 0;
    int boundary_cut_cells = 0;
    int wall_faces = 0;
    int sharp_ridges_captured = 0;
    bool coeffs_available = false;
    double cl = 0.0;
    double cd = 0.0;
    double cy = 0.0;
    std::array<double, 3> force_n{0.0, 0.0, 0.0};
    std::array<double, 3> moment_nm{0.0, 0.0, 0.0};
    std::array<double, 3> cm{0.0, 0.0, 0.0};
    double cl_tail_delta_5 = 0.0;
    double cd_tail_delta_5 = 0.0;
    double max_local_mach = 0.0;
    double peak_temp_k = 0.0;
    double mean_cf = 0.0;
    bool wall_y_plus_available = false;
    bool wall_y_plus_unclamped = true;
    double wall_y_plus_min = std::numeric_limits<double>::quiet_NaN();
    double wall_y_plus_mean = std::numeric_limits<double>::quiet_NaN();
    double wall_y_plus_max = std::numeric_limits<double>::quiet_NaN();
    double wall_y_plus_median = std::numeric_limits<double>::quiet_NaN();
    double wall_y_plus_p95 = std::numeric_limits<double>::quiet_NaN();
    double min_wall_distance_m = std::numeric_limits<double>::quiet_NaN();
    double peak_fuel_mass_frac = 0.0;
    double peak_product_mass_frac = 0.0;
    double mass_residual = 1.0;
    double momentum_residual = 1.0;
    double energy_residual = 1.0;
    double mass_residual_initial = 0.0;
    double mom_residual_initial = 0.0;
    double energy_residual_initial = 0.0;
    double mass_residual_reduction = 1.0;
    double mom_residual_reduction = 1.0;
    double energy_residual_reduction = 1.0;
    bool mass_conservation_available = false;
    bool momentum_conservation_available = false;
    bool energy_conservation_available = false;
    double global_mass_imbalance_pct = std::numeric_limits<double>::quiet_NaN();
    std::array<double, 3> momentum_imbalance_xyz_pct{
        std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::quiet_NaN()};
    double momentum_imbalance_vec_pct = std::numeric_limits<double>::quiet_NaN();
    double energy_imbalance_pct = std::numeric_limits<double>::quiet_NaN();
    double delta_q_rho = 0.0;
    double delta_q_mom = 0.0;
    double delta_q_rhoE = 0.0;
    double delta_q_k = 0.0;
    double delta_q_omega = 0.0;
    double delta_q_srd = 0.0;
    double sim_time_s = 0.0;
    double elapsed_ms = 0.0;
    bool checkpoint_written = false;
    bool checkpoint_resumed = false;
    std::string checkpoint_error{};
    std::vector<double> cell_rho_kg_m3;
    std::vector<double> cell_p_pa;
    std::vector<double> cell_temp_k;
    std::vector<double> cell_mach;
    std::vector<double> cell_k;
    std::vector<double> cell_omega;
    std::vector<double> cell_mut_pa_s;
    std::vector<std::array<double, 3>> cell_vel_m_s;
    double surface_cp_pressure_scale_pa = 0.0; // denominator used to form tri_cp
    std::vector<float> tri_cp;
    std::vector<float> tri_cf;
    std::vector<float> tri_temp_k;
    std::vector<LiveRansProgress> convergence_history;
    std::vector<RansTransientSample> transient_samples;
    // Projection used on the solver's input surface, in analysis triangle order.
    std::vector<int> transient_surface_cells;
    double transient_reference_pressure_pa = 0.0;
};

// Check the stored structure and checksum, including legacy snapshots.
// The solver separately checks the source identities before restoring a state.
bool inspect_rans_checkpoint(
    const std::string &path,
    int expected_cells,
    std::string &out_error);

// Fault-tolerant non-manifold STL healer & voxel surface shrink-wrapper producing a closed watertight mesh.
ShrinkWrapResult heal_and_shrinkwrap_stl(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    int grid_res = 20);

// Curved body-fitted multi-layer prism BL inflation mesh along smoothed CAD vertex normals (target y+ < 1).
CurvedPrismMeshResult generate_curved_prism_bl_mesh(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    double u_inf_m_s = 60.0,
    double rho_inf = 1.225,
    const PrismLayerSpec &spec = {});

// Feature-edge dihedral detection (> 35 deg) + stretched anisotropic BL conformal mesh
ConformalCfdMesh generate_anisotropic_feature_cfd_mesh(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const std::vector<int> &tri_face_ids,
    double airspeed_m_s,
    double bl_growth_rate = 1.20,
    int nx = 22,
    int ny = 14,
    int nz = 12,
    int *out_sharp_ridges = nullptr);

// Coupled Unstructured 3D Compressible Navier-Stokes + Energy + Menter k-omega SST Solver via HLLC Riemann Fluxes
UnstructuredCompRansResult solve_unstructured_compressible_rans(
    const ConformalCfdMesh &mesh,
    const std::vector<std::array<float, 3>> &surf_verts,
    const std::vector<std::uint32_t> &surf_indices,
    const UnstructuredCompRansConfig &cfg = {});

} // namespace lab
