#pragma once

#include "lab/conformal_volume_mesher.hpp"

#include <array>
#include <cstdint>
#include <functional>
#include <vector>

namespace lab {

enum class RansLinearSolver {
    PointImplicit = 0,
    BlockLusgs = 1,
    Gmres = 2,
};

struct LiveRansProgress {
    int iter = 0;
    double log10_mass_res = 0.0;
    double log10_energy_res = 0.0;
    double cl = 0.0;
    double cd = 0.0;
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
    ConformalCfdMesh mesh;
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
    int iters_completed = 0;
    std::string termination_reason = "NOT_RUN";
    int n_cells = 0;
    int n_faces = 0;
    int sharp_ridges_captured = 0;
    double cl = 0.0;
    double cd = 0.0;
    double max_local_mach = 0.0;
    double peak_temp_k = 0.0;
    double mean_cf = 0.0;
    double wall_y_plus_mean = 0.0;
    double peak_fuel_mass_frac = 0.0;
    double peak_product_mass_frac = 0.0;
    double mass_residual = 1.0;
    double energy_residual = 1.0;
    std::vector<double> cell_rho_kg_m3;
    std::vector<double> cell_p_pa;
    std::vector<double> cell_temp_k;
    std::vector<double> cell_mach;
    std::vector<std::array<double, 3>> cell_vel_m_s;
    std::vector<float> tri_cp;
    std::vector<float> tri_cf;
    std::vector<float> tri_temp_k;
    std::vector<LiveRansProgress> convergence_history;
};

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
