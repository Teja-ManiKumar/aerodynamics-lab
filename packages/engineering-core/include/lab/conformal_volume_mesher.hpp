#pragma once

#include "lab/unstructured_poly_fvm.hpp"

#include <array>
#include <cstdint>
#include <limits>
#include <map>
#include <string>
#include <vector>

namespace lab {

enum class MeshStatus {
    OK = 0,
    GEOMETRY_UNRESOLVED = 1,
    INSUFFICIENT_MESH_RESOLUTION = 2,
    INVALID_SURFACE = 3,
    UNSUPPORTED_GEOMETRY = 4,
};

const char *mesh_status_name(MeshStatus s);

struct SurfaceIntegrityReport {
    bool valid = false;
    bool closed = false;
    bool consistent_orientation = false;
    bool manifold = false;
    bool has_degenerate_tris = false;
    bool has_duplicate_tris = false;
    bool has_nonmanifold_edges = false;
    bool has_invalid_indices = false;
    bool has_nonfinite_coords = false;
    bool has_self_intersections = false;
    bool inward_winding = false;
    int triangle_count = 0;
    int vertex_count = 0;
    int open_boundary_edges = 0;
    int nonmanifold_edges = 0;
    int orientation_mismatches = 0;
    int degenerate_triangles = 0;
    int duplicate_triangles = 0;
    int self_intersections = 0;
    int component_count = 0;
    int closed_valid_components = 0;
    int nested_cavity_count = 0;
    bool has_overlapping_components = false;
    double cad_surface_area_m2 = 0.0;
    double cad_solid_volume_m3 = 0.0; // union solid volume (or net cavity-subtracted signed volume)
    double per_component_signed_volume_sum_m3 = 0.0;
    double union_solid_volume_m3 = 0.0;
    double union_surface_area_m2 = 0.0;
    std::string union_approximation_method = "NONE";
    int union_subdivision_n = 0;
    std::vector<int> component_solid_ids{};
    std::vector<double> component_volumes_m3{};
    std::string detail{};
};

// Error-free-transformation double-double adaptive 3D orientation predicate: positive iff d lies below oriented plane (a,b,c).
double orient3d_robust(
    const std::array<double, 3> &a,
    const std::array<double, 3> &b,
    const std::array<double, 3> &c,
    const std::array<double, 3> &d);

struct CutCellMeshConfig {
    int nx = 22;
    int ny = 14;
    int nz = 12;
    bool use_cut_cells = true;          // Path B conservative cut cells; false = explicit approximate staircase
    bool cluster_to_body = true;        // hyperbolic/tanh grading clustering toward body AABB
    bool use_custom_bounds = false;
    std::array<double, 3> dom_min_m{0.0, 0.0, 0.0};
    std::array<double, 3> dom_max_m{1.0, 1.0, 1.0};
    double pad_upstream_plus_x_mult = 2.0;    // multiples of char_len upstream (+X nose)
    double pad_downstream_minus_x_mult = 3.5; // multiples of char_len downstream (-X wake)
    double pad_y_mult = 1.4;
    double pad_z_mult = 1.6;
    bool farfield_riemann_all_sides = false;  // true sets all 6 box sides to Inlet/Farfield (Riemann characteristics)
    bool flow_from_pos_x = true;              // +X -> -X freestream convention matching +X nose CAD
    bool allow_overlapping_multi_part = false;
    bool reject_split_cell_fragments = true; // Required by structured solvers with one state per brick
    double tiny_cell_vol_frac_threshold = 0.25;
    bool allow_grid_clamping = true;
    bool reject_unresolved_components = false;
    bool align_axes_to_thin_features = false;
    int union_subdivision_n = 8;
    std::vector<int> tri_solid_ids{};
    bool use_custom_axis_coords = false;
    bool focus_cells_near_body = false;
    std::vector<double> custom_x_coords_m{};
    std::vector<double> custom_y_coords_m{};
    std::vector<double> custom_z_coords_m{};
};

void align_axis_coords_to_thin_spans(
    std::vector<double> &ax,
    const std::vector<std::array<double, 2>> &component_spans_m);

struct ConformalFeaMesh {
    bool valid = false;
    std::vector<std::array<double, 3>> nodes_m;
    std::vector<std::array<int, 8>> hex_elements; // positive-Jacobian H8 connectivity
    std::vector<std::array<int, 4>> quad_faces;   // boundary faces (outward normal)
    std::vector<int> boundary_quad_face_ids;      // inherited CAD face_id per boundary quad
    std::map<int, std::vector<int>> face_id_to_nodes; // picked CAD face_id -> surface FEA nodes
    double min_jacobian = 0.0;
    double volume_m3 = 0.0;
    int snapped_surface_nodes = 0;
    int inverted_or_degenerate_elements = 0;
};

enum class StructuralLoadSource {
    AutoExplicitOrIntegrated = 0, // explicit nodal/body loads or integrated aero_lift_n without fabricated Cp
    ExplicitNodalAndBodyLoads = 1,// explicit nodal/surface/body loads only (no synthetic/CFD lift scaling)
    CfdSurfacePressure = 2,       // requires explicit tri_cp matching triangles + positive q_inf + valid provenance
    IntegratedForceElliptical = 3,// integrated aero_lift_n distributed spanwise without fabricating Cp
    SyntheticTeachingDemo = 4,    // explicit teaching demo mode only (marked authoritative_result_accepted=false)
};

struct CfdLoadProvenance {
    std::string source_geometry_id{};
    std::uint64_t source_design_rev_hash = 0;
    std::uint64_t expected_design_rev_hash = 0; // non-zero rejects stale CFD revision
    std::string solver_name = "Unspecified";
    std::string pressure_convention = "Cp=(p-p_inf)/q_inf; t=-(p_ref+q_inf*Cp)*n_out";
    double dynamic_pressure_pa = 0.0;
    double reference_pressure_pa = 0.0;
    double reference_area_m2 = 0.0;
    std::array<double, 3> cfd_total_force_n{0.0, 0.0, 0.0};
    std::array<double, 3> cfd_total_moment_nm{0.0, 0.0, 0.0};
    bool cfd_converged = false;
    bool cfd_qualified = false;
    std::string qualification_note = "UNQUALIFIED_EXPLORATORY_CFD";
};

struct StructuralPrescribedDof {
    int node = -1;
    int comp = 0;       // 0=X, 1=Y, 2=Z
    double value_m = 0.0;
};

struct StructuralEquilibriumReport {
    bool linear_system_symmetric = false;
    bool linear_solve_converged = false;
    double linear_solve_tol = 0.0;
    double linear_relative_residual = std::numeric_limits<double>::quiet_NaN();
    double free_dof_residual_l2 = std::numeric_limits<double>::quiet_NaN();
    double free_dof_rhs_l2 = std::numeric_limits<double>::quiet_NaN();
    double free_dof_rel_residual = std::numeric_limits<double>::quiet_NaN();
    int connected_components = 0;
    int rigid_body_constrained_modes = 0;
    double rigid_body_min_gram_eig = 0.0;
    double structural_mass_kg = 0.0;
    std::array<double, 3> center_of_mass_m{0.0, 0.0, 0.0};
    std::array<double, 3> applied_force_total_n{0.0, 0.0, 0.0};
    std::array<double, 3> applied_moment_total_nm{0.0, 0.0, 0.0};
    std::array<double, 3> reaction_force_total_n{0.0, 0.0, 0.0};
    std::array<double, 3> reaction_moment_total_nm{0.0, 0.0, 0.0};
    double force_balance_discrepancy_n = std::numeric_limits<double>::quiet_NaN();
    double moment_balance_discrepancy_nm = std::numeric_limits<double>::quiet_NaN();
    std::array<double, 3> source_load_force_n{0.0, 0.0, 0.0};
    std::array<double, 3> source_load_moment_nm{0.0, 0.0, 0.0};
    double load_transfer_force_err_n = 0.0;
    double load_transfer_moment_err_nm = 0.0;
    double strain_energy_global_j = std::numeric_limits<double>::quiet_NaN();
    double strain_energy_element_j = std::numeric_limits<double>::quiet_NaN();
    double external_work_j = std::numeric_limits<double>::quiet_NaN();
    double energy_assembly_discrepancy_j = std::numeric_limits<double>::quiet_NaN();
    double energy_equilibrium_discrepancy_j = std::numeric_limits<double>::quiet_NaN();
    bool energy_conservation_verified = false;
    double peak_vm_gauss_mpa = std::numeric_limits<double>::quiet_NaN();
    double peak_vm_elem_avg_mpa = std::numeric_limits<double>::quiet_NaN();
    double peak_vm_nodal_extrap_mpa = std::numeric_limits<double>::quiet_NaN();
    bool equilibrium_verified = false;
    double expected_assembly_mass_kg = 0.0;
    double mass_discrepancy_ratio = 0.0;
    bool mass_consistency_verified = true;
    bool gross_mass_band_passed = true;
    bool tight_mesh_mass_verified = false;
    double geometry_solid_volume_m3 = 0.0;
    double mesh_integrated_volume_m3 = 0.0;
    double geometry_solid_mass_kg = 0.0;
    double mesh_integrated_mass_kg = 0.0;
    double participating_structural_mass_kg = 0.0;
    double complete_assembly_mass_kg = 0.0;
    double lumped_nonstructural_mass_kg = 0.0;
    std::string mass_reference_source = "UNSPECIFIED";
    std::string mass_consistency_status = "UNCHECKED_NO_REFERENCE_MASS";
    int unmapped_solid_ids_count = 0;
    bool all_regions_mapped = false;
    std::vector<std::string> element_region_ids{};
    std::map<std::string, double> region_masses_kg{};
};

struct ConformalFeaLoadConfig {
    std::vector<int> fixed_face_ids{};
    std::vector<int> loaded_face_ids{};
    std::vector<StructuralPrescribedDof> prescribed_dofs{};
    std::vector<std::pair<int, std::array<double, 3>>> nodal_forces_n{};
    std::array<double, 3> total_force_n{0.0, 0.0, 0.0};
    double uniform_surface_pressure_pa = 0.0; // external pressure t = -p * n_out on selected/all faces
    bool uniform_pressure_all_boundary = false;
    std::vector<int> uniform_pressure_face_ids{};
    std::array<double, 3> body_accel_m_s2{0.0, 0.0, 0.0};
    double density_kg_m3 = 2700.0;
    double youngs_modulus_pa = 70.0e9;
    double poisson_ratio = 0.33;
    double yield_strength_mpa = 0.0; // <= 0 => FoS unavailable
    double reference_temp_c = 25.0;
    double thermal_delta_c = 0.0;
    double thermal_expansion_per_k = std::numeric_limits<double>::quiet_NaN();
    std::string material_id{};
    bool enforce_material_temp_limits = true;
    std::vector<double> elem_density_kg_m3{};     // optional per-element density override
    std::vector<double> elem_youngs_modulus_pa{}; // optional per-element E override
    std::array<double, 3> moment_ref_m{0.0, 0.0, 0.0};
    bool allow_default_cantilever_bc = false;
    double solver_rel_tol = 1e-10;
    StructuralLoadSource load_source = StructuralLoadSource::ExplicitNodalAndBodyLoads;
    CfdLoadProvenance cfd_provenance{};
    std::vector<std::array<float, 3>> tri_verts{};
    std::vector<std::uint32_t> tri_indices{};
    std::vector<float> tri_cp{};
    std::vector<std::array<double, 3>> tri_tractions_pa{}; // optional explicit traction t(r) [Pa] per tri
};

bool validate_isotropic_elastic_material(
    double youngs_modulus_pa,
    double poisson_ratio,
    double density_kg_m3,
    std::string &out_reason);

double compute_hex_gauss_min_jacobian(
    const std::array<std::array<double, 3>, 8> &xn,
    double &out_vol_m3);

double compute_von_mises_from_cauchy(const double sig[6]);
double compute_von_mises_from_principal(double s1, double s2, double s3);

bool analyze_rigid_body_constraints_3d(
    const std::vector<std::array<double, 3>> &nodes_xyz,
    const std::vector<std::vector<int>> &elem_nodes_list,
    const std::vector<std::uint8_t> &dof_fixed,
    int &out_components,
    int &out_min_modes,
    double &out_min_gram_eig,
    std::string &out_reason);

bool distribute_point_load_moment_conserving(
    const std::array<double, 3> &pt_m,
    const std::array<double, 3> &force_n,
    const std::vector<std::array<double, 3>> &nodes_xyz,
    const std::vector<int> &target_nodes,
    std::vector<double> &f_ext);

struct ConformalCfdMesh {
    bool valid = false;
    bool watertight_sealed = false;
    MeshStatus mesh_status = MeshStatus::OK;
    std::string status_detail{};
    std::string mesh_type_label = "Uninitialized";
    bool is_cut_cell_mesh = false;
    int input_dirty_gaps = 0;
    int hexcore_cells = 0;
    int cut_cells = 0;
    int prism_bl_cells = 0; // ONLY non-zero when actual VTK_WEDGE (type 13) prism cells exist
    int tet_cells = 0;
    int wall_faces = 0;
    int omp_threads = 1;
    double min_orthogonality_deg = 90.0;
    double max_skewness = 0.0;
    double estimated_y_plus = std::numeric_limits<double>::quiet_NaN(); // NaN unless actual BL/solved data exists

    SurfaceIntegrityReport surface_diag{};
    double represented_solid_volume_m3 = 0.0;
    double represented_fluid_volume_m3 = 0.0;
    double represented_wall_area_m2 = 0.0;
    double volume_error_rel = std::numeric_limits<double>::quiet_NaN();
    double area_error_rel = std::numeric_limits<double>::quiet_NaN();
    double max_surface_deviation_m = std::numeric_limits<double>::quiet_NaN();
    double mean_surface_deviation_m = std::numeric_limits<double>::quiet_NaN();
    double max_normal_deviation_deg = std::numeric_limits<double>::quiet_NaN();
    double min_resolved_thickness_m = std::numeric_limits<double>::quiet_NaN();

    double min_cell_volume_m3 = 0.0;
    double max_cell_volume_m3 = 0.0;
    double max_closure_error = 0.0;
    double mean_closure_error = 0.0;
    int inverted_or_degenerate_cells = 0;
    bool connectivity_valid = false;
    int fluid_region_count = 0; // connected components via positive-area internal faces
    std::string connectivity_error{};

    std::vector<std::array<float, 3>> nodes_m;
    std::vector<UnstructuredCell> cells;
    std::vector<UnstructuredFace> faces;
    std::vector<int> boundary_face_cad_ids; // parallel to faces (-1 for non-CAD/interior)

    // Cut-cell / wall diagnostics per cell
    std::vector<double> cell_vol_frac;    // alpha_i in (0, 1]
    std::vector<double> cell_full_vol_m3; // unclipped grid cell volume V_full,i
    std::vector<double> cell_wall_dist_m; // BVH closest CAD surface distance [m]
    std::vector<std::array<double, 3>> cell_wall_normal;   // unit normal pointing from body into fluid
    std::vector<std::array<double, 3>> cell_wall_centroid_m;
    std::vector<double> cell_wall_area_m2;

    // Exact axis coordinates, domain bounds, background cell indices, and split-fragment diagnostics
    int nx = 0;
    int ny = 0;
    int nz = 0;
    std::array<double, 3> domain_min_m{0.0, 0.0, 0.0};
    std::array<double, 3> domain_max_m{0.0, 0.0, 0.0};
    std::vector<double> x_coords_m;
    std::vector<double> y_coords_m;
    std::vector<double> z_coords_m;
    bool axis_bounds_valid = false;
    double min_dx_m = 0.0, max_dx_m = 0.0, avg_dx_m = 0.0;
    double min_dy_m = 0.0, max_dy_m = 0.0, avg_dy_m = 0.0;
    double min_dz_m = 0.0, max_dz_m = 0.0, avg_dz_m = 0.0;
    double bg_total_vol_m3 = 0.0;
    bool solid_contained_in_domain = false;
    int split_cell_fragments_detected = 0;
    int split_bricks_partitioned = 0;
    std::vector<std::array<int, 3>> split_grid_bricks_sample;
    int requested_nx = 0;
    int requested_ny = 0;
    int requested_nz = 0;
    bool resolution_clamped = false;
    std::size_t estimated_memory_bytes = 0;
    int total_component_count = 0;
    int unresolved_component_count = 0;
    double discretized_cutcell_solid_volume_m3 = 0.0;
    double subcell_solid_volume_m3 = 0.0;
    std::string geometry_accuracy_status = "UNINITIALIZED";
    std::vector<int> component_solid_ids{};
    std::vector<int> unresolved_component_ids{};
    std::vector<std::array<int, 3>> cell_grid_ijk;
};

struct AxisBoundsCheck {
    bool valid = false;
    double min_dx = 0.0, max_dx = 0.0, avg_dx = 0.0, sum_dx = 0.0;
    double min_dy = 0.0, max_dy = 0.0, avg_dy = 0.0, sum_dy = 0.0;
    double min_dz = 0.0, max_dz = 0.0, avg_dz = 0.0, sum_dz = 0.0;
    std::string error{};
};

AxisBoundsCheck validate_axis_and_bounds(
    const std::vector<double> &xs,
    const std::vector<double> &ys,
    const std::vector<double> &zs,
    const std::array<double, 3> &dom_min,
    const std::array<double, 3> &dom_max);

// Published p=0 overlap-weighted redistribution operator (Section 8 contract):
// Vhat_k = sum_{i in M_k} (V_i / N_i), Uhat_k = [sum_{i in M_k} (V_i / N_i) U_i] / Vhat_k,
// U_{i,new} = (1 / N_i) * sum_{k: i in M_k} Uhat_k.
struct OverlapRedistributionDiagnostics {
    bool valid = false;
    std::string error{};
    int total_cells = 0;
    int participating_cells = 0;
    int neighborhoods_count = 0;
    int min_multiplicity = 0;
    int max_multiplicity = 0;
    int omp_threads_used = 1;
    double q_before = 0.0;
    double q_after = 0.0;
    double delta_q = 0.0;
    double abs_error = 0.0;
    double q_scale = 0.0;
    bool has_nonzero_scale = false;
    double rel_error = std::numeric_limits<double>::quiet_NaN();
    std::vector<int> multiplicity;
    std::vector<double> v_hat;
    std::vector<double> u_hat;
};

OverlapRedistributionDiagnostics apply_overlap_weighted_redistribution(
    const std::vector<double> &cell_volumes,
    std::vector<double> &values,
    const std::vector<std::vector<int>> &neighborhoods,
    const std::vector<std::uint8_t> *participating_mask = nullptr,
    int requested_threads = 0);

// Validate closed CAD triangle surface integrity (orientation, manifoldness, degenerates, duplicates, self-intersection, signed volume).
SurfaceIntegrityReport validate_cad_surface_integrity(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const std::vector<int> &tri_face_ids = {},
    bool check_self_intersections = true,
    int union_subdivision_n = 8,
    const std::vector<int> &tri_solid_ids = {});

// Validate unstructured mesh connectivity, face closure error, positive signed volumes, and owner/neighbor consistency.
bool validate_cfd_mesh_connectivity(ConformalCfdMesh &mesh, double closure_tol = 1e-9);

// Compute exact BVH unsigned distance from arbitrary query points to a triangle surface.
std::vector<double> compute_cad_wall_distances(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const std::vector<std::array<double, 3>> &query_points_m);

// Tensor-product axis coordinate builder (uniform when cluster=false, smooth geometric near-body grading when true).
std::vector<double> build_stretched_axis(
    double dom_min,
    double bmin,
    double bmax,
    double dom_max,
    int n,
    bool cluster);

// Path B Conservative Embedded-Boundary Cut-Cell Polyhedral Mesh Generator (also used directly by CFD solvers).
ConformalCfdMesh build_cutcell_cfd_mesh(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const std::vector<int> &tri_face_ids,
    const CutCellMeshConfig &cfg);

// Generate conformal positive-Jacobian H8 solid FEA mesh directly from arbitrary closed CAD/STL triangles.
ConformalFeaMesh generate_conformal_solid_fea_mesh(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const std::vector<int> &tri_face_ids,
    int nx = 14,
    int ny = 8,
    int nz = 6);

// Generate external fluid poly-hexcore + surface-wrapped wall prism mesh around arbitrary CAD/STL geometry.
ConformalCfdMesh generate_conformal_cfd_volume_mesh(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const std::vector<int> &tri_face_ids,
    double airspeed_m_s = 32.0,
    double gap_heal_tol_m = 0.004,
    int nx = 22,
    int ny = 14,
    int nz = 12);

// Parse Nastran (.bdf/.dat) or CalculiX/Abaqus (.inp) volumetric meshes (GRID/CTETRA/CHEXA/RBE2/PCOMP/MAT8/CBUSH/SPC/FORCE).
struct Rbe2Spider {
    int master_node = -1;
    std::vector<int> slave_nodes;
};

struct Rbe3Spider {
    int dep_node = -1;
    std::vector<std::pair<int, double>> weighted_nodes;
};

struct MpcTerm {
    int node = -1;
    int dof = 1; // 1=X, 2=Y, 3=Z
    double coeff = 1.0;
};

struct MpcEquation {
    std::vector<MpcTerm> terms;
};

struct CgapElement {
    int ga = -1;
    int gb = -1;
    double u0_m = 0.0;
    double ka_n_m = 1.0e8;
    double kb_n_m = 1.0e2;
};

struct FollowerLoadCard {
    int node = -1;
    double pressure_pa = 0.0;
    double area_m2 = 0.01;
    std::array<double, 3> ref_normal{0.0, 0.0, 1.0};
};

struct CbushJoint {
    int ga = -1;
    int gb = -1;
    double k_n_m = 1.0e6;
};

struct PcompPlyCard {
    double thickness_m = 0.00015;
    double theta_deg = 0.0;
    int global_ply_id = 0;
};

struct ExternalFeaDeck {
    bool valid = false;
    std::string format;
    std::vector<std::array<double, 3>> nodes_m;
    std::vector<std::array<int, 4>> tet_elements;
    std::vector<std::array<int, 8>> hex_elements;
    std::vector<std::array<int, 8>> quad8_elements; // CQUAD8 / S8R 8-node quadratic curved shells
    double shell_thickness_m = 0.005;
    double youngs_modulus_pa = 70.0e9;
    double poisson_ratio = 0.33;
    double density_kg_m3 = 2700.0;
    double mat8_e1_pa = 0.0;
    double mat8_e2_pa = 0.0;
    double mat8_g12_pa = 0.0;
    double creep_a = 0.0;
    double creep_n = 3.0;
    double creep_hold_s = 0.0;
    std::vector<PcompPlyCard> pcomp_plies;
    std::vector<Rbe2Spider> rbe2_spiders;
    std::vector<Rbe3Spider> rbe3_spiders;
    std::vector<MpcEquation> mpc_equations;
    std::vector<CgapElement> cgap_elements;
    std::vector<FollowerLoadCard> follower_loads;
    std::vector<CbushJoint> cbush_joints;
    std::vector<std::pair<int, int>> contact_pairs;
    std::vector<int> spc_fixed_nodes;
    std::vector<std::pair<int, std::array<double, 3>>> nodal_forces_n;
};

ExternalFeaDeck parse_external_fea_deck(const std::string &deck_text);

// Parse Ansys Fluent ASCII .msh s-expression mesh ((10 nodes, (13 faces, (12 cells) into ConformalCfdMesh.
ConformalCfdMesh parse_fluent_msh_ascii(const std::string &msh_text);

// Industrial BVH-accelerated dirty multi-component CAD shrink-wrapper + conformal prism BL mesher.
ConformalCfdMesh heal_and_mesh_multi_part_dirty_cad(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const std::vector<int> &tri_face_ids,
    double airspeed_m_s = 32.0,
    double gap_heal_tol_m = 0.006,
    int nx = 26,
    int ny = 18,
    int nz = 14);

struct CsrMatrix;

bool solve_spd_skyline_ldlt_csr(
    const CsrMatrix &K,
    const std::vector<double> &rhs,
    std::vector<double> &x,
    double rel_tol,
    double &out_rel_res,
    std::string &out_reason);

} // namespace lab
