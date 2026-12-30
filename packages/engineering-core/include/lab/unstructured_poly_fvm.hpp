#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

namespace lab {

enum class PolyPatchType {
    Interior = -1,
    Inlet = 0,
    Outlet = 1,
    Wall = 2,
    Symmetry = 3,
};

struct UnstructuredFace {
    std::vector<std::uint32_t> node_indices;
    int owner = -1;
    int neighbor = -1; // <0 means boundary face
    PolyPatchType patch = PolyPatchType::Interior;
    std::array<double, 3> centroid_m{0.0, 0.0, 0.0};
    std::array<double, 3> normal_area_m2{0.0, 0.0, 0.0}; // points owner -> neighbor (or outward)
    double area_m2 = 0.0;
};

struct UnstructuredCell {
    std::vector<std::uint32_t> node_indices;
    std::vector<int> face_indices;
    std::array<double, 3> centroid_m{0.0, 0.0, 0.0};
    double volume_m3 = 0.0;
    int cell_type_vtk = 10; // 10=VTK_TETRA, 12=VTK_HEXAHEDRON, 42=VTK_POLYHEDRON
};

struct UnstructuredFvmConfig {
    int nx_div = 10;
    int ny_div = 6;
    int nz_div = 5;
    double domain_len_m = 1.6;
    double domain_width_m = 0.8;
    double domain_height_m = 0.6;
    double airspeed_m_s = 32.0;
    double air_density_kg_m3 = 1.225;
    double viscosity_pa_s = 1.8e-5;
    int max_iters = 45;
    bool dual_polyhedral_mode = true; // builds split tetrahedral + clipped dual polyhedral boundary cells
};

struct UnstructuredFvmResult {
    bool valid = false;
    bool converged = false;
    int n_nodes = 0;
    int n_cells = 0;
    int n_faces = 0;
    int n_tet_cells = 0;
    int n_poly_cells = 0;
    double green_gauss_linear_error = 1.0;
    double mass_flux_imbalance_pct = 100.0;
    double pressure_drop_pa = 0.0;
    double mean_wall_shear_pa = 0.0;
    double residual_l2 = 1.0;

    std::vector<std::array<float, 3>> nodes_m;
    std::vector<UnstructuredCell> cells;
    std::vector<UnstructuredFace> faces;
    std::vector<double> cell_p_pa;
    std::vector<std::array<double, 3>> cell_vel_m_s;
};

// Solve 3D FVM on arbitrary unstructured tetrahedral / dual-polyhedral connectivity with Green-Gauss gradients + Barth-Jespersen limiter.
UnstructuredFvmResult solve_unstructured_poly_fvm(const UnstructuredFvmConfig &cfg);

// Export unstructured FVM mesh and solution fields (p_Pa, Velocity) to ParaView XML UnstructuredGrid (.vtu).
bool export_unstructured_vtu(const UnstructuredFvmResult &res, const std::string &vtu_path);

struct ConformalCfdMesh;

// Export any ConformalCfdMesh (hexcore + cut-cell VTK_POLYHEDRON + prisms + tets) with spec-compliant <faces>/<faceoffsets> & fields.
bool export_conformal_cfd_mesh_vtu(
    const ConformalCfdMesh &mesh,
    const std::string &vtu_path,
    const std::vector<double> *cell_pressure_pa = nullptr,
    const std::vector<std::array<double, 3>> *cell_velocity_m_s = nullptr);

struct UnstructuredCompRansResult;
struct ConformalCfdSolveResult;

struct ConformalFlowVtuIdentity {
    std::string_view study_id;
    std::string_view engineering_input_sha256;
    std::string_view result_sha256;
    std::string_view analysis_mesh_sha256;
    std::string_view computational_mesh_sha256;
    std::string_view field_sha256{};
};
using ConformalRansVtuIdentity = ConformalFlowVtuIdentity;

// Write the retained finite-volume state and its source study as VTU field data.
bool export_conformal_rans_vtu(
    const ConformalCfdMesh &mesh, const UnstructuredCompRansResult &field,
    const std::filesystem::path &path, ConformalRansVtuIdentity identity);

std::string conformal_transient_field_sha256(const ConformalCfdMesh &mesh, const UnstructuredCompRansResult &field);
// Publish a new directory containing a PVD collection and its timed VTU files.
bool export_conformal_transient_pvd(const ConformalCfdMesh &mesh, const UnstructuredCompRansResult &field,
                                    const std::filesystem::path &directory, ConformalFlowVtuIdentity identity);

// Potential-flow screening exports carry the original study and retained field identity.
std::string conformal_potential_field_sha256(const ConformalCfdMesh &mesh, const ConformalCfdSolveResult &field);
bool export_conformal_potential_vtu(
    const ConformalCfdMesh &mesh, const ConformalCfdSolveResult &field,
    const std::filesystem::path &path, ConformalFlowVtuIdentity identity);

struct VtuInspectionResult {
    bool valid = false;
    int n_points = 0;
    int n_cells = 0;
    int n_polyhedron_cells = 0;
    int n_hex_cells = 0;
    int n_tet_cells = 0;
    int n_wedge_cells = 0;
    int declared_mesh_faces = 0;
    int declared_wall_faces = 0;
    bool has_polyhedron_face_stream = false;
    bool has_pressure_field = false;
    bool has_velocity_field = false;
    double total_volume_m3 = 0.0;
    double min_cell_volume_m3 = 0.0;
    double max_cell_volume_rel_diff = 0.0;
    std::vector<int> parsed_cell_types;
    std::vector<double> parsed_cell_volumes_m3;
    std::string error{};
};

// Parse and verify a .vtu file independently (nodes, cells, types, polyhedral faces, divergence volumes, fields).
VtuInspectionResult inspect_vtu_file(const std::string &vtu_path, const ConformalCfdMesh *ref_mesh = nullptr);

// Export 3D surface mesh to spec-compliant glTF 2.0 (.gltf + .bin) with PBR material and Wavefront (.obj).
bool export_surface_gltf2_and_obj(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::array<float, 3>> &normals,
    const std::vector<std::uint32_t> &indices,
    const std::string &stem_path,
    double metallic_factor = 0.25,
    double roughness_factor = 0.42);

} // namespace lab
