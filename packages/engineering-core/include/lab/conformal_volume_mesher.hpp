#pragma once

#include "lab/unstructured_poly_fvm.hpp"

#include <array>
#include <cstdint>
#include <map>
#include <vector>

namespace lab {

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
};

struct ConformalCfdMesh {
    bool valid = false;
    bool watertight_sealed = false;
    int input_dirty_gaps = 0;
    int hexcore_cells = 0;
    int prism_bl_cells = 0;
    int wall_faces = 0;
    int omp_threads = 1;
    double min_orthogonality_deg = 90.0;
    double max_skewness = 0.0;
    double estimated_y_plus = 1.0;

    std::vector<std::array<float, 3>> nodes_m;
    std::vector<UnstructuredCell> cells;
    std::vector<UnstructuredFace> faces;
    std::vector<int> boundary_face_cad_ids; // parallel to faces (-1 for non-CAD/interior)
};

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

} // namespace lab
