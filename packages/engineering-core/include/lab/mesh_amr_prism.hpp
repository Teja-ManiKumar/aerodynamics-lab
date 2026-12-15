#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace lab {

struct AmrPrismConfig {
    double target_y_plus = 1.0;
    double reynolds = 3.0e6;
    double ref_chord_m = 0.30;
    int prism_layers = 8;
    double growth_ratio = 1.22;
    int max_octree_levels = 3; // 2:1 balanced octree levels
    double min_jacobian_limit = 0.25;
    double max_skewness_limit = 0.78;
    double max_non_ortho_deg_limit = 55.0;
};

struct AmrPrismReport {
    bool valid = false;
    bool quality_gate_passed = false;
    double first_layer_height_m = 0.0;
    double expected_y_plus = 0.0;
    double boundary_layer_thickness_m = 0.0;
    int octree_leaf_cells = 0;
    int refined_wall_cells = 0;
    int prism_cells_generated = 0;        // strictly count of validated volumetric VTK_WEDGE elements with Jacobian > 0
    int planned_prism_cell_estimate = 0;  // planning-level n_tris * n_layers (never conflated with actual generated cells)
    int inverted_prism_cells = 0;
    bool actual_prisms_valid = false;
    bool prism_self_overlaps_detected = false;
    bool standalone_surface_extrusion_only = true;
    double prism_min_jacobian = 0.0;
    double octree_volume_conservation_err_rel = 0.0;
    bool two_to_one_balanced = true;
    std::string capability_classification = "UNINITIALIZED";
    std::string prism_jacobian_note{};

    // Measured mesh quality gate metrics
    double min_scaled_jacobian = 1.0;
    double max_skewness = 0.0;
    double max_non_orthogonality_deg = 0.0;
    double max_aspect_ratio = 1.0;

    std::vector<std::array<float, 3>> leaf_centers;
    std::vector<float> leaf_sizes;
    std::vector<std::array<float, 3>> prism_nodes_m;
    std::vector<std::array<std::uint32_t, 6>> prism_wedge_conn;
};

// Estimate turbulent flat-plate y+ scaling, build 2:1 balanced octree + near-wall prism layers, and run quality gates.
AmrPrismReport generate_wall_prism_octree_mesh(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const AmrPrismConfig &cfg);

} // namespace lab
