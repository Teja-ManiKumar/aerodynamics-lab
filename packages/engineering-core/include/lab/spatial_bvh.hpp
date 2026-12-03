#pragma once

#include <array>
#include <cstdint>
#include <utility>
#include <vector>

namespace lab {

struct AabbItem {
    int id = 0;
    std::array<float, 3> bmin{0.0f, 0.0f, 0.0f};
    std::array<float, 3> bmax{0.0f, 0.0f, 0.0f};
};

struct BvhNode {
    std::array<float, 3> bmin{0.0f, 0.0f, 0.0f};
    std::array<float, 3> bmax{0.0f, 0.0f, 0.0f};
    int left = -1;
    int right = -1;
    int item_start = 0;
    int item_count = 0;
};

class SpatialBVH {
public:
    void build(std::vector<AabbItem> items);
    void query_box(const std::array<float, 3> &qmin, const std::array<float, 3> &qmax, std::vector<int> &out_ids) const;
    std::vector<std::pair<int, int>> find_all_overlapping_pairs() const;
    int node_count() const noexcept { return static_cast<int>(nodes_.size()); }
    int item_count() const noexcept { return static_cast<int>(items_.size()); }

private:
    int build_recursive(int start, int end, int depth);
    std::vector<AabbItem> items_;
    std::vector<BvhNode> nodes_;
};

// Discrete differential geometry vertex mean curvature H magnitude [1/m] over triangle mesh.
std::vector<float> compute_mesh_mean_curvature(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices);

struct GordonSurfaceContinuity {
    bool valid = false;
    int u_samples = 0;
    int v_samples = 0;
    double max_g0_gap_mm = 0.0;
    double max_g1_kink_deg = 0.0;
    double max_g2_curv_jump = 0.0;
    bool g2_class_a_ok = false;
    std::vector<std::array<float, 3>> points;
    std::vector<std::array<float, 3>> normals;
    std::vector<std::uint32_t> tri_indices;
};

// Evaluate bicubic Hermite-Coons / Gordon boundary-blended surface patch and check G0/G1/G2 continuity.
GordonSurfaceContinuity build_class_a_gordon_patch(
    double length_m,
    double width_m,
    double crown_height_m,
    double nose_taper,
    int nu = 16,
    int nv = 12);

} // namespace lab
