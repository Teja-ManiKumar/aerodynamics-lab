#include "lab/cad_robustness_hil.hpp"
#include "lab/viscous_3d_cfd.hpp"

#include <cassert>
#include <cstdio>

#define CHECK(cond) do { if (!(cond)) { std::fprintf(stderr, "CHECK FAILED: %s (line %d)\n", #cond, __LINE__); return 1; } } while (0)

int main() {
    const auto fuzz = lab::run_persistent_topology_fuzzer(400);
    std::printf("TOPO_FUZZ iters=%d broken=%d survival=%.2f%%\n",
                fuzz.iterations, fuzz.broken_references, fuzz.survival_rate_pct);
    CHECK(fuzz.valid && fuzz.passed);

    std::vector<std::array<float, 3>> verts;
    std::vector<std::uint32_t> indices;
    lab::build_verification_cylinder_mesh(0.25, 1.0, verts, indices);
    // Inject degenerate sliver triangle + duplicate vertex + flipped normal
    const auto dup = verts[0];
    verts.push_back(dup);
    indices.push_back(0); indices.push_back(static_cast<std::uint32_t>(verts.size() - 1)); indices.push_back(1);
    std::swap(indices[1], indices[2]);
    const auto heal = lab::heal_dirty_surface_mesh(verts, indices);
    std::printf("MESH_HEAL slivers=%d flipped=%d stitched=%d open_edges=%d\n",
                heal.removed_slivers, heal.flipped_normals_fixed, heal.stitched_vertices, heal.open_boundary_edges);
    CHECK(heal.valid && heal.removed_slivers >= 1 && heal.stitched_vertices >= 1 && heal.flipped_normals_fixed >= 1);

    const auto hil = lab::run_deterministic_hil_fault_campaign(200);
    std::printf("HIL_JITTER p99=%.2fus max=%.2fus misses=%d passed=%d\n",
                hil.p99_jitter_us, hil.max_jitter_us, hil.deadline_misses, hil.passed ? 1 : 0);
    CHECK(hil.valid && hil.passed);

    const auto uq = lab::run_sobol_variance_uq(256);
    std::printf("SOBOL_UQ mean=%.2fmin sum_S1=%.3f passed=%d\n",
                uq.mean_endurance_min, uq.sum_first_order, uq.passed ? 1 : 0);
    CHECK(uq.valid && uq.passed);
    return 0;
}
