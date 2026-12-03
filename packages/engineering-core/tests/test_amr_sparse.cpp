#include "lab/mesh_amr_prism.hpp"
#include "lab/units_and_sparse.hpp"
#include "lab/viscous_3d_cfd.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>

#define CHECK(cond) do { if (!(cond)) { std::fprintf(stderr, "CHECK FAILED: %s (line %d)\n", #cond, __LINE__); return 1; } } while (0)

int main() {
    // 1. Verify strong dimensional units arithmetic
    using namespace lab::units;
    const auto rho = kg_per_m3(1.225);
    const auto v = m_per_s(32.0);
    const auto c = meters(0.30);
    const DynamicViscosity mu(1.81e-5);
    const double re = reynolds_number(rho, v, c, mu);
    const Pressure q = dynamic_pressure(rho, v);
    CHECK(re > 6.0e5 && std::abs(q.si() - 627.2) < 1e-6);

    // 2. Verify CSR Matrix + AMG-CG + OpenMP
    const int n = 64;
    std::vector<int> rows_i, cols_i;
    std::vector<double> v_val, rhs(n, 1.0);
    for (int i = 0; i < n; ++i) {
        rows_i.push_back(i); cols_i.push_back(i); v_val.push_back(2.0);
        if (i > 0) { rows_i.push_back(i); cols_i.push_back(i - 1); v_val.push_back(-1.0); }
        if (i + 1 < n) { rows_i.push_back(i); cols_i.push_back(i + 1); v_val.push_back(-1.0); }
    }
    lab::CsrMatrix mat;
    mat.build_from_triplets(n, rows_i, cols_i, v_val);
    std::vector<double> sol(n, 0.0);
    const auto srep = lab::solve_cg_amg(mat, rhs, sol, 400, 1e-10);
    std::printf("CSR_AMG_CG conv=%d iters=%d threads=%d rel=%.2e\n",
                srep.converged ? 1 : 0, srep.iterations, srep.omp_threads_used, srep.relative_residual);
    CHECK(srep.converged && srep.relative_residual <= 1e-9);

    // 3. Verify 2:1 balanced octree + prism layer + quality gate
    std::vector<std::array<float, 3>> verts;
    std::vector<std::uint32_t> indices;
    lab::build_verification_wing_mesh(1.6, 0.28, 0.16, 12.0, 0.12, verts, indices);
    lab::AmrPrismConfig cfg;
    cfg.reynolds = re;
    cfg.ref_chord_m = 0.28;
    cfg.target_y_plus = 1.0;
    const auto mrep = lab::generate_wall_prism_octree_mesh(verts, indices, cfg);
    std::printf("AMR_PRISM leafs=%d wall_ref=%d prisms=%d y+=%.2f qual=%d (jac=%.2f skew=%.2f)\n",
                mrep.octree_leaf_cells, mrep.refined_wall_cells, mrep.prism_cells_generated,
                mrep.expected_y_plus, mrep.quality_gate_passed ? 1 : 0,
                mrep.min_scaled_jacobian, mrep.max_skewness);
    CHECK(mrep.valid && mrep.two_to_one_balanced && mrep.quality_gate_passed);
    CHECK(mrep.expected_y_plus <= 1.2 && mrep.octree_leaf_cells > 64);
    return 0;
}
