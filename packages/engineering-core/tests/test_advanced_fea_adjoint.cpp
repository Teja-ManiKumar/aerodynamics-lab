#include "lab/advanced_fea_adjoint.hpp"

#include <cassert>
#include <cstdio>

#define CHECK(cond) do { if (!(cond)) { std::fprintf(stderr, "CHECK FAILED: %s (line %d)\n", #cond, __LINE__); return 1; } } while (0)

int main() {
    const auto fea = lab::run_advanced_fea_aeroelastic_suite();
    std::printf("ADV_FEA c3d10_err=%.4f%% mitc4_err=%.3f%% riks_snap=%d agard_err=%.2f%% passed=%d\n",
                fea.c3d10_patch_error_pct, fea.mitc4_error_pct, fea.riks_captured_snapback ? 1 : 0,
                fea.agard_error_pct, fea.passed ? 1 : 0);
    CHECK(fea.valid && fea.passed);

    const auto adj = lab::solve_discrete_adjoint_wing_cd(8);
    std::printf("ADJOINT max_grad_err=%.4f%% baseline_cd=%.5f opt_cd=%.5f passed=%d\n",
                adj.max_grad_rel_error_pct, adj.baseline_cd, adj.optimized_cd, adj.passed ? 1 : 0);
    CHECK(adj.valid && adj.passed && adj.optimized_cd < adj.baseline_cd);
    return 0;
}
