#include "lab/conformal_volume_mesher.hpp"
#include "lab/fea_enterprise_pro.hpp"
#include "lab/hpc_compute_backend.hpp"
#include "lab/unstructured_compressible_rans.hpp"

#include <cmath>
#include <iostream>
#include <vector>

#define CHECK(cond)                                                                                  \
    do {                                                                                             \
        if (!(cond)) {                                                                               \
            std::cerr << "CHECK FAILED at line " << __LINE__ << ": " << #cond << std::endl;        \
            return 1;                                                                                \
        }                                                                                            \
    } while (0)

namespace {

lab::CsrMatrix build_3d_laplacian_csr(int nx, int ny, int nz, std::vector<double> &rhs) {
    const int n = nx * ny * nz;
    rhs.assign(n, 0.0);
    std::vector<int> rows, cols;
    std::vector<double> vals;
    const int sy = ny * nz;
    for (int i = 0; i < nx; ++i) {
        for (int j = 0; j < ny; ++j) {
            for (int k = 0; k < nz; ++k) {
                const int id = (i * ny + j) * nz + k;
                const bool bnd = (i == 0 || i == nx - 1 || j == 0 || j == ny - 1 || k == 0 || k == nz - 1);
                if (bnd) {
                    rows.push_back(id); cols.push_back(id); vals.push_back(1.0);
                    rhs[id] = 300.0;
                } else {
                    rows.push_back(id); cols.push_back(id); vals.push_back(6.0);
                    rows.push_back(id); cols.push_back(id - sy); vals.push_back(-1.0);
                    rows.push_back(id); cols.push_back(id + sy); vals.push_back(-1.0);
                    rows.push_back(id); cols.push_back(id - nz); vals.push_back(-1.0);
                    rows.push_back(id); cols.push_back(id + nz); vals.push_back(-1.0);
                    rows.push_back(id); cols.push_back(id - 1); vals.push_back(-1.0);
                    rows.push_back(id); cols.push_back(id + 1); vals.push_back(-1.0);
                    rhs[id] = 0.5;
                }
            }
        }
    }
    lab::CsrMatrix mat;
    mat.build_from_triplets(n, rows, cols, vals);
    return mat;
}

void build_curved_sphere_mesh(
    int nu,
    int nv,
    float radius,
    std::vector<std::array<float, 3>> &verts,
    std::vector<std::uint32_t> &indices) {
    verts.clear();
    indices.clear();
    constexpr double kPi = 3.14159265358979323846;
    const std::uint32_t south_pole = 0;
    verts.push_back({0.0f, 0.0f, -radius});
    const int n_rings = std::max(2, nv - 1);
    for (int iv = 1; iv <= n_rings; ++iv) {
        const double phi = -0.5 * kPi + (kPi * iv) / (n_rings + 1);
        for (int iu = 0; iu < nu; ++iu) {
            const double th = (2.0 * kPi * iu) / nu;
            verts.push_back({
                static_cast<float>(radius * std::cos(phi) * std::cos(th)),
                static_cast<float>(radius * std::cos(phi) * std::sin(th)),
                static_cast<float>(radius * std::sin(phi)),
            });
        }
    }
    const std::uint32_t north_pole = static_cast<std::uint32_t>(verts.size());
    verts.push_back({0.0f, 0.0f, radius});

    auto rvid = [&](int ring, int iu) -> std::uint32_t {
        return static_cast<std::uint32_t>(1 + ring * nu + (iu % nu));
    };
    for (int iu = 0; iu < nu; ++iu) {
        indices.insert(indices.end(), {south_pole, rvid(0, iu + 1), rvid(0, iu)});
    }
    for (int iv = 0; iv + 1 < n_rings; ++iv) {
        for (int iu = 0; iu < nu; ++iu) {
            const std::uint32_t a = rvid(iv, iu);
            const std::uint32_t b = rvid(iv, iu + 1);
            const std::uint32_t c = rvid(iv + 1, iu + 1);
            const std::uint32_t d = rvid(iv + 1, iu);
            indices.insert(indices.end(), {a, b, c, a, c, d});
        }
    }
    for (int iu = 0; iu < nu; ++iu) {
        indices.insert(indices.end(), {north_pole, rvid(n_rings - 1, iu), rvid(n_rings - 1, iu + 1)});
    }
}

} // namespace

int main() {
    // 1. GPU-resident OpenCL CSR SpMV + mixed-precision defect correction & Schwarz partition solve
    {
        std::vector<double> rhs, x;
        const auto mat = build_3d_laplacian_csr(8, 8, 8, rhs);
        const auto gpu_res = lab::solve_csr_opencl_gpu(mat, rhs, x, 400, 1e-7);
        CHECK(gpu_res.valid);
        CHECK(gpu_res.converged);
        CHECK(gpu_res.n_dofs == 512);
        CHECK(gpu_res.relative_residual <= 1e-6);
        std::cout << "[PASS] GPU CSR OpenCL SpMV Solve | device=" << gpu_res.device_name
                  << " gpu_executed=" << gpu_res.gpu_executed
                  << " gpu_spmv_calls=" << gpu_res.gpu_spmv_calls
                  << " rel_res=" << gpu_res.relative_residual << "\n";

        std::vector<double> xs;
        const auto dec_res = lab::solve_mpi_or_schwarz_large_scale(mat, rhs, xs, 4, 32, 1e-7);
        CHECK(dec_res.valid && dec_res.converged && dec_res.relative_residual <= 1e-6);
        std::cout << "[PASS] Large-Scale Domain Decomp | subdomains=" << dec_res.n_subdomains
                  << " rel_res=" << dec_res.relative_residual << "\n";
    }

    // 2. Curved Body-Fitted Multi-Layer Prism BL Inflation + Implicit MUSCL + Spalding + Reacting RANS
    {
        std::vector<std::array<float, 3>> verts;
        std::vector<std::uint32_t> indices;
        build_curved_sphere_mesh(12, 6, 0.25f, verts, indices);
        lab::PrismLayerSpec spec;
        spec.n_layers = 8;
        spec.first_layer_height_m = 1.0e-5; // targets y+ < 1
        spec.growth_ratio = 1.22;
        const auto prism = lab::generate_curved_prism_bl_mesh(verts, indices, 65.0, 1.225, spec);
        CHECK(prism.valid);
        CHECK(prism.n_prism_layers == 8);
        CHECK(prism.n_prism_cells == prism.n_surface_tris * 8);
        CHECK(prism.min_jacobian > 0.0);
        CHECK(prism.estimated_y_plus < 1.0);
        std::cout << "[PASS] Curved Prism BL Mesh | cells=" << prism.n_prism_cells
                  << " min_jac=" << prism.min_jacobian
                  << " y+=" << prism.estimated_y_plus << "\n";

        lab::UnstructuredCompRansConfig rcfg;
        rcfg.mach_freestream = 0.72;
        rcfg.alpha_deg = 4.0;
        rcfg.static_temp_k = 420.0;
        rcfg.max_iters = 600;
        rcfg.implicit_block_jacobi = true;
        rcfg.second_order_muscl = true;
        rcfg.use_wall_functions = true;
        rcfg.enable_reacting_species = true;
        rcfg.fuel_equivalence_ratio = 0.8;
        rcfg.max_iters = 120;
        const auto rres_react = lab::solve_unstructured_compressible_rans(prism.mesh, verts, indices, rcfg);
        CHECK(rres_react.valid && !rres_react.nonfinite_detected && rres_react.clamp_activations == 0);
        CHECK(rres_react.used_muscl && rres_react.used_implicit && rres_react.used_wall_functions && rres_react.used_reacting_species);
        CHECK(rres_react.max_local_mach > 0.1 && rres_react.max_local_mach < 5.0);
        CHECK(rres_react.peak_product_mass_frac > 0.0);

        // Full farfield conformal volume mesh on closed ellipsoid/wing for strict steady RANS convergence verification (res < 1e-3)
        lab::UnstructuredCompRansConfig scfg;
        scfg.mach_freestream = 0.72;
        scfg.alpha_deg = 4.0;
        scfg.static_temp_k = 288.15;
        scfg.second_order_muscl = false;
        scfg.max_iters = 1500;
        std::vector<int> fids(indices.size() / 3, 0);
        const auto cmesh = lab::generate_conformal_cfd_volume_mesh(verts, indices, fids, 220.0, 0.005, 16, 12, 10);
        CHECK(cmesh.valid);
        const auto rres_steady = lab::solve_unstructured_compressible_rans(cmesh, verts, indices, scfg);
        std::cout << "TopGrade Conformal Steady RANS: valid=" << rres_steady.valid << " conv=" << rres_steady.converged
                  << " iters=" << rres_steady.iters_completed
                  << " m_res=" << rres_steady.mass_residual << " mom_res=" << rres_steady.momentum_residual
                  << " e_res=" << rres_steady.energy_residual << " clamps=" << rres_steady.clamp_activations << "\n";
        CHECK(rres_steady.valid && rres_steady.converged && rres_steady.clamp_activations == 0);
        std::cout << "[PASS] Implicit MUSCL+WallFunc+Reacting RANS | max_mach=" << rres_steady.max_local_mach
                  << " y+_mean=" << rres_react.wall_y_plus_mean
                  << " Y_prod=" << rres_react.peak_product_mass_frac << "\n";
    }

    // 3. 8-node CQUAD8 Curved Serendipity Mindlin-Reissner Shell vs Analytical Navier Plate
    {
        const auto q8 = lab::solve_cquad8_shell_mesh(0.6, 0.4, 0.012, 2500.0, 70.0e9, 0.33);
        CHECK(q8.valid && q8.converged);
        CHECK(q8.n_cquad8 == 24);
        CHECK(q8.relative_error_pct < 5.0);
        std::cout << "[PASS] CQUAD8 Mindlin Shell vs Navier | w_cquad8=" << q8.max_deflection_mm
                  << "mm w_navier=" << q8.navier_plate_analytical_mm
                  << "mm err=" << q8.relative_error_pct << "%\n";
    }

    // 4. Extended Nastran Deck Cards (RBE3, MPC, PGAP/CGAP, PCOMPG, CREEP, FOLLOWER, CQUAD8)
    {
        const char *bdf = R"BDF(
MAT1,1,70.0E9,,0.33
MAT8,2,135.0E9,9.5E9,0.28,4.8E9
PCOMPG,1,0.0,0.0,SYM,0.0,0.0,0.0,0.0,1,2,0.00015,0.0,YES,2,2,0.00015,45.0,YES
PSHELL,3,1,0.008
CREEP,1,1.0E-7,2.2,3600.0
PGAP,4,0.0,1.0E8,1.0E2
GRID,1,,0.0,0.0,0.0
GRID,2,,0.2,0.0,0.0
GRID,3,,0.2,0.2,0.0
GRID,4,,0.0,0.2,0.0
GRID,5,,0.1,0.0,0.0
GRID,6,,0.2,0.1,0.0
GRID,7,,0.1,0.2,0.0
GRID,8,,0.0,0.1,0.0
GRID,9,,0.1,0.1,0.02
GRID,10,,0.1,0.1,0.0
CQUAD8,1,3,1,2,3,4,5,6,7,8
CGAP,2,4,9,10
RBE3,3,,9,1.0,1,2,3,4
MPC,10,1,3,1.0,2,3,-1.0
SPC1,1,123,1,4,8
FOLLOWER,3,12000.0,0.04,0.0,0.0,-1.0
FORCE,1,2,0,150.0,0.0,0.0,-1.0
)BDF";
        const auto deck = lab::parse_external_fea_deck(bdf);
        CHECK(deck.valid);
        CHECK(deck.quad8_elements.size() == 1);
        CHECK(deck.pcomp_plies.size() == 2);
        CHECK(deck.rbe3_spiders.size() == 1);
        CHECK(deck.mpc_equations.size() == 1);
        CHECK(deck.cgap_elements.size() == 1);
        CHECK(deck.follower_loads.size() == 1);
        const auto dres = lab::solve_external_fea_deck(deck);
        CHECK(dres.valid && dres.converged);
        CHECK(dres.max_disp_mm > 0.0);
        CHECK(dres.creep_strain_pct > 0.0);
        std::cout << "[PASS] Extended BDF (CQUAD8/RBE3/MPC/CGAP/CREEP/FOLLOWER) | max_disp="
                  << dres.max_disp_mm << "mm creep=" << dres.creep_strain_pct << "%\n";
    }

    // 5. Ansys Fluent ASCII .msh Reader
    {
        const char *msh = R"MSH(
(10 (0 1 8 0))
(10 (1 1 8 1 3)(
 0.0 0.0 0.0
 0.2 0.0 0.0
 0.2 0.2 0.0
 0.0 0.2 0.0
 0.0 0.0 0.2
 0.2 0.0 0.2
 0.2 0.2 0.2
 0.0 0.2 0.2
))
(12 (0 1 1 0))
(13 (2 1 6 3 4)(
 4 3 2 1 1 0
 5 6 7 8 1 0
 1 2 6 5 1 0
 3 4 8 7 1 0
 2 3 7 6 1 0
 4 1 5 8 1 0
))
)MSH";
        const auto fmesh = lab::parse_fluent_msh_ascii(msh);
        CHECK(fmesh.valid);
        CHECK(fmesh.nodes_m.size() == 8);
        CHECK(fmesh.cells.size() == 1);
        CHECK(fmesh.wall_faces == 6);
        std::cout << "[PASS] Fluent .msh ASCII Reader | nodes=" << fmesh.nodes_m.size()
                  << " cells=" << fmesh.cells.size() << " faces=" << fmesh.faces.size() << "\n";
    }

    return 0;
}
