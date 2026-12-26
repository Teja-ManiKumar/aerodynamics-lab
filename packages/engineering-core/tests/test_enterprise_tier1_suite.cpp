#include "lab/cad_drafting_plm_pro.hpp"
#include "lab/conformal_volume_mesher.hpp"
#include "lab/fea_enterprise_pro.hpp"
#include "lab/hpc_compute_backend.hpp"
#include "lab/multiphysics_domain_pro.hpp"
#include "lab/unstructured_compressible_rans.hpp"

#include "lab/test_assert.hpp"
#include <cmath>
#include <filesystem>
#include <iostream>
#include <limits>

int main() {
    // 1. Runtime OpenCL GPU Kernel + Overlapping Schwarz RCB Domain Decomposition
    const auto ocl = lab::solve_3d_poisson_opencl_gpu(36, 36, 36, 40);
    LAB_CHECK(ocl.valid && ocl.total_cells == 36 * 36 * 36);
    std::cout << "  OpenCL device: " << ocl.device_name << " (gpu_executed=" << ocl.gpu_executed
              << ", elapsed_ms=" << ocl.elapsed_ms << ")\n";

    const auto schw = lab::solve_distributed_schwarz_domain_decomp(32, 16, 16, 4);
    LAB_CHECK(schw.valid && schw.converged && schw.halo_continuity_err < 1e-10);
    LAB_CHECK(schw.n_subdomains == 4 && schw.halo_ghost_cells > 0);

    // 2. Sharp-Ridge Anisotropic BL Mesher + Coupled Unstructured Compressible RANS (HLLC + Menter k-omega SST)
    const std::vector<std::array<float, 3>> verts{
        {0.00f, -0.05f, -0.02f}, {0.35f, -0.03f, -0.015f}, {0.35f, 0.03f, -0.015f}, {0.00f, 0.05f, -0.02f},
        {0.02f, -0.05f,  0.02f}, {0.37f, -0.03f,  0.015f}, {0.37f, 0.03f,  0.015f}, {0.02f, 0.05f,  0.02f},
    };
    const std::vector<std::uint32_t> indices{
        0,3,2, 0,2,1, 4,5,6, 4,6,7, 0,1,5, 0,5,4,
        2,3,7, 2,7,6, 0,4,7, 0,7,3, 1,2,6, 1,6,5,
    };
    const std::vector<int> fids{0,0, 1,1, 2,2, 3,3, 4,4, 5,5};
    int sharp_ridges = 0;
    const auto aniso = lab::generate_anisotropic_feature_cfd_mesh(verts, indices, fids, 220.0, 1.20, 16, 10, 8, &sharp_ridges);
    LAB_CHECK(aniso.valid && sharp_ridges >= 8);
    lab::UnstructuredCompRansConfig rcfg;
    rcfg.mach_freestream = 0.72;
    rcfg.alpha_deg = 4.0;
    rcfg.max_iters = 800;
    const auto crans = lab::solve_unstructured_compressible_rans(aniso, verts, indices, rcfg);
    std::fprintf(stderr, "Tier1 RANS: valid=%d conv=%d m_res=%.3e mom_res=%.3e e_res=%.3e red=(%.2e,%.2e,%.2e) clamps=%d mach=%.3f term=%s\n",
                 crans.valid ? 1 : 0, crans.converged ? 1 : 0,
                 crans.mass_residual, crans.momentum_residual, crans.energy_residual,
                 crans.mass_residual_reduction, crans.mom_residual_reduction, crans.energy_residual_reduction,
                 crans.clamp_activations, crans.max_local_mach, crans.termination_reason.c_str());
    LAB_CHECK(crans.valid && crans.converged && crans.max_local_mach > 0.3 && crans.peak_temp_k > 250.0);
    LAB_CHECK(crans.tri_cp.size() == 12 && crans.tri_temp_k.size() == 12);

    // 3. 3D Battery Pack Thermal Runaway Propagation, 3D Tank SPH+CHT, 3D Ray-Traced S2S, CHEMKIN, Maxwell EM
    const auto bat3d = lab::solve_newman_p2d_thermal_abuse_3d(4, 3, 2, 5.0, 65.0);
    LAB_CHECK(bat3d.valid && bat3d.propagation_resolved && bat3d.total_cells == 24);
    LAB_CHECK(bat3d.trigger_cell_peak_c > 240.0 && bat3d.neighbor_cell_peak_c > bat3d.far_cell_peak_c);

    const auto sph3d = lab::solve_sph_cht_coupled_3d(verts, indices, 125, {4.5, 2.2, -9.81});
    LAB_CHECK(sph3d.valid && sph3d.contained_and_coupled);
    LAB_CHECK(sph3d.impulse_ns[0] > 0.0 || sph3d.impulse_ns[2] > 0.0);

    const auto s2s3d = lab::solve_s2s_radiation_enclosure_3d(verts, indices, fids, 980.0, 320.0, 0.85, 160);
    LAB_CHECK(s2s3d.valid && s2s3d.radiosity_converged && s2s3d.rays_traced >= 400);
    LAB_CHECK(s2s3d.max_row_sum_err < 1e-3 && s2s3d.reciprocity_err < 0.05);

    const auto chem = lab::solve_multispecies_chemkin_flame(0.85, 620.0);
    LAB_CHECK(chem.valid && chem.converged && chem.species_count == 6 && chem.mass_conservation_err < 1e-9);
    LAB_CHECK(chem.flame_temp_k > 1500.0 && chem.final_co2_mass_frac > 0.05);

    const auto em = lab::solve_3d_motor_em_losses(68.0, 28.0, 420.0);
    LAB_CHECK(em.valid && em.peak_b_tesla > 0.3 && em.total_em_loss_w > 10.0);

    // 4. Extended Nastran Deck: RBE2 Spider + CBUSH + MAT8 + PCOMP + *CONTACT PAIR
    const std::string ext_bdf = R"(
GRID,1,0,0.0,0.0,0.0
GRID,2,0,0.2,0.0,0.0
GRID,3,0,0.0,0.1,0.0
GRID,4,0,0.0,0.0,0.1
GRID,5,0,0.2,0.1,0.1
GRID,6,0,0.3,0.05,0.05
CTETRA,1,1,1,2,3,4
CTETRA,2,1,2,3,4,5
MAT8,1,1.35e11,9.0e9,0.30,4.8e9
PCOMP,1,0.0,0.0,0.0,0.0,0.0,0.0,0.0,1,0.0002,0.0,YES,1,0.0002,45.0,YES
PBUSH,1,K,2.5e6,2.5e6,2.5e6
CBUSH,10,1,5,6
RBE2,20,6,123456,2,5
SPC1,1,123456,1,3,4
FORCE,1,6,0,300.0,0.0,0.0,1.0
)";
    const auto deck = lab::parse_external_fea_deck(ext_bdf);
    LAB_CHECK(deck.valid && deck.rbe2_spiders.size() == 1 && deck.cbush_joints.size() == 1 && deck.pcomp_plies.size() == 2);
    LAB_CHECK(deck.mat8_e1_pa > 1.0e11);
    const auto dsol = lab::solve_external_fea_deck(deck);
    LAB_CHECK(dsol.valid && dsol.converged && dsol.max_disp_mm > 0.0);

    // 5. 50,000-Part Octree Frustum LoD Benchmark + RSS/Worst-Case Tolerance Stack-Up + ISO Y14.5 Drawing SVG
    const auto lod50 = lab::benchmark_50k_assembly_octree_lod(50000);
    LAB_CHECK(lod50.valid && lod50.total_parts == 50000 && lod50.under_16ms_budget && lod50.visible_parts > 0);
    std::cout << "  50k-Part Octree Cull: " << lod50.frustum_cull_ms << " ms, LRU=" << lod50.lru_resident_mib << " MiB\n";

    const auto stack = lab::solve_tolerance_stackup_1d_3d({
        {"Bearing Bore", 25.00, 0.02, 0.01, 1},
        {"Shaft Journal", 24.82, 0.01, 0.02, -1},
        {"Circlip Endplay", 0.04, 0.02, 0.02, -1},
    }, 0.05);
    LAB_CHECK(stack.valid && stack.rss_passes_zero_interference && stack.cpk_rss_defined && stack.cpk_rss > 1.0);

    const std::vector<lab::ToleranceContributor> asymmetric{
        {"Housing", 12.0, 0.3, 0.1, 1},
        {"Rotor", 11.0, 0.2, 0.4, -1},
    };
    const auto asymmetric_result = lab::solve_tolerance_stackup_1d_3d(asymmetric, 0.8);
    const double reference_rss = std::sqrt(13.0) / 10.0;
    LAB_CHECK(asymmetric_result.valid && asymmetric_result.rss_passes_zero_interference);
    LAB_CHECK(std::abs(asymmetric_result.min_gap_wc_mm - 0.7) < 1e-13);
    LAB_CHECK(std::abs(asymmetric_result.rss_3sigma_plus_minus_mm - reference_rss) < 1e-13);
    LAB_CHECK(asymmetric_result.cpk_rss_defined &&
              std::abs(asymmetric_result.cpk_rss - 0.4 / reference_rss) < 1e-13);

    const auto deterministic = lab::solve_tolerance_stackup_1d_3d({{"Gap", 0.1, 0.0, 0.0, 1}}, 0.05);
    LAB_CHECK(deterministic.valid && deterministic.rss_passes_zero_interference && !deterministic.cpk_rss_defined);
    const auto tiny = lab::solve_tolerance_stackup_1d_3d({{"Gap", 1e-9, 1e-10, 1e-10, 1}}, 0.0);
    LAB_CHECK(tiny.valid && tiny.cpk_rss_defined && std::abs(tiny.cpk_rss - 10.0) < 1e-13);

    const double infinity = std::numeric_limits<double>::infinity();
    const auto refuse = [](const std::vector<lab::ToleranceContributor> &chain, double spec) {
        const auto result = lab::solve_tolerance_stackup_1d_3d(chain, spec);
        return !result.valid && !result.rss_passes_zero_interference && !result.cpk_rss_defined;
    };
    LAB_CHECK(refuse({{"Invalid sign", 20.0, 0.3, 0.1, 0}}, 0.8));
    LAB_CHECK(refuse({{"Invalid sign", 20.0, 0.3, 0.1, 2}}, 0.8));
    LAB_CHECK(refuse({{"Negative tolerance", 20.0, -0.3, 0.1, 1}}, 0.8));
    LAB_CHECK(refuse({{"Nonfinite nominal", infinity, 0.3, 0.1, 1}}, 0.8));
    LAB_CHECK(refuse(asymmetric, -infinity));
    const double maximum = std::numeric_limits<double>::max();
    LAB_CHECK(refuse({{"Overflow", maximum, maximum, 0.0, 1}}, 0.8));

    const auto svg_tmp = (std::filesystem::temp_directory_path() / "aerolab_y14_5_test.svg").string();
    const auto drw = lab::generate_iso_y14_5_production_drawing("Wing_Rib_Asm", {340.0, 95.0, 32.0}, {
        {1, "Carbon Spar Web", 1, "T700 CFRP"},
        {2, "Ti-6Al-4V Clevis", 2, "Ti-6Al-4V"},
    }, svg_tmp);
    LAB_CHECK(drw.valid && drw.views_generated == 4 && drw.balloons_placed == 2);
    LAB_CHECK(drw.svg_content.find("ASME Y14.5") != std::string::npos);

    std::cout << "[PASS] Tier-1 Enterprise Suite (OpenCL GPU, Schwarz, Unstruct. Comp-RANS, 3D P2D/SPH/S2S/CHEMKIN/EM, RBE2/CBUSH/PCOMP, 50k LoD, Y14.5) passed.\n";
    return 0;
}
