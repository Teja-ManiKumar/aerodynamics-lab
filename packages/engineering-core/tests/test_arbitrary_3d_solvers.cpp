#include "lab/cad_enterprise_nx.hpp"
#include "lab/cfd_multiphysics_pro.hpp"
#include "lab/conformal_volume_mesher.hpp"
#include "lab/fea_enterprise_pro.hpp"

#include <cassert>
#include <cmath>
#include <iostream>

int main() {
    // Construct an arbitrary swept tapered prism (closed 3D CAD wing-box surface, 6 face_ids)
    const std::vector<std::array<float, 3>> verts{
        {0.00f, -0.04f, -0.015f}, {0.32f, -0.025f, -0.012f}, {0.32f, 0.025f, -0.012f}, {0.00f, 0.04f, -0.015f},
        {0.02f, -0.04f,  0.018f}, {0.34f, -0.025f,  0.015f}, {0.34f, 0.025f,  0.015f}, {0.02f, 0.04f,  0.018f},
    };
    const std::vector<std::uint32_t> indices{
        0, 3, 2, 0, 2, 1, // bottom (face 0)
        4, 5, 6, 4, 6, 7, // top (face 1)
        0, 1, 5, 0, 5, 4, // -Y side (face 2)
        2, 3, 7, 2, 7, 6, // +Y side (face 3)
        0, 4, 7, 0, 7, 3, // root X=0 (face 4)
        1, 2, 6, 1, 6, 5, // tip X=0.32 (face 5)
    };
    const std::vector<int> fids{0,0, 1,1, 2,2, 3,3, 4,4, 5,5};

    // 1. Conformal CFD poly-hexcore + wall prism mesher + 3D FVM solve with CAD face overrides
    const auto cfd_mesh = lab::generate_conformal_cfd_volume_mesh(verts, indices, fids, 36.0, 0.004, 16, 10, 8);
    assert(cfd_mesh.valid && cfd_mesh.watertight_sealed);
    assert(cfd_mesh.wall_faces > 0 && cfd_mesh.prism_bl_cells > 0);
    const auto cfd_sol = lab::solve_cfd_on_conformal_mesh(cfd_mesh, verts, indices, {}, {}, 36.0, 5.0);
    assert(cfd_sol.valid && cfd_sol.converged);
    assert(cfd_sol.tri_cp.size() == indices.size() / 3);
    assert(cfd_sol.max_vel_m_s > 10.0);

    // 2. Arbitrary-mesh 3D FVM Combustion, Cell-Advected DPM Spray, Permeable FW-H & Zero-Disk In-Situ
    const auto tfm3 = lab::solve_tfm_combustion_flame_3d(cfd_mesh, 0.85, 620.0);
    assert(tfm3.valid && tfm3.fvm_cells == static_cast<int>(cfd_mesh.cells.size()) && tfm3.peak_flame_temp_k > 1700.0);
    const auto dpm3 = lab::solve_lagrangian_dpm_spray_3d(cfd_mesh, cfd_sol.cell_vel_m_s, 64, 60.0, 780.0);
    assert(dpm3.valid && dpm3.mass_conserved && dpm3.final_mean_diam_um < 60.0);
    const auto fwh3 = lab::solve_fwh_acoustic_propagation_3d(verts, indices, 4800.0, 2, 18.0, {0.0, 0.0, 15.0});
    assert(fwh3.valid && fwh3.surface_tris_integrated == 12 && fwh3.oaspl_dba > 20.0);
    const auto ins3 = lab::run_insitu_filter_pipeline_3d(cfd_mesh, cfd_sol.cell_p_pa, cfd_sol.cell_vel_m_s);
    assert(ins3.valid && ins3.zero_disk_io_ok && ins3.voxels == cfd_sol.n_cells);

    // 3. Conformal H8 solid FEA mesher + face-picked SPC/Load sparse AMG-PCG solve + 3D Craig-Bampton CMS
    const auto fea_mesh = lab::generate_conformal_solid_fea_mesh(verts, indices, fids, 8, 2, 2);
    assert(fea_mesh.valid && fea_mesh.min_jacobian > 0.0 && !fea_mesh.quad_faces.empty());
    assert(!fea_mesh.face_id_to_nodes.at(4).empty());
    const auto fea_sol = lab::solve_fea_on_conformal_mesh(fea_mesh, {4}, {5}, {0.0, 0.0, 180.0}, 70.0e9, 0.33);
    assert(fea_sol.valid && fea_sol.converged && fea_sol.max_disp_mm > 0.05 && fea_sol.peak_von_mises_mpa > 1.0);
    assert(fea_sol.quad_vm_mpa.size() == fea_mesh.quad_faces.size());

    const auto cms3 = lab::solve_craig_bampton_cms_3d(fea_mesh, {});
    assert(cms3.valid && cms3.reduced_accurate && cms3.cms_rel_error_pct < 1.0);

    // 4. External Nastran .bdf & CalculiX .inp deck ingestion + solve
    const std::string bdf = R"(
$ Minimal Nastran 2-tet cantilever verification deck
GRID,1,0,0.0,0.0,0.0
GRID,2,0,0.2,0.0,0.0
GRID,3,0,0.0,0.1,0.0
GRID,4,0,0.0,0.0,0.1
GRID,5,0,0.2,0.1,0.1
CTETRA,1,1,1,2,3,4
CTETRA,2,1,2,3,4,5
MAT1,1,7.0e10,,0.33
SPC1,1,123456,1,3,4
FORCE,1,5,0,250.0,0.0,0.0,1.0
)";
    const auto deck_bdf = lab::parse_external_fea_deck(bdf);
    assert(deck_bdf.valid && deck_bdf.format == "BDF" && deck_bdf.tet_elements.size() == 2);
    const auto deck_bdf_sol = lab::solve_external_fea_deck(deck_bdf);
    assert(deck_bdf_sol.valid && deck_bdf_sol.max_disp_mm > 0.0);

    const std::string inp = R"(
*NODE
1, 0.0, 0.0, 0.0
2, 0.1, 0.0, 0.0
3, 0.1, 0.1, 0.0
4, 0.0, 0.1, 0.0
5, 0.0, 0.0, 0.1
6, 0.1, 0.0, 0.1
7, 0.1, 0.1, 0.1
8, 0.0, 0.1, 0.1
*ELEMENT, TYPE=C3D8
1, 1, 2, 3, 4, 5, 6, 7, 8
*ELASTIC
70.0e9, 0.33
*BOUNDARY
1, 1, 3
2, 1, 3
4, 1, 3
3, 1, 3
*CLOAD
7, 3, 150.0
8, 3, 150.0
)";
    const auto deck_inp = lab::parse_external_fea_deck(inp);
    assert(deck_inp.valid && deck_inp.format == "INP" && deck_inp.hex_elements.size() == 1);
    const auto deck_inp_sol = lab::solve_external_fea_deck(deck_inp);
    assert(deck_inp_sol.valid && deck_inp_sol.max_disp_mm > 0.0);

    // 5. Arbitrary-Mesh CAD NX Convergent Synchronous Edit, Class-A Bezier Sculpt, and Bounds PMI
    const auto conv_m = lab::solve_convergent_synchronous_edit_on_mesh(verts, indices, fids, 1, 5.0);
    assert(conv_m.valid && conv_m.edited_volume_cm3 > conv_m.base_volume_cm3);
    const auto sc_m = lab::sculpt_class_a_bezier_surface_on_mesh(verts, indices, fids, 1, 6.0);
    assert(sc_m.valid && sc_m.micron_tolerance_ok);
    const auto pmi_m = lab::convert_2d_drawing_to_3d_pmi_and_fai_from_bounds({0.0, -0.04, -0.015}, {0.34, 0.04, 0.018}, 2, 6);
    assert(pmi_m.valid && pmi_m.total_characteristics == 5);

    std::cout << "[PASS] Arbitrary-3D Conformal Mesher, 3D FVM/DPM/FW-H, Sparse 3D FEA/CMS, and .bdf/.inp Deck Solvers passed.\n";
    return 0;
}
