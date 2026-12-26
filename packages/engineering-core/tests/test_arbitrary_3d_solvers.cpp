#include "lab/cad_enterprise_nx.hpp"
#include "lab/cfd_multiphysics_pro.hpp"
#include "lab/conformal_volume_mesher.hpp"
#include "lab/engineering_document.hpp"
#include "lab/fea_enterprise_pro.hpp"
#include "lab/nonlinear_fea.hpp"
#include "lab/unstructured_compressible_rans.hpp"
#include "lab/viscous_3d_cfd.hpp"

#include "lab/test_assert.hpp"
#include <cmath>
#include <filesystem>
#include <iostream>
#include <limits>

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

    // 1. External-flow conformal mesh and solve using the generated farfield.
    const auto cfd_mesh = lab::generate_conformal_cfd_volume_mesh(verts, indices, fids, 36.0, 0.004, 16, 10, 8);
    LAB_CHECK(cfd_mesh.valid && cfd_mesh.watertight_sealed);
    LAB_CHECK(cfd_mesh.wall_faces > 0 && cfd_mesh.cut_cells > 0 && cfd_mesh.prism_bl_cells == 0);
    const auto cfd_sol = lab::solve_cfd_on_conformal_mesh(cfd_mesh, verts, indices, {}, {}, 36.0, 5.0);
    LAB_CHECK(cfd_sol.valid && cfd_sol.converged);
    LAB_CHECK(cfd_sol.tri_cp.size() == indices.size() / 3);
    LAB_CHECK(cfd_sol.max_vel_m_s > 10.0);
    const auto inlet_wall = lab::solve_cfd_on_conformal_mesh(cfd_mesh, verts, indices, {4}, {}, 36.0, 5.0);
    const auto outlet_wall = lab::solve_cfd_on_conformal_mesh(cfd_mesh, verts, indices, {}, {5}, 36.0, 5.0);
    LAB_CHECK(!inlet_wall.valid && inlet_wall.cell_p_pa.empty());
    LAB_CHECK(!outlet_wall.valid && outlet_wall.cell_p_pa.empty());

    {
        lab::UnstructuredCompRansConfig config;
        config.mach_freestream = 0.052;
        config.max_iters = 4;
        const auto lu_sgs = lab::solve_unstructured_compressible_rans(cfd_mesh, verts, indices, config);
        LAB_CHECK(lu_sgs.valid && lu_sgs.used_lusgs && lu_sgs.interior_face_conservation_verified);
        LAB_CHECK(lu_sgs.srd_redistributed_cells > 0);
        config.linear_solver = lab::RansLinearSolver::Gmres;
        const auto unavailable = lab::solve_unstructured_compressible_rans(cfd_mesh, verts, indices, config);
        LAB_CHECK(!unavailable.valid && !unavailable.used_lusgs && unavailable.iters_completed == 0);
        LAB_CHECK(unavailable.termination_reason == "UNSUPPORTED_RANS_LINEAR_SOLVER" &&
                  unavailable.cell_p_pa.empty());

        config.linear_solver = lab::RansLinearSolver::BlockLusgs;
        config.verify_interior_face_flux_balance = false;
        const auto unchecked = lab::solve_unstructured_compressible_rans(cfd_mesh, verts, indices, config);
        LAB_CHECK(unchecked.valid && !unchecked.interior_face_conservation_verified);
        LAB_CHECK(unchecked.cell_p_pa == lu_sgs.cell_p_pa && unchecked.cell_vel_m_s == lu_sgs.cell_vel_m_s);
        config.redistribution_mode = lab::RansRedistributionMode::None;
        const auto no_redistribution = lab::solve_unstructured_compressible_rans(cfd_mesh, verts, indices, config);
        LAB_CHECK(no_redistribution.valid && no_redistribution.srd_redistributed_cells == 0 &&
                  no_redistribution.redistribution_method_label == "None" && no_redistribution.delta_q_srd == 0.0);

        config.mach_freestream = 0.0;
        config.inviscid_euler_only = true;
        config.linear_solver = lab::RansLinearSolver::PointImplicit;
        config.implicit_block_jacobi = false;
        config.unsteady_global_dt = true;
        config.fixed_dt_s = 1e-8;
        const auto timed = lab::solve_unstructured_compressible_rans(cfd_mesh, verts, indices, config);
        LAB_CHECK(timed.valid && !timed.converged && timed.termination_reason == "TIME_WINDOW_COMPLETED" &&
                  timed.iters_completed == config.max_iters && timed.sim_time_s == 4e-8);
        config.fixed_dt_s = 1e-13;
        const auto clamped_step = lab::solve_unstructured_compressible_rans(cfd_mesh, verts, indices, config);
        LAB_CHECK(!clamped_step.valid && clamped_step.sim_time_s == 0.0 &&
                  clamped_step.termination_reason == "TRANSIENT_TIMESTEP_OUTSIDE_SUPPORTED_RANGE");
        config.fixed_dt_s = std::numeric_limits<double>::quiet_NaN();
        const auto unknown_step = lab::solve_unstructured_compressible_rans(cfd_mesh, verts, indices, config);
        LAB_CHECK(!unknown_step.valid && unknown_step.termination_reason == "INVALID_TRANSIENT_TIMESTEP");
    }

    {
        lab::UnstructuredCompRansConfig config;
        config.mach_freestream = 0.052;
        config.linear_solver = lab::RansLinearSolver::PointImplicit;
        config.implicit_block_jacobi = false;
        config.unsteady_global_dt = true;
        config.fixed_dt_s = 1e-8;
        config.max_iters = 5;
        config.transient_sample_stride = 2;
        auto series = lab::solve_unstructured_compressible_rans(cfd_mesh, verts, indices, config);
        LAB_CHECK(series.valid && !series.converged && series.termination_reason == "TIME_WINDOW_COMPLETED");
        LAB_CHECK(series.transient_samples.size() == 3);
        config.transient_sample_stride = 0;
        const std::array<int, 3> steps{2, 4, 5};
        for (std::size_t i = 0; i < steps.size(); ++i) {
            const auto &sample = series.transient_samples[i];
            config.max_iters = steps[i];
            const auto expected = lab::solve_unstructured_compressible_rans(cfd_mesh, verts, indices, config);
            LAB_CHECK(expected.valid && sample.step == steps[i]);
            LAB_CHECK(sample.time_s == expected.sim_time_s && sample.time_s > 0.0);
            LAB_CHECK(sample.pressure_pa == expected.cell_p_pa && sample.velocity_m_s == expected.cell_vel_m_s);
            LAB_CHECK(sample.density_kg_m3 == expected.cell_rho_kg_m3 && sample.temperature_k == expected.cell_temp_k);
            LAB_CHECK(sample.mach == expected.cell_mach);
        }
        LAB_CHECK(series.transient_samples.front().pressure_pa != series.transient_samples.back().pressure_pa);

        const auto field_sha = lab::conformal_transient_field_sha256(cfd_mesh, series);
        const std::string digest(64, 'a');
        const lab::ConformalFlowVtuIdentity identity{
            "3060461f-aa20-4698-b81f-2ba5ef683190", digest, digest, digest, digest, field_sha};
        const auto directory = std::filesystem::path("test_conformal_transient_" + lab::generate_uuid_v4());
        LAB_CHECK(lab::export_conformal_transient_pvd(cfd_mesh, series, directory, identity));
        LAB_CHECK(std::filesystem::is_regular_file(directory / "flow.pvd"));
        LAB_CHECK(!lab::export_conformal_transient_pvd(cfd_mesh, series, directory, identity));
        for (const int step : steps) {
            const auto file = directory / ("step-" + std::to_string(step) + ".vtu");
            const auto inspection = lab::inspect_vtu_file(file.string(), &cfd_mesh);
            LAB_CHECK(inspection.valid && inspection.has_pressure_field && inspection.has_velocity_field);
            LAB_CHECK(std::filesystem::remove(file));
        }
        LAB_CHECK(std::filesystem::remove(directory / "flow.pvd"));
        LAB_CHECK(std::filesystem::remove(directory));
        series.transient_samples.front().pressure_pa.front() += 1.0;
        LAB_CHECK(!lab::export_conformal_transient_pvd(cfd_mesh, series, directory, identity));
        LAB_CHECK(!std::filesystem::exists(directory));

        config.transient_sample_stride = 1;
        config.progress_cb = [](const auto &progress) { return progress.iter < 3; };
        const auto canceled = lab::solve_unstructured_compressible_rans(cfd_mesh, verts, indices, config);
        LAB_CHECK(canceled.canceled_by_user && canceled.transient_samples.empty());
        config.unsteady_global_dt = false;
        const auto steady = lab::solve_unstructured_compressible_rans(cfd_mesh, verts, indices, config);
        LAB_CHECK(!steady.valid && steady.termination_reason == "UNSUPPORTED_TRANSIENT_SAMPLING_CONFIGURATION");
        config.unsteady_global_dt = true;
        config.max_iters = 65;
        const auto over_budget = lab::solve_unstructured_compressible_rans(cfd_mesh, verts, indices, config);
        LAB_CHECK(!over_budget.valid && over_budget.termination_reason == "TRANSIENT_SAMPLING_BUDGET_EXCEEDED");
    }

    {
        const auto checkpoint_path = std::filesystem::path("test_conformal_restart.ckpt");
        lab::UnstructuredCompRansConfig config;
        config.mach_freestream = 0.05;
        config.max_iters = 4;
        const auto full = lab::solve_unstructured_compressible_rans(cfd_mesh, verts, indices, config);
        auto writer = config;
        writer.max_iters = 2;
        writer.checkpoint_every_iters = 2;
        writer.checkpoint_out_path = checkpoint_path.string();
        const auto first_half = lab::solve_unstructured_compressible_rans(cfd_mesh, verts, indices, writer);
        LAB_CHECK(first_half.valid && first_half.checkpoint_written);
        std::string inspection_error;
        LAB_CHECK(lab::inspect_rans_checkpoint(checkpoint_path.string(), static_cast<int>(cfd_mesh.cells.size()),
                                               inspection_error));

        config.checkpoint_in_path = checkpoint_path.string();
        config.mass_res_tol *= 0.1;
        const auto resumed = lab::solve_unstructured_compressible_rans(cfd_mesh, verts, indices, config);
        LAB_CHECK(resumed.valid && resumed.checkpoint_resumed && resumed.cell_p_pa == full.cell_p_pa);
        LAB_CHECK(resumed.cell_vel_m_s == full.cell_vel_m_s && resumed.cell_rho_kg_m3 == full.cell_rho_kg_m3);

        auto changed_mesh = cfd_mesh;
        changed_mesh.cells.front().volume_m3 *= 1.01;
        const auto other_mesh = lab::solve_unstructured_compressible_rans(changed_mesh, verts, indices, config);
        LAB_CHECK(!other_mesh.valid && !other_mesh.checkpoint_resumed && other_mesh.cell_p_pa.empty());
        LAB_CHECK(other_mesh.checkpoint_error == "CHECKPOINT_INCOMPATIBLE_MESH");

        auto changed_surface = verts;
        changed_surface.front().front() += 0.001f;
        const auto other_surface = lab::solve_unstructured_compressible_rans(cfd_mesh, changed_surface, indices, config);
        LAB_CHECK(!other_surface.valid && other_surface.checkpoint_error == "CHECKPOINT_INCOMPATIBLE_MESH");

        auto changed_config = config;
        changed_config.mach_freestream *= 1.2;
        const auto changed_flow = lab::solve_unstructured_compressible_rans(cfd_mesh, verts, indices, changed_config);
        LAB_CHECK(!changed_flow.valid && !changed_flow.checkpoint_resumed && changed_flow.cell_p_pa.empty());
        LAB_CHECK(changed_flow.checkpoint_error == "CHECKPOINT_INCOMPATIBLE_CONFIGURATION");

        config.mms_source_cb = [](const auto &) { return std::array<double, 5>{}; };
        const auto callback = lab::solve_unstructured_compressible_rans(cfd_mesh, verts, indices, config);
        LAB_CHECK(!callback.valid && callback.checkpoint_error == "CHECKPOINT_UNIDENTIFIED_MODEL_CALLBACK");
        std::filesystem::remove(checkpoint_path);
    }

    {
        const std::string digest(64, 'a');
        const auto field_digest = lab::conformal_potential_field_sha256(cfd_mesh, cfd_sol);
        lab::ConformalFlowVtuIdentity identity{
            "3060461f-aa20-4698-b81f-2ba5ef683190", digest, digest, digest, digest, field_digest};
        const std::filesystem::path path = "test_conformal_potential.vtu";
        LAB_CHECK(lab::export_conformal_potential_vtu(cfd_mesh, cfd_sol, path, identity));
        const auto inspection = lab::inspect_vtu_file(path.string(), &cfd_mesh);
        LAB_CHECK(inspection.valid && inspection.has_pressure_field && inspection.has_velocity_field);
        LAB_CHECK(inspection.n_polyhedron_cells > 0 && inspection.max_cell_volume_rel_diff < 1e-5);
        const auto file_size = std::filesystem::file_size(path);
        auto modified = cfd_sol;
        modified.cell_p_pa.front() += 1.0;
        LAB_CHECK(!lab::export_conformal_potential_vtu(cfd_mesh, modified, path, identity));
        auto modified_mesh = cfd_mesh;
        modified_mesh.cells.front().volume_m3 *= 1.01;
        LAB_CHECK(!lab::export_conformal_potential_vtu(modified_mesh, cfd_sol, path, identity));
        identity.field_sha256 = digest;
        LAB_CHECK(!lab::export_conformal_potential_vtu(cfd_mesh, cfd_sol, path, identity));
        LAB_CHECK(std::filesystem::file_size(path) == file_size);
        std::filesystem::remove(path);
    }

    {
        lab::UnstructuredCompRansConfig config;
        config.mach_freestream = 0.05;
        config.max_iters = 2;
        auto field = lab::solve_unstructured_compressible_rans(cfd_mesh, verts, indices, config);
        LAB_CHECK(field.valid);
        const std::string digest(64, 'a');
        const lab::ConformalRansVtuIdentity identity{
            "3060461f-aa20-4698-b81f-2ba5ef683190", digest, digest, digest, digest};
        const std::filesystem::path path = "test_conformal_rans.vtu";
        LAB_CHECK(lab::export_conformal_rans_vtu(cfd_mesh, field, path, identity));
        const auto inspection = lab::inspect_vtu_file(path.string(), &cfd_mesh);
        LAB_CHECK(inspection.valid && inspection.has_pressure_field && inspection.has_velocity_field);
        LAB_CHECK(inspection.n_polyhedron_cells > 0 && inspection.max_cell_volume_rel_diff < 1e-5);
        const auto file_size = std::filesystem::file_size(path);
        field.cell_p_pa.pop_back();
        LAB_CHECK(!lab::export_conformal_rans_vtu(cfd_mesh, field, path, identity));
        LAB_CHECK(!lab::export_conformal_cfd_mesh_vtu(cfd_mesh, path.string(), &field.cell_p_pa, &field.cell_vel_m_s));
        LAB_CHECK(std::filesystem::file_size(path) == file_size);
        std::filesystem::remove(path);
    }

    // An oblique plate bisects a background brick while the farfield remains connected.
    {
        std::vector<std::array<float, 3>> plate;
        for (const float z : {-0.11f, 0.63f}) {
            for (const auto &sd : std::array<std::array<float, 2>, 4>{{
                    {0.4f, -0.8f}, {0.6f, -0.8f}, {0.6f, 0.8f}, {0.4f, 0.8f}}}) {
                plate.push_back({(sd[0] - sd[1]) / 2, (sd[0] + sd[1]) / 2, z});
            }
        }
        lab::CutCellMeshConfig config;
        config.nx = config.ny = config.nz = 8;
        config.cluster_to_body = false;
        config.use_custom_bounds = true;
        config.dom_min_m = {-0.5, -0.5, -0.5};
        config.dom_max_m = {1.5, 1.5, 1.5};
        const auto structured = lab::build_cutcell_cfd_mesh(plate, indices, fids, config);
        LAB_CHECK(!structured.valid && structured.split_cell_fragments_detected > 0);
        LAB_CHECK(structured.split_bricks_partitioned == 0);
        config.reject_split_cell_fragments = false;
        const auto split = lab::build_cutcell_cfd_mesh(plate, indices, fids, config);
        std::cout << "split plate mesh detail=" << split.status_detail
                  << " detected=" << split.split_cell_fragments_detected
                  << " partitioned=" << split.split_bricks_partitioned << '\n';
        LAB_CHECK(split.valid && split.connectivity_valid && split.fluid_region_count == 1);
        LAB_CHECK(split.split_bricks_partitioned == structured.split_cell_fragments_detected);
        const std::array<int, 3> brick{2, 3, 3};
        std::vector<int> pockets;
        for (std::size_t i = 0; i < split.cell_grid_ijk.size(); ++i)
            if (split.cell_grid_ijk[i] == brick) pockets.push_back(static_cast<int>(i));
        LAB_CHECK(pockets.size() == 2);
        for (const int cell_id : pockets) {
            const auto &cell = split.cells[cell_id];
            LAB_CHECK(std::abs(cell.volume_m3 - 0.0028125) < 1e-8);
            LAB_CHECK(std::abs(cell.centroid_m[2] - 0.375) < 1e-8);
            for (const int face_id : cell.face_indices) {
                const auto &face = split.faces[face_id];
                LAB_CHECK(!(face.owner == pockets.front() && face.neighbor == pockets.back()));
                LAB_CHECK(!(face.owner == pockets.back() && face.neighbor == pockets.front()));
            }
        }
        LAB_CHECK(std::abs(split.represented_solid_volume_m3 - structured.represented_solid_volume_m3) < 1e-10);
    }

    // A closed cell at rest has no advective mass flux. A uniform mass
    // source must integrate over its physical volume even below 1e-12 m^3.
    {
        constexpr double side_m = 5e-5;
        constexpr double volume_m3 = side_m * side_m * side_m;
        constexpr double source_kg_m3_s = 2.0;
        lab::ConformalCfdMesh closed_cell;
        closed_cell.valid = closed_cell.watertight_sealed = true;
        auto &cell = closed_cell.cells.emplace_back();
        cell.volume_m3 = volume_m3;
        for (int axis = 0; axis < 3; ++axis) {
            for (const double sign : {-1.0, 1.0}) {
                cell.face_indices.push_back(static_cast<int>(closed_cell.faces.size()));
                auto &face = closed_cell.faces.emplace_back();
                face.owner = 0;
                face.patch = lab::PolyPatchType::Symmetry;
                face.centroid_m[axis] = sign * side_m / 2.0;
                face.area_m2 = side_m * side_m;
                face.normal_area_m2[axis] = sign * face.area_m2;
            }
        }
        lab::UnstructuredCompRansConfig cfg;
        cfg.mach_freestream = 0.0;
        cfg.max_iters = 1;
        cfg.unsteady_global_dt = true;
        cfg.fixed_dt_s = 1e-8;
        cfg.inviscid_euler_only = true;
        cfg.second_order_muscl = false;
        cfg.implicit_block_jacobi = false;
        cfg.mms_source_cb = [](const std::array<double, 3> &) {
            return std::array<double, 5>{source_kg_m3_s, 0.0, 0.0, 0.0, 0.0};
        };
        for (const auto solver : {lab::RansLinearSolver::PointImplicit, lab::RansLinearSolver::BlockLusgs}) {
            cfg.linear_solver = solver;
            const auto result = lab::solve_unstructured_compressible_rans(closed_cell, {}, {}, cfg);
            LAB_CHECK(result.valid && result.cell_rho_kg_m3.size() == 1);
            LAB_CHECK(result.convergence_history.size() == 1);
            const double integrated_source = source_kg_m3_s * volume_m3;
            LAB_CHECK(std::abs(result.convergence_history.front().raw_mass_res - integrated_source) < 1e-22);
            const double initial_rho = cfg.static_pressure_pa / (287.058 * cfg.static_temp_k);
            LAB_CHECK(std::abs(result.cell_rho_kg_m3.front() - initial_rho - source_kg_m3_s * cfg.fixed_dt_s) < 1e-13);
        }
    }

    // 2. Arbitrary-mesh 3D FVM Combustion, Cell-Advected DPM Spray, Permeable FW-H & Zero-Disk In-Situ
    const auto tfm3 = lab::solve_tfm_combustion_flame_3d(cfd_mesh, 0.85, 620.0);
    LAB_CHECK(tfm3.valid && tfm3.fvm_cells == static_cast<int>(cfd_mesh.cells.size()) && tfm3.peak_flame_temp_k > 1700.0);
    const auto dpm3 = lab::solve_lagrangian_dpm_spray_3d(cfd_mesh, cfd_sol.cell_vel_m_s, 64, 60.0, 780.0);
    LAB_CHECK(dpm3.valid && dpm3.mass_conserved && dpm3.final_mean_diam_um < 60.0);
    const auto fwh3 = lab::solve_fwh_acoustic_propagation_3d(verts, indices, 4800.0, 2, 18.0, {0.0, 0.0, 15.0});
    LAB_CHECK(fwh3.valid && fwh3.surface_tris_integrated == 12 && fwh3.oaspl_dba > 20.0);
    const auto ins3 = lab::run_insitu_filter_pipeline_3d(cfd_mesh, cfd_sol.cell_p_pa, cfd_sol.cell_vel_m_s);
    LAB_CHECK(ins3.valid && ins3.zero_disk_io_ok && ins3.voxels == cfd_sol.n_cells);

    // 3. Conformal H8 solid FEA mesher + face-picked SPC/Load sparse AMG-PCG solve + 3D Craig-Bampton CMS
    const auto fea_mesh = lab::generate_conformal_solid_fea_mesh(verts, indices, fids, 8, 2, 2);
    LAB_CHECK(fea_mesh.valid && fea_mesh.min_jacobian > 0.0 && !fea_mesh.quad_faces.empty());
    LAB_CHECK(!fea_mesh.face_id_to_nodes.at(4).empty());
    const auto fea_sol = lab::solve_fea_on_conformal_mesh(fea_mesh, {4}, {5}, {0.0, 0.0, 180.0}, 70.0e9, 0.33);
    LAB_CHECK(fea_sol.valid && fea_sol.converged && fea_sol.max_disp_mm > 0.05 && fea_sol.peak_von_mises_mpa > 1.0);
    LAB_CHECK(fea_sol.quad_vm_mpa.size() == fea_mesh.quad_faces.size());

    const auto cms3 = lab::solve_craig_bampton_cms_3d(fea_mesh, {});
    LAB_CHECK(cms3.valid && cms3.reduced_accurate && cms3.cms_rel_error_pct < 1.0);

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
    LAB_CHECK(deck_bdf.valid && deck_bdf.format == "BDF" && deck_bdf.tet_elements.size() == 2);
    const auto deck_bdf_sol = lab::solve_external_fea_deck(deck_bdf);
    LAB_CHECK(deck_bdf_sol.valid && deck_bdf_sol.max_disp_mm > 0.0);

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
    LAB_CHECK(deck_inp.valid && deck_inp.format == "INP" && deck_inp.hex_elements.size() == 1);
    const auto deck_inp_sol = lab::solve_external_fea_deck(deck_inp);
    LAB_CHECK(deck_inp_sol.valid && deck_inp_sol.max_disp_mm > 0.0);

    // 5. Arbitrary-Mesh CAD NX Convergent Synchronous Edit, Class-A Bezier Sculpt, and Bounds PMI
    const auto conv_m = lab::solve_convergent_synchronous_edit_on_mesh(verts, indices, fids, 1, 5.0);
    LAB_CHECK(conv_m.valid && conv_m.edited_volume_cm3 > conv_m.base_volume_cm3);
    const auto sc_m = lab::sculpt_class_a_bezier_surface_on_mesh(verts, indices, fids, 1, 6.0);
    LAB_CHECK(sc_m.valid && sc_m.micron_tolerance_ok);
    const auto pmi_m = lab::convert_2d_drawing_to_3d_pmi_and_fai_from_bounds({0.0, -0.04, -0.015}, {0.34, 0.04, 0.018}, 2, 6);
    LAB_CHECK(pmi_m.valid && pmi_m.total_characteristics == 5);

    // 6. Negative & Fail-Closed Solver Verification Gates
    {
        lab::UnstructuredCompRansConfig nan_cfg;
        nan_cfg.mach_freestream = std::numeric_limits<double>::quiet_NaN();
        const auto nan_rans = lab::solve_unstructured_compressible_rans(cfd_mesh, verts, indices, nan_cfg);
        LAB_CHECK(!nan_rans.valid && !nan_rans.converged && nan_rans.nonfinite_detected &&
                  nan_rans.termination_reason == "INVALID_INPUT");

        lab::UnstructuredCompRansConfig cancel_cfg;
        cancel_cfg.max_iters = 20;
        cancel_cfg.progress_cb = [](const lab::LiveRansProgress &p) { return p.iter < 2; };
        const auto cancel_rans = lab::solve_unstructured_compressible_rans(cfd_mesh, verts, indices, cancel_cfg);
        LAB_CHECK(cancel_rans.canceled_by_user && !cancel_rans.valid && !cancel_rans.converged &&
                  cancel_rans.termination_reason == "CANCELLED");

        lab::ViscousCfdConfig bad_vcfg;
        bad_vcfg.air_density_kg_m3 = -1.0;
        const auto bad_v = lab::solve_viscous_3d_cfd(verts, indices, bad_vcfg);
        LAB_CHECK(!bad_v.valid && !bad_v.converged && bad_v.termination_reason == "INVALID_INPUT");

        const auto bad_fea_bc = lab::solve_fea_on_conformal_mesh(fea_mesh, {999999}, {5}, {0.0, 0.0, 100.0});
        LAB_CHECK(!bad_fea_bc.valid && !bad_fea_bc.converged &&
                  bad_fea_bc.termination_reason == "UNMATCHED_OR_UNDERCONSTRAINED_BC_FACE_IDS");

        auto free_deck = deck_bdf;
        free_deck.spc_fixed_nodes.clear();
        const auto free_sol = lab::solve_external_fea_deck(free_deck);
        LAB_CHECK(!free_sol.valid && !free_sol.converged && free_sol.fixed_dofs == 0 &&
                  free_sol.termination_reason == "UNCONSTRAINED_RIGID_BODY");

        lab::NonlinearFeaConfig nl_unconstrained;
        nl_unconstrained.enforce_default_root_y_mid_bc = false;
        nl_unconstrained.nx = 3; nl_unconstrained.ny = 4; nl_unconstrained.nz = 2;
        const auto nl_free = lab::solve_nonlinear_fea_and_composites(verts, indices, nl_unconstrained);
        LAB_CHECK(!nl_free.valid && !nl_free.converged && nl_free.termination_reason == "UNCONSTRAINED_RIGID_BODY");

        lab::NonlinearFeaConfig nl_zero_lift;
        nl_zero_lift.mode = lab::NonlinearFeaMode::TotalLagrangianElastic;
        nl_zero_lift.nx = 3; nl_zero_lift.ny = 4; nl_zero_lift.nz = 2;
        nl_zero_lift.aero_lift_n = 0.0;
        nl_zero_lift.load_factor_g = 1.0;
        const auto nl_ok = lab::solve_nonlinear_fea_and_composites(verts, indices, nl_zero_lift);
        LAB_CHECK(nl_ok.valid && nl_ok.inverted_elements == 0 && nl_ok.min_jacobian > 0.0 &&
                  nl_ok.used_default_root_fixture);
    }

    std::cout << "[PASS] Arbitrary-3D Conformal Mesher, 3D FVM/DPM/FW-H, Sparse 3D FEA/CMS, and .bdf/.inp Deck Solvers passed.\n";
    return 0;
}
