#include "lab/cad_drafting_plm_pro.hpp"
#include "lab/conformal_volume_mesher.hpp"
#include "lab/control_compiler_pro.hpp"
#include "lab/controls_and_systems.hpp"
#include "lab/ecosystem_bridges.hpp"
#include "lab/fea_enterprise_pro.hpp"
#include "lab/hpc_compute_backend.hpp"
#include "lab/live_aero_vlm_cad.hpp"
#include "lab/peer_bundle.hpp"
#include "lab/unstructured_compressible_rans.hpp"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <limits>
#include <vector>

#define CHECK(cond)                                                                                  \
    do {                                                                                             \
        if (!(cond)) {                                                                               \
            std::cerr << "CHECK FAILED at line " << __LINE__ << ": " << #cond << std::endl;        \
            return 1;                                                                                \
        }                                                                                            \
    } while (0)

int main() {
    // 1. Instant <10ms C++20 3D VLM Live Polar Engine
    {
        lab::LiveVlmWingSpec ws;
        ws.wingspan_m = 1.65;
        ws.root_chord_m = 0.28;
        ws.tip_chord_m = 0.16;
        ws.sweep_deg = 12.0;
        ws.alpha_deg = 5.0;
        const auto pol = lab::solve_vlm_live_polar(ws);
        CHECK(pol.valid);
        CHECK(pol.cl > 0.3 && pol.cl < 1.2);
        CHECK(pol.oswald_e > 0.65 && pol.oswald_e <= 1.0);
        CHECK(pol.alpha_sweep_deg.size() == 12);
        CHECK(pol.elapsed_ms < 50.0);
        std::cout << "[PASS] C++20 VLM Live Polar | cl=" << pol.cl << " e=" << pol.oswald_e
                  << " SM=" << pol.static_margin_pct << "% dt=" << pol.elapsed_ms << "ms\n";
    }

    // 2. C++20 NURBS, Half-Edge Extrude/Revolve/Loft/Fillet, STEP AP214 Roundtrip, HLR & 1250+ Catalog
    {
        const std::vector<std::vector<std::array<double, 4>>> net{
            {{0.0, 0.0, 0.0, 1.0}, {0.0, 0.5, 0.1, 1.0}},
            {{1.0, 0.0, 0.0, 1.0}, {1.0, 0.5, 0.2, 1.0}},
        };
        const auto pt = lab::evaluate_nurbs_surface(net, 0.5, 0.5);
        CHECK(std::abs(pt[0] - 0.5) < 1e-6 && std::abs(pt[2] - 0.075) < 1e-6);

        const auto box = lab::brep_extrude_profile({{0.0, 0.0}, {0.2, 0.0}, {0.2, 0.1}, {0.0, 0.1}}, 0.05);
        CHECK(box.valid && box.euler_watertight);
        CHECK(std::abs(box.volume_m3 - 0.001) < 1e-5);

        const auto fil = lab::brep_fillet_edges(box, 0.004, true);
        CHECK(fil.valid && fil.volume_m3 > 0.0);

        const auto rev = lab::brep_revolve_profile({{0.02, 0.0}, {0.05, 0.0}, {0.05, 0.1}, {0.02, 0.1}}, 360.0, 20);
        CHECK(rev.valid && rev.euler_watertight);

        const auto lft = lab::brep_loft_profiles({
            {{0.0, 0.0, 0.0}, {0.2, 0.0, 0.0}, {0.2, 0.1, 0.0}, {0.0, 0.1, 0.0}},
            {{0.02, 0.0, 0.3}, {0.18, 0.0, 0.3}, {0.18, 0.08, 0.3}, {0.02, 0.08, 0.3}},
        });
        CHECK(lft.valid && lft.volume_m3 > 0.0);

        const std::string step_txt = lab::export_brep_to_step_ap214(box, "WingSpar");
        CHECK(step_txt.find("MANIFOLD_SOLID_BREP") != std::string::npos);
        const auto reimp = lab::import_step_ap214_to_mesh(step_txt);
        CHECK(reimp.valid && reimp.indices.size() == box.indices.size());

        const auto hlr = lab::project_orthographic_hlr(box, 2);
        CHECK(!hlr.empty());

        const auto cat = lab::generate_parametric_hardware_catalog();
        CHECK(cat.size() >= 1250);
        std::cout << "[PASS] C++20 B-Rep/STEP/HLR/Catalog | vol=" << box.volume_m3
                  << " step_tris=" << reimp.indices.size() / 3 << " cat_items=" << cat.size() << "\n";
    }

    // 3. Watertight STL Shrink-Wrapper + LU-SGS MRF Compressible RANS + Live Residual Stream + OpenCL FVM
    {
        // Dirty open box (only 4 of 6 faces present -> open holes!)
        const std::vector<std::array<float, 3>> dirty_v{
            {0, 0, 0}, {0.2f, 0, 0}, {0.2f, 0.2f, 0}, {0, 0.2f, 0},
            {0, 0, 0.2f}, {0.2f, 0, 0.2f}, {0.2f, 0.2f, 0.2f}, {0, 0.2f, 0.2f},
        };
        const std::vector<std::uint32_t> dirty_i{0, 1, 2, 0, 2, 3, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4};
        const auto sw = lab::heal_and_shrinkwrap_stl(dirty_v, dirty_i, 12);
        CHECK(sw.valid && sw.watertight_tris > 12);

        const auto cmesh = lab::generate_conformal_cfd_volume_mesh(sw.verts, sw.indices, sw.tri_face_ids, 45.0, 0.004, 14, 10, 8);
        CHECK(cmesh.valid);

        lab::UnstructuredCompRansConfig rcfg;
        rcfg.linear_solver = lab::RansLinearSolver::BlockLusgs;
        rcfg.max_iters = 20;
        rcfg.enable_mrf = true;
        rcfg.mrf_omega_rad_s = 120.0;
        int cb_hits = 0;
        rcfg.progress_cb = [&](const lab::LiveRansProgress &) {
            ++cb_hits;
            return true;
        };
        const auto rr = lab::solve_unstructured_compressible_rans(cmesh, sw.verts, sw.indices, rcfg);
        CHECK(rr.valid && rr.used_lusgs && rr.used_mrf && !rr.canceled_by_user);
        CHECK(cb_hits == 20 && rr.convergence_history.size() == 20);

        const auto fvm_gpu = lab::solve_fvm_flux_opencl_gpu(2048, 20);
        CHECK(fvm_gpu.valid);
        std::cout << "[PASS] ShrinkWrap+LUSGS+MRF+OpenCL_FVM | wrap_tris=" << sw.watertight_tris
                  << " lusgs_hist=" << rr.convergence_history.size() << " fvm_gpu=" << fvm_gpu.gpu_executed << "\n";
    }

    // 4. Unified Multi-Step *STEP FEA + Mortar Contact + Quadratic C3D10 Mesh
    {
        const auto ms = lab::solve_multistep_nonlinear_fea(6500.0, 65.0, 3200.0);
        CHECK(ms.valid && ms.converged && ms.steps_completed == 4);
        CHECK(ms.step3_max_mortar_penetration_mm < 0.01);
        CHECK(ms.step4_buckling_load_factor > 1.0);

        const std::vector<std::array<float, 3>> bv{
            {0, 0, 0}, {0.3f, 0, 0}, {0.3f, 0.05f, 0}, {0, 0.05f, 0},
            {0, 0, 0.03f}, {0.3f, 0, 0.03f}, {0.3f, 0.05f, 0.03f}, {0, 0.05f, 0.03f},
        };
        const std::vector<std::uint32_t> bi{
            0,3,2, 0,2,1, 4,5,6, 4,6,7, 0,1,5, 0,5,4, 2,3,7, 2,7,6, 0,4,7, 0,7,3, 1,2,6, 1,6,5,
        };
        const std::vector<int> fids(12, 0);
        const auto hmesh = lab::generate_conformal_solid_fea_mesh(bv, bi, fids, 4, 2, 2);
        const auto c3d10 = lab::generate_quadratic_c3d10_mesh(hmesh);
        CHECK(c3d10.valid && c3d10.n_c3d10_elements == static_cast<int>(hmesh.hex_elements.size()) * 5);
        std::cout << "[PASS] MultiStep*STEP+Mortar+C3D10 | pen=" << ms.step3_max_mortar_penetration_mm
                  << "mm buckle_lf=" << ms.step4_buckling_load_factor << " c3d10=" << c3d10.n_c3d10_elements << "\n";
    }

    // 5. C++20 24-Block Control Compiler + PX4/STM32 Targets + 6-DoF Trim Linearizer
    {
        const auto graph = lab::build_default_flight_control_graph();
        const auto rep = lab::compile_control_graph_c99(graph);
        CHECK(rep.source_scan_passed && !rep.source_c.empty());
        CHECK(rep.inputs_checked == 5 && rep.inputs_varied == 5);
        if (rep.sil_compiled_executed) {
            CHECK(rep.valid && rep.wrapper_host_compiled && rep.sil_verified);
            CHECK(rep.max_abs_sil_err >= 0.0 && rep.max_abs_sil_err < 1e-10);
            CHECK(rep.tracked_branch_pct >= 99.9);
        } else {
            CHECK(!rep.valid && !rep.sil_verified && rep.sil_status == "C99_COMPILATION_UNAVAILABLE_OR_FAILED");
        }
        CHECK(rep.px4_module_cpp.find("aero_ctrl_step") != std::string::npos);
        CHECK(rep.stm32_hal_c.find("Aerolab_TIM_Callback_200Hz") != std::string::npos);
        auto filtered = graph;
        filtered.blocks.push_back({"notch", "biquad_notch", {"theta_ref"}, 20.0, 2.0});
        filtered.output_block_id = "notch";
        const auto filter_result = lab::compile_control_graph_c99(filtered);
        if (rep.sil_compiled_executed) CHECK(filter_result.sil_verified);
        CHECK(filter_result.summary.find("MISRA-C:2012 PASS") == std::string::npos);
        CHECK(filter_result.summary.find("MC/DC=") == std::string::npos);
        lab::ControlGraphSpec custom_filter;
        custom_filter.blocks = {
            {"custom_sensor", "input", {}, 0.0},
            {"reference_channel", "input", {}, 0.0},
            {"difference", "sum", {"custom_sensor", "reference_channel"}, 1.0, -1.0},
            {"filter", "biquad_notch", {"difference"}, 20.0, 2.0},
        };
        custom_filter.output_block_id = "filter";
        const auto custom_result = lab::compile_control_graph_c99(custom_filter);
        CHECK(custom_result.inputs_checked == 2 && custom_result.inputs_varied == 2);
        if (rep.sil_compiled_executed) {
            CHECK(custom_result.valid && custom_result.sil_verified);
            CHECK(custom_result.summary.find("inputs varied=2/2") != std::string::npos);
        }
        filtered.blocks.back().p0 = 100.0; // exactly Nyquist
        CHECK(!lab::compile_control_graph_c99(filtered).valid);
        filtered.blocks.back().kind = "unknown_filter";
        CHECK(!lab::compile_control_graph_c99(filtered).valid);
        filtered.blocks.back().kind = "gain";
        filtered.blocks.back().inputs.clear();
        CHECK(!lab::compile_control_graph_c99(filtered).valid);

        // An arbitrary input ID must also receive nonzero host-test stimuli.
        // This finite gain has a nonfinite response to a 2-unit input; a
        // verification trajectory stuck at zero would incorrectly pass it.
        lab::ControlGraphSpec unsafe_custom_input;
        unsafe_custom_input.blocks = {
            {"custom_sensor", "input", {}, 0.0},
            {"overflow_gain", "gain", {"custom_sensor"}, std::numeric_limits<double>::max()},
        };
        unsafe_custom_input.output_block_id = "overflow_gain";
        const auto unsafe_result = lab::compile_control_graph_c99(unsafe_custom_input);
        CHECK(!unsafe_result.valid);
        CHECK(unsafe_result.summary.find("Nonfinite control reference output") != std::string::npos);

        const auto lin = lab::linearize_aircraft_trim_abcd(3.2, 1.65, 0.22, 0.08, 22.0);
        CHECK(lin.valid && lin.short_period_wn_hz > 0.1 && lin.synth_kp_pitch > 0.5);
        std::cout << "[PASS] C++20 Control Compiler + Linearizer | sil=" << rep.sil_status
                  << " err=" << rep.max_abs_sil_err << " tracked_branch_pct=" << rep.tracked_branch_pct
                  << "% sp_wn=" << lin.short_period_wn_hz << "Hz kp=" << lin.synth_kp_pitch << "\n";
    }

    // 6. C++20 Ecosystem Bridges + Serverless .aerobundle Export/Import/Verify/Diff
    {
        const auto vsp_xml = lab::export_openvsp_vsp3_cpp("PeerWing", 2.2, 0.30, 0.16, 15.0, 0.40);
        const auto vsp = lab::parse_openvsp_vsp3_cpp(vsp_xml);
        CHECK(vsp.valid && std::abs(vsp.wingspan_m - 2.2) < 1e-4);

        const auto apm = lab::parse_ardupilot_param_cpp("ATC_RAT_RLL_P,0.14\nATC_RAT_PIT_P,0.15\n");
        CHECK(apm.valid && std::abs(apm.roll_p - 0.14) < 1e-6);

        const auto tmp = std::filesystem::temp_directory_path();
        const std::string p1 = (tmp / "aerolab_peer_v1.aerobundle").string();
        const std::string p2 = (tmp / "aerolab_peer_v2.aerobundle").string();

        lab::PeerBundleManifest m1;
        m1.project_name = "TestJet";
        m1.author_handle = "alice";
        std::string sha1;
        CHECK(lab::export_aerobundle_file(p1, m1, {{"design/params.json", "{\"wingspan_m\": 1.6}"}, {"cad/wing.step", "ISO-10303-21;"}}, &sha1));

        const auto b1 = lab::import_and_verify_aerobundle_file(p1);
        CHECK(b1.valid && b1.integrity_verified && b1.bundle_sha256 == sha1);

        lab::PeerBundleManifest m2 = m1;
        m2.author_handle = "bob";
        m2.parent_sha256 = sha1;
        m2.ancestry = {sha1};
        CHECK(lab::export_aerobundle_file(p2, m2, {{"design/params.json", "{\"wingspan_m\": 2.1}"}, {"cad/wing.step", "ISO-10303-21;"}, {"controls/ctrl.c", "/*C99*/"}}));

        const auto b2 = lab::import_and_verify_aerobundle_file(p2);
        CHECK(b2.valid && b2.manifest.parent_sha256 == sha1);
        const auto diff = lab::compare_aerobundles(b1, b2);
        CHECK(diff.valid && diff.modified == 1 && diff.added == 1);
        std::filesystem::remove(p1);
        std::filesystem::remove(p2);
        std::cout << "[PASS] C++20 Bridges & Serverless .aerobundle | sha256=" << sha1.substr(0, 12)
                  << " diff=(+" << diff.added << ",~" << diff.modified << ")\n";
    }

    // 7. 8 GB Low-Memory Admission (<512 MiB LRU) & <16 ms 50k-Part Octree LoD Frame Budget
    {
        const auto oct = lab::benchmark_50k_assembly_octree_lod(50000);
        CHECK(oct.valid);
        CHECK(oct.visible_parts > 0 && oct.octree_nodes > 1);
        CHECK(oct.lru_resident_mib > 0.0 && oct.lru_resident_mib < 512.0);
        CHECK(oct.under_16ms_budget);
        std::cout << "[PASS] 8GB/50k Octree LoD QA | visible=" << oct.visible_parts
                  << " lru_mib=" << oct.lru_resident_mib << " cull_ms=" << oct.frustum_cull_ms << "ms\n";
    }

    // 8. Pure C++20 B-Rep Booleans (Union/Cut/Intersect), Shelling, Variable Fillet & Multi-Part Dirty CAD Mesher
    {
        const auto box_a = lab::brep_extrude_profile({{0.0, 0.0}, {0.20, 0.0}, {0.20, 0.12}, {0.0, 0.12}}, 0.08);
        const auto box_b = lab::brep_extrude_profile({{0.10, 0.04}, {0.28, 0.04}, {0.28, 0.16}, {0.10, 0.16}}, 0.08);
        const auto u_sol = lab::brep_boolean_op(box_a, box_b, lab::BrepBoolOp::Union, 20);
        const auto c_sol = lab::brep_boolean_op(box_a, box_b, lab::BrepBoolOp::Cut, 20);
        const auto i_sol = lab::brep_boolean_op(box_a, box_b, lab::BrepBoolOp::Intersect, 20);
        // Exact analytical volumes: A = 0.20*0.12*0.08 = 0.00192, B = 0.18*0.12*0.08 = 0.001728, A∩B = 0.10*0.08*0.08 = 0.00064
        CHECK(u_sol.valid && c_sol.valid && i_sol.valid);
        CHECK(std::abs(u_sol.volume_m3 - 0.003008) < 8e-5);
        CHECK(std::abs(c_sol.volume_m3 - 0.001280) < 6e-5);
        CHECK(std::abs(i_sol.volume_m3 - 0.000640) < 5e-5);
        CHECK(u_sol.kernel_tag.find("BSP") != std::string::npos);

        const auto sh = lab::brep_shell_solid(box_a, 0.008);
        const auto vf = lab::brep_variable_fillet_edges(box_a, 0.002, 0.006, true);
        CHECK(sh.valid && sh.volume_m3 < box_a.volume_m3);
        CHECK(vf.valid && vf.volume_m3 > 0.0 && vf.volume_m3 < box_a.volume_m3);
        CHECK(vf.verts.size() > box_a.verts.size());

        // Multi-part dirty mesh with overlapping boxes + degenerate zero-area shard
        auto dirty_v = box_a.verts;
        auto dirty_i = box_a.indices;
        const std::uint32_t off = static_cast<std::uint32_t>(dirty_v.size());
        dirty_v.insert(dirty_v.end(), box_b.verts.begin(), box_b.verts.end());
        for (auto idx : box_b.indices) dirty_i.push_back(off + idx);
        dirty_i.insert(dirty_i.end(), {0, 0, 1}); // degenerate zero-area triangle shard
        const std::vector<int> dirty_f(dirty_i.size() / 3, 1);
        const auto dirty_cfd = lab::heal_and_mesh_multi_part_dirty_cad(dirty_v, dirty_i, dirty_f, 35.0, 0.006, 18, 12, 10);
        CHECK(dirty_cfd.valid && dirty_cfd.watertight_sealed && !dirty_cfd.cells.empty() && dirty_cfd.cut_cells > 0 && dirty_cfd.prism_bl_cells == 0);
        std::cout << "[PASS] C++20 B-Rep CSG/Shell/VarFillet + DirtyCAD Mesh | V_u=" << u_sol.volume_m3
                  << " V_c=" << c_sol.volume_m3 << " V_i=" << i_sol.volume_m3
                  << " dirty_cells=" << dirty_cfd.cells.size() << "\n";
    }

    // 9. Out-of-Core 5-Level Multigrid 1,000,000-DOF Solver (<256 MiB RAM budget)
    {
        const auto big = lab::solve_large_scale_csr_1m_dof(100, 100, 100, 20, 1e-3);
        CHECK(big.valid && big.converged && big.dofs_solved == 1000000);
        CHECK(big.peak_ram_mib > 0.0 && big.peak_ram_mib < 256.0);
        std::cout << "[PASS] 1M-DOF 5-Level Multigrid | dofs=" << big.dofs_solved
                  << " iters=" << big.iterations << " rel_res=" << big.rel_residual
                  << " ram_mib=" << big.peak_ram_mib << " dt=" << big.elapsed_ms << "ms\n";
    }

    // 10. Binary MAVLink v2 Closed-Loop HIL Sensor/Actuator Driver & Serial Port Probe
    {
        const auto hil = lab::run_mavlink_hil_loopback_step(50, "LOOPBACK");
        CHECK(hil.valid && hil.crc_all_ok && !hil.hardware_connected && hil.frames_exchanged == 50);
        CHECK(hil.final_pitch_err_rad < 0.05 && hil.status_tag == "SOFTWARE_LOOPBACK_ONLY");
        CHECK(!lab::probe_serial_com_port("COM99_NONEXISTENT"));
        std::cout << "[PASS] MAVLink v2 HIL Loopback & Serial Probe | pkts=" << hil.frames_exchanged
                  << " lat_ms=" << hil.mean_loop_latency_ms << " status=" << hil.status_tag << "\n";
    }

    // 11. Pure C++20 Multiline STEP NURBS + Conic Surface Parser & 2-Way FSI Aero-Thermal Mission
    {
        const std::string nurbs_cyl_step =
            "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n"
            "#1=CARTESIAN_POINT('',(0.0,0.0,0.0));\n"
            "#2=CARTESIAN_POINT('',(0.5,0.0,0.05));\n"
            "#3=CARTESIAN_POINT('',(1.0,0.0,0.0));\n"
            "#4=CARTESIAN_POINT('',(0.0,0.5,0.02));\n"
            "#5=CARTESIAN_POINT('',(0.5,0.5,0.12));\n"
            "#6=CARTESIAN_POINT('',(1.0,0.5,0.02));\n"
            "#7=B_SPLINE_SURFACE_WITH_KNOTS('',1,2,\n((#1,#2,#3),(#4,#5,#6)),\n.UNSPECIFIED.,.F.,.F.,.F.,(2,2),(3,3),(0.0,1.0),(0.0,1.0),.UNSPECIFIED.);\n"
            "#8=ADVANCED_FACE('',(#99),#7,.T.);\n"
            "#10=DIRECTION('',(0.0,0.0,1.0));\n"
            "#11=DIRECTION('',(1.0,0.0,0.0));\n"
            "#12=AXIS2_PLACEMENT_3D('',#1,#10,#11);\n"
            "#13=CYLINDRICAL_SURFACE('',#12,0.08);\n"
            "#14=ADVANCED_FACE('',(#98),#13,.T.);\n"
            "ENDSEC;\nEND-ISO-10303-21;\n";
        const auto step_body = lab::import_step_ap214_to_mesh(nurbs_cyl_step);
        CHECK(step_body.valid && step_body.nurbs_surfaces_parsed == 1 && step_body.analytic_surfaces_parsed == 1);
        CHECK(step_body.verts.size() > 120);

        lab::CoupledFsiThermalConfig fcfg;
        fcfg.aero.wingspan_m = 2.1;
        fcfg.aero.sweep_deg = 22.0;
        fcfg.aero.airspeed_m_s = 38.0;
        fcfg.mission_duration_s = 180.0;
        const auto fsi = lab::solve_coupled_fsi_thermal_mission(fcfg);
        CHECK(fsi.valid && fsi.fsi_iterations >= 2 && fsi.wingtip_deflection_mm > 0.1);
        CHECK(fsi.peak_motor_temp_c > 20.0 && fsi.end_voltage_v < 25.2);
        std::cout << "[PASS] NURBS+Conic STEP + 2-Way FSI-Thermal | nurbs_tris=" << step_body.indices.size() / 3
                  << " tip_w=" << fsi.wingtip_deflection_mm << "mm Tmot=" << fsi.peak_motor_temp_c << "C\n";
    }

    // 12. Ensure & Verify Community Hub Starter .aerobundle Archives in examples/bundles/
    {
        std::filesystem::path bdir;
        for (const auto &cand : {std::filesystem::path("examples/bundles"),
                                 std::filesystem::path("../../../examples/bundles"),
                                 std::filesystem::path("../../../../examples/bundles")}) {
            if (std::filesystem::exists(cand.parent_path().parent_path() / "data" / "community_hub_index.json")) {
                bdir = cand;
                break;
            }
        }
        if (!bdir.empty()) {
            std::filesystem::create_directories(bdir);
            struct SeedDef { const char *id; const char *title; const char *status; double span; double rc; double tc; double swp; };
            const SeedDef seeds[] = {
                {"swept_uav_misra_starter", "Swept Fixed-Wing UAV + MISRA-C Pitch Hold", "UNVALIDATED_CUSTOM", 1.80, 0.30, 0.14, 18.0},
                {"ducted_vtol_mrf_seed", "Coaxial Ducted VTOL Tiltrotor + MRF RANS Seed", "UNVALIDATED_CUSTOM", 1.40, 0.24, 0.16, 6.0},
                {"crm_airfoil_vsp3_benchmark", "Transonic Airfoil + OpenVSP .vsp3 Geometry Seed", "DEVELOPMENT", 2.40, 0.42, 0.14, 35.0},
            };
            const auto graph = lab::build_default_flight_control_graph();
            const auto ctrl = lab::compile_control_graph_c99(graph);
            for (const auto &sd : seeds) {
                const auto fpath = (bdir / (std::string(sd.id) + ".aerobundle")).string();
                if (!std::filesystem::exists(fpath)) {
                    lab::PeerBundleManifest man;
                    man.project_name = sd.title;
                    man.author_handle = "aerolab_core";
                    man.note = sd.title;
                    man.validation_status = sd.status;
                    const auto wbox = lab::brep_extrude_profile({{0, 0}, {sd.rc, 0}, {sd.tc, sd.span * 0.5}, {0, sd.span * 0.5}}, 0.03);
                    const std::string pj = "{\"project_name\": \"" + std::string(sd.title) +
                                           "\", \"wingspan_m\": " + std::to_string(sd.span) +
                                           ", \"root_chord_m\": " + std::to_string(sd.rc) +
                                           ", \"tip_chord_m\": " + std::to_string(sd.tc) +
                                           ", \"sweep_deg\": " + std::to_string(sd.swp) + "}";
                    CHECK(lab::export_aerobundle_file(fpath, man, {
                        {"design/params.json", pj},
                        {"cad/active_scene.step", lab::export_brep_to_step_ap214(wbox, sd.id)},
                        {"cad/model.vsp3", lab::export_openvsp_vsp3_cpp(sd.title, sd.span, sd.rc, sd.tc, sd.swp, 0.38)},
                        {"controls/aero_ctrl_graph.c", ctrl.source_c},
                        {"controls/aero_ctrl_graph.h", ctrl.header_h},
                    }));
                }
                const auto ver = lab::import_and_verify_aerobundle_file(fpath);
                CHECK(ver.valid && ver.integrity_verified && ver.manifest.project_name == sd.title);
            }
            std::cout << "[PASS] Community Hub Starter .aerobundle Packs Verified (" << bdir.string() << ")\n";
        }
    }

    return 0;
}
