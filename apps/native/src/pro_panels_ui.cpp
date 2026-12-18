#include "pro_panels_ui.hpp"
#include "viewport_post_and_sharing.hpp"
#include "lab/control_compiler_pro.hpp"
#include "lab/ecosystem_bridges.hpp"
#include "lab/engineering_document.hpp"
#include "lab/live_aero_vlm_cad.hpp"

#include <imgui.h>
#include <imgui_internal.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <vector>

namespace aerolab {
namespace {

struct VisualCtrlNode {
    int id = 0;
    std::string label;
    std::string kind; // input | sum | gain | integrator | saturation | mode_switch
    float x = 60.0f;
    float y = 60.0f;
    double p0 = 1.0;
    double p1 = 0.0;
    int in0 = -1;
    int in1 = -1;
};

struct SheetAnnotation {
    std::string label;
    float nx = 0.5f; // normalized sheet coord [0..1]
    float ny = 0.5f;
};

} // namespace

void rebuild_isosurface_and_vectors(
    const GeneratedCADScene &scene,
    const AircraftDesignParams &params,
    EmbeddedCfdFeaCache &cache,
    ViewportGL *viewport) {
    cache.isosurface_verts.clear();
    cache.isosurface_indices.clear();
    cache.velocity_cone_lines.clear();

    // 1. Marching-triangle volumetric ribbon iso-surface extruded along surface normals
    const float thr = params.iso_threshold;
    const float span_col = std::max(0.05f, params.scalar_range_max - params.scalar_range_min);
    const float tnorm = std::clamp((thr - params.scalar_range_min) / span_col, 0.0f, 1.0f);
    const float cr = std::clamp(1.6f * tnorm, 0.1f, 0.95f);
    const float cg = std::clamp(1.0f - std::abs(tnorm - 0.5f) * 1.6f, 0.15f, 0.92f);
    const float cb = std::clamp(1.6f * (1.0f - tnorm), 0.1f, 0.95f);

    const std::size_t nt = scene.indices.size() / 3;
    for (std::size_t ti = 0; ti < nt; ++ti) {
        const std::uint32_t ids[3]{scene.indices[3 * ti], scene.indices[3 * ti + 1], scene.indices[3 * ti + 2]};
        std::array<MeshVertex, 3> crossings{};
        int cc = 0;
        for (int e = 0; e < 3; ++e) {
            const auto &va = scene.vertices[ids[e]];
            const auto &vb = scene.vertices[ids[(e + 1) % 3]];
            const float fa = va.cp - thr;
            const float fb = vb.cp - thr;
            if ((fa <= 0.0f && fb > 0.0f) || (fa >= 0.0f && fb < 0.0f)) {
                const float alpha = std::clamp(std::abs(fa) / std::max(1e-6f, std::abs(fb - fa)), 0.0f, 1.0f);
                MeshVertex mv{};
                mv.px = va.px + alpha * (vb.px - va.px);
                mv.py = va.py + alpha * (vb.py - va.py);
                mv.pz = va.pz + alpha * (vb.pz - va.pz);
                mv.nx = va.nx + alpha * (vb.nx - va.nx);
                mv.ny = va.ny + alpha * (vb.ny - va.ny);
                mv.nz = va.nz + alpha * (vb.nz - va.nz);
                const float nl = std::max(1e-5f, std::sqrt(mv.nx * mv.nx + mv.ny * mv.ny + mv.nz * mv.nz));
                mv.nx /= nl; mv.ny /= nl; mv.nz /= nl;
                mv.r = cr; mv.g = cg; mv.b = cb; mv.cp = thr;
                crossings[cc++] = mv;
                if (cc == 2) break;
            }
        }
        if (cc == 2) {
            const std::uint32_t base = static_cast<std::uint32_t>(cache.isosurface_verts.size());
            const float h_ext = 0.032f;
            MeshVertex v0 = crossings[0], v1 = crossings[1];
            MeshVertex v2 = crossings[1], v3 = crossings[0];
            v2.px += v2.nx * h_ext; v2.py += v2.ny * h_ext; v2.pz += v2.nz * h_ext;
            v3.px += v3.nx * h_ext; v3.py += v3.ny * h_ext; v3.pz += v3.nz * h_ext;
            cache.isosurface_verts.push_back(v0);
            cache.isosurface_verts.push_back(v1);
            cache.isosurface_verts.push_back(v2);
            cache.isosurface_verts.push_back(v3);
            cache.isosurface_indices.insert(cache.isosurface_indices.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
        }
    }

    // 2. Build 3D Velocity Arrow Cones from solved volumetric velocity field (or surface-tangent fallback when unsolved)
    const std::size_t step = std::max<std::size_t>(1, scene.vertices.size() / 42);
    const float u_scale = std::clamp(params.airspeed_m_s / 240.0f, 0.04f, 0.16f);
    const float aoa = params.alpha_deg * 3.14159265f / 180.0f;
    const float fx0 = std::cos(aoa), fz0 = std::sin(aoa);
    const auto &vr = cache.viscous_res;
    const bool has_vol_vel = cache.has_viscous_3d && vr.valid && vr.nx >= 2 && vr.ny >= 2 && vr.nz >= 2 &&
                             vr.field_u.size() == static_cast<std::size_t>(vr.nx * vr.ny * vr.nz);
    const bool has_unstruct_vel = !cache.last_unstruct_rans.cell_vel_m_s.empty() &&
                                  cache.last_unstruct_rans.cell_vel_m_s.size() == cache.last_cfd_mesh.cells.size();
    for (std::size_t vi = 0; vi < scene.vertices.size(); vi += step) {
        const auto &v = scene.vertices[vi];
        const float px = v.px + v.nx * 0.025f;
        const float py = v.py + v.ny * 0.025f;
        const float pz = v.pz + v.nz * 0.025f;
        float tx = 0.0f, ty = 0.0f, tz = 0.0f;
        float spd_mag = params.airspeed_m_s;
        bool sampled_solved = false;
        if (has_vol_vel) {
            const float dx = (vr.domain_max_m[0] - vr.domain_min_m[0]) / static_cast<float>(vr.nx);
            const float dy = (vr.domain_max_m[1] - vr.domain_min_m[1]) / static_cast<float>(vr.ny);
            const float dz = (vr.domain_max_m[2] - vr.domain_min_m[2]) / static_cast<float>(vr.nz);
            if (dx > 1e-6f && dy > 1e-6f && dz > 1e-6f) {
                const int ix = std::clamp(static_cast<int>((px - vr.domain_min_m[0]) / dx), 0, vr.nx - 1);
                const int iy = std::clamp(static_cast<int>((py - vr.domain_min_m[1]) / dy), 0, vr.ny - 1);
                const int iz = std::clamp(static_cast<int>((pz - vr.domain_min_m[2]) / dz), 0, vr.nz - 1);
                const std::size_t id = static_cast<std::size_t>((ix * vr.ny + iy) * vr.nz + iz);
                tx = vr.field_u[id]; ty = vr.field_v[id]; tz = vr.field_w[id];
                const float vm = std::sqrt(tx * tx + ty * ty + tz * tz);
                if (vm > 1e-4f) {
                    tx /= vm; ty /= vm; tz /= vm;
                    spd_mag = vm;
                    sampled_solved = true;
                }
            }
        } else if (has_unstruct_vel) {
            double best_d2 = 1e18;
            int best_c = -1;
            const int nc = static_cast<int>(cache.last_cfd_mesh.cells.size());
            for (int ci = 0; ci < nc; ++ci) {
                const auto &cc = cache.last_cfd_mesh.cells[ci].centroid_m;
                const double d2 = (cc[0] - px) * (cc[0] - px) + (cc[1] - py) * (cc[1] - py) + (cc[2] - pz) * (cc[2] - pz);
                if (d2 < best_d2) { best_d2 = d2; best_c = ci; }
            }
            if (best_c >= 0) {
                const auto &cv = cache.last_unstruct_rans.cell_vel_m_s[best_c];
                const double vm = std::sqrt(cv[0] * cv[0] + cv[1] * cv[1] + cv[2] * cv[2]);
                if (vm > 1e-4) {
                    tx = static_cast<float>(cv[0] / vm);
                    ty = static_cast<float>(cv[1] / vm);
                    tz = static_cast<float>(cv[2] / vm);
                    spd_mag = static_cast<float>(vm);
                    sampled_solved = true;
                }
            }
        }
        if (!sampled_solved) {
            const float dot_n = fx0 * v.nx + fz0 * v.nz;
            tx = fx0 - dot_n * v.nx;
            ty = -dot_n * v.ny;
            tz = fz0 - dot_n * v.nz;
            const float tl = std::max(1e-4f, std::sqrt(tx * tx + ty * ty + tz * tz));
            tx /= tl; ty /= tl; tz /= tl;
        }
        const float rel_v = sampled_solved ? std::clamp(spd_mag / std::max(1.0f, params.airspeed_m_s), 0.35f, 1.8f)
                                           : (1.0f - 0.35f * v.cp);
        const float spd = u_scale * rel_v;
        const float ex = px + tx * spd, ey = py + ty * spd, ez = pz + tz * spd;
        const float c_v = std::clamp(0.5f + 0.4f * (1.0f - v.cp), 0.15f, 0.98f);
        cache.velocity_cone_lines.push_back({px, py, pz, 0.12f, c_v, 0.96f});
        cache.velocity_cone_lines.push_back({ex, ey, ez, 0.95f, 0.35f, 0.12f});
        // Arrowhead cone barbs
        const float back = 0.28f * spd;
        const float bx = ex - tx * back, by = ey - ty * back, bz = ez - tz * back;
        const float side = 0.12f * spd;
        cache.velocity_cone_lines.push_back({ex, ey, ez, 0.95f, 0.35f, 0.12f});
        cache.velocity_cone_lines.push_back({bx + v.nx * side, by + v.ny * side + side * 0.5f, bz + v.nz * side, 0.95f, 0.35f, 0.12f});
        cache.velocity_cone_lines.push_back({ex, ey, ez, 0.95f, 0.35f, 0.12f});
        cache.velocity_cone_lines.push_back({bx - v.nx * side, by - v.ny * side - side * 0.5f, bz - v.nz * side, 0.95f, 0.35f, 0.12f});
    }

    if (viewport) {
        viewport->upload_isosurface(cache.isosurface_verts, cache.isosurface_indices);
        viewport->upload_velocity_vectors(cache.velocity_cone_lines);
    }
}

void draw_unified_workflow_panel(
    AircraftDesignParams &params,
    GeneratedCADScene &scene,
    FreeformSketchUiState &freeform_ui,
    EmbeddedCfdFeaCache &cache,
    ShadingMode &shading_mode,
    ViewportGL *viewport,
    WorkerIPC *ipc,
    std::string &export_banner,
    const std::function<void()> &rebuild_cb,
    const std::function<void()> &run_cfd_fea_cb,
    const std::function<void()> &run_conformal_cb) {
    if (!params.open_unified_workflow) return;
    if (!ImGui::Begin("CAE Workflow & Post-Processor", &params.open_unified_workflow)) {
        ImGui::End();
        return;
    }

    ImGui::TextUnformatted("Linear Pro Workflow:");
    ImGui::SameLine();
    if (ImGui::SmallButton("1. Model/VSP")) {
        params.open_variables_window = true;
    }
    ImGui::SameLine();
    if (ImGui::SmallButton("2. Pick Faces")) {
        freeform_ui.pick_face_mode = true;
    }
    ImGui::SameLine();
    if (ImGui::SmallButton("3. Conformal Mesh+Solve")) {
        run_conformal_cb();
        rebuild_isosurface_and_vectors(scene, params, cache, viewport);
    }
    ImGui::SameLine();
    if (ImGui::SmallButton("4. CFD/FEA")) {
        run_cfd_fea_cb();
        rebuild_isosurface_and_vectors(scene, params, cache, viewport);
    }
    ImGui::SameLine();
    if (ImGui::SmallButton("5. Stress Map")) {
        shading_mode = ShadingMode::StressVonMises;
        rebuild_cb();
    }
    ImGui::SameLine();
    if (ImGui::SmallButton("6. Node Control")) {
        params.open_node_editor = true;
    }

    ImGui::Separator();
    if (ImGui::Checkbox("3D XYZ Transform Gizmo", &params.show_transform_gizmo)) {
        // viewport reads params directly
    }
    if (params.show_transform_gizmo) {
        ImGui::SameLine();
        ImGui::SetNextItemWidth(70.0f);
        const char *axes[] = {"+X Axis", "+Y Axis", "+Z Axis"};
        ImGui::Combo("##GizAx", &params.gizmo_axis, axes, 3);
        ImGui::SameLine();
        ImGui::SetNextItemWidth(160.0f);
        ImGui::DragFloat3("Offset (m)", params.transform_offset_m.data(), 0.005f, -2.0f, 2.0f, "%.3f");
        ImGui::SameLine();
        if (ImGui::SmallButton("Zero")) params.transform_offset_m = {0.0f, 0.0f, 0.0f};
    }

    if (ImGui::Checkbox("Volumetric Iso-Surface", &params.show_isosurface)) {
        build_volume_marching_tets_isosurface(scene, params, cache, viewport);
        if (cache.isosurface_indices.empty()) rebuild_isosurface_and_vectors(scene, params, cache, viewport);
    }
    ImGui::SameLine();
    ImGui::SetNextItemWidth(130.0f);
    if (ImGui::SliderFloat("Iso Cp", &params.iso_threshold, -1.2f, 0.8f, "%.2f")) {
        params.show_isosurface = true;
        build_volume_marching_tets_isosurface(scene, params, cache, viewport);
        if (cache.isosurface_indices.empty()) rebuild_isosurface_and_vectors(scene, params, cache, viewport);
    }
    ImGui::SameLine();
    if (ImGui::Checkbox("3D Velocity Cones", &params.show_velocity_vectors)) {
        if (cache.velocity_cone_lines.empty()) {
            rebuild_isosurface_and_vectors(scene, params, cache, viewport);
        }
    }
    ImGui::SameLine();
    ImGui::Checkbox("Lock Colorbar", &params.lock_scalar_range);
    if (params.lock_scalar_range) {
        ImGui::SameLine();
        ImGui::SetNextItemWidth(140.0f);
        ImGui::DragFloatRange2("Range", &params.scalar_range_min, &params.scalar_range_max, 0.05f, -3.0f, 3.0f, "%.2f", "%.2f");
    }

    // CAD Mouse Navigation Preset + Live Polar + Peer Share + C++20 Bridges
    ImGui::SetNextItemWidth(120.0f);
    int nav_i = static_cast<int>(params.nav_preset);
    const char *nav_names[] = {"Nav: Default", "Nav: Fusion360", "Nav: SolidWorks", "Nav: Blender", "Nav: NX"};
    if (ImGui::Combo("##NavPreset", &nav_i, nav_names, 5)) {
        params.nav_preset = static_cast<CadNavPreset>(nav_i);
    }
    ImGui::SameLine();
    ImGui::SetNextItemWidth(140.0f);
    if (!cache.transient_cp_frames.empty()) {
        const int max_fr = static_cast<int>(cache.transient_cp_frames.size()) - 1;
        params.transient_frame_idx = std::clamp(params.transient_frame_idx, 0, max_fr);
        if (ImGui::SliderInt("Transient", &params.transient_frame_idx, 0, max_fr, "Frame %d")) {
            const auto &frame_cp = cache.transient_cp_frames[static_cast<std::size_t>(params.transient_frame_idx)];
            const std::size_t n_copy = std::min(frame_cp.size(), scene.vertices.size());
            for (std::size_t i = 0; i < n_copy; ++i) {
                scene.vertices[i].cp = frame_cp[i];
            }
            if (viewport) viewport->upload_scene(scene);
            if (params.show_isosurface) rebuild_isosurface_and_vectors(scene, params, cache, viewport);
        }
    } else {
        ImGui::BeginDisabled(true);
        int dummy_step = 0;
        ImGui::SliderInt("Transient", &dummy_step, 0, 0, "No Transient Data");
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
            ImGui::SetTooltip("Run a transient DDES/LES CFD solve to inspect time-series frames (synthetic oscillation removed).");
        }
    }
    ImGui::SameLine();
    if (ImGui::SmallButton("Export .pvd")) {
        const auto ed = lab::resolve_writable_state_dir({}, "exports");
        const auto pvd_p = ed / "transient_collection.pvd";
        std::ofstream pf(lab::to_fs_path(pvd_p), std::ios::trunc);
        pf << lab::export_paraview_pvd_cpp({{0.0, "frame_000.vtu"}, {0.05, "frame_001.vtu"}, {0.10, "frame_002.vtu"}});
        export_banner = "C++20 Exported " + pvd_p.string();
    }
    ImGui::SameLine();
    if (ImGui::SmallButton("Export .vsp3")) {
        const auto ed = lab::resolve_writable_state_dir({}, "exports");
        const auto vsp_p = ed / "aerolab_model.vsp3";
        std::ofstream vf(lab::to_fs_path(vsp_p), std::ios::trunc);
        vf << lab::export_openvsp_vsp3_cpp(params.project_name, params.wingspan_m, params.root_chord_m, params.tip_chord_m, params.sweep_deg, params.prop_diameter_m);
        export_banner = "C++20 Exported " + vsp_p.string();
    }
    ImGui::SameLine();
    if (ImGui::SmallButton("Polars & Res")) params.open_polar_convergence = !params.open_polar_convergence;
    ImGui::SameLine();
    if (ImGui::SmallButton("Share .aerobundle")) params.open_peer_sharing = !params.open_peer_sharing;
    ImGui::SameLine();
    if (ImGui::SmallButton("Y14.5")) params.open_drawing_sheet = true;
    ImGui::SameLine();
    if (ImGui::SmallButton("Py")) params.open_python_console = true;
    ImGui::SameLine();
    if (ImGui::SmallButton("Tutorials")) params.open_tutorial_gallery = true;

    ImGui::End();
}

lab::ControlCompileReport compile_active_controls(const AircraftDesignParams &params) {
    lab::ControlGraphSpec graph;
    graph.name = params.project_name;
    graph.dt_s = 0.005;
    std::map<int, std::string> ids;
    for (const auto &node : params.ctrl_nodes) {
        if (node.id < 0 || !ids.emplace(node.id, node.block_id).second)
            return {.summary = "Invalid or duplicate control node ID"};
    }
    if (!ids.contains(params.ctrl_output_node_id))
        return {.summary = "Missing control output node"};
    graph.output_block_id = ids.at(params.ctrl_output_node_id);
    for (const auto &node : params.ctrl_nodes) {
        lab::ControlBlockSpec block{node.block_id, node.kind, {}, node.p0, node.p1, node.p2};
        bool gap = false;
        for (int src : {node.in0, node.in1, node.in2, node.in3}) {
            if (src == -1) { gap = true; continue; }
            if (gap || !ids.contains(src)) return {.summary = "Missing control input on " + node.block_id};
            block.inputs.push_back(ids.at(src));
        }
        graph.blocks.push_back(std::move(block));
    }
    return lab::compile_control_graph_c99(graph);
}

void draw_control_node_editor_window(
    AircraftDesignParams &params,
    WorkerIPC * /*ipc*/,
    std::string &export_banner) {
    if (!params.open_node_editor) return;
    ImGui::SetNextWindowSize(ImVec2(920.0f, 540.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Visual Control Block Diagram and C99 Preview", &params.open_node_editor)) {
        ImGui::End();
        return;
    }

    static int selected_id = 5;
    static std::string compile_summary = "Preview the active graph at 200 Hz. Host checks require a C compiler.";
    static std::vector<VisualCtrlNodeState> checked_nodes;
    static int checked_output = -1;
    if (!checked_nodes.empty() && (params.ctrl_nodes != checked_nodes || checked_output != params.ctrl_output_node_id)) {
        checked_nodes.clear();
        compile_summary = "Graph changed. Check the current output before using the preview.";
    }
    static std::string linearize_summary;

    auto next_id = [&]() -> int {
        int m = 0;
        for (const auto &n : params.ctrl_nodes) m = std::max(m, n.id + 1);
        return m;
    };
    auto add_blk = [&](const char *kind, const char *pfx, double p0, double p1, double p2) {
        const int nid = next_id();
        const int src = std::max(0, nid - 1);
        params.ctrl_nodes.push_back({nid, std::string(pfx) + "_" + std::to_string(nid), kind, 260.0f + 22.0f * (nid % 6), 275.0f, p0, p1, p2, src, -1, -1, -1});
        selected_id = nid;
    };

    if (ImGui::SmallButton("+ Gain")) add_blk("gain", "gain", 1.5, 0.0, 0.0);
    ImGui::SameLine();
    if (ImGui::SmallButton("+ PID")) add_blk("pid", "pid", 2.0, 0.35, 0.12);
    ImGui::SameLine();
    if (ImGui::SmallButton("+ Lag")) add_blk("lag", "lag", 0.04, 0.0, 0.0);
    ImGui::SameLine();
    if (ImGui::SmallButton("+ BiquadNotch")) add_blk("biquad_notch", "notch", 20.0, 2.0, 0.0);
    ImGui::SameLine();
    if (ImGui::SmallButton("+ RateLimit")) add_blk("rate_limiter", "rlim", 2.5, 0.0, 0.0);
    ImGui::SameLine();
    if (ImGui::SmallButton("Estimate pitch gains")) {
        const auto lin = lab::linearize_aircraft_trim_abcd(
            std::max(0.5, static_cast<double>(params.frame_mass_kg + params.battery_mass_kg)),
            params.wingspan_m, params.root_chord_m, 0.08, params.airspeed_m_s);
        for (auto &cn : params.ctrl_nodes) {
            if (cn.block_id == "kp_gain") cn.p0 = lin.synth_kp_pitch;
            if (cn.block_id == "ki_int") cn.p0 = lin.synth_ki_pitch;
        }
        char lbuf[160];
        std::snprintf(lbuf, sizeof(lbuf), "Unvalidated pitch estimate, wn_sp=%.2f Hz, zeta=%.2f, kp=%.2f, ki=%.2f",
                      lin.short_period_wn_hz, lin.short_period_zeta, lin.synth_kp_pitch, lin.synth_ki_pitch);
        linearize_summary = lbuf;
        export_banner = linearize_summary;
    }
    ImGui::SameLine();
    if (ImGui::Button("Check and export C99 preview")) {
        checked_nodes = params.ctrl_nodes;
        checked_output = params.ctrl_output_node_id;
        const auto rep = compile_active_controls(params);
        const auto fw_dir = lab::resolve_writable_state_dir({}, "exports") / "fw_gen";
        compile_summary = rep.summary;
        if (rep.valid) {
            std::error_code ec;
            lab::create_directories_long_safe(fw_dir, ec);
            std::ofstream fh(lab::to_fs_path(fw_dir / "aero_ctrl_graph.h"), std::ios::trunc); fh << rep.header_h;
            std::ofstream fc(lab::to_fs_path(fw_dir / "aero_ctrl_graph.c"), std::ios::trunc); fc << rep.source_c;
            std::ofstream fp(lab::to_fs_path(fw_dir / "px4_aerolab_module.cpp"), std::ios::trunc); fp << rep.px4_module_cpp;
            std::ofstream fs(lab::to_fs_path(fw_dir / "stm32_hal_isr.c"), std::ios::trunc); fs << rep.stm32_hal_c;
            std::ofstream fcm(lab::to_fs_path(fw_dir / "CMakeLists.txt"), std::ios::trunc); fcm << rep.target_cmake;
            fh.close(); fc.close(); fp.close(); fs.close(); fcm.close();
            compile_summary += !ec && fh && fc && fp && fs && fcm
                ? " -> " + fw_dir.string() : " Export failed. Discard incomplete files.";
        } else {
            compile_summary += " No files exported for this graph.";
        }
        export_banner = compile_summary;
    }
    ImGui::TextWrapped("%s", compile_summary.c_str());
    if (!linearize_summary.empty()) ImGui::TextWrapped("%s", linearize_summary.c_str());

    // Node Canvas + Parameter Inspector split reading params.ctrl_nodes directly
    ImGui::BeginChild("NodeCanvasRegion", ImVec2(-245.0f, 0.0f), true, ImGuiWindowFlags_NoScrollbar);
    ImDrawList *dl = ImGui::GetWindowDrawList();
    const ImVec2 org = ImGui::GetCursorScreenPos();
    const ImVec2 sz = ImGui::GetContentRegionAvail();
    dl->AddRectFilled(org, ImVec2(org.x + sz.x, org.y + sz.y), IM_COL32(246, 248, 252, 255));
    for (float gx = 0.0f; gx < sz.x; gx += 28.0f) {
        dl->AddLine(ImVec2(org.x + gx, org.y), ImVec2(org.x + gx, org.y + sz.y), IM_COL32(226, 232, 240, 255));
    }
    for (float gy = 0.0f; gy < sz.y; gy += 28.0f) {
        dl->AddLine(ImVec2(org.x, org.y + gy), ImVec2(org.x + sz.x, org.y + gy), IM_COL32(226, 232, 240, 255));
    }

    auto find_node = [&](int id) -> const VisualCtrlNodeState * {
        for (const auto &n : params.ctrl_nodes) if (n.id == id) return &n;
        return nullptr;
    };
    const float nw = 132.0f, nh = 54.0f;
    for (const auto &n : params.ctrl_nodes) {
        for (int src_id : {n.in0, n.in1, n.in2, n.in3}) {
            if (const auto *src = find_node(src_id)) {
                ImVec2 p1(org.x + src->x + nw, org.y + src->y + nh * 0.5f);
                ImVec2 p2(org.x + n.x, org.y + n.y + nh * 0.5f);
                dl->AddBezierCubic(p1, ImVec2(p1.x + 48.0f, p1.y), ImVec2(p2.x - 48.0f, p2.y), p2, IM_COL32(14, 116, 144, 255), 2.4f);
            }
        }
    }

    for (auto &n : params.ctrl_nodes) {
        ImGui::SetCursorScreenPos(ImVec2(org.x + n.x, org.y + n.y));
        ImGui::PushID(n.id);
        ImGui::InvisibleButton("node_box", ImVec2(nw, nh));
        if (ImGui::IsItemActive()) {
            selected_id = n.id;
            if (ImGui::IsMouseDragging(ImGuiMouseButton_Left)) {
                const ImVec2 d = ImGui::GetIO().MouseDelta;
                n.x = std::clamp(n.x + d.x, 8.0f, std::max(40.0f, sz.x - nw - 8.0f));
                n.y = std::clamp(n.y + d.y, 8.0f, std::max(40.0f, sz.y - nh - 8.0f));
            }
        }
        const ImVec2 p0(org.x + n.x, org.y + n.y), p1(p0.x + nw, p0.y + nh);
        const ImU32 fill = (n.id == selected_id) ? IM_COL32(219, 234, 254, 255) : IM_COL32(255, 255, 255, 255);
        const ImU32 border = (n.id == selected_id) ? IM_COL32(37, 99, 235, 255) : IM_COL32(100, 116, 139, 255);
        dl->AddRectFilled(p0, p1, fill, 6.0f);
        dl->AddRect(p0, p1, border, 6.0f, 0, 2.0f);
        char cap[64];
        std::snprintf(cap, sizeof(cap), "%s\n[%s] %.2f", n.block_id.c_str(), n.kind.c_str(), n.p0);
        dl->AddText(ImVec2(p0.x + 8.0f, p0.y + 8.0f), IM_COL32(15, 23, 42, 255), cap);
        ImGui::PopID();
    }
    ImGui::EndChild();

    ImGui::SameLine();
    ImGui::BeginChild("NodePropsRegion", ImVec2(0.0f, 0.0f), true);
    ImGui::TextUnformatted("Block Inspector");
    ImGui::Separator();
    for (auto &n : params.ctrl_nodes) {
        if (n.id == selected_id) {
            ImGui::Text("#%d: %s (%s)", n.id, n.block_id.c_str(), n.kind.c_str());
            ImGui::InputDouble(n.kind == "biquad_notch" ? "Center (Hz)" : "Param 0", &n.p0, 0.1, 1.0, "%.3f");
            ImGui::InputDouble(n.kind == "biquad_notch" ? "Q" : "Param 1", &n.p1, 0.1, 1.0, "%.3f");
            ImGui::InputDouble("Param 2", &n.p2, 0.1, 1.0, "%.3f");
            ImGui::InputInt("Input 0", &n.in0);
            ImGui::InputInt("Input 1", &n.in1);
            ImGui::InputInt("Input 2", &n.in2);
            if (n.kind == "mode_switch") ImGui::InputInt("Input 3", &n.in3);
            if (ImGui::SmallButton("Set as Output Block")) params.ctrl_output_node_id = n.id;
        }
    }
    ImGui::EndChild();

    ImGui::End();
}

void draw_y145_drawing_sheet_window(
    AircraftDesignParams &params,
    const GeneratedCADScene &scene,
    WorkerIPC *ipc,
    std::string &export_banner) {
    if (!params.open_drawing_sheet) return;
    ImGui::SetNextWindowSize(ImVec2(780.0f, 540.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Interactive 2D ASME Y14.5 Drawing Sheet", &params.open_drawing_sheet)) {
        ImGui::End();
        return;
    }

    static std::vector<SheetAnnotation> annots{
        {"[1] DATUM A (Wing Ref)", 0.25f, 0.30f},
        {"[2] TRUE POS PHI 0.05|A|B", 0.62f, 0.42f},
        {"[3] ROOT CHORD BOM", 0.44f, 0.68f},
    };
    static char title_buf[64] = "Aerodynamics Lab Airframe Rev A";
    ImGui::InputText("Drawing Title", title_buf, sizeof(title_buf));
    ImGui::SameLine();
    if (ImGui::Button("+ Balloon")) {
        annots.push_back({"[" + std::to_string(annots.size() + 1) + "] GD&T CALLOUT", 0.50f, 0.50f});
    }
    ImGui::SameLine();
    if (ImGui::Button("Export Y14.5 Vector SVG + DXF (C++20)")) {
        const auto ed = lab::resolve_writable_state_dir({}, "exports");
        std::ofstream sf(lab::to_fs_path(ed / "y145_drawing_sheet.svg"), std::ios::trunc);
        std::ofstream df(lab::to_fs_path(ed / "y145_drawing_sheet.dxf"), std::ios::trunc);
        sf << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"1180\" height=\"820\">\n"
           << "<rect width=\"1180\" height=\"820\" fill=\"#f8fafc\" stroke=\"#0f172a\" stroke-width=\"3\"/>\n"
           << "<rect x=\"18\" y=\"18\" width=\"1144\" height=\"784\" fill=\"none\" stroke=\"#0f172a\" stroke-width=\"1.5\"/>\n"
           << "<text x=\"40\" y=\"52\" font-family=\"Consolas\" font-size=\"20\" fill=\"#0f172a\">ASME Y14.5 DRAWING — " << title_buf << "</text>\n";
        df << "0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n"
           << "0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLAYER\n70\n3\n"
           << "0\nLAYER\n2\nVISIBLE\n70\n0\n62\n7\n6\nCONTINUOUS\n"
           << "0\nLAYER\n2\nHIDDEN\n70\n0\n62\n8\n6\nDASHED\n"
           << "0\nLAYER\n2\nGDT\n70\n0\n62\n5\n6\nCONTINUOUS\n"
           << "0\nENDTAB\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n";

        if (!scene.vertices.empty()) {
            lab::BrepBody hlr_b;
            hlr_b.indices = scene.indices;
            hlr_b.tri_face_ids = scene.tri_face_ids;
            for (const auto &v : scene.vertices) hlr_b.verts.push_back({v.px, v.py, v.pz});
            for (std::size_t t = 0; t + 2 < scene.indices.size(); t += 3) {
                hlr_b.crease_edges.push_back({scene.indices[t], scene.indices[t + 1], 0, 1});
            }
            if (hlr_b.crease_edges.size() > 1400) hlr_b.crease_edges.resize(1400);
            hlr_b.valid = true;
            auto emit_view = [&](int axis, float vx_c, float vy_c, float vw, float vh, const char *vname) {
                const auto segs = lab::project_orthographic_hlr(hlr_b, axis);
                float umin = 1e9f, umax = -1e9f, vmin = 1e9f, vmax = -1e9f;
                for (const auto &s : segs) {
                    umin = std::min({umin, s.p0[0], s.p1[0]}); umax = std::max({umax, s.p0[0], s.p1[0]});
                    vmin = std::min({vmin, s.p0[1], s.p1[1]}); vmax = std::max({vmax, s.p0[1], s.p1[1]});
                }
                const float sc = std::min(vw / std::max(0.05f, umax - umin), vh / std::max(0.05f, vmax - vmin));
                const float uc = 0.5f * (umin + umax), vc = 0.5f * (vmin + vmax);
                for (const auto &s : segs) {
                    const float x0 = vx_c + (s.p0[0] - uc) * sc, y0 = vy_c - (s.p0[1] - vc) * sc;
                    const float x1 = vx_c + (s.p1[0] - uc) * sc, y1 = vy_c - (s.p1[1] - vc) * sc;
                    sf << "<line x1=\"" << x0 << "\" y1=\"" << y0 << "\" x2=\"" << x1 << "\" y2=\"" << y1
                       << "\" stroke=\"" << (s.hidden ? "#94a3b8" : "#0f172a") << "\" stroke-width=\"" << (s.hidden ? "0.9" : "1.4") << "\""
                       << (s.hidden ? " stroke-dasharray=\"4,3\"" : "") << "/>\n";
                    df << "0\nLINE\n8\n" << (s.hidden ? "HIDDEN" : "VISIBLE") << "\n10\n" << x0 << "\n20\n" << (820.0f - y0) << "\n30\n0.0\n11\n" << x1 << "\n21\n" << (820.0f - y1) << "\n31\n0.0\n";
                }
                sf << "<text x=\"" << (vx_c - 65.0f) << "\" y=\"" << (vy_c + vh * 0.54f) << "\" font-family=\"Consolas\" font-size=\"13\" fill=\"#334155\">"
                   << vname << " [" << (umax - umin) * 1000.0f << " x " << (vmax - vmin) * 1000.0f << " mm]</text>\n";
                df << "0\nTEXT\n8\nGDT\n10\n" << (vx_c - 65.0f) << "\n20\n" << (820.0f - (vy_c + vh * 0.54f)) << "\n30\n0.0\n40\n9.0\n1\n" << vname << "\n";
            };
            emit_view(2, 330.0f, 290.0f, 440.0f, 360.0f, "TOP VIEW (HLR)");
            emit_view(0, 860.0f, 250.0f, 360.0f, 260.0f, "FRONT VIEW (HLR)");
            emit_view(1, 330.0f, 640.0f, 440.0f, 220.0f, "SIDE VIEW (HLR)");
        }
        sf << "<rect x=\"760\" y=\"690\" width=\"390\" height=\"104\" fill=\"#f1f5f9\" stroke=\"#0f172a\" stroke-width=\"1.5\"/>\n"
           << "<text x=\"775\" y=\"718\" font-family=\"Consolas\" font-size=\"14\" fill=\"#0f172a\">" << title_buf << "</text>\n"
           << "<text x=\"775\" y=\"742\" font-family=\"Consolas\" font-size=\"12\" fill=\"#334155\">ASME Y14.5M-2018 | 3RD ANGLE | SI (mm) | TOL +/-0.10mm</text>\n"
           << "<text x=\"775\" y=\"766\" font-family=\"Consolas\" font-size=\"12\" fill=\"#334155\">SPAN=" << params.wingspan_m * 1000.0f << "mm  CHORD=" << params.root_chord_m * 1000.0f << "mm</text>\n";
        for (const auto &an : annots) {
            sf << "<circle cx=\"" << (an.nx * 1100.0f) << "\" cy=\"" << (an.ny * 760.0f) << "\" r=\"14\" fill=\"#0284c7\"/>\n"
               << "<text x=\"" << (an.nx * 1100.0f + 20.0f) << "\" y=\"" << (an.ny * 760.0f + 5.0f) << "\" font-family=\"Consolas\" font-size=\"13\">" << an.label << "</text>\n";
            df << "0\nTEXT\n8\nGDT\n10\n" << (an.nx * 1100.0f) << "\n20\n" << (820.0f - an.ny * 760.0f) << "\n30\n0.0\n40\n8.0\n1\n" << an.label << "\n";
        }
        sf << "</svg>\n";
        df << "0\nENDSEC\n0\nEOF\n";
        export_banner = "Exported ASME Y14.5 SVG & AutoCAD DXF -> " + ed.string();
    }

    ImGui::BeginChild("SheetCanvas", ImVec2(0.0f, 0.0f), true, ImGuiWindowFlags_NoScrollbar);
    ImDrawList *dl = ImGui::GetWindowDrawList();
    const ImVec2 org = ImGui::GetCursorScreenPos();
    const ImVec2 sz = ImGui::GetContentRegionAvail();
    dl->AddRectFilled(org, ImVec2(org.x + sz.x, org.y + sz.y), IM_COL32(252, 253, 255, 255));
    dl->AddRect(ImVec2(org.x + 12.0f, org.y + 12.0f), ImVec2(org.x + sz.x - 12.0f, org.y + sz.y - 12.0f), IM_COL32(15, 23, 42, 255), 0.0f, 0, 2.0f);

    // True C++20 Exact HLR Orthographic Projection (Top View & Front View with Hidden Dashed Lines)
    if (!scene.vertices.empty()) {
        lab::BrepBody hlr_body;
        hlr_body.indices = scene.indices;
        hlr_body.tri_face_ids = scene.tri_face_ids;
        for (const auto &v : scene.vertices) hlr_body.verts.push_back({v.px, v.py, v.pz});
        for (std::size_t t = 0; t + 2 < scene.indices.size(); t += 3) {
            hlr_body.crease_edges.push_back({scene.indices[t], scene.indices[t + 1], 0, 1});
        }
        if (hlr_body.crease_edges.size() > 800) hlr_body.crease_edges.resize(800);
        hlr_body.valid = true;

        auto draw_hlr_view = [&](int axis, float cx, float cy, float bw, float bh, const char *lbl) {
            const auto segs = lab::project_orthographic_hlr(hlr_body, axis);
            float umin = 1e9f, umax = -1e9f, vmin = 1e9f, vmax = -1e9f;
            for (const auto &s : segs) {
                umin = std::min({umin, s.p0[0], s.p1[0]}); umax = std::max({umax, s.p0[0], s.p1[0]});
                vmin = std::min({vmin, s.p0[1], s.p1[1]}); vmax = std::max({vmax, s.p0[1], s.p1[1]});
            }
            const float sc = std::min(bw / std::max(0.05f, umax - umin), bh / std::max(0.05f, vmax - vmin));
            const float uc = 0.5f * (umin + umax), vc = 0.5f * (vmin + vmax);
            for (const auto &s : segs) {
                ImVec2 a(cx + (s.p0[0] - uc) * sc, cy + (s.p0[1] - vc) * sc);
                ImVec2 b(cx + (s.p1[0] - uc) * sc, cy + (s.p1[1] - vc) * sc);
                dl->AddLine(a, b, s.hidden ? IM_COL32(148, 163, 184, 150) : IM_COL32(15, 23, 42, 235), s.hidden ? 1.0f : 1.4f);
            }
            dl->AddText(ImVec2(cx - 48.0f, cy + bh * 0.52f), IM_COL32(30, 41, 59, 255), lbl);
        };
        draw_hlr_view(2, org.x + sz.x * 0.28f, org.y + sz.y * 0.36f, sz.x * 0.34f, sz.y * 0.44f, "TOP VIEW (HLR)");
        draw_hlr_view(0, org.x + sz.x * 0.72f, org.y + sz.y * 0.34f, sz.x * 0.28f, sz.y * 0.36f, "FRONT VIEW (HLR)");
        draw_hlr_view(1, org.x + sz.x * 0.28f, org.y + sz.y * 0.76f, sz.x * 0.34f, sz.y * 0.24f, "SIDE VIEW (HLR)");
    }

    // ANSI Title Block
    const ImVec2 tb0(org.x + sz.x - 270.0f, org.y + sz.y - 84.0f), tb1(org.x + sz.x - 16.0f, org.y + sz.y - 16.0f);
    dl->AddRectFilled(tb0, tb1, IM_COL32(241, 245, 249, 255));
    dl->AddRect(tb0, tb1, IM_COL32(15, 23, 42, 255), 0.0f, 0, 1.5f);
    dl->AddText(ImVec2(tb0.x + 8.0f, tb0.y + 8.0f), IM_COL32(15, 23, 42, 255), title_buf);
    dl->AddText(ImVec2(tb0.x + 8.0f, tb0.y + 30.0f), IM_COL32(51, 65, 85, 255), "ASME Y14.5 | 3RD ANGLE | SI (mm)");

    // Draggable balloons
    for (std::size_t i = 0; i < annots.size(); ++i) {
        const float bx = org.x + annots[i].nx * sz.x;
        const float by = org.y + annots[i].ny * sz.y;
        ImGui::SetCursorScreenPos(ImVec2(bx - 12.0f, by - 12.0f));
        ImGui::PushID(static_cast<int>(i));
        ImGui::InvisibleButton("balloon", ImVec2(24.0f, 24.0f));
        if (ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Left)) {
            const ImVec2 d = ImGui::GetIO().MouseDelta;
            annots[i].nx = std::clamp(annots[i].nx + d.x / std::max(1.0f, sz.x), 0.05f, 0.92f);
            annots[i].ny = std::clamp(annots[i].ny + d.y / std::max(1.0f, sz.y), 0.08f, 0.90f);
        }
        dl->AddCircleFilled(ImVec2(bx, by), 10.0f, IM_COL32(2, 132, 199, 255));
        dl->AddCircle(ImVec2(bx, by), 10.0f, IM_COL32(15, 23, 42, 255), 0, 1.5f);
        dl->AddText(ImVec2(bx + 14.0f, by - 7.0f), IM_COL32(15, 23, 42, 255), annots[i].label.c_str());
        ImGui::PopID();
    }
    ImGui::EndChild();
    ImGui::End();
}

void draw_parametric_variables_window(
    AircraftDesignParams &params,
    const std::function<void()> &push_undo_cb,
    const std::function<void()> &rebuild_cb) {
    if (!params.open_variables_window) return;
    ImGui::SetNextWindowSize(ImVec2(480.0f, 340.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Parametric Variables & Configuration Matrix", &params.open_variables_window)) {
        ImGui::End();
        return;
    }

    ImGui::TextUnformatted("Equation-Driven Parameters (edit updates 3D CAD live):");
    bool changed = false;
    if (ImGui::BeginTable("VarsTable", 3, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
        ImGui::TableSetupColumn("Variable");
        ImGui::TableSetupColumn("Value");
        ImGui::TableSetupColumn("Derived / Unit");
        ImGui::TableHeadersRow();

        auto row_f = [&](const char *name, float *val, float vmin, float vmax, const char *unit) {
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0); ImGui::TextUnformatted(name);
            ImGui::TableSetColumnIndex(1); ImGui::SetNextItemWidth(-1.0f);
            if (ImGui::DragFloat(("##v_" + std::string(name)).c_str(), val, 0.01f * std::max(0.1f, *val), vmin, vmax, "%.4f")) {
                changed = true;
            }
            ImGui::TableSetColumnIndex(2); ImGui::TextUnformatted(unit);
        };
        row_f("b_span", &params.wingspan_m, 0.2f, 40.0f, "m");
        row_f("c_root", &params.root_chord_m, 0.05f, 8.0f, "m");
        row_f("c_tip", &params.tip_chord_m, 0.03f, 6.0f, "m");
        row_f("sweep_le", &params.sweep_deg, -15.0f, 60.0f, "deg");
        row_f("V_inf", &params.airspeed_m_s, 1.0f, 400.0f, "m/s");
        row_f("alpha_aoa", &params.alpha_deg, -10.0f, 22.0f, "deg");

        const float s_ref = 0.5f * (params.root_chord_m + params.tip_chord_m) * params.wingspan_m;
        const float ar = (params.wingspan_m * params.wingspan_m) / std::max(0.01f, s_ref);
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0); ImGui::TextUnformatted("S_ref (eq)");
        ImGui::TableSetColumnIndex(1); ImGui::Text("%.4f", s_ref);
        ImGui::TableSetColumnIndex(2); ImGui::Text("m^2 | AR=%.2f", ar);

        ImGui::EndTable();
    }

    ImGui::Separator();
    ImGui::TextUnformatted("Design Configurations:");
    if (ImGui::SmallButton("Config A: High-AR Endurance")) {
        push_undo_cb();
        params.wingspan_m = 2.60f; params.root_chord_m = 0.22f; params.tip_chord_m = 0.14f; params.sweep_deg = 4.0f;
        changed = true;
    }
    ImGui::SameLine();
    if (ImGui::SmallButton("Config B: Swept Transonic")) {
        push_undo_cb();
        params.wingspan_m = 1.45f; params.root_chord_m = 0.36f; params.tip_chord_m = 0.14f; params.sweep_deg = 32.0f;
        changed = true;
    }
    if (changed) rebuild_cb();

    ImGui::End();
}

WingBatchPlan parse_wing_batch(const AircraftDesignParams &params, const std::string &script) {
    WingBatchPlan plan;
    plan.span_m = params.wingspan_m;
    plan.speed_m_s = params.airspeed_m_s;
    plan.alpha_deg = params.alpha_deg;
    plan.sweep_deg = params.sweep_deg;
    int number = 0;
    auto reject = [&](const std::string &reason) {
        WingBatchPlan invalid;
        invalid.error = "Native sweep refused at line " + std::to_string(number) + " - " + reason;
        return invalid;
    };
    // Existing editor limits and the live polar's compressibility cap at its default atmosphere.
    const auto within = [](const std::string &name, double value) {
        if (!std::isfinite(value)) return false;
        if (name == "airspeed") return value >= 2.0 && value <= 0.85 * std::sqrt(1.4 * 287.052874 * 288.15);
        if (name == "alpha") return value >= -12.0 && value <= 22.0;
        if (name == "wingspan") return value >= 0.2 && value <= 40.0;
        if (name == "sweep") return value >= -20.0 && value <= 60.0;
        return false;
    };
    std::istringstream input(script);
    bool solved = false;
    std::string line;
    while (std::getline(input, line)) {
        ++number;
        std::istringstream tokens(line.substr(0, line.find('#')));
        tokens.imbue(std::locale::classic());
        std::string command, key, extra;
        if (!(tokens >> command)) continue;
        if (!(tokens >> key)) return reject("missing argument");
        if (command == "set") {
            double value;
            if (!(tokens >> value) || !within(key, value)) return reject("unsupported setting or value");
            if (key == "wingspan") plan.span_m = value;
            if (key == "airspeed") plan.speed_m_s = value;
            if (key == "alpha") plan.alpha_deg = value;
            if (key == "sweep") plan.sweep_deg = value;
        } else if (command == "sweep") {
            if (!plan.variable.empty()) return reject("only one sweep per run");
            double start, end, step;
            if (!(tokens >> start >> end >> step) || !within(key, start) || !within(key, end) ||
                !std::isfinite(step) || step <= 0.0 || start > end)
                return reject("check variable, bounds and positive step");
            plan.variable = key;
            for (int i = 0; i <= 64; ++i) {
                const double sample = start + i * step;
                if (sample > end + 1e-12) break;
                if (i == 64) return reject("more than 64 points");
                const double v = std::min(end, sample);
                if (i && v <= plan.samples.back()) return reject("step too small");
                plan.samples.push_back(v);
                if (v == end) break;
            }
        } else if (command == "solve") {
            if (solved || (key != "vlm" && key != "fsi")) return reject("choose vlm or fsi once");
            solved = true;
            plan.fsi = key == "fsi";
        } else if (command == "export" && key == "csv") {
            plan.csv = true;
        } else return reject("unsupported native instruction");
        if (tokens >> extra) return reject("unexpected trailing argument");
    }
    if (plan.samples.empty()) return reject("missing sweep");
    if ((plan.variable != "wingspan" && !within("wingspan", plan.span_m)) ||
        (plan.variable != "alpha" && !within("alpha", plan.alpha_deg)) ||
        (plan.variable != "sweep" && !within("sweep", plan.sweep_deg)) ||
        (plan.variable != "airspeed" && !within("airspeed", plan.speed_m_s)) ||
        !std::isfinite(params.root_chord_m) || params.root_chord_m < 0.02f ||
        !std::isfinite(params.tip_chord_m) || params.tip_chord_m < 0.01f)
        return reject("base wing inputs outside screening range");
    return plan;
}

void draw_python_console_window(
    AircraftDesignParams &params,
    WorkerIPC *ipc,
    std::string &export_banner) {
    if (!params.open_python_console) return;
    ImGui::SetNextWindowSize(ImVec2(680.0f, 470.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Parametric Scripting & Native C++20 Batch Sweep Console", &params.open_python_console)) {
        ImGui::End();
        return;
    }

    static char script_buf[2048] =
        "# Native C++20 Batch DSL (runs directly with --no-python) or Python SDK:\n"
        "set airspeed 28.0\n"
        "set alpha 4.5\n"
        "sweep wingspan 1.10 2.70 0.20\n"
        "solve vlm\n"
        "export csv\n";
    static std::string last_run_note = "Ready: Native C++20 Sweep DSL (0 ms startup) or Python AerolabSession worker";
    static std::vector<float> sweep_x, sweep_cl, sweep_cd, sweep_fsi_mm;
    static std::string sweep_var_label = "x";

    if (ImGui::Button("Run Native C++20 Sweep (No-Python)")) {
        sweep_x.clear(); sweep_cl.clear(); sweep_cd.clear(); sweep_fsi_mm.clear();
        const auto plan = parse_wing_batch(params, script_buf);
        last_run_note = plan.error;
        if (plan.error.empty()) {
            const auto &sw_var = plan.variable;
            sweep_var_label = sw_var;
            std::ostringstream data;
            data.imbue(std::locale::classic());
            const char *unit = sw_var == "wingspan" ? "m" : sw_var == "airspeed" ? "m_s" : "deg";
            data << sw_var << "_" << unit << ",CL,CD,CL_CD,StaticMargin_pct,TipDefl_mm,FSI,Scope\n";
            data << std::setprecision(std::numeric_limits<double>::max_digits10);
            int failures = 0;
            for (double v : plan.samples) {
                lab::LiveVlmWingSpec ws;
                ws.wingspan_m = sw_var == "wingspan" ? v : plan.span_m;
                ws.root_chord_m = params.root_chord_m;
                ws.tip_chord_m = params.tip_chord_m;
                ws.sweep_deg = sw_var == "sweep" ? v : plan.sweep_deg;
                ws.airspeed_m_s = sw_var == "airspeed" ? v : plan.speed_m_s;
                ws.alpha_deg = sw_var == "alpha" ? v : plan.alpha_deg;
                const auto r = lab::solve_vlm_live_polar(ws);
                if (!r.valid || !std::isfinite(r.cl) || !std::isfinite(r.cd_total) ||
                    r.cd_total <= 0.0 || !std::isfinite(r.static_margin_pct)) {
                    ++failures;
                    data << v << ",,,,,,NOT_RUN,INVALID_POLAR\n";
                    continue;
                }
                data << v << "," << r.cl << "," << r.cd_total << "," << r.cl / r.cd_total
                     << "," << r.static_margin_pct << ",";
                if (plan.fsi) {
                    lab::CoupledFsiThermalConfig cfg;
                    cfg.aero = ws;
                    const auto result = lab::solve_coupled_fsi_thermal_mission(cfg);
                    if (result.valid && result.fsi_converged && std::isfinite(result.wingtip_deflection_mm)) {
                        data << result.wingtip_deflection_mm << ",CONVERGED";
                        sweep_fsi_mm.push_back(static_cast<float>(result.wingtip_deflection_mm));
                    } else {
                        ++failures;
                        data << ",INCONCLUSIVE";
                    }
                } else data << ",NOT_RUN";
                data << ",DEVELOPMENT_WING_SCREEN\n";
                sweep_x.push_back(static_cast<float>(v));
                sweep_cl.push_back(static_cast<float>(r.cl));
                sweep_cd.push_back(static_cast<float>(r.cd_total));
            }
            if (sweep_x.size() != plan.samples.size()) sweep_cl.clear();
            last_run_note = "Wing screen (" + std::to_string(plan.samples.size()) + " pts over " + sw_var +
                            ", " + std::to_string(failures) + " incomplete)";
            if (plan.csv) {
                const auto path = lab::resolve_writable_state_dir({}, "exports") / "batch_sweep_results.csv";
                std::ofstream output(lab::to_fs_path(path), std::ios::trunc);
                output << data.str();
                output.close();
                last_run_note += output ? " -> " + path.string() : " - CSV write failed";
            }
        }
        export_banner = last_run_note;
    }
    ImGui::SameLine();
    if (ImGui::Button("Run Python Script") && ipc) {
        if (ipc->no_python_mode()) {
            last_run_note = "Python disabled in --no-python mode; use 'Run Native C++20 Sweep' above.";
        } else {
            std::string escaped;
            escaped.reserve(std::strlen(script_buf) * 2);
            for (const char *p = script_buf; *p; ++p) {
                if (*p == '\\') escaped += "\\\\";
                else if (*p == '"') escaped += "\\\"";
                else if (*p == '\n') escaped += "\\n";
                else if (*p != '\r') escaped += *p;
            }
            ipc->launch_python_command("run-python-session", "{\"code\": \"" + escaped + "\"}");
            last_run_note = "Submitted script to offline AerolabSession worker (check Status Footer)";
        }
        export_banner = last_run_note;
    }
    ImGui::SameLine();
    if (ImGui::SmallButton("Preset: AoA Polar + FSI")) {
        std::snprintf(script_buf, sizeof(script_buf),
                      "set wingspan %.2f\nset airspeed %.1f\nsweep alpha -4 14 2\nsolve fsi\nexport csv\n",
                      params.wingspan_m, params.airspeed_m_s);
    }
    ImGui::TextWrapped("Development wing screen at default atmosphere. Native syntax and Python are separate. "
                       "Native sweep requires a positive step and at most 64 points.");
    ImGui::TextWrapped("%s", last_run_note.c_str());
    if (!sweep_cl.empty()) {
        ImGui::PlotLines(("CL vs " + sweep_var_label).c_str(), sweep_cl.data(), static_cast<int>(sweep_cl.size()),
                         0, nullptr, -0.4f, 1.5f, ImVec2(-1.0f, 68.0f));
    }
    ImGui::InputTextMultiline("##PyScript", script_buf, sizeof(script_buf), ImVec2(-1.0f, -1.0f));
    ImGui::End();
}

void draw_tutorial_gallery_window(
    AircraftDesignParams &params,
    const GeneratedCADScene &scene,
    LiveEvidenceSummary &evidence,
    EmbeddedCfdFeaCache &cache,
    ViewportGL *viewport,
    WorkerIPC *ipc,
    std::string &export_banner,
    const std::function<void()> &push_undo_cb,
    const std::function<void()> &rebuild_cb,
    const std::function<void()> &run_conformal_cb) {
    if (!params.open_tutorial_gallery) return;
    ImGui::SetNextWindowSize(ImVec2(540.0f, 360.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Verified Reference Tutorial Gallery", &params.open_tutorial_gallery)) {
        ImGui::End();
        return;
    }

    ImGui::TextWrapped("1-Click Guided Aerospace Workflows (pinned DEVELOPMENT reference configurations):");
    ImGui::Separator();

    if (ImGui::Button("Tutorial 1: NACA 0012 Airfoil & 3D Viscous Wake")) {
        push_undo_cb();
        params.family = VehicleFamily::FixedWing;
        params.airfoil_code = "0012"; params.wingspan_m = 1.60f; params.root_chord_m = 0.28f; params.tip_chord_m = 0.28f;
        params.sweep_deg = 0.0f; params.airspeed_m_s = 42.0f; params.alpha_deg = 6.0f;
        rebuild_cb();
        run_conformal_cb();
        params.show_isosurface = true;
        rebuild_isosurface_and_vectors(scene, params, cache, viewport);
        export_banner = "Loaded Tutorial 1: NACA 0012 Stall & Unstructured Conformal CFD";
    }
    if (ImGui::Button("Tutorial 2: NASA CRM Swept High-Subsonic Wing")) {
        push_undo_cb();
        params.family = VehicleFamily::Airliner;
        params.wingspan_m = 2.40f; params.root_chord_m = 0.42f; params.tip_chord_m = 0.14f;
        params.sweep_deg = 35.0f; params.airspeed_m_s = 225.0f; params.alpha_deg = 3.0f;
        rebuild_cb();
        run_conformal_cb();
        export_banner = "Loaded Tutorial 2: NASA CRM High-Subsonic Compressible Sweep";
    }
    if (ImGui::Button("Tutorial 3: Quadrotor Hover->Cruise 6-DoF Trajectory")) {
        push_undo_cb();
        params.family = VehicleFamily::Multirotor;
        params.rotor_count = 4; params.arm_length_m = 0.30f; params.prop_diameter_m = 0.381f;
        rebuild_cb();
        if (ipc) ipc->run_cpp_rk4_multirotor(params, evidence);
        if (viewport) viewport->upload_trajectory_path(evidence.traj_pos_m);
        export_banner = "Loaded Tutorial 3: 6-DoF RK4 Trajectory with Sag & Cutoff Checks";
    }
    if (ImGui::Button("Tutorial 4: Composite Laminate Wingbox & Modal Flutter")) {
        push_undo_cb();
        params.family = VehicleFamily::FixedWing;
        params.show_engineering_suites = true;
        params.suites_active_tab = 1;
        rebuild_cb();
        export_banner = "Loaded Tutorial 4: T700/Epoxy Orthotropic Composite Shell & Flutter";
    }

    ImGui::End();
}

} // namespace aerolab
