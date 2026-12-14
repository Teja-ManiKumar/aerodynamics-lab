#include "app_workbench.hpp"
#include "logo_assets.hpp"
#include "viewport_post_and_sharing.hpp"
#include "lab/unstructured_poly_fvm.hpp"
#include "lab/thermal_physics.hpp"

#include "imgui.h"
#include "imgui_internal.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <numbers>

namespace aerolab {
namespace {

constexpr float kPi = std::numbers::pi_v<float>;

void draw_polar_plot(const LiveEvidenceSummary &ev) {
    if (ev.rocket_traj_t_s.size() >= 2) {
        ImGui::TextUnformatted("Rocket Ascent (Alt km [Blue] & q kPa [Orange])");
        const ImVec2 avail = ImGui::GetContentRegionAvail();
        const ImVec2 size(std::max(140.0f, avail.x), 118.0f);
        const ImVec2 p0 = ImGui::GetCursorScreenPos();
        const ImVec2 p1(p0.x + size.x, p0.y + size.y);
        ImDrawList *dl = ImGui::GetWindowDrawList();

        dl->AddRectFilled(p0, p1, IM_COL32(250, 252, 255, 255), 4.0f);
        dl->AddRect(p0, p1, IM_COL32(204, 213, 224, 255), 4.0f);

        const float pad_l = 32.0f, pad_r = 10.0f, pad_t = 10.0f, pad_b = 18.0f;
        const float gx0 = p0.x + pad_l, gx1 = p1.x - pad_r;
        const float gy0 = p0.y + pad_t, gy1 = p1.y - pad_b;
        const float t_max = std::max(10.0f, ev.rocket_traj_t_s.back());
        float alt_max = 100.0f, q_max = 35.0f;
        for (float a : ev.rocket_traj_alt_km) alt_max = std::max(alt_max, a);
        for (float qk : ev.rocket_traj_q_kpa) q_max = std::max(q_max, qk);

        for (std::size_t i = 0; i + 1 < ev.rocket_traj_t_s.size(); ++i) {
            const float u0 = ev.rocket_traj_t_s[i] / t_max;
            const float u1 = ev.rocket_traj_t_s[i + 1] / t_max;
            const float va0 = std::clamp(ev.rocket_traj_alt_km[i] / alt_max, 0.0f, 1.0f);
            const float va1 = std::clamp(ev.rocket_traj_alt_km[i + 1] / alt_max, 0.0f, 1.0f);
            dl->AddLine(ImVec2(gx0 + u0 * (gx1 - gx0), gy1 - va0 * (gy1 - gy0)),
                        ImVec2(gx0 + u1 * (gx1 - gx0), gy1 - va1 * (gy1 - gy0)),
                        IM_COL32(37, 99, 235, 255), 2.2f);
            const float vq0 = std::clamp(ev.rocket_traj_q_kpa[i] / q_max, 0.0f, 1.0f);
            const float vq1 = std::clamp(ev.rocket_traj_q_kpa[i + 1] / q_max, 0.0f, 1.0f);
            dl->AddLine(ImVec2(gx0 + u0 * (gx1 - gx0), gy1 - vq0 * (gy1 - gy0)),
                        ImVec2(gx0 + u1 * (gx1 - gx0), gy1 - vq1 * (gy1 - gy0)),
                        IM_COL32(234, 88, 12, 255), 2.0f);
        }
        char top_lbl[32], q_lbl[32];
        std::snprintf(top_lbl, sizeof(top_lbl), "%.0fkm", alt_max);
        std::snprintf(q_lbl, sizeof(q_lbl), "MaxQ %.0fkPa", q_max);
        dl->AddText(ImVec2(p0.x + 3.0f, gy0), IM_COL32(37, 99, 235, 255), top_lbl);
        dl->AddText(ImVec2(gx1 - 76.0f, gy0), IM_COL32(234, 88, 12, 255), q_lbl);
        dl->AddText(ImVec2(gx0, p1.y - 16.0f), IM_COL32(95, 108, 125, 255), "0s");
        dl->AddText(ImVec2(gx1 - 36.0f, p1.y - 16.0f), IM_COL32(95, 108, 125, 255), "420s");
        ImGui::Dummy(size);
        return;
    }
    if (ev.curve_alpha_deg.size() < 2) return;
    ImGui::TextUnformatted("Lift Coefficient (CL vs Alpha)");
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const ImVec2 size(std::max(140.0f, avail.x), 118.0f);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    const ImVec2 p1(p0.x + size.x, p0.y + size.y);
    ImDrawList *dl = ImGui::GetWindowDrawList();

    dl->AddRectFilled(p0, p1, IM_COL32(250, 252, 255, 255), 4.0f);
    dl->AddRect(p0, p1, IM_COL32(204, 213, 224, 255), 4.0f);

    const float pad_l = 28.0f, pad_r = 10.0f, pad_t = 10.0f, pad_b = 18.0f;
    const float gx0 = p0.x + pad_l, gx1 = p1.x - pad_r;
    const float gy0 = p0.y + pad_t, gy1 = p1.y - pad_b;

    for (int g = 0; g <= 3; ++g) {
        const float t = static_cast<float>(g) / 3.0f;
        const float y = gy0 + t * (gy1 - gy0);
        dl->AddLine(ImVec2(gx0, y), ImVec2(gx1, y), IM_COL32(230, 236, 244, 255));
    }

    const float cl_min = -0.3f, cl_max = 1.6f;
    auto to_px = [&](float alpha, float cl) -> ImVec2 {
        const float u = (alpha + 4.0f) / 18.0f;
        const float v = std::clamp((cl - cl_min) / (cl_max - cl_min), 0.0f, 1.0f);
        return ImVec2(gx0 + u * (gx1 - gx0), gy1 - v * (gy1 - gy0));
    };

    for (std::size_t i = 0; i + 1 < ev.curve_alpha_deg.size(); ++i) {
        dl->AddLine(to_px(ev.curve_alpha_deg[i], ev.curve_cl[i]),
                    to_px(ev.curve_alpha_deg[i + 1], ev.curve_cl[i + 1]),
                    IM_COL32(37, 99, 235, 255), 2.2f);
    }
    dl->AddText(ImVec2(p0.x + 4.0f, gy0), IM_COL32(95, 108, 125, 255), "1.6");
    dl->AddText(ImVec2(p0.x + 4.0f, gy1 - 12.0f), IM_COL32(95, 108, 125, 255), "-.3");
    dl->AddText(ImVec2(gx0, p1.y - 16.0f), IM_COL32(95, 108, 125, 255), "-4 deg");
    dl->AddText(ImVec2(gx1 - 42.0f, p1.y - 16.0f), IM_COL32(95, 108, 125, 255), "+14 deg");
    ImGui::Dummy(size);
}

bool draw_interactive_2d_sketch_canvas(CustomPartParams &part) {
    bool modified = false;
    ImGui::Text("Interactive 2D Sketch (Drag blue handle in XY):");
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const ImVec2 size(std::max(150.0f, avail.x), 116.0f);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    const ImVec2 p1(p0.x + size.x, p0.y + size.y);
    ImDrawList *dl = ImGui::GetWindowDrawList();

    dl->AddRectFilled(p0, p1, IM_COL32(252, 253, 255, 255), 4.0f);
    dl->AddRect(p0, p1, IM_COL32(198, 208, 222, 255), 4.0f);
    const float ox = p0.x + 26.0f;
    const float oy = 0.5f * (p0.y + p1.y);
    dl->AddLine(ImVec2(p0.x + 6.0f, oy), ImVec2(p1.x - 6.0f, oy), IM_COL32(226, 232, 240, 255), 1.0f);
    dl->AddLine(ImVec2(ox, p0.y + 6.0f), ImVec2(ox, p1.y - 6.0f), IM_COL32(226, 232, 240, 255), 1.0f);

    const float px_per_m = (size.x - 44.0f) / 0.62f;
    const float len_px = std::clamp(part.length_m * px_per_m, 12.0f, size.x - 42.0f);
    const float half_w_px = std::clamp(part.width_m * 0.5f * px_per_m, 6.0f, 44.0f);
    const ImVec2 r0(ox, oy - half_w_px);
    const ImVec2 r1(ox + len_px, oy + half_w_px);
    dl->AddRectFilled(r0, r1, IM_COL32(219, 234, 254, 180), 3.0f);
    dl->AddRect(r0, r1, IM_COL32(37, 99, 235, 255), 3.0f, 0, 1.8f);
    if (part.hole_radius_m > 0.001f) {
        dl->AddCircle(ImVec2(ox + len_px, oy), std::clamp(part.hole_radius_m * px_per_m, 3.0f, 22.0f),
                      IM_COL32(220, 38, 38, 255), 16, 1.5f);
    }
    const ImVec2 handle(ox + len_px, oy - half_w_px);
    dl->AddCircleFilled(handle, 5.5f, IM_COL32(37, 99, 235, 255));
    char dim_lbl[64];
    std::snprintf(dim_lbl, sizeof(dim_lbl), "%.0f x %.0f mm", part.length_m * 1000.0f, part.width_m * 1000.0f);
    dl->AddText(ImVec2(p0.x + 8.0f, p1.y - 16.0f), IM_COL32(71, 85, 105, 255), dim_lbl);

    ImGui::InvisibleButton("##sketch2d_canvas", size);
    if (ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Left)) {
        const ImVec2 mp = ImGui::GetIO().MousePos;
        part.length_m = std::clamp((mp.x - ox) / px_per_m, 0.04f, 0.60f);
        part.width_m = std::clamp((std::abs(oy - mp.y) * 2.0f) / px_per_m, 0.015f, 0.25f);
        modified = true;
    }
    return modified;
}

void draw_view_cube_and_triad(ImDrawList *dl, ImVec2 vp_pos, ImVec2 vp_size,
                              CameraOrbitState &cam, ViewportLayout layout) {
    // 1. Bottom-left RGB Axis Triad
    const ImVec2 origin(vp_pos.x + 42.0f, vp_pos.y + vp_size.y - 42.0f);
    const float yaw = cam.yaw_deg * kPi / 180.0f;
    const float pitch = cam.pitch_deg * kPi / 180.0f;
    auto proj_dir = [&](float dx, float dy, float dz) -> ImVec2 {
        const float cx = -std::sin(yaw) * dx + std::cos(yaw) * dy;
        const float cy = -std::sin(pitch) * (std::cos(yaw) * dx + std::sin(yaw) * dy) + std::cos(pitch) * dz;
        return ImVec2(origin.x + cx * 28.0f, origin.y - cy * 28.0f);
    };
    const ImVec2 ax = proj_dir(1, 0, 0);
    const ImVec2 ay = proj_dir(0, 1, 0);
    const ImVec2 az = proj_dir(0, 0, 1);
    dl->AddLine(origin, ax, IM_COL32(215, 55, 55, 255), 2.2f);
    dl->AddLine(origin, ay, IM_COL32(45, 165, 68, 255), 2.2f);
    dl->AddLine(origin, az, IM_COL32(37, 99, 235, 255), 2.2f);
    dl->AddText(ax, IM_COL32(190, 35, 35, 255), "X");
    dl->AddText(ay, IM_COL32(30, 130, 50, 255), "Y");
    dl->AddText(az, IM_COL32(25, 80, 210, 255), "Z");

    // 2. Quadrant divider lines & clean labels in Ortho 4-View
    if (layout == ViewportLayout::Ortho4View) {
        const float mx = vp_pos.x + vp_size.x * 0.5f;
        const float my = vp_pos.y + vp_size.y * 0.5f;
        dl->AddLine(ImVec2(mx, vp_pos.y), ImVec2(mx, vp_pos.y + vp_size.y), IM_COL32(180, 192, 208, 255), 1.5f);
        dl->AddLine(ImVec2(vp_pos.x, my), ImVec2(vp_pos.x + vp_size.x, my), IM_COL32(180, 192, 208, 255), 1.5f);
        dl->AddText(ImVec2(vp_pos.x + 10, vp_pos.y + 8), IM_COL32(45, 55, 72, 255), "TOP (Z+)");
        dl->AddText(ImVec2(mx + 10, vp_pos.y + 8), IM_COL32(45, 55, 72, 255), "SIDE (Y+)");
        dl->AddText(ImVec2(vp_pos.x + 10, my + 8), IM_COL32(45, 55, 72, 255), "FRONT (X+)");
        dl->AddText(ImVec2(mx + 10, my + 8), IM_COL32(45, 55, 72, 255), "3D ISO");
    }

    // 3. Top-right ViewCube control strip
    const ImVec2 vc_pos(vp_pos.x + vp_size.x - 166.0f, vp_pos.y + 12.0f);
    dl->AddRectFilled(vc_pos, ImVec2(vc_pos.x + 154.0f, vc_pos.y + 30.0f), IM_COL32(255, 255, 255, 232), 5.0f);
    dl->AddRect(vc_pos, ImVec2(vc_pos.x + 154.0f, vc_pos.y + 30.0f), IM_COL32(192, 203, 218, 255), 5.0f);

    const char *labels[4] = {"Top", "Front", "Side", "Iso"};
    const float yaws[4] = {0.0f, 0.0f, 90.0f, 42.0f};
    const float pitches[4] = {84.0f, 2.0f, 2.0f, 28.0f};
    for (int i = 0; i < 4; ++i) {
        const ImVec2 b0(vc_pos.x + 5.0f + i * 37.0f, vc_pos.y + 4.0f);
        const ImVec2 b1(b0.x + 33.0f, b0.y + 22.0f);
        const ImVec2 mp = ImGui::GetIO().MousePos;
        const bool hovered = mp.x >= b0.x && mp.x <= b1.x && mp.y >= b0.y && mp.y <= b1.y;
        dl->AddRectFilled(b0, b1, hovered ? IM_COL32(219, 234, 254, 255) : IM_COL32(241, 245, 249, 255), 3.0f);
        dl->AddText(ImVec2(b0.x + 4.0f, b0.y + 4.0f), IM_COL32(30, 41, 59, 255), labels[i]);
        if (hovered && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
            cam.yaw_deg = yaws[i];
            cam.pitch_deg = pitches[i];
        }
    }
}

} // namespace

void AppWorkbench::draw_menu_bar() {
    if (!ImGui::BeginMenuBar()) return;

    if (ImGui::BeginMenu("File")) {
        if (ImGui::MenuItem("New Multirotor")) new_project(VehicleFamily::Multirotor);
        if (ImGui::MenuItem("New Fixed-Wing Airplane")) new_project(VehicleFamily::FixedWing);
        if (ImGui::MenuItem("New Helicopter")) new_project(VehicleFamily::Helicopter);
        if (ImGui::MenuItem("New VTOL Tiltrotor")) new_project(VehicleFamily::VTOL);
        if (ImGui::MenuItem("New Twin-Float Seaplane")) new_project(VehicleFamily::Seaplane);
        if (ImGui::MenuItem("New Swept Jet Aircraft")) new_project(VehicleFamily::Jet);
        if (ImGui::MenuItem("New Insect Micro-Flapper MAV")) new_project(VehicleFamily::InsectFlapper);
        if (ImGui::MenuItem("New Morphing-Wing Flyer (PigeonBot)")) new_project(VehicleFamily::MorphingWing);
        if (ImGui::MenuItem("New Cargo Slung-Load Hex (Carrier)")) new_project(VehicleFamily::CargoUAV);
        if (ImGui::MenuItem("New VTOL Tailsitter (dRehmFlight)")) new_project(VehicleFamily::Tailsitter);
        if (ImGui::MenuItem("New Swept Flying Wing (Project-Air)")) new_project(VehicleFamily::FlyingWing);
        if (ImGui::MenuItem("New 2-Stage Rocket / Hypersonic (Phase 4)")) new_project(VehicleFamily::RocketSpacecraft);
        if (ImGui::MenuItem("New Transonic Airliner (NASA CRM)")) new_project(VehicleFamily::Airliner);
        if (ImGui::MenuItem("New Custom Part Sketch")) new_project(VehicleFamily::CustomPart);
        ImGui::Separator();
        if (ImGui::MenuItem("Open Project (.json)...")) {
            const auto path = native_open_file_dialog("Aerodynamics Lab Project", "json");
            if (!path.empty()) {
                open_project_file(std::filesystem::path(path));
            }
        }
        if (ImGui::MenuItem("Save Project")) {
            if (!doc_meta.active_file_path.empty()) {
                save_project_file(std::filesystem::path(doc_meta.active_file_path));
            } else {
                const auto path = native_save_file_dialog("project.v2.json", "JSON Project", "json");
                if (!path.empty()) {
                    save_project_file(std::filesystem::path(path));
                }
            }
        }
        if (ImGui::MenuItem("Save Project Copy (Preserve ID)...")) {
            const auto path = native_save_file_dialog("project_copy.v2.json", "JSON Project", "json");
            if (!path.empty()) {
                save_project_copy_preserving_id(std::filesystem::path(path));
            }
        }
        if (ImGui::MenuItem("Fork As Independent Project (New ID)...")) {
            const auto path = native_save_file_dialog("project_fork.v2.json", "JSON Project", "json");
            if (!path.empty()) {
                fork_project_to_file(std::filesystem::path(path));
            }
        }
        if (ImGui::MenuItem("Save Version Snapshot")) {
            save_version_snapshot("Manual snapshot");
        }
        if (ImGui::BeginMenu("Restore Version Snapshot")) {
            const auto vers = list_versions();
            if (vers.empty()) {
                ImGui::MenuItem("No versions saved for this project", nullptr, false, false);
            } else {
                for (auto it = vers.rbegin(); it != vers.rend(); ++it) {
                    const std::string lbl = "v" + std::to_string(it->version) + " [" + it->id + "] " + it->note;
                    if (ImGui::MenuItem(lbl.c_str())) {
                        restore_version_snapshot(*it);
                    }
                }
            }
            ImGui::EndMenu();
        }
        if (ImGui::MenuItem("Restore Project Recovery Snapshot")) {
            restore_last_session();
        }
        ImGui::Separator();
        if (ImGui::MenuItem("Build Exact Part STEP/STL/DXF (OCCT Worker)")) {
            ipc_->launch_python_command("build-custom-part",
                                        ipc_->build_part_payload_json(params, ipc_->exports_dir()));
            show_part_export_modal = true;
        }
        if (ImGui::MenuItem("Export 2D Wing Drawing (SVG / DXF)")) {
            ipc_->launch_python_command("export-drawing",
                                        ipc_->build_drawing_payload_json(params, ipc_->exports_dir()));
        }
        if (ImGui::MenuItem("Export Full 2D Orthographic Blueprint + GD&T (.svg)")) {
            const auto out_dir = ipc_->exports_dir();
            std::error_code ec;
            lab::create_directories_long_safe(out_dir, ec);
            const auto svg_p = (out_dir / "vehicle_blueprint_gdnt.svg").string();
            if (export_vehicle_blueprint_svg(params, scene, evidence, svg_p)) {
                export_banner = "Saved 2D Orthographic GD&T Blueprint: " + svg_p;
            }
        }
        if (ImGui::MenuItem("Export HLR 2D Drawing + Section A-A + MBD PMI (OCCT)")) {
            ipc_->launch_python_command("drawing-mbd",
                                        ipc_->build_drawing_mbd_payload_json(params, scene, ipc_->exports_dir() / "drawing_mbd"));
        }
        if (ImGui::MenuItem("Export Assembly XCAF STEP Hierarchy (OCCT)")) {
            ipc_->launch_python_command("assembly-step",
                                        ipc_->build_assembly_step_payload_json(params, ipc_->exports_dir()));
        }
        if (ImGui::MenuItem("Export PBR Surface glTF 2.0 & Wavefront .obj (C++20)")) {
            const auto out_dir = ipc_->exports_dir();
            std::error_code ec;
            lab::create_directories_long_safe(out_dir, ec);
            std::vector<std::array<float, 3>> vp, vn;
            vp.reserve(scene.vertices.size());
            vn.reserve(scene.vertices.size());
            for (const auto &v : scene.vertices) {
                vp.push_back({v.px, v.py, v.pz});
                vn.push_back({v.nx, v.ny, v.nz});
            }
            const auto stem = (out_dir / "vehicle_pbr").string();
            if (lab::export_surface_gltf2_and_obj(vp, vn, scene.indices, stem)) {
                export_banner = "Exported glTF 2.0 + BIN + OBJ -> " + stem + ".gltf";
            }
        }
        if (ImGui::MenuItem("Export EWIS 3D Harness Bundle + Nailboard (SVG/DXF/STEP)")) {
            ipc_->launch_python_command("ewis-harness",
                                        ipc_->build_ewis_payload_json(params, evidence, ipc_->exports_dir() / "ewis"));
        }
        if (ImGui::MenuItem("Export ECAD IDF 3.0 (.emn/.emp) + 3D PCB STEP + DRC")) {
            ipc_->launch_python_command("ecad-mcad",
                                        ipc_->build_ecad_payload_json(params, ipc_->exports_dir() / "ecad"));
        }
        if (ImGui::MenuItem("Export Traceable HTML Engineering Report (.html)")) {
            const auto rep_p = lab::resolve_writable_state_dir(repo_root_, "reports") / "aerodynamics_lab_report.html";
            std::ostringstream js;
            js << "{\n  \"project_name\": \"" << params.project_name << "\",\n"
               << "  \"wingspan_m\": " << params.wingspan_m << ",\n"
               << "  \"airspeed_m_s\": " << params.airspeed_m_s << ",\n"
               << "  \"mass_kg\": " << std::max(0.1, evidence.total_mass_kg) << ",\n"
               << "  \"cl\": " << evidence.cl << ",\n"
               << "  \"cd\": " << std::max(0.01, evidence.cd) << ",\n"
               << "  \"structural_fos\": " << evidence.structural_fos << ",\n"
               << "  \"output_html\": \"" << rep_p.generic_string() << "\"\n}";
            ipc_->launch_python_command("export-html-report", js.str());
            export_banner = "Exported HTML Engineering Report -> " + rep_p.string();
        }
        if (ImGui::MenuItem("Save Session Python Macro (.py)")) {
            const auto mpath = lab::resolve_writable_state_dir(repo_root_, "journals") / "session_macro.py";
            export_banner = save_macro_script()
                                ? ("Saved SDK Macro -> " + mpath.string())
                                : "Failed writing session macro script";
        }
        ImGui::Separator();
        if (ImGui::MenuItem("Exit")) {
            request_app_exit = true;
        }
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu("Edit")) {
        if (ImGui::MenuItem("Undo", "Ctrl+Z", false, !undo_stack_.empty())) undo();
        if (ImGui::MenuItem("Redo", "Ctrl+Y", false, !redo_stack_.empty())) redo();
        ImGui::Separator();
        if (ImGui::MenuItem("Reset Camera View")) {
            camera = CameraOrbitState{};
        }
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu("View")) {
        if (ImGui::MenuItem("Single 3D Perspective", nullptr, viewport_layout == ViewportLayout::Single3D))
            viewport_layout = ViewportLayout::Single3D;
        if (ImGui::MenuItem("4-Quadrant Engineering View (Top/Side/Front/Iso)", nullptr, viewport_layout == ViewportLayout::Ortho4View))
            viewport_layout = ViewportLayout::Ortho4View;
        ImGui::Separator();
        if (ImGui::MenuItem("Shaded + CAD Edges", nullptr, shading_mode == ShadingMode::ShadedEdges))
            shading_mode = ShadingMode::ShadedEdges;
        if (ImGui::MenuItem("Shaded Smooth", nullptr, shading_mode == ShadingMode::ShadedOnly))
            shading_mode = ShadingMode::ShadedOnly;
        if (ImGui::MenuItem("Wireframe", nullptr, shading_mode == ShadingMode::Wireframe))
            shading_mode = ShadingMode::Wireframe;
        if (ImGui::MenuItem("Aerodynamic Cp Contour", nullptr, shading_mode == ShadingMode::SurfaceCp)) {
            shading_mode = ShadingMode::SurfaceCp;
            rebuild_geometry();
        }
        if (ImGui::MenuItem("Structural Von Mises Stress Heatmap", nullptr, shading_mode == ShadingMode::StressVonMises)) {
            shading_mode = ShadingMode::StressVonMises;
            rebuild_geometry();
        }
        if (ImGui::MenuItem("Class-A Zebra Reflection Stripes", nullptr, shading_mode == ShadingMode::ZebraStripes)) {
            shading_mode = ShadingMode::ZebraStripes;
            rebuild_geometry();
        }
        if (ImGui::MenuItem("Class-A Mean Curvature Heatmap", nullptr, shading_mode == ShadingMode::SurfaceCurvature)) {
            shading_mode = ShadingMode::SurfaceCurvature;
            rebuild_geometry();
        }
        if (ImGui::MenuItem("3D Viscous CFD Cf / y+ Map", nullptr, shading_mode == ShadingMode::ViscousYPlusThermal)) {
            shading_mode = ShadingMode::ViscousYPlusThermal;
            rebuild_geometry();
        }
        if (ImGui::MenuItem("Nonlinear Plasticity / Composite Damage", nullptr, shading_mode == ShadingMode::PlasticCompositeDamage)) {
            shading_mode = ShadingMode::PlasticCompositeDamage;
            rebuild_geometry();
        }
        if (ImGui::MenuItem("Load 2,000-Part GPU-Instanced Wingbox", nullptr, params.family == VehicleFamily::Benchmark2000)) {
            switch_family(VehicleFamily::Benchmark2000);
        }
        ImGui::Separator();
        if (ImGui::MenuItem("Section / Cut View (3D Clip Plane)", nullptr, section_cut.enabled)) {
            section_cut.enabled = !section_cut.enabled;
            if (section_cut.enabled) recenter_section_cut();
        }
        ImGui::MenuItem("Flip Section Cut Side", nullptr, &section_cut.flip, section_cut.enabled);
        ImGui::MenuItem("Show Section Plane Frame", nullptr, &section_cut.show_plane_guide, section_cut.enabled);
        ImGui::Separator();
        ImGui::MenuItem("Show Vortex & 3D CFD Streamlines", nullptr, &params.show_streamlines);
        ImGui::MenuItem("Show Vortex Wake Lines", nullptr, &show_wake);
        ImGui::MenuItem("Show CoG Datum", nullptr, &show_cog);
        ImGui::MenuItem("Dark Viewport Canvas", nullptr, &dark_canvas);
        ImGui::Separator();
        if (ImGui::MenuItem("Display Units: Metric (SI)", nullptr, params.unit_system == DisplayUnitSystem::MetricSI)) {
            params.unit_system = DisplayUnitSystem::MetricSI;
        }
        if (ImGui::MenuItem("Display Units: Aviation Imperial (ft / kts / lbf)", nullptr, params.unit_system == DisplayUnitSystem::AviationImperial)) {
            params.unit_system = DisplayUnitSystem::AviationImperial;
        }
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu("Sketch")) {
        if (ImGui::MenuItem("Open Freeform Constraint Sketcher & OCCT Studio", nullptr, freeform_ui.open_window)) {
            freeform_ui.open_window = !freeform_ui.open_window;
            init_default_freeform_sketch(params.active_part);
        }
        if (ImGui::MenuItem("Pick 3D Face as Sketch Plane", "Ctrl+Click", freeform_ui.pick_face_mode)) {
            freeform_ui.pick_face_mode = !freeform_ui.pick_face_mode;
        }
        if (ImGui::MenuItem("New Freeform OCCT Solid Part")) {
            push_undo_snapshot();
            params.active_part.freeform_mode = true;
            params.active_part.sketch_kind = SketchShapeKind::FreeformBrep;
            init_default_freeform_sketch(params.active_part);
            freeform_ui.open_window = true;
            switch_family(VehicleFamily::CustomPart);
            trigger_freeform_occt_build();
        }
        ImGui::Separator();
        if (ImGui::MenuItem("New Rounded Plate / Arm Sketch")) {
            push_undo_snapshot();
            params.active_part.sketch_kind = SketchShapeKind::RoundedPlate;
            params.active_part.revolve_360 = false;
            switch_family(VehicleFamily::CustomPart);
        }
        if (ImGui::MenuItem("New Ducted Shroud / Ring Sketch")) {
            push_undo_snapshot();
            params.active_part.sketch_kind = SketchShapeKind::RingDuct;
            params.active_part.revolve_360 = false;
            switch_family(VehicleFamily::CustomPart);
        }
        if (ImGui::MenuItem("New NACA Airfoil Rib Sketch")) {
            push_undo_snapshot();
            params.active_part.sketch_kind = SketchShapeKind::AirfoilSection;
            params.active_part.revolve_360 = false;
            switch_family(VehicleFamily::CustomPart);
        }
        ImGui::Separator();
        if (ImGui::MenuItem("New Custom Propeller Blade")) {
            push_undo_snapshot();
            params.active_part.sketch_kind = SketchShapeKind::CustomPropeller;
            params.active_part.revolve_360 = false;
            switch_family(VehicleFamily::CustomPart);
        }
        if (ImGui::MenuItem("New Custom Body Shell")) {
            push_undo_snapshot();
            params.active_part.sketch_kind = SketchShapeKind::CustomBodyShell;
            params.active_part.revolve_360 = false;
            switch_family(VehicleFamily::CustomPart);
        }
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu("Model")) {
        if (ImGui::MenuItem("Standard Part & Propulsion Library (170 Items)", nullptr, lib_mates_ui.open_library_window)) {
            lib_mates_ui.open_library_window = !lib_mates_ui.open_library_window;
        }
        if (ImGui::MenuItem("Multi-Body Mechanical Mates & Kinematics", nullptr, lib_mates_ui.open_mates_window)) {
            lib_mates_ui.open_mates_window = !lib_mates_ui.open_mates_window;
        }
        ImGui::Separator();
        if (ImGui::MenuItem("Attach / Swap Custom Part on Current Aircraft", nullptr, params.attach_custom_part)) {
            push_undo_snapshot();
            params.attach_custom_part = !params.attach_custom_part;
            rebuild_geometry();
        }
        if (ImGui::MenuItem("Toggle 360 deg Revolve Feature", nullptr, params.active_part.revolve_360)) {
            push_undo_snapshot();
            params.active_part.revolve_360 = !params.active_part.revolve_360;
            rebuild_geometry();
        }
        if (ImGui::MenuItem("Quad Circular Pattern (4x)")) {
            push_undo_snapshot();
            params.active_part.circular_pattern_count = 4;
            rebuild_geometry();
        }
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu("Aero")) {
        if (ImGui::MenuItem("Enable Cp Pressure Surface View")) {
            shading_mode = ShadingMode::SurfaceCp;
            rebuild_geometry();
        }
        if (ImGui::MenuItem("Run Embedded 3D CFD/FEA Mesher & Solver")) {
            trigger_embedded_cfd_fea_solve();
        }
        if (ImGui::MenuItem("Run Lifting-Line / Fixed-Wing Solver (Python)")) {
            ipc_->launch_python_command("fixed-wing-sim", ipc_->build_project_payload_json(params));
        }
        if (ImGui::MenuItem("Evaluate Assembly Layout & BOM")) {
            ipc_->launch_python_command("layout-bom", ipc_->build_project_payload_json(params));
        }
        if (ImGui::MenuItem("Export OpenFOAM + CalculiX CFD/FEA Deck")) {
            trigger_embedded_cfd_fea_solve();
        }
        if (ImGui::MenuItem("Run Multiphysics Audit (Acoustics / VRS / Cav / RCS)")) {
            ipc_->launch_python_command("multiphysics-audit", ipc_->build_project_payload_json(params));
        }
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu("Flight")) {
        if (ImGui::MenuItem("Run 6-DoF RK4 Flight Simulation (C++20)")) {
            ipc_->run_cpp_rk4_multirotor(params, evidence);
            if (viewport_) viewport_->upload_trajectory_path(evidence.traj_pos_m);
        }
        if (ImGui::MenuItem("Run 6-DoF Fixed-Wing Mission (Python Worker)")) {
            ipc_->launch_python_command("6dof-fixed-wing", ipc_->build_project_payload_json(params));
        }
        if (ImGui::MenuItem("Run VTOL Transition Corridor")) {
            ipc_->launch_python_command("vtol-transition", ipc_->build_project_payload_json(params));
        }
        if (ImGui::MenuItem("Run Helicopter Autorotation Sim")) {
            ipc_->launch_python_command("autorotation-sim", ipc_->build_project_payload_json(params));
        }
        if (ImGui::MenuItem("Run Adverse Weather / Icing Check")) {
            ipc_->launch_python_command("adverse-weather", ipc_->build_project_payload_json(params));
        }
        ImGui::Separator();
        if (ImGui::MenuItem("Physical Autopilot HIL (Pixhawk / ArduPilot USB COM)")) {
            ipc_->launch_python_command("hil-probe", "{\"mode\": \"live_serial\", \"rc_throttle\": 0.58}");
            show_part_export_modal = true;
        }
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu("Verification")) {
        if (ImGui::MenuItem("Open Verification & Benchmark Scorecard")) show_verification_modal = true;
        if (ImGui::MenuItem("Open MMS / GCI / AMR / Adjoint V&V Suite")) {
            params.show_engineering_suites = true;
            params.suites_active_tab = 3;
        }
        if (ImGui::MenuItem("Command Palette (Search & Remap Keys)", "Ctrl+K")) show_command_palette = true;
        if (ImGui::MenuItem("Open Failure Atlas (10 Curated Crash Cases)")) show_failure_atlas_modal = true;
        if (ImGui::MenuItem("Progressive Stress & Failure-Boundary Search (Modes 1-5)")) {
            show_boundary_search_window = true;
            boundary_dirty = true;
        }
        if (ImGui::MenuItem("Run Twin % Source Comparison")) {
            ipc_->launch_python_command("compare-source", ipc_->build_compare_payload_json(params, evidence));
        }
        if (ImGui::MenuItem("Run Bounded Parameter Sweep")) {
            ipc_->launch_python_command("bounded-sweep", ipc_->build_project_payload_json(params));
        }
        if (ImGui::MenuItem("Equations & Physical Limits Reference")) show_equations_modal = true;
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu("Pro Tools")) {
        if (ImGui::MenuItem("Unified CAE Workflow & Post-Processor", nullptr, params.open_unified_workflow)) {
            params.open_unified_workflow = !params.open_unified_workflow;
        }
        if (ImGui::MenuItem("Visual Control Node Editor (MISRA-C)", nullptr, params.open_node_editor)) {
            params.open_node_editor = !params.open_node_editor;
        }
        if (ImGui::MenuItem("Interactive 2D Y14.5 Drawing Sheet", nullptr, params.open_drawing_sheet)) {
            params.open_drawing_sheet = !params.open_drawing_sheet;
        }
        if (ImGui::MenuItem("Parametric Variables & Config Table", nullptr, params.open_variables_window)) {
            params.open_variables_window = !params.open_variables_window;
        }
        if (ImGui::MenuItem("Embedded Python Console (AerolabSession)", nullptr, params.open_python_console)) {
            params.open_python_console = !params.open_python_console;
        }
        if (ImGui::MenuItem("Verified Reference Tutorial Gallery", nullptr, params.open_tutorial_gallery)) {
            params.open_tutorial_gallery = !params.open_tutorial_gallery;
        }
        if (ImGui::MenuItem("Live VLM Polars & CFD Convergence", nullptr, params.open_polar_convergence)) {
            params.open_polar_convergence = !params.open_polar_convergence;
        }
        if (ImGui::MenuItem("Serverless Peer Sharing (.aerobundle)", nullptr, params.open_peer_sharing)) {
            params.open_peer_sharing = !params.open_peer_sharing;
        }
        ImGui::Separator();
        bool no_py = params.no_python_mode;
        if (ImGui::MenuItem("Zero-Python C++20 Engine Mode (--no-python)", nullptr, &no_py)) {
            set_no_python_mode(no_py);
        }
        if (ImGui::BeginMenu("CAD Navigation Preset")) {
            if (ImGui::MenuItem("Standard (L/R Orbit, Shift Pan)", nullptr, params.nav_preset == CadNavPreset::Standard))
                params.nav_preset = CadNavPreset::Standard;
            if (ImGui::MenuItem("Fusion 360 (MMB Pan, Shift+MMB Orbit)", nullptr, params.nav_preset == CadNavPreset::Fusion360))
                params.nav_preset = CadNavPreset::Fusion360;
            if (ImGui::MenuItem("SolidWorks (MMB Orbit, Ctrl+MMB Pan)", nullptr, params.nav_preset == CadNavPreset::SolidWorks))
                params.nav_preset = CadNavPreset::SolidWorks;
            if (ImGui::MenuItem("Blender (MMB Orbit, Shift+MMB Pan)", nullptr, params.nav_preset == CadNavPreset::Blender))
                params.nav_preset = CadNavPreset::Blender;
            if (ImGui::MenuItem("Siemens NX (MMB Orbit, Shift/RMB Pan)", nullptr, params.nav_preset == CadNavPreset::SiemensNX))
                params.nav_preset = CadNavPreset::SiemensNX;
            ImGui::EndMenu();
        }
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu("Help")) {
        if (ImGui::MenuItem("About Aerodynamics Lab")) show_about_modal = true;
        ImGui::EndMenu();
    }

    ImGui::EndMenuBar();
}

void AppWorkbench::draw_quick_toolstrip() {
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(6.0f, 4.0f));
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(4.0f, 4.0f));
    if (ImGui::Button("Multirotor")) switch_family(VehicleFamily::Multirotor);
    ImGui::SameLine();
    if (ImGui::Button("Fixed-Wing")) switch_family(VehicleFamily::FixedWing);
    ImGui::SameLine();
    if (ImGui::Button("Helicopter")) switch_family(VehicleFamily::Helicopter);
    ImGui::SameLine();
    if (ImGui::Button("VTOL")) switch_family(VehicleFamily::VTOL);
    ImGui::SameLine();
    if (ImGui::Button("Seaplane")) switch_family(VehicleFamily::Seaplane);
    ImGui::SameLine();
    if (ImGui::Button("Jet")) switch_family(VehicleFamily::Jet);
    ImGui::SameLine();
    if (ImGui::Button("Insect MAV")) switch_family(VehicleFamily::InsectFlapper);
    ImGui::SameLine();
    if (ImGui::Button("Morph Wing")) switch_family(VehicleFamily::MorphingWing);
    ImGui::SameLine();
    if (ImGui::Button("Cargo")) switch_family(VehicleFamily::CargoUAV);
    ImGui::SameLine();
    if (ImGui::Button("Tailsitter")) switch_family(VehicleFamily::Tailsitter);
    ImGui::SameLine();
    if (ImGui::Button("FlyWing")) switch_family(VehicleFamily::FlyingWing);
    ImGui::SameLine();
    if (ImGui::Button("Rocket")) switch_family(VehicleFamily::RocketSpacecraft);
    ImGui::SameLine();
    if (ImGui::Button("Airliner")) switch_family(VehicleFamily::Airliner);
    ImGui::SameLine();
    if (ImGui::Button("Human Scale")) switch_family(VehicleFamily::HumanScale);
    ImGui::SameLine();
    if (ImGui::Button("Part Designer")) switch_family(VehicleFamily::CustomPart);

    // Row 2: CAD Assembly, Motion, Multiphysics & Solver Tools
    if (ImGui::Button(freeform_ui.open_window ? "Sketcher: ON" : "Sketch 2D/OCCT")) {
        freeform_ui.open_window = !freeform_ui.open_window;
        init_default_freeform_sketch(params.active_part);
    }
    ImGui::SameLine();
    if (ImGui::Button(freeform_ui.pick_face_mode ? "Pick Face: ON" : "Pick Face")) {
        freeform_ui.pick_face_mode = !freeform_ui.pick_face_mode;
    }
    ImGui::SameLine();
    if (ImGui::Button(freeform_ui.canvas_3d_sketch_mode ? "3D Sketch: ON" : "3D Sketch")) {
        freeform_ui.canvas_3d_sketch_mode = !freeform_ui.canvas_3d_sketch_mode;
        if (freeform_ui.canvas_3d_sketch_mode) {
            init_default_freeform_sketch(params.active_part);
            if (freeform_ui.active_tool == SketchTool::SelectDrag) freeform_ui.active_tool = SketchTool::DrawLine;
        }
    }
    ImGui::SameLine();
    const char *pick_acts[] = {"Sketch", "FEA SPC", "FEA Load", "CFD Inlet", "CFD Outlet"};
    ImGui::SetNextItemWidth(92.0f);
    ImGui::Combo("##PickAction", &params.pick_face_action, pick_acts, 5);
    ImGui::SameLine();
    if (ImGui::Button(params.explode_factor > 0.1f ? "Assemble" : "Explode")) {
        params.explode_factor = (params.explode_factor > 0.1f) ? 0.0f : 1.0f;
        rebuild_geometry();
    }
    ImGui::SameLine();
    if (ImGui::Button(section_cut.enabled ? "Cut View: ON" : "Cut View")) {
        section_cut.enabled = !section_cut.enabled;
        if (section_cut.enabled) recenter_section_cut();
    }
    ImGui::SameLine();
    if (ImGui::Button(params.motion_study_active ? "Motion: ON" : "Motion")) {
        params.motion_study_active = !params.motion_study_active;
    }
    ImGui::SameLine();
    if (ImGui::Button("Failure Atlas")) show_failure_atlas_modal = true;
    ImGui::SameLine();
    if (ImGui::Button(show_boundary_search_window ? "Stress Search: ON" : "Stress Search")) {
        show_boundary_search_window = !show_boundary_search_window;
        if (show_boundary_search_window) boundary_dirty = true;
    }
    ImGui::SameLine();
    if (ImGui::Button(params.show_rc_hud ? "RC HUD: ON" : "RC Stick")) {
        params.show_rc_hud = !params.show_rc_hud;
    }
    ImGui::SameLine();
    if (ImGui::Button(viewport_layout == ViewportLayout::Single3D ? "4-View" : "Single 3D")) {
        viewport_layout = (viewport_layout == ViewportLayout::Single3D) ? ViewportLayout::Ortho4View : ViewportLayout::Single3D;
    }
    ImGui::SameLine();
    const char *shade_lbl = (shading_mode == ShadingMode::SurfaceCp) ? "Stress FEA" : (shading_mode == ShadingMode::StressVonMises ? "CAD Edges" : "Cp Map");
    if (ImGui::Button(shade_lbl)) {
        shading_mode = (shading_mode == ShadingMode::SurfaceCp) ? ShadingMode::StressVonMises
                                                                 : (shading_mode == ShadingMode::StressVonMises ? ShadingMode::ShadedEdges : ShadingMode::SurfaceCp);
        rebuild_geometry();
    }
    ImGui::SameLine();
    if (ImGui::Button("Run 3D CFD/FEA")) {
        trigger_embedded_cfd_fea_solve();
    }
    ImGui::SameLine();
    if (ImGui::Button("Viscous 3D")) {
        run_viscous_3d_cfd_cpp();
    }
    ImGui::SameLine();
    if (ImGui::Button("NL FEA")) {
        run_nonlinear_fea_cpp();
    }
    ImGui::SameLine();
    if (ImGui::Button(shading_mode == ShadingMode::ZebraStripes ? "Zebra: ON" : "Zebra")) {
        shading_mode = (shading_mode == ShadingMode::ZebraStripes) ? ShadingMode::ShadedEdges : ShadingMode::ZebraStripes;
        rebuild_geometry();
    }
    ImGui::SameLine();
    if (ImGui::Button("Run 6-DoF")) {
        ipc_->run_cpp_rk4_multirotor(params, evidence);
        if (viewport_) viewport_->upload_trajectory_path(evidence.traj_pos_m);
    }
    ImGui::SameLine();
    if (ImGui::Button(lib_mates_ui.open_library_window ? "Library: ON" : "Library (170)")) {
        lib_mates_ui.open_library_window = !lib_mates_ui.open_library_window;
    }
    ImGui::SameLine();
    if (ImGui::Button(lib_mates_ui.open_mates_window ? "Mates: ON" : "Mates")) {
        lib_mates_ui.open_mates_window = !lib_mates_ui.open_mates_window;
    }
    ImGui::SameLine();
    if (ImGui::Button(params.show_engineering_suites ? "Suites: ON" : "Eng Suites")) {
        params.show_engineering_suites = !params.show_engineering_suites;
    }
    ImGui::SameLine();
    if (ImGui::Button(params.show_pfd_hud ? "HUD: ON" : "PFD HUD")) {
        params.show_pfd_hud = !params.show_pfd_hud;
    }
    ImGui::SameLine();
    if (ImGui::Button("Reset")) {
        camera = CameraOrbitState{};
    }
    ImGui::PopStyleVar(2);
    ImGui::Separator();
}

void AppWorkbench::draw_left_feature_tree() {
    ImGui::Begin("Model & Feature Tree");
    if (logo_tex_) {
        ImGui::Image(static_cast<ImTextureID>(logo_texture_id()), ImVec2(24.0f, 24.0f));
        ImGui::SameLine();
        ImGui::AlignTextToFramePadding();
    }
    ImGui::Text("Project: %s", params.project_name.c_str());
    ImGui::Separator();

    if (ImGui::CollapsingHeader("Feature History", ImGuiTreeNodeFlags_DefaultOpen)) {
        for (std::size_t i = 0; i < feature_tree.size(); ++i) {
            auto &node = feature_tree[i];
            ImGui::PushID(static_cast<int>(i));
            ImGui::BulletText("[%s] %s", node.kind.c_str(), node.label.c_str());
            ImGui::PopID();
        }
        if (ImGui::Button("Undo", ImVec2(64, 0))) undo();
        ImGui::SameLine();
        if (ImGui::Button("Redo", ImVec2(64, 0))) redo();
    }

    ImGui::Spacing();
    if (ImGui::CollapsingHeader("Assembly Components", ImGuiTreeNodeFlags_DefaultOpen)) {
        if (!scene.instances.empty()) {
            ImGui::TextDisabled("GPU-Instanced: %zu | BVH Overlaps: %d", scene.instances.size(), scene.bvh_overlap_pairs);
        }
        const int n_parts = static_cast<int>(scene.assembly_parts.size());
        if (n_parts > 48) {
            if (ImGui::BeginChild("##parts_clip_list", ImVec2(0.0f, 180.0f), true)) {
                ImGuiListClipper clipper;
                clipper.Begin(n_parts);
                while (clipper.Step()) {
                    for (int i = clipper.DisplayStart; i < clipper.DisplayEnd; ++i) {
                        const auto &part = scene.assembly_parts[i];
                        char label[160];
                        std::snprintf(label, sizeof(label), "%s  (%.3f kg)##p%d", part.name.c_str(), part.mass_kg, i);
                        if (ImGui::Selectable(label, selected_part_idx == i)) {
                            selected_part_idx = (selected_part_idx == i) ? -1 : i;
                            update_selection_presentation();
                        }
                    }
                }
            }
            ImGui::EndChild();
        } else {
            for (int i = 0; i < n_parts; ++i) {
                const auto &part = scene.assembly_parts[i];
                const ImVec4 badge = part.is_custom_part
                                         ? ImVec4(0.14f, 0.65f, 0.38f, 1.0f)
                                         : (i % 3 == 0 ? ImVec4(0.18f, 0.44f, 0.86f, 1.0f)
                                                       : (i % 3 == 1 ? ImVec4(0.88f, 0.56f, 0.14f, 1.0f)
                                                                     : ImVec4(0.42f, 0.48f, 0.58f, 1.0f)));
                ImGui::ColorButton("##p_swatch", badge, ImGuiColorEditFlags_NoTooltip | ImGuiColorEditFlags_NoPicker, ImVec2(10.0f, 10.0f));
                ImGui::SameLine();
                char label[160];
                std::snprintf(label, sizeof(label), "%s  (%.3f kg)", part.name.c_str(), part.mass_kg);
                if (ImGui::Selectable(label, selected_part_idx == i)) {
                    selected_part_idx = (selected_part_idx == i) ? -1 : i;
                    update_selection_presentation();
                }
            }
        }
    }

    ImGui::Spacing();
    if (ImGui::CollapsingHeader("Worker Status", ImGuiTreeNodeFlags_DefaultOpen)) {
        const auto st = ipc_->snapshot_status();
        const ImVec4 st_col = st.running
            ? ImVec4(0.12f, 0.36f, 0.78f, 1.0f)
            : (st.last_ok ? ImVec4(0.10f, 0.42f, 0.25f, 1.0f) : ImVec4(0.80f, 0.16f, 0.16f, 1.0f));
        ImGui::TextColored(st_col, "[%s] %s",
                           worker_lifecycle_state_name(st.lifecycle_state),
                           st.last_ok ? "OK" : (st.running ? "Active" : "Notice / Error"));
        if (!st.job_id.empty()) {
            ImGui::TextDisabled("Session %s | Job %s (%.0f ms)",
                                st.session_id.substr(0, 8).c_str(),
                                st.job_id.substr(0, 8).c_str(),
                                st.elapsed_ms);
        }
        ImGui::TextWrapped("%s", st.summary_line.c_str());
        if (!st.failure_reason.empty()) {
            ImGui::TextColored(ImVec4(0.78f, 0.18f, 0.16f, 1.0f), "Detail: %s", st.failure_reason.c_str());
        }
        if (st.running && ImGui::Button("Cancel Active Job")) {
            ipc_->cancel_active_job();
        }
        if (!export_banner.empty()) {
            ImGui::Separator();
            ImGui::TextWrapped("%s", export_banner.c_str());
        }
    }
    ImGui::End();
}

void AppWorkbench::draw_center_viewport(float dt_s) {
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
    ImGui::Begin("3D CAD Viewport");

    std::array<double, 3> v_pos{0.0, 0.0, 0.0};
    std::array<double, 4> v_quat{1.0, 0.0, 0.0, 0.0};
    if (evidence.has_trajectory && !evidence.traj_pos_m.empty()) {
        if (evidence.playing) {
            evidence.playback_time_s += dt_s;
            if (evidence.playback_time_s > evidence.duration_s) evidence.playback_time_s = 0.0f;
        }
        const float u = evidence.duration_s > 0.0f ? (evidence.playback_time_s / evidence.duration_s) : 0.0f;
        const std::size_t idx = std::min(evidence.traj_pos_m.size() - 1,
                                         static_cast<std::size_t>(u * static_cast<float>(evidence.traj_pos_m.size() - 1)));
        v_pos = evidence.traj_pos_m[idx];
        v_quat = evidence.traj_quat_wxyz[idx];
    }

    if (section_cut.enabled) {
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(8.0f, 5.0f));
        if (ImGui::BeginChild("##section_cut_strip", ImVec2(0.0f, 34.0f), false,
                              ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse)) {
            ImGui::AlignTextToFramePadding();
            ImGui::TextColored(ImVec4(0.84f, 0.36f, 0.04f, 1.0f), "Section Cut:");
            ImGui::SameLine();
            auto axis_btn = [&](const char *lbl, SectionCutAxis ax) {
                const bool active = (section_cut.axis == ax);
                if (active) {
                    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.15f, 0.39f, 0.92f, 1.0f));
                    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 1.0f, 1.0f, 1.0f));
                }
                if (ImGui::Button(lbl, ImVec2(26.0f, 0.0f))) {
                    section_cut.axis = ax;
                    recenter_section_cut();
                }
                if (active) ImGui::PopStyleColor(2);
                ImGui::SameLine();
            };
            axis_btn("X", SectionCutAxis::X);
            axis_btn("Y", SectionCutAxis::Y);
            axis_btn("Z", SectionCutAxis::Z);

            std::array<float, 3> bmin{-0.6f, -0.6f, -0.3f}, bmax{0.6f, 0.6f, 0.3f};
            if (viewport_) viewport_->scene_bounds(bmin, bmax);
            const int a = static_cast<int>(section_cut.axis);
            const float span = std::max(0.05f, bmax[a] - bmin[a]);
            const float pad = 0.05f * span;
            ImGui::SetNextItemWidth(std::max(110.0f, std::min(220.0f, ImGui::GetContentRegionAvail().x - 245.0f)));
            ImGui::SliderFloat("##cut_offset", &section_cut.offset_m, bmin[a] - pad, bmax[a] + pad, "%.3f m");
            ImGui::SameLine();
            ImGui::Checkbox("Flip", &section_cut.flip);
            ImGui::SameLine();
            ImGui::Checkbox("Frame", &section_cut.show_plane_guide);
            ImGui::SameLine();
            if (ImGui::Button("Center")) recenter_section_cut();
            ImGui::SameLine();
            if (ImGui::Button("Off")) section_cut.enabled = false;
        }
        ImGui::EndChild();
        ImGui::PopStyleVar();
    }

    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float bar_h = evidence.has_trajectory ? 34.0f : 0.0f;
    last_vp_w_ = std::max(64, static_cast<int>(avail.x));
    last_vp_h_ = std::max(64, static_cast<int>(avail.y - bar_h));

    const std::array<float, 3> gizmo_anchor{
        static_cast<float>(evidence.center_of_mass_m[0]) + params.transform_offset_m[0],
        static_cast<float>(evidence.center_of_mass_m[1]) + params.transform_offset_m[1],
        static_cast<float>(evidence.center_of_mass_m[2]) + params.transform_offset_m[2],
    };
    viewport_->render(last_vp_w_, last_vp_h_, camera, viewport_layout, shading_mode, dark_canvas,
                      show_wake, show_cog, evidence.center_of_mass_m, v_pos, v_quat,
                      cfd_fea_cache.has_field, section_cut,
                      params.show_isosurface, params.show_velocity_vectors,
                      params.show_transform_gizmo, gizmo_anchor, params.gizmo_axis);

    const ImVec2 vp_pos = ImGui::GetCursorScreenPos();
    const ImVec2 vp_size(static_cast<float>(last_vp_w_), static_cast<float>(last_vp_h_));
    ImGui::Image(static_cast<ImTextureID>(viewport_->texture_id()), vp_size, ImVec2(0, 1), ImVec2(1, 0));

    static int dragging_gizmo_ax = -1;
    if (!ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
        dragging_gizmo_ax = -1;
    }

    if (ImGui::IsItemHovered()) {
        const ImGuiIO &io = ImGui::GetIO();
        if (!io.WantTextInput && io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_Z, false)) {
            if (io.KeyShift) redo();
            else undo();
            export_banner = io.KeyShift ? "Redo applied (Ctrl+Shift+Z)" : "Undo applied (Ctrl+Z)";
        } else if (!io.WantTextInput && io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_Y, false)) {
            redo();
            export_banner = "Redo applied (Ctrl+Y)";
        }
        if (!io.WantTextInput && ImGui::IsKeyPressed(ImGuiKey_F, false) && viewport_) {
            std::array<float, 3> bmin{}, bmax{};
            viewport_->scene_bounds(bmin, bmax);
            camera.target_m = {0.5f * (bmin[0] + bmax[0]), 0.5f * (bmin[1] + bmax[1]), 0.5f * (bmin[2] + bmax[2])};
            const float dx = bmax[0] - bmin[0], dy = bmax[1] - bmin[1], dz = bmax[2] - bmin[2];
            const float diag = std::sqrt(dx * dx + dy * dy + dz * dz);
            camera.distance_m = std::clamp(std::max(0.45f, diag * 1.45f), 0.35f, 14.0f);
            export_banner = "Framed camera onto scene bounds (F).";
        }
        if (freeform_ui.canvas_3d_sketch_mode) {
            const float yaw_r = camera.yaw_deg * kPi / 180.0f;
            const float pit_r = std::clamp(camera.pitch_deg, -85.0f, 85.0f) * kPi / 180.0f;
            const std::array<float, 3> eye{
                camera.target_m[0] + camera.distance_m * std::cos(pit_r) * std::cos(yaw_r),
                camera.target_m[1] + camera.distance_m * std::cos(pit_r) * std::sin(yaw_r),
                camera.target_m[2] + camera.distance_m * std::sin(pit_r),
            };
            const float sub_w = (viewport_layout == ViewportLayout::Single3D) ? vp_size.x : 0.5f * vp_size.x;
            const float sub_h = (viewport_layout == ViewportLayout::Single3D) ? vp_size.y : 0.5f * vp_size.y;
            const float nx = 2.0f * ((io.MousePos.x - vp_pos.x) / std::max(1.0f, sub_w)) - 1.0f;
            const float ny = 1.0f - 2.0f * ((io.MousePos.y - vp_pos.y) / std::max(1.0f, sub_h));
            auto norm3f = [](std::array<float, 3> v) {
                const float l = std::max(1e-6f, std::sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]));
                return std::array<float, 3>{v[0]/l, v[1]/l, v[2]/l};
            };
            auto cross3f = [](std::array<float, 3> a, std::array<float, 3> b) {
                return std::array<float, 3>{a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]};
            };
            const auto fwd = norm3f({camera.target_m[0] - eye[0], camera.target_m[1] - eye[1], camera.target_m[2] - eye[2]});
            const auto right = norm3f(cross3f(fwd, {0, 0, 1}));
            const auto up = cross3f(right, fwd);
            const float tan_half = std::tan(21.0f * kPi / 180.0f);
            const float asp = sub_w / std::max(1.0f, sub_h);
            const auto rdir = norm3f({
                fwd[0] + nx * asp * tan_half * right[0] + ny * tan_half * up[0],
                fwd[1] + nx * asp * tan_half * right[1] + ny * tan_half * up[1],
                fwd[2] + nx * asp * tan_half * right[2] + ny * tan_half * up[2],
            });
            const auto &wp = params.active_part.active_workplane;
            const float denom = rdir[0]*wp.normal[0] + rdir[1]*wp.normal[1] + rdir[2]*wp.normal[2];
            if (std::abs(denom) > 1e-4f) {
                const float num = (wp.origin_m[0]-eye[0])*wp.normal[0] + (wp.origin_m[1]-eye[1])*wp.normal[1] + (wp.origin_m[2]-eye[2])*wp.normal[2];
                const float t_hit = num / denom;
                if (t_hit > 0.01f && t_hit < 30.0f) {
                    const std::array<float, 3> hp{eye[0] + t_hit*rdir[0], eye[1] + t_hit*rdir[1], eye[2] + t_hit*rdir[2]};
                    const std::array<float, 3> dp{hp[0] - wp.origin_m[0], hp[1] - wp.origin_m[1], hp[2] - wp.origin_m[2]};
                    float u = dp[0]*wp.u_axis[0] + dp[1]*wp.u_axis[1] + dp[2]*wp.u_axis[2];
                    float v = dp[0]*wp.v_axis[0] + dp[1]*wp.v_axis[1] + dp[2]*wp.v_axis[2];
                    freeform_ui.active_snap_tag.clear();
                    float best_d2 = 0.008f * 0.008f;
                    for (const auto &ent : params.active_part.freeform_sketch.entities) {
                        const std::array<float, 2> ea{ent.x0, ent.y0};
                        const std::array<float, 2> eb{ent.x1, ent.y1};
                        for (const auto &pt : {ea, eb}) {
                            const float d2 = (u - pt[0])*(u - pt[0]) + (v - pt[1])*(v - pt[1]);
                            if (d2 < best_d2) { best_d2 = d2; u = pt[0]; v = pt[1]; freeform_ui.active_snap_tag = "END"; }
                        }
                        if (ent.kind == FreeformEntityKind::Line) {
                            const float mx_ = 0.5f * (ent.x0 + ent.x1);
                            const float my_ = 0.5f * (ent.y0 + ent.y1);
                            const float d2 = (u - mx_)*(u - mx_) + (v - my_)*(v - my_);
                            if (d2 < best_d2) { best_d2 = d2; u = mx_; v = my_; freeform_ui.active_snap_tag = "MID"; }
                        }
                    }
                    if (freeform_ui.active_snap_tag.empty() && !freeform_ui.pending_pts.empty()) {
                        const auto &p0 = freeform_ui.pending_pts.back();
                        if (std::abs(u - p0[0]) < 0.006f) { u = p0[0]; freeform_ui.active_snap_tag = "VERT"; }
                        else if (std::abs(v - p0[1]) < 0.006f) { v = p0[1]; freeform_ui.active_snap_tag = "HORIZ"; }
                    }
                    if (freeform_ui.active_snap_tag.empty() && freeform_ui.snap_grid) {
                        const float g = std::max(0.001f, freeform_ui.grid_step_m);
                        u = std::round(u / g) * g;
                        v = std::round(v / g) * g;
                    }
                    freeform_ui.hover_sketch_uv = {u, v};
                    freeform_ui.has_hover_uv = true;

                    if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && !io.KeyCtrl) {
                        if (freeform_ui.pending_pts.empty()) {
                            freeform_ui.pending_pts.push_back({u, v});
                        } else {
                            push_undo_snapshot();
                            const auto p0 = freeform_ui.pending_pts.back();
                            FreeformSketchEntity ent;
                            ent.id = "sk3d_" + std::to_string(params.active_part.freeform_sketch.entities.size());
                            ent.kind = (freeform_ui.active_tool == SketchTool::DrawCircle) ? FreeformEntityKind::Circle : FreeformEntityKind::Line;
                            ent.x0 = p0[0]; ent.y0 = p0[1];
                            ent.x1 = u; ent.y1 = v;
                            ent.radius = std::max(0.002f, std::hypot(u - p0[0], v - p0[1]));
                            params.active_part.freeform_sketch.entities.push_back(ent);
                            params.active_part.freeform_mode = true;
                            params.active_part.sketch_kind = SketchShapeKind::FreeformBrep;
                            if (params.family == VehicleFamily::Multirotor) params.attach_custom_part = true;
                            solve_sketch_constraints_cpp(params.active_part.freeform_sketch);
                            freeform_ui.pending_pts.clear();
                            if (ent.kind == FreeformEntityKind::Line) freeform_ui.pending_pts.push_back({u, v});
                            rebuild_geometry();
                            export_banner = "3D Canvas Sketch added entity (" + std::to_string(static_cast<int>(ent.radius * 1000.0f)) + " mm)";
                        }
                    }
                    if (!io.WantTextInput && ImGui::IsKeyPressed(ImGuiKey_D, false)) {
                        ImGui::OpenPopup("##LiveSketchDimPopup");
                    }
                    if (ImGui::IsMouseClicked(ImGuiMouseButton_Right)) {
                        freeform_ui.pending_pts.clear();
                    }
                }
            }
        }
        if ((freeform_ui.pick_face_mode || io.KeyCtrl) && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
            const auto hit = pick_face_under_cursor(
                scene, brep_cache, camera, viewport_layout, last_vp_w_, last_vp_h_,
                io.MousePos.x - vp_pos.x, io.MousePos.y - vp_pos.y);
            if (hit.hit) {
                push_undo_snapshot();
                auto toggle_face = [&](std::vector<int> &vec) {
                    auto it = std::find(vec.begin(), vec.end(), hit.face_id);
                    if (it != vec.end()) vec.erase(it);
                    else vec.push_back(hit.face_id);
                };
                if (params.pick_face_action == 1) {
                    toggle_face(params.fea_fixed_face_ids);
                    export_banner = "Toggled Face #" + std::to_string(hit.face_id) + " as FEA Fixed SPC";
                } else if (params.pick_face_action == 2) {
                    toggle_face(params.fea_loaded_face_ids);
                    export_banner = "Toggled Face #" + std::to_string(hit.face_id) + " as FEA Force Load";
                } else if (params.pick_face_action == 3) {
                    toggle_face(params.cfd_inlet_face_ids);
                    export_banner = "Toggled Face #" + std::to_string(hit.face_id) + " as CFD Inlet";
                } else if (params.pick_face_action == 4) {
                    toggle_face(params.cfd_outlet_face_ids);
                    export_banner = "Toggled Face #" + std::to_string(hit.face_id) + " as CFD Outlet";
                } else {
                    params.active_part.picked_face_id = hit.face_id;
                    params.active_part.active_workplane = hit.workplane;
                    params.active_part.freeform_sketch.workplane = hit.workplane;
                    freeform_ui.open_window = true;
                    export_banner = "Picked 3D Face #" + std::to_string(hit.face_id) + " as active sketch plane";
                }
                freeform_ui.pick_face_mode = false;
                rebuild_geometry();
            }
        } else if (params.show_transform_gizmo && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
            const int ax = pick_gizmo_axis_under_cursor(
                camera, viewport_layout, last_vp_w_, last_vp_h_,
                io.MousePos.x - vp_pos.x, io.MousePos.y - vp_pos.y, gizmo_anchor);
            if (ax >= 0 && ax <= 2) {
                params.gizmo_axis = ax;
                dragging_gizmo_ax = ax;
                push_undo_snapshot();
                static const char *kAxisLbl[3] = {"X", "Y", "Z"};
                export_banner = std::string("Dragging 3D Gizmo ") + kAxisLbl[ax] + " axis";
            }
        }

        if (dragging_gizmo_ax >= 0 && ImGui::IsMouseDragging(ImGuiMouseButton_Left)) {
            const float delta_m = (io.MouseDelta.x - io.MouseDelta.y) * 0.004f;
            if (dragging_gizmo_ax == 2 && params.active_part.freeform_mode && !params.active_part.freeform_features.empty()) {
                auto &ft = params.active_part.freeform_features.back();
                ft.depth_m = std::clamp(ft.depth_m + delta_m, 0.002f, 0.50f);
                rebuild_geometry();
                export_banner = "3D Push-Pull Depth: " + std::to_string(static_cast<int>(ft.depth_m * 1000.0f)) + " mm";
            } else {
                params.transform_offset_m[dragging_gizmo_ax] =
                    std::clamp(params.transform_offset_m[dragging_gizmo_ax] + delta_m, -2.0f, 2.0f);
            }
        } else {
            const bool drag_l = ImGui::IsMouseDragging(ImGuiMouseButton_Left);
            const bool drag_r = ImGui::IsMouseDragging(ImGuiMouseButton_Right);
            const bool drag_m = ImGui::IsMouseDragging(ImGuiMouseButton_Middle);
            bool do_orbit = false, do_pan = false, do_zoom_drag = false;
            switch (params.nav_preset) {
            case CadNavPreset::Fusion360:
                if (drag_m && io.KeyShift) do_orbit = true;
                else if (drag_m) do_pan = true;
                else if (drag_l || drag_r) { do_orbit = !io.KeyShift; do_pan = io.KeyShift; }
                break;
            case CadNavPreset::SolidWorks:
                if (drag_m && io.KeyCtrl) do_pan = true;
                else if (drag_m && io.KeyShift) do_zoom_drag = true;
                else if (drag_m || drag_r || drag_l) do_orbit = true;
                break;
            case CadNavPreset::Blender:
                if (drag_m && io.KeyShift) do_pan = true;
                else if (drag_m || drag_r || drag_l) do_orbit = true;
                break;
            case CadNavPreset::SiemensNX:
                if (drag_m && (drag_r || io.KeyShift)) do_pan = true;
                else if (drag_m || drag_r || drag_l) do_orbit = true;
                break;
            case CadNavPreset::Standard:
            default:
                if (drag_r || drag_l) {
                    if (params.show_transform_gizmo && io.KeyShift) {
                        const float delta_m = (io.MouseDelta.x - io.MouseDelta.y) * 0.004f;
                        params.transform_offset_m[params.gizmo_axis] =
                            std::clamp(params.transform_offset_m[params.gizmo_axis] + delta_m, -2.0f, 2.0f);
                    } else if (!io.KeyShift) {
                        do_orbit = true;
                    } else {
                        do_pan = true;
                    }
                } else if (drag_m) {
                    do_pan = true;
                }
                break;
            }
            if (do_orbit) {
                camera.yaw_deg -= io.MouseDelta.x * 0.45f;
                camera.pitch_deg = std::clamp(camera.pitch_deg + io.MouseDelta.y * 0.40f, -82.0f, 82.0f);
            } else if (do_pan) {
                const float yaw_r = camera.yaw_deg * kPi / 180.0f;
                const float scale = 0.0022f * camera.distance_m;
                camera.target_m[0] += (-std::sin(yaw_r) * io.MouseDelta.x) * scale;
                camera.target_m[1] += (std::cos(yaw_r) * io.MouseDelta.x) * scale;
                camera.target_m[2] += io.MouseDelta.y * scale;
            } else if (do_zoom_drag) {
                camera.distance_m = std::clamp(camera.distance_m * (1.0f + io.MouseDelta.y * 0.008f), 0.35f, 14.0f);
            }
        }
        if (io.MouseWheel != 0.0f) {
            camera.distance_m = std::clamp(camera.distance_m * std::pow(0.90f, io.MouseWheel), 0.35f, 14.0f);
        }
        if (io.KeyAlt && cfd_fea_cache.has_field) {
            const auto h_probe = pick_face_under_cursor(
                scene, brep_cache, camera, viewport_layout, last_vp_w_, last_vp_h_,
                io.MousePos.x - vp_pos.x, io.MousePos.y - vp_pos.y);
            if (h_probe.hit) {
                ImGui::BeginTooltip();
                ImGui::Text("Field Probe | Face #%d | XYZ=(%.3f, %.3f, %.3f) m",
                            h_probe.face_id, h_probe.hit_pos_m[0], h_probe.hit_pos_m[1], h_probe.hit_pos_m[2]);
                char cl_s[24] = "N/A", cd_s[24] = "N/A";
                if (std::isfinite(cfd_fea_cache.integrated_cl)) std::snprintf(cl_s, sizeof(cl_s), "%.3f", cfd_fea_cache.integrated_cl);
                if (std::isfinite(cfd_fea_cache.integrated_cd)) std::snprintf(cd_s, sizeof(cd_s), "%.4f", cfd_fea_cache.integrated_cd);
                ImGui::Text("CL=%s CD=%s Cp_min=%.2f | VM_max=%.1f MPa Disp=%.2f mm",
                            cl_s, cd_s, cfd_fea_cache.peak_suction_cp,
                            cfd_fea_cache.peak_vm_mpa, cfd_fea_cache.max_disp_mm);
                ImGui::EndTooltip();
            }
        }
    }

    draw_view_cube_and_triad(ImGui::GetWindowDrawList(), vp_pos, vp_size, camera, viewport_layout);
    draw_pfd_hud_overlay(params, evidence, vp_pos.x, vp_pos.y, vp_size.x, vp_size.y);

    if (freeform_ui.canvas_3d_sketch_mode) {
        ImDrawList *vdl = ImGui::GetWindowDrawList();
        const float yaw_r = camera.yaw_deg * kPi / 180.0f;
        const float pit_r = std::clamp(camera.pitch_deg, -85.0f, 85.0f) * kPi / 180.0f;
        const std::array<float, 3> eye{
            camera.target_m[0] + camera.distance_m * std::cos(pit_r) * std::cos(yaw_r),
            camera.target_m[1] + camera.distance_m * std::cos(pit_r) * std::sin(yaw_r),
            camera.target_m[2] + camera.distance_m * std::sin(pit_r),
        };
        const float sub_w = (viewport_layout == ViewportLayout::Single3D) ? vp_size.x : 0.5f * vp_size.x;
        const float sub_h = (viewport_layout == ViewportLayout::Single3D) ? vp_size.y : 0.5f * vp_size.y;
        const Mat4 vp_mat = mat4_mul(
            mat4_perspective(42.0f * kPi / 180.0f, sub_w / std::max(1.0f, sub_h), 0.04f, 80.0f),
            mat4_look_at(eye, camera.target_m, {0.0f, 0.0f, 1.0f}));
        const auto &wp = params.active_part.active_workplane;
        auto wp_to_screen = [&](float u, float v) -> ImVec2 {
            const float wx = wp.origin_m[0] + u * wp.u_axis[0] + v * wp.v_axis[0];
            const float wy = wp.origin_m[1] + u * wp.u_axis[1] + v * wp.v_axis[1];
            const float wz = wp.origin_m[2] + u * wp.u_axis[2] + v * wp.v_axis[2];
            const float cx = vp_mat.m[0]*wx + vp_mat.m[4]*wy + vp_mat.m[8]*wz + vp_mat.m[12];
            const float cy = vp_mat.m[1]*wx + vp_mat.m[5]*wy + vp_mat.m[9]*wz + vp_mat.m[13];
            const float cw = std::max(1e-4f, vp_mat.m[3]*wx + vp_mat.m[7]*wy + vp_mat.m[11]*wz + vp_mat.m[15]);
            return ImVec2(vp_pos.x + 0.5f * (cx / cw + 1.0f) * sub_w, vp_pos.y + 0.5f * (1.0f - cy / cw) * sub_h);
        };
        for (const auto &ent : params.active_part.freeform_sketch.entities) {
            const ImVec2 sa = wp_to_screen(ent.x0, ent.y0);
            const ImVec2 sb = wp_to_screen(ent.x1, ent.y1);
            if (ent.kind == FreeformEntityKind::Circle) {
                const float r_px = std::max(6.0f, std::hypot(sb.x - sa.x, sb.y - sa.y));
                vdl->AddCircle(sa, r_px, IM_COL32(2, 132, 199, 240), 28, 2.0f);
            } else {
                vdl->AddLine(sa, sb, IM_COL32(2, 132, 199, 240), 2.2f);
            }
            vdl->AddCircleFilled(sa, 3.2f, IM_COL32(16, 185, 129, 255));
            vdl->AddCircleFilled(sb, 3.2f, IM_COL32(16, 185, 129, 255));
        }
        if (freeform_ui.has_hover_uv) {
            const ImVec2 sh = wp_to_screen(freeform_ui.hover_sketch_uv[0], freeform_ui.hover_sketch_uv[1]);
            vdl->AddCircle(sh, 6.0f, IM_COL32(234, 88, 12, 255), 16, 2.0f);
            if (!freeform_ui.pending_pts.empty()) {
                const auto &p0 = freeform_ui.pending_pts.back();
                const ImVec2 s0 = wp_to_screen(p0[0], p0[1]);
                vdl->AddLine(s0, sh, IM_COL32(234, 88, 12, 240), 2.0f);
                const float len_mm = 1000.0f * std::hypot(freeform_ui.hover_sketch_uv[0] - p0[0], freeform_ui.hover_sketch_uv[1] - p0[1]);
                char dim_lbl[48];
                std::snprintf(dim_lbl, sizeof(dim_lbl), "%.1f mm %s", len_mm, freeform_ui.active_snap_tag.c_str());
                vdl->AddRectFilled(ImVec2(sh.x + 10.0f, sh.y - 22.0f), ImVec2(sh.x + 112.0f, sh.y - 2.0f), IM_COL32(15, 23, 42, 220), 4.0f);
                vdl->AddText(ImVec2(sh.x + 14.0f, sh.y - 20.0f), IM_COL32(255, 255, 255, 255), dim_lbl);
            } else if (!freeform_ui.active_snap_tag.empty()) {
                vdl->AddText(ImVec2(sh.x + 10.0f, sh.y - 16.0f), IM_COL32(16, 185, 129, 255), freeform_ui.active_snap_tag.c_str());
            }
        }
        if (ImGui::BeginPopup("##LiveSketchDimPopup")) {
            ImGui::TextUnformatted("Direct Sketch Length (mm):");
            ImGui::SetNextItemWidth(110.0f);
            ImGui::InputFloat("##DimMM", &freeform_ui.dim_input_mm, 1.0f, 10.0f, "%.1f");
            if (ImGui::Button("Apply") && !freeform_ui.pending_pts.empty() && freeform_ui.has_hover_uv) {
                push_undo_snapshot();
                const auto p0 = freeform_ui.pending_pts.back();
                const float dx = freeform_ui.hover_sketch_uv[0] - p0[0];
                const float dy = freeform_ui.hover_sketch_uv[1] - p0[1];
                const float l = std::max(1e-5f, std::hypot(dx, dy));
                const float tgt_m = std::max(0.002f, freeform_ui.dim_input_mm * 0.001f);
                const std::array<float, 2> p1{p0[0] + (dx / l) * tgt_m, p0[1] + (dy / l) * tgt_m};
                FreeformSketchEntity ent;
                ent.id = "sk3d_" + std::to_string(params.active_part.freeform_sketch.entities.size());
                ent.kind = FreeformEntityKind::Line; ent.x0 = p0[0]; ent.y0 = p0[1]; ent.x1 = p1[0]; ent.y1 = p1[1]; ent.radius = tgt_m;
                params.active_part.freeform_sketch.entities.push_back(ent);
                params.active_part.freeform_mode = true;
                params.active_part.sketch_kind = SketchShapeKind::FreeformBrep;
                freeform_ui.pending_pts.clear();
                freeform_ui.pending_pts.push_back(p1);
                rebuild_geometry();
                ImGui::CloseCurrentPopup();
            }
            ImGui::EndPopup();
        }
    }

    // Compact CAE Scalar Colorbar Legend when contour or iso-surface visualization is active
    if (shading_mode == ShadingMode::SurfaceCp || shading_mode == ShadingMode::StressVonMises ||
        shading_mode == ShadingMode::ViscousYPlusThermal || shading_mode == ShadingMode::PlasticCompositeDamage ||
        params.show_isosurface) {
        ImDrawList *vdl = ImGui::GetWindowDrawList();
        const float bx = vp_pos.x + vp_size.x - 92.0f;
        const float by = vp_pos.y + 115.0f;
        const float bw = 14.0f, bh = 130.0f;
        vdl->AddRectFilled(ImVec2(bx - 10.0f, by - 22.0f), ImVec2(bx + 82.0f, by + bh + 22.0f), IM_COL32(250, 252, 255, 220), 6.0f);
        const int bands = 16;
        for (int b = 0; b < bands; ++b) {
            const float t0 = 1.0f - static_cast<float>(b) / bands;
            const float t1 = 1.0f - static_cast<float>(b + 1) / bands;
            const ImU32 col = IM_COL32(
                static_cast<int>(255.0f * std::clamp(1.6f * t0, 0.1f, 0.95f)),
                static_cast<int>(255.0f * std::clamp(1.0f - std::abs(t0 - 0.5f) * 1.6f, 0.15f, 0.92f)),
                static_cast<int>(255.0f * std::clamp(1.6f * (1.0f - t0), 0.1f, 0.95f)),
                255);
            vdl->AddRectFilled(ImVec2(bx, by + (1.0f - t0) * bh), ImVec2(bx + bw, by + (1.0f - t1) * bh + 0.5f), col);
        }
        vdl->AddRect(ImVec2(bx, by), ImVec2(bx + bw, by + bh), IM_COL32(30, 41, 59, 255));
        const char *hdr = "Scalar Cp";
        float vmin = params.scalar_range_min;
        float vmax = params.scalar_range_max;
        if (shading_mode == ShadingMode::StressVonMises) {
            hdr = "VM (MPa)";
            vmin = 0.0f;
            vmax = static_cast<float>(std::max(1e-4, cfd_fea_cache.peak_vm_mpa));
        } else if (shading_mode == ShadingMode::PlasticCompositeDamage) {
            hdr = "Damage FI";
            vmin = 0.0f;
            vmax = 1.0f;
        } else if (shading_mode == ShadingMode::ViscousYPlusThermal) {
            hdr = "Wall y+ (-)";
            vmin = 0.0f;
            vmax = 120.0f;
        } else if (shading_mode == ShadingMode::SurfaceCurvature) {
            hdr = "Curv H";
        }
        auto fmt_legend = [](char *buf, std::size_t cap, float val) {
            const float av = std::abs(val);
            if (av > 0.0f && av < 0.01f) {
                std::snprintf(buf, cap, "%.2e", val);
            } else {
                std::snprintf(buf, cap, "%.2f", val);
            }
        };
        char s_max[24], s_mid[24], s_min[24];
        fmt_legend(s_max, sizeof(s_max), vmax);
        fmt_legend(s_mid, sizeof(s_mid), 0.5f * (vmax + vmin));
        fmt_legend(s_min, sizeof(s_min), vmin);
        vdl->AddText(ImVec2(bx - 4.0f, by - 18.0f), IM_COL32(15, 23, 42, 255), hdr);
        vdl->AddText(ImVec2(bx + bw + 6.0f, by - 4.0f), IM_COL32(15, 23, 42, 255), s_max);
        vdl->AddText(ImVec2(bx + bw + 6.0f, by + 0.5f * bh - 6.0f), IM_COL32(15, 23, 42, 255), s_mid);
        vdl->AddText(ImVec2(bx + bw + 6.0f, by + bh - 10.0f), IM_COL32(15, 23, 42, 255), s_min);
    }

    if (evidence.has_trajectory) {
        ImGui::SetCursorPos(ImVec2(8.0f, vp_size.y + 6.0f));
        if (ImGui::Button(evidence.playing ? "Pause" : "Play")) {
            evidence.playing = !evidence.playing;
        }
        ImGui::SameLine();
        ImGui::SetNextItemWidth(std::max(120.0f, vp_size.x - 210.0f));
        ImGui::SliderFloat("t (s)", &evidence.playback_time_s, 0.0f, std::max(0.1f, evidence.duration_s), "%.2f s");
        ImGui::SameLine();
        if (ImGui::Button("Clear Replay")) {
            evidence.has_trajectory = false;
            evidence.playing = false;
            evidence.playback_time_s = 0.0f;
            evidence.traj_t_s.clear();
            evidence.traj_pos_m.clear();
            evidence.traj_quat_wxyz.clear();
            if (viewport_) {
                viewport_->upload_trajectory_path({});
            }
        }
    }

    ImGui::End();
    ImGui::PopStyleVar();
}

void AppWorkbench::draw_right_inspector() {
    ImGui::Begin("Parameters & Evidence");

    bool changed = false;
    ImGui::PushItemWidth(ImGui::GetContentRegionAvail().x * 0.48f);
    if (ImGui::CollapsingHeader("Live Design Parameters", ImGuiTreeNodeFlags_DefaultOpen)) {
        if (params.family == VehicleFamily::Multirotor) {
            changed |= ImGui::SliderInt("Rotors (1-32)", &params.rotor_count, 1, 32);
            changed |= ImGui::SliderFloat("Arm Length (m)", &params.arm_length_m, 0.025f, 5.00f, "%.3f", ImGuiSliderFlags_Logarithmic);
            changed |= ImGui::SliderFloat("Prop Diameter (m)", &params.prop_diameter_m, 0.030f, 3.50f, "%.3f", ImGuiSliderFlags_Logarithmic);
            changed |= ImGui::SliderFloat("Blade Pitch (deg)", &params.prop_pitch_deg, 4.0f, 36.0f, "%.1f");
            changed |= ImGui::SliderInt("Prop Blades", &params.prop_blades, 2, 6);
        } else if (params.family == VehicleFamily::CargoUAV) {
            changed |= ImGui::SliderFloat("Arm Length (m)", &params.arm_length_m, 0.12f, 4.00f, "%.3f", ImGuiSliderFlags_Logarithmic);
            changed |= ImGui::SliderFloat("Cargo Mass (kg)", &params.cargo_mass_kg, 0.0f, 500.0f, "%.2f", ImGuiSliderFlags_Logarithmic);
            changed |= ImGui::SliderFloat("Cable Length (m)", &params.cable_length_m, 0.10f, 15.00f, "%.2f", ImGuiSliderFlags_Logarithmic);
            changed |= ImGui::Checkbox("Release Slung Parcel", &params.payload_released);
        } else if (params.family == VehicleFamily::Tailsitter) {
            changed |= ImGui::SliderFloat("Wingspan (m)", &params.wingspan_m, 0.15f, 12.00f, "%.2f", ImGuiSliderFlags_Logarithmic);
            changed |= ImGui::SliderFloat("Transition Pitch (deg)", &params.transition_pitch_deg, 0.0f, 90.0f, "%.0f");
            changed |= ImGui::SliderFloat("Duct Area Ratio", &params.duct_area_ratio, 1.0f, 1.80f, "%.2f");
            changed |= ImGui::SliderFloat("Prop Diameter (m)", &params.prop_diameter_m, 0.05f, 2.50f, "%.3f", ImGuiSliderFlags_Logarithmic);
        } else if (params.family == VehicleFamily::FixedWing || params.family == VehicleFamily::VTOL ||
                   params.family == VehicleFamily::Seaplane || params.family == VehicleFamily::Jet ||
                   params.family == VehicleFamily::FlyingWing || params.family == VehicleFamily::Airliner) {
            changed |= ImGui::SliderFloat("Wingspan (m)", &params.wingspan_m, 0.08f, 65.0f, "%.2f", ImGuiSliderFlags_Logarithmic);
            changed |= ImGui::SliderFloat("Root Chord (m)", &params.root_chord_m, 0.015f, 12.0f, "%.3f", ImGuiSliderFlags_Logarithmic);
            changed |= ImGui::SliderFloat("Tip Chord (m)", &params.tip_chord_m, 0.008f, 9.0f, "%.3f", ImGuiSliderFlags_Logarithmic);
            changed |= ImGui::SliderFloat("Sweep (deg)", &params.sweep_deg, -20.0f, 60.0f, "%.1f");
            changed |= ImGui::SliderFloat("Dihedral (deg)", &params.dihedral_deg, -10.0f, 20.0f, "%.1f");
            changed |= ImGui::SliderFloat("Washout Twist (deg)", &params.twist_tip_deg, -8.0f, 6.0f, "%.1f");
            if (params.family == VehicleFamily::VTOL) {
                changed |= ImGui::SliderFloat("Rotor Tilt (deg)", &params.vtol_tilt_deg, 0.0f, 90.0f, "%.0f");
            }
            if (params.family == VehicleFamily::Seaplane) {
                changed |= ImGui::SliderFloat("Float Beam (m)", &params.float_beam_m, 0.06f, 0.30f, "%.3f");
                changed |= ImGui::SliderFloat("Deadrise (deg)", &params.float_deadrise_deg, 8.0f, 30.0f, "%.0f");
                changed |= ImGui::SliderFloat("Water Chop (m)", &params.water_chop_m, 0.0f, 0.20f, "%.3f");
            }
            if (params.family == VehicleFamily::Jet) {
                changed |= ImGui::SliderFloat("Jet Throt (%)", &params.jet_throttle_pct, 20.0f, 105.0f, "%.0f");
                changed |= ImGui::Checkbox("Afterburner (1.55x Wet)", &params.jet_afterburner);
                changed |= ImGui::Checkbox("Ramjet / Scramjet M2-6", &params.jet_ramjet);
                changed |= ImGui::SliderFloat("Wing t/c", &params.wing_tc_ratio, 0.04f, 0.16f, "%.3f");
                changed |= ImGui::SliderFloat("Intake Area (m2)", &params.intake_area_m2, 0.0010f, 0.0100f, "%.4f");
                changed |= ImGui::SliderFloat("Nozzle Ae/At", &params.nozzle_area_ratio, 0.75f, 2.00f, "%.2f");
                changed |= ImGui::SliderFloat("Fuel Mass (kg)", &params.fuel_mass_kg, 0.10f, 4.00f, "%.2f");
            } else if (params.family == VehicleFamily::Airliner) {
                changed |= ImGui::SliderFloat("Cruise Throt (%)", &params.jet_throttle_pct, 20.0f, 105.0f, "%.0f");
                changed |= ImGui::SliderFloat("Wing t/c", &params.wing_tc_ratio, 0.07f, 0.14f, "%.3f");
            }
            const char *airfoils[] = {"2412", "0012", "4412", "23012", "6412"};
            for (int a = 0; a < 5; ++a) {
                if (a > 0) ImGui::SameLine();
                if (ImGui::SmallButton(airfoils[a])) {
                    params.airfoil_code = airfoils[a];
                    changed = true;
                }
            }
        } else if (params.family == VehicleFamily::InsectFlapper) {
            changed |= ImGui::SliderFloat("Span (m)", &params.wingspan_m, 0.08f, 0.45f, "%.3f");
            changed |= ImGui::SliderFloat("Flap Freq (Hz)", &params.flap_freq_hz, 8.0f, 160.0f, "%.0f");
            changed |= ImGui::SliderFloat("Stroke Amp (deg)", &params.stroke_amp_deg, 25.0f, 90.0f, "%.0f");
            changed |= ImGui::SliderFloat("Morph Tuck (%)", &params.morph_tuck_pct, 0.0f, 80.0f, "%.0f");
            changed |= ImGui::Checkbox("Animate Wingbeat", &params.animate_flapping);
        } else if (params.family == VehicleFamily::MorphingWing) {
            changed |= ImGui::SliderFloat("Wingspan (m)", &params.wingspan_m, 0.60f, 2.40f, "%.2f");
            changed |= ImGui::SliderFloat("Morph Tuck (%)", &params.morph_tuck_pct, 0.0f, 80.0f, "%.0f");
            changed |= ImGui::SliderFloat("Wing Asym Roll", &params.wing_asymmetry_diff, -0.45f, 0.45f, "%.2f");
            changed |= ImGui::SliderFloat("Tail Spread (%)", &params.tail_spread_pct, 0.0f, 100.0f, "%.0f");
            changed |= ImGui::SliderFloat("Tail Tilt (deg)", &params.tail_tilt_deg, -25.0f, 25.0f, "%.1f");
        } else if (params.family == VehicleFamily::Helicopter) {
            changed |= ImGui::SliderFloat("Main Rotor Dia (m)", &params.main_rotor_diameter_m, 0.18f, 16.0f, "%.2f", ImGuiSliderFlags_Logarithmic);
            changed |= ImGui::SliderFloat("Tail Boom (m)", &params.tail_boom_length_m, 0.12f, 12.0f, "%.2f", ImGuiSliderFlags_Logarithmic);
            changed |= ImGui::SliderInt("Main Blades", &params.prop_blades, 2, 6);
        } else if (params.family == VehicleFamily::HumanScale) {
            const char *hs_modes[] = {"Human-Scale eVTOL (N-1 + BRS)", "Daedalus HPA (Winged Cruise)", "Bio-Human Flapping (Hover Refusal)"};
            changed |= ImGui::Combo("Phase 2 Study Mode", &params.human_scale_mode, hs_modes, 3);
            changed |= ImGui::SliderFloat("Pilot Assumed (kg)", &params.pilot_mass_kg, 40.0f, 135.0f, "%.1f");
            changed |= ImGui::SliderInt("Redundant Rotors", &params.rotor_count, 4, 32);
            changed |= ImGui::SliderFloat("Arm Radius (m)", &params.arm_length_m, 0.85f, 4.50f, "%.2f");
            changed |= ImGui::SliderFloat("Rotor Dia (m)", &params.prop_diameter_m, 0.45f, 3.00f, "%.2f");
            changed |= ImGui::SliderFloat("BRS Canopy (m2)", &params.brs_canopy_area_m2, 20.0f, 250.0f, "%.1f");
            changed |= ImGui::SliderFloat("BRS Deploy Alt (m)", &params.brs_deploy_alt_m, 15.0f, 250.0f, "%.0f");
            changed |= ImGui::SliderFloat("Seat Crush Stroke (m)", &params.seat_stroke_m, 0.05f, 0.55f, "%.2f");
        }

        if (params.family == VehicleFamily::CustomPart || params.attach_custom_part) {
            ImGui::Separator();
            changed |= draw_interactive_2d_sketch_canvas(params.active_part);
            ImGui::Text("Custom Part Sketch & Solid Feature:");
            const char *kinds[] = {"Rounded Arm/Plate", "Ring Duct", "NACA Airfoil Rib",
                                   "Hex Mount",         "Custom Propeller", "Custom Body Shell", "Freeform OCCT B-Rep"};
            int k = static_cast<int>(params.active_part.sketch_kind);
            if (ImGui::Combo("Sketch Profile", &k, kinds, 7)) {
                params.active_part.sketch_kind = static_cast<SketchShapeKind>(k);
                params.active_part.freeform_mode = (params.active_part.sketch_kind == SketchShapeKind::FreeformBrep);
                if (params.active_part.freeform_mode) init_default_freeform_sketch(params.active_part);
                changed = true;
            }
            if (ImGui::Button("Open Freeform Constraint Sketcher")) {
                freeform_ui.open_window = true;
                init_default_freeform_sketch(params.active_part);
            }
            if (ImGui::Button("Build OCCT Solid (STEP/STL/B-Rep)")) {
                trigger_freeform_occt_build();
            }
            changed |= ImGui::SliderFloat("Part Length (m)", &params.active_part.length_m, 0.04f, 0.60f, "%.3f");
            changed |= ImGui::SliderFloat("Part Width (m)", &params.active_part.width_m, 0.015f, 0.25f, "%.3f");
            changed |= ImGui::SliderFloat("Thickness (m)", &params.active_part.thickness_m, 0.004f, 0.08f, "%.3f");
            changed |= ImGui::SliderFloat("Cut Hole R (m)", &params.active_part.hole_radius_m, 0.0f, 0.06f, "%.3f");
            changed |= ImGui::Checkbox("360 deg Revolve", &params.active_part.revolve_360);
            changed |= ImGui::SliderInt("Circular Pattern", &params.active_part.circular_pattern_count, 1, 8);
            if (params.family == VehicleFamily::CustomPart && ImGui::Button("Test Part in Multirotor Sim")) {
                push_undo_snapshot();
                params.attach_custom_part = true;
                switch_family(VehicleFamily::Multirotor);
            }
        }

        if (params.family != VehicleFamily::RocketSpacecraft) {
            ImGui::Separator();
            ImGui::TextDisabled("Preloaded Hardware (Select Only):");
            const char *hw_items[] = {"MN3508 + 6S 10Ah", "ECOII 2807 + 4S", "70mm 12B EDF 6S",
                                      "Micro Coreless 1S", "KingTech K-45G4 45N", "JetCat P100-RX 100N"};
            if (ImGui::Combo("Catalog Power", &params.hardware_catalog_idx, hw_items, 6)) {
                push_undo_snapshot();
                if (params.hardware_catalog_idx == 0) {
                    params.battery_cells_s = 6; params.battery_capacity_ah = 10.0f; params.battery_r0_ohm = 0.025f; params.battery_mass_kg = 1.55f;
                    params.active_propulsion_part_id = "motor_mn3508_kv380"; params.active_battery_part_id = "bat_6s_10000_hv";
                } else if (params.hardware_catalog_idx == 1) {
                    params.battery_cells_s = 4; params.battery_capacity_ah = 4.5f; params.battery_r0_ohm = 0.018f; params.battery_mass_kg = 0.55f;
                    params.active_propulsion_part_id = "motor_ecoii_2807_1300kv"; params.active_battery_part_id = "bat_4s_4500_lipo";
                } else if (params.hardware_catalog_idx == 2) {
                    params.battery_cells_s = 6; params.battery_capacity_ah = 5.0f; params.battery_r0_ohm = 0.015f; params.battery_mass_kg = 0.78f;
                    params.active_propulsion_part_id = "edf_70mm_12b_6s"; params.active_battery_part_id = "bat_6s_5000_60c";
                } else if (params.hardware_catalog_idx == 3) {
                    params.battery_cells_s = 1; params.battery_capacity_ah = 0.5f; params.battery_r0_ohm = 0.065f; params.battery_mass_kg = 0.012f;
                    params.active_propulsion_part_id = "motor_coreless_7x20_1s"; params.active_battery_part_id = "bat_1s_500mah";
                } else if (params.hardware_catalog_idx == 4) {
                    params.battery_cells_s = 2; params.battery_capacity_ah = 2.2f; params.battery_r0_ohm = 0.020f; params.battery_mass_kg = 0.90f;
                    params.active_propulsion_part_id = "turbine_kingtech_k45g4"; params.active_battery_part_id = "tank_jeta1_2500ml";
                } else {
                    params.battery_cells_s = 3; params.battery_capacity_ah = 3.0f; params.battery_r0_ohm = 0.020f; params.battery_mass_kg = 1.45f;
                    params.active_propulsion_part_id = "turbine_jetcat_p100rx"; params.active_battery_part_id = "tank_jeta1_2500ml";
                }
                changed = true;
            }
            changed |= ImGui::SliderFloat("Frame Mass (kg)", &params.frame_mass_kg, 0.005f, 25000.0f, "%.3f", ImGuiSliderFlags_Logarithmic);
            changed |= ImGui::SliderFloat("Motor Mass (kg)", &params.motor_mass_kg, 0.001f, 500.0f, "%.3f", ImGuiSliderFlags_Logarithmic);
            changed |= ImGui::SliderFloat("Battery Mass (kg)", &params.battery_mass_kg, 0.002f, 5000.0f, "%.3f", ImGuiSliderFlags_Logarithmic);
            changed |= ImGui::SliderFloat("Payload Mass (kg)", &params.payload_mass_kg, 0.0f, 50000.0f, "%.2f", ImGuiSliderFlags_Logarithmic);
            changed |= ImGui::SliderFloat("Alpha (deg)", &params.alpha_deg, -10.0f, 22.0f, "%.1f");
            const float max_spd = (params.family == VehicleFamily::Jet)
                                      ? (params.jet_ramjet ? 2800.0f : 850.0f)
                                      : (params.family == VehicleFamily::Airliner ? 420.0f : 120.0f);
            changed |= ImGui::SliderFloat("Airspeed (m/s)", &params.airspeed_m_s, 0.5f, max_spd, "%.1f", ImGuiSliderFlags_Logarithmic);
            ImGui::Separator();
            ImGui::TextDisabled("Airframe Structural Material (FEA):");
            const char *mat_ids[] = {"cfrp_quasi_iso", "alu_6061_t6", "ti_6al_4v", "steel_4130", "pa12_nylon", "pla_fdg"};
            const char *mat_labels[] = {
                "CFRP Quasi-Iso (E=45 GPa)",
                "Alu 6061-T6 (E=68.9 GPa)",
                "Ti-6Al-4V Grade 5 (E=113.8 GPa)",
                "Steel 4130 (E=205 GPa)",
                "Nylon PA12 (E=1.65 GPa)",
                "PLA Polymer (E=3.5 GPa)"
            };
            int mat_idx = 0;
            for (int mi = 0; mi < 6; ++mi) {
                if (params.structural_material_id == mat_ids[mi]) {
                    mat_idx = mi;
                    break;
                }
            }
            if (ImGui::Combo("Airframe Material", &mat_idx, mat_labels, 6)) {
                push_undo_snapshot();
                params.structural_material_id = mat_ids[mat_idx];
                lab::StructuralMaterialSpec ms{};
                if (lab::lookup_structural_material(params.structural_material_id, ms)) {
                    params.structural_youngs_modulus_pa = ms.youngs_modulus_pa;
                    params.structural_yield_mpa = ms.yield_strength_pa * 1e-6;
                    if (ms.category != "composite" && params.nonlinear_fea_mode == 2) {
                        params.nonlinear_fea_mode = 0; // Switch from composite CDM to isotropic TotalLagrangian for metals/polymers
                    }
                }
                changed = true;
            }
            ImGui::Separator();
            ImGui::TextDisabled("Standards Fasteners & Harness BOM (Bolts/Screws only):");
            const char *screw_sizes[] = {"M2 (ISO 4762)", "M2.5 (ISO 4762)", "M3 (ISO 4762)", "M4 (ISO 4762)", "M5 (ISO 4762)", "M6 (ISO 4762)"};
            changed |= ImGui::Combo("Joint Screw", &params.screw_size_idx, screw_sizes, 6);
            changed |= ImGui::Checkbox("Ti-6Al-4V Fasteners (BOM/Bolts only)", &params.titanium_screws);
            changed |= ImGui::SliderInt("Power Wire (AWG)", &params.wire_awg, 10, 22);
            changed |= ImGui::SliderFloat("Exploded View", &params.explode_factor, 0.0f, 1.5f, "%.2f");
            changed |= ImGui::SliderFloat("RF Range (km)", &params.rf_distance_km, 0.2f, 25.0f, "%.1f");
            changed |= ImGui::Checkbox("Stealth RCS Shaping", &params.stealth_shaping);
        }
        if (params.family == VehicleFamily::Helicopter) {
            changed |= ImGui::SliderFloat("Descent Rate (m/s)", &params.heli_descent_m_s, -10.0f, 5.0f, "%.1f");
        } else if (params.family == VehicleFamily::RocketSpacecraft) {
            changed |= ImGui::Checkbox("Saturn V 3-Stage AS-506", &params.rocket_saturn_v_preset);
            changed |= ImGui::SliderFloat("Payload Mass (kg)", &params.payload_mass_kg, 50.0f, 50000.0f, "%.0f");
            changed |= ImGui::SliderFloat("Stage 1 Prop (kg)", &params.rocket_stage1_prop_kg, 2000.0f, 35000.0f, "%.0f");
            changed |= ImGui::SliderFloat("Thrust (kN)", &params.rocket_thrust_kn, 150.0f, 750.0f, "%.0f");
            changed |= ImGui::SliderFloat("Nose Heatshield R (m)", &params.rocket_nose_radius_m, 0.15f, 1.60f, "%.2f");
            changed |= ImGui::SliderFloat("Re-entry (km/s)", &params.reentry_speed_km_s, 2.0f, 11.2f, "%.2f");
            changed |= ImGui::SliderFloat("Exploded View", &params.explode_factor, 0.0f, 1.5f, "%.2f");
        }
    }

    ImGui::Spacing();
    if (ImGui::CollapsingHeader("C++20 Physics & Electronics", ImGuiTreeNodeFlags_DefaultOpen)) {
        if (params.unit_system == DisplayUnitSystem::AviationImperial) {
            ImGui::Text("Mass: %.2f lb | T/W: %.2fx (Lift: %.1f lbf)",
                        evidence.total_mass_kg * 2.20462, evidence.thrust_to_weight, evidence.lift_n * 0.224809);
            ImGui::Text("Span: %.2f ft | Speed: %.1f kts (%.1f ft/s)",
                        params.wingspan_m * 3.28084, params.airspeed_m_s * 1.94384, params.airspeed_m_s * 3.28084);
        } else {
            ImGui::Text("Mass: %.3f kg | T/W: %.2fx", evidence.total_mass_kg, evidence.thrust_to_weight);
        }
        ImGui::Text("Throt: %.0f%% | Hover: %.0f min", evidence.hover_throttle_pct, evidence.est_endurance_min);
        ImGui::Text("Pack: %.1f V | %.1f A | %.0f C", evidence.loaded_bus_voltage_v, evidence.hover_or_cruise_current_a, evidence.motor_temp_c);
        ImGui::Text("Wind: %.1f %s | Rho: %.3f | FoS: %.2fx",
                    (params.unit_system == DisplayUnitSystem::AviationImperial) ? (evidence.wind_speed_m_s * 1.94384) : evidence.wind_speed_m_s,
                    (params.unit_system == DisplayUnitSystem::AviationImperial) ? "kts" : "m/s",
                    evidence.air_density_kg_m3, evidence.structural_fos);
        ImGui::Text("Bolt: %.1fx (T=%.2fNm, Brg %.1fx) | Wire: %.2fV [<=%.0fA, x%.2f]",
                    evidence.bolt_shear_fos, evidence.bolt_torque_nm, evidence.bolt_bearing_fos,
                    evidence.wire_drop_v, evidence.wire_ampacity_a, evidence.harness_derating_factor);
        ImGui::Text("Modal f1: %.0f Hz | 1P: %.0f Hz (%s)", evidence.modal_f1_hz, evidence.rotor_1p_hz,
                    evidence.resonance_safe ? "No Res" : "RES RISK");
        if (params.family == VehicleFamily::RocketSpacecraft) {
            ImGui::Text("Delta-V: %.0f m/s | Orbit: %s", evidence.rocket_dv_m_s, evidence.rocket_orbit_ok ? "LEO OK" : "Suborbital");
            ImGui::Text("TPS: %.0f C | Kn: %.4f", evidence.rocket_tps_c, evidence.rocket_kn);
        } else {
            ImGui::Text("SPL: %.1f dBA | RF: %.1f dB | RCS: %.1f dBsm", evidence.spl_dba, evidence.rf_margin_db, evidence.rcs_dbsm);
        }
        if (params.family == VehicleFamily::Helicopter) {
            ImGui::Text("mu: %.2f | Gyro: %.1f Nm | VRS: %s", evidence.heli_mu, evidence.heli_gyro_nm, evidence.heli_vrs ? "FAIL" : "OK");
        } else if (params.family == VehicleFamily::Jet) {
            ImGui::Text("M: %.2f | MDD: %.2f | eta_r: %.3f | T_aw: %.0fC", evidence.mach, evidence.m_dd, evidence.inlet_recovery_eta, evidence.skin_temp_c);
        } else if (params.family == VehicleFamily::Airliner) {
            ImGui::Text("M: %.2f | Cabin dP: %.1fkPa | Hoop FoS: %.2fx", evidence.mach, evidence.cabin_delta_p_kpa, evidence.hoop_fos);
        } else if (params.family == VehicleFamily::HumanScale) {
            ImGui::Text("N-1 T/W: %.2fx (%s) | BRS Sink: %.2f m/s (%s)", evidence.human_n1_tw,
                        evidence.human_n1_ok ? "OK" : "FAIL", evidence.human_brs_sink_m_s,
                        evidence.human_brs_ok ? "OK" : "FAIL");
            ImGui::Text("Eiband Seat Impact: %.1f G (%s) | No Crewed Auth", evidence.human_seat_gz,
                        evidence.human_eiband_ok ? "<=15G OK" : "FAIL");
        } else if (params.family == VehicleFamily::CargoUAV) {
            ImGui::Text("Trail: %.1f deg | Pendulum: %.2f Hz | Clr: %.0fmm", evidence.trail_angle_deg, evidence.pendulum_hz, evidence.min_tip_clearance_m * 1000.0);
        } else if (params.family == VehicleFamily::Tailsitter) {
            ImGui::Text("Propwash Slip: %.1f m/s", evidence.propwash_slip_m_s);
        } else if (params.family == VehicleFamily::Seaplane) {
            ImGui::Text("Water Hump Drag: %.2f N", evidence.hump_resistance_n);
        } else if (params.family == VehicleFamily::InsectFlapper || params.family == VehicleFamily::MorphingWing) {
            ImGui::Text("C(k): %.2f | Phi: %.2f | St: %.2f", evidence.theodorsen_ck, evidence.wagner_phi, evidence.strouhal);
            ImGui::Text("Tip: %.1fmm | f1: %.0fHz | qD: %.0fx",
                        evidence.flex_tip_deflection_mm, evidence.first_bending_mode_hz, evidence.divergence_margin);
            if (params.family == VehicleFamily::MorphingWing) {
                ImGui::Text("Roll: %.2f Nm | Yaw Cn: %.3f", evidence.roll_moment_nm, evidence.yaw_damping_cn);
            }
        } else if (params.family != VehicleFamily::RocketSpacecraft) {
            ImGui::Text("Clearance: %.0f mm (%s)", evidence.min_tip_clearance_m * 1000.0,
                        evidence.clearance_ok ? "OK" : "FAIL");
        }
        if (params.family != VehicleFamily::RocketSpacecraft) {
            ImGui::Text("CL: %.2f | CD: %.3f | L/D: %.1f", evidence.cl, evidence.cd, evidence.lift_to_drag);
        }
        auto fmt_sci = [](char *buf, std::size_t cap, double val) {
            const double av = std::abs(val);
            if (av > 0.0 && av < 0.01) {
                std::snprintf(buf, cap, "%.3e", val);
            } else if (av < 10.0) {
                std::snprintf(buf, cap, "%.3f", val);
            } else {
                std::snprintf(buf, cap, "%.1f", val);
            }
        };
        if (evidence.cfd_fea_solved) {
            char vm_s[24], disp_s[24];
            fmt_sci(vm_s, sizeof(vm_s), evidence.fem_peak_vm_mpa);
            fmt_sci(disp_s, sizeof(disp_s), evidence.fem_max_disp_mm);
            ImGui::TextWrapped("%s / %s: %d fluid, %d solid | VM: %s MPa | %s mm",
                               evidence.active_cfd_solver_method.c_str(),
                               evidence.active_struct_solver_method.c_str(),
                               evidence.cfd_fluid_cells, evidence.fem_solid_elems, vm_s, disp_s);
        }
        if (evidence.mates_active_count > 0 || evidence.library_parts_count > 0) {
            ImGui::TextWrapped("Library: %d parts (%.3f kg) | %s",
                               evidence.library_parts_count, evidence.library_parts_mass_kg,
                               evidence.mates_summary.c_str());
        }
        draw_polar_plot(evidence);
    }

    ImGui::Spacing();
    if (ImGui::CollapsingHeader("Virtual vs Real Evidence", ImGuiTreeNodeFlags_DefaultOpen)) {
        const ImVec4 badge_col = (evidence.validation_status == "FAIL")
                                     ? ImVec4(0.82f, 0.16f, 0.16f, 1.0f)
                                     : ((evidence.validation_status == "UNVALIDATED_CUSTOM" || evidence.validation_status == "OUT_OF_ENVELOPE")
                                            ? ImVec4(0.75f, 0.45f, 0.08f, 1.0f)
                                            : ImVec4(0.10f, 0.42f, 0.80f, 1.0f));
        ImGui::TextColored(badge_col, "Overall Evidence Status: %s", evidence.validation_status.c_str());
        const char *phys_ev_label = (evidence.validation_status == "DEVELOPMENT")
            ? "DEVELOPMENT COMPARISON ONLY (not confirmatory)"
            : ((evidence.validation_status == "OUT_OF_ENVELOPE")
                   ? "OUTSIDE MODEL DOMAIN"
                   : "UNVALIDATED (synthetic / exploratory)");
        const char *decision_label = (evidence.validation_status == "FAIL")
            ? "MODELLED LIMIT EXCEEDED"
            : ((evidence.validation_status == "OUT_OF_ENVELOPE") ? "INCONCLUSIVE / UNSUPPORTED" : "EXPLORATORY ONLY");
        ImGui::TextWrapped("Physical Evidence: %s | Decision: %s", phys_ev_label, decision_label);

        char ready_buf[72];
        std::snprintf(ready_buf, sizeof(ready_buf), "Sampled Margin Check (%d/%d): %.1f%%",
                      evidence.monte_carlo_passed, evidence.monte_carlo_trials, evidence.predicted_readiness_pct);
        ImGui::PushStyleColor(ImGuiCol_PlotHistogram,
                              evidence.predicted_readiness_pct >= 75.0
                                  ? ImVec4(0.13f, 0.62f, 0.32f, 1.0f)
                                  : (evidence.predicted_readiness_pct > 0.0 ? ImVec4(0.85f, 0.55f, 0.10f, 1.0f) : ImVec4(0.82f, 0.16f, 0.16f, 1.0f)));
        ImGui::ProgressBar(static_cast<float>(evidence.predicted_readiness_pct / 100.0), ImVec2(-1.0f, 18.0f), ready_buf);
        ImGui::PopStyleColor();
        ImGui::TextDisabled("Static margins only (not calibrated mission probability)");
        if (evidence.monte_carlo_passed < evidence.monte_carlo_trials && evidence.monte_carlo_limiter != "None") {
            ImGui::TextColored(ImVec4(0.85f, 0.55f, 0.10f, 1.0f), "Margin Limiting Gate: %s", evidence.monte_carlo_limiter.c_str());
        }

        if (evidence.benchmark_match_pct >= 0.0) {
            char bench_buf[72];
            std::snprintf(bench_buf, sizeof(bench_buf), "Static Asset Ref (DEV, uncalibrated): %.1f%%", evidence.benchmark_match_pct);
            ImGui::PushStyleColor(ImGuiCol_PlotHistogram, ImVec4(0.15f, 0.39f, 0.92f, 1.0f));
            ImGui::ProgressBar(static_cast<float>(evidence.benchmark_match_pct / 100.0), ImVec2(-1.0f, 18.0f), bench_buf);
            ImGui::PopStyleColor();
        } else {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.75f, 0.45f, 0.08f, 1.0f));
            ImGui::TextWrapped("Baseline Ref: N/A (%s)", evidence.benchmark_source_tag.c_str());
            ImGui::PopStyleColor();
        }
        ImGui::TextWrapped("%s", evidence.status_detail.c_str());
        if (ImGui::Button("Progressive Boundary Search (Modes 1-5)")) {
            show_boundary_search_window = true;
            boundary_dirty = true;
        }
    }

    ImGui::Spacing();
    if (ImGui::CollapsingHeader("Sensitivity (+/-2% Error Impact)")) {
        ImGui::Text("Mass +2%%      -> +%.1f%% Power", evidence.sens_mass_pct);
        ImGui::Text("Prop Eff -2%%  -> +%.1f%% Power", evidence.sens_prop_pct);
        ImGui::Text("Wind Gust     -> +%.1f%% Drag/Tilt", evidence.sens_wind_pct);
        ImGui::Text("Pack R0 +2%%   -> +%.2f%% V-Sag Loss", evidence.sens_batt_r0_pct);
    }

    ImGui::Spacing();
    if (ImGui::CollapsingHeader("Lab Bench Calibration (Override)")) {
        changed |= ImGui::Checkbox("Use Measured Hardware Data", &params.use_bench_calibration);
        if (params.use_bench_calibration) {
            ImGui::TextColored(ImVec4(0.10f, 0.50f, 0.25f, 1.0f), "Measured Overrides Active (0=model)");
            changed |= ImGui::InputFloat("Scale Mass (kg)", &params.cal_measured_mass_kg, 0.05f, 0.5f, "%.3f");
            changed |= ImGui::InputFloat("Bench Thrust (N)", &params.cal_measured_max_thrust_n, 0.5f, 5.0f, "%.2f");
            changed |= ImGui::InputFloat("IR Meter R0 (Ohm)", &params.cal_measured_r0_ohm, 0.002f, 0.01f, "%.3f");
            changed |= ImGui::InputFloat("Hover Current (A)", &params.cal_measured_hover_a, 0.5f, 2.0f, "%.1f");
        }
    }

    ImGui::Spacing();
    if (ImGui::CollapsingHeader("What-If Stress & Overload")) {
        if (ImGui::SmallButton("Nominal")) {
            push_undo_snapshot();
            switch_family(params.family);
            params.rain_mm_h = 0.0f;
            params.oat_c = 25.0f;
            params.wind_x_m_s = 0.0f;
            params.wind_y_m_s = 0.0f;
            params.turbulence_pct = 10.0f;
            params.mfg_tolerance_pct = 5.0f;
            params.altitude_asl_m = 0.0f;
            params.motor_cooling_grade = 1;
            changed = true;
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("Overload")) {
            push_undo_snapshot();
            params.payload_mass_kg = (params.family == VehicleFamily::InsectFlapper) ? 0.06f : 9.5f;
            changed = true;
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("Overspeed")) {
            push_undo_snapshot();
            if (params.family == VehicleFamily::InsectFlapper) {
                params.flap_freq_hz = 160.0f;
            } else if (params.family == VehicleFamily::Jet) {
                params.airspeed_m_s = 325.0f;
                params.jet_throttle_pct = 105.0f;
            } else if (params.family == VehicleFamily::FixedWing || params.family == VehicleFamily::Seaplane ||
                       params.family == VehicleFamily::MorphingWing) {
                params.airspeed_m_s = 68.0f;
                params.rotor_rpm = 13500.0f;
            } else {
                params.rotor_rpm = 13500.0f;
            }
            changed = true;
        }
        if (ImGui::SmallButton("Weak Pack")) {
            push_undo_snapshot();
            params.battery_r0_ohm = 0.24f;
            changed = true;
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("Storm Wind")) {
            push_undo_snapshot();
            params.wind_x_m_s = 14.0f;
            params.wind_y_m_s = 6.0f;
            params.turbulence_pct = 35.0f;
            params.rain_mm_h = 25.0f;
            changed = true;
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("Bad Tolerance")) {
            push_undo_snapshot();
            params.mfg_tolerance_pct = 20.0f;
            params.motor_cooling_grade = 0;
            changed = true;
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("Find Limits...")) {
            show_boundary_search_window = true;
            boundary_dirty = true;
        }
        changed |= ImGui::SliderFloat("Wind X (m/s)", &params.wind_x_m_s, -25.0f, 25.0f, "%.1f");
        changed |= ImGui::SliderFloat("Wind Y (m/s)", &params.wind_y_m_s, -25.0f, 25.0f, "%.1f");
        changed |= ImGui::SliderFloat("Gust/Turb (%)", &params.turbulence_pct, 0.0f, 50.0f, "%.0f");
        changed |= ImGui::SliderFloat("Mfg Tol (%)", &params.mfg_tolerance_pct, 0.0f, 25.0f, "%.0f");
        const float max_alt = (params.family == VehicleFamily::Jet || params.family == VehicleFamily::Airliner ||
                               params.family == VehicleFamily::RocketSpacecraft)
                                  ? 35000.0f
                                  : 4000.0f;
        changed |= ImGui::SliderFloat("Alt ASL (m)", &params.altitude_asl_m, 0.0f, max_alt, "%.0f");
        const char *cooling_grades[] = {"Poor", "Medium", "Good"};
        changed |= ImGui::Combo("Motor Cooling", &params.motor_cooling_grade, cooling_grades, 3);
        changed |= ImGui::SliderFloat("Rotor RPM", &params.rotor_rpm, 800.0f, 16000.0f, "%.0f");
        changed |= ImGui::SliderInt("Cells (S)", &params.battery_cells_s, 1, 12);
        changed |= ImGui::SliderFloat("Cap (Ah)", &params.battery_capacity_ah, 0.2f, 30.0f, "%.2f");
        changed |= ImGui::SliderFloat("R0 (Ohm)", &params.battery_r0_ohm, 0.008f, 0.300f, "%.3f");
        changed |= ImGui::SliderFloat("Rain mm/h", &params.rain_mm_h, 0.0f, 80.0f, "%.0f");
        changed |= ImGui::SliderFloat("Temp (C)", &params.oat_c, -20.0f, 45.0f, "%.0f");
    }
    ImGui::PopItemWidth();

    if (changed) {
        rebuild_geometry();
    }

    ImGui::End();
}

void AppWorkbench::draw_modals() {
    if (show_verification_modal) {
        ImGui::OpenPopup("Verification & Benchmark Scorecard");
        show_verification_modal = false;
    }
    if (ImGui::BeginPopupModal("Verification & Benchmark Scorecard", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::Text("Authoritative Local Verification (Zero HTTP Server / Zero Game Engine)");
        ImGui::Separator();
        ImGui::BulletText("C++20 lab_core: mass/CoG, tip clearance, and 6-DoF RK4 run natively.");
        ImGui::BulletText("Pinned Campaigns: SIT battery, UIUC propeller, QDrone, Fixed-Wing, Rotorcraft -> DEVELOPMENT.");
        ImGui::BulletText("Physical validation remains explicit until real matched test logs pass held-out criteria.");
        if (ImGui::Button("Run Twin % Source Comparison")) {
            ipc_->launch_python_command("compare-source", ipc_->build_compare_payload_json(params, evidence));
        }
        ImGui::SameLine();
        if (ImGui::Button("Run Bounded Parameter Sweep")) {
            ipc_->launch_python_command("bounded-sweep", ipc_->build_project_payload_json(params));
        }
        ImGui::SameLine();
        if (ImGui::Button("Close")) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }

    if (show_part_export_modal) {
        ImGui::OpenPopup("CAD Part Build Worker");
        show_part_export_modal = false;
    }
    if (ImGui::BeginPopupModal("CAD Part Build Worker", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        const auto st = ipc_->snapshot_status();
        ImGui::TextWrapped("%s", st.summary_line.c_str());
        if (ImGui::Button("Close")) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }

    if (show_equations_modal) {
        ImGui::OpenPopup("Aerospace Equations & Assumptions");
        show_equations_modal = false;
    }
    if (ImGui::BeginPopupModal("Aerospace Equations & Assumptions", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::Text("1. Coordinates: Right-handed SI (+X fwd, +Y left, +Z up), active Hamilton wxyz quaternions.");
        ImGui::Text("2. Aero: Prandtl lifting-line (M <= 0.30) & annular BEMT + Prandtl tip-loss (M_tip <= 0.70).");
        ImGui::Text("3. Electronics: 2-RC Thevenin bus sag V_load = V_oc - I*R0 - V1 - V2, thermal cutoff > 95 C.");
        ImGui::Text("4. Structures & Clearance: Euler-Bernoulli root moment FoS >= 1.25x, rotor spacing >= 20 mm.");
        ImGui::Text("5. Phase 1 Unsteady & Hydro: Theodorsen C(k), Wagner Phi(tau), Polhamus LEV, Savitsky 1964.");
        if (ImGui::Button("Close")) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }

    if (show_about_modal) {
        ImGui::OpenPopup("About Aerodynamics Lab");
        show_about_modal = false;
    }
    if (ImGui::BeginPopupModal("About Aerodynamics Lab", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        if (logo_tex_) {
            ImGui::Image(static_cast<ImTextureID>(logo_texture_id()), ImVec2(104.0f, 104.0f));
            ImGui::SameLine();
        }
        ImGui::BeginGroup();
        ImGui::Text("Aerodynamics Lab - Standalone Zero-Engine Engineering Workbench");
        ImGui::Text("Copyright 2026 Teja-ManiKumar | License: Elastic License 2.0 (ELv2)");
        ImGui::Spacing();
        ImGui::Text("Stack: C++20 + OpenGL 3.3 Core + Dear ImGui Docking (MIT) + GLFW 3.4 (zlib/libpng) + lab_core");
        ImGui::Text("Capabilities: Parametric & OCCT CAD, Live 3D Section Cut, C3D8I FEA, Fluid-Mesh CFD, 6-DoF RK4");
        ImGui::TextDisabled("See LICENSE and NOTICE for bundled software and public dataset attributions.");
        ImGui::Spacing();
        if (ImGui::Button("Close", ImVec2(110.0f, 0.0f))) ImGui::CloseCurrentPopup();
        ImGui::EndGroup();
        ImGui::EndPopup();
    }

    if (show_failure_atlas_modal) {
        ImGui::OpenPopup("Failure Atlas — 10 Curated Real Failure Scenarios");
        show_failure_atlas_modal = false;
    }
    if (ImGui::BeginPopupModal("Failure Atlas — 10 Curated Real Failure Scenarios", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::Text("Click any failure scenario to load it directly into the live 3D physics workbench:");
        ImGui::Separator();
        if (ImGui::Button("1. Jet Choked Intake + EGT Melt")) {
            switch_family(VehicleFamily::Jet);
            params.intake_area_m2 = 0.0012f;
            params.jet_throttle_pct = 104.0f;
            params.motor_cooling_grade = 0;
            params.oat_c = 42.0f;
            rebuild_geometry();
            ImGui::CloseCurrentPopup();
        }
        if (ImGui::Button("2. Jet Supersonic Wave Drag & Mach Cone (M~1.42)")) {
            switch_family(VehicleFamily::Jet);
            params.hardware_catalog_idx = 5;
            params.airspeed_m_s = 485.0f;
            params.jet_throttle_pct = 100.0f;
            rebuild_geometry();
            ImGui::CloseCurrentPopup();
        }
        if (ImGui::Button("3. Cargo Slung-Load Over-Blowback & Overload")) {
            switch_family(VehicleFamily::CargoUAV);
            params.cargo_mass_kg = 7.5f;
            params.airspeed_m_s = 25.0f;
            rebuild_geometry();
            ImGui::CloseCurrentPopup();
        }
        if (ImGui::Button("4. Flying Wing Low-Sweep Pitch Tumble")) {
            switch_family(VehicleFamily::FlyingWing);
            params.sweep_deg = 6.0f;
            rebuild_geometry();
            ImGui::CloseCurrentPopup();
        }
        if (ImGui::Button("5. Tailsitter Transition Stall")) {
            switch_family(VehicleFamily::Tailsitter);
            params.rotor_rpm = 1900.0f;
            params.airspeed_m_s = 2.0f;
            rebuild_geometry();
            ImGui::CloseCurrentPopup();
        }
        if (ImGui::Button("6. Multirotor Tip Clash + M2 Bolt Shear + 22AWG Burn")) {
            switch_family(VehicleFamily::Multirotor);
            params.arm_length_m = 0.14f;
            params.prop_diameter_m = 0.50f;
            params.screw_size_idx = 0;
            params.wire_awg = 22;
            rebuild_geometry();
            ImGui::CloseCurrentPopup();
        }
        if (ImGui::Button("7. Seaplane Choppy-Water Hump Lock")) {
            switch_family(VehicleFamily::Seaplane);
            params.rotor_rpm = 1800.0f;
            params.water_chop_m = 0.18f;
            rebuild_geometry();
            ImGui::CloseCurrentPopup();
        }
        if (ImGui::Button("8. Helicopter Vortex Ring State (VRS Descent)")) {
            switch_family(VehicleFamily::Helicopter);
            params.rotor_rpm = 1450.0f;
            params.airspeed_m_s = 1.2f;
            params.heli_descent_m_s = -2.1f;
            rebuild_geometry();
            ImGui::CloseCurrentPopup();
        }
        if (ImGui::Button("9. X-15A-2 Mach 6.7 Skin Thermal Burn (>1100C)")) {
            switch_family(VehicleFamily::Jet);
            params.hardware_catalog_idx = 5;
            params.jet_afterburner = true;
            params.jet_ramjet = true;
            params.altitude_asl_m = 31120.0f;
            params.airspeed_m_s = 2020.0f;
            params.jet_throttle_pct = 100.0f;
            rebuild_geometry();
            ImGui::CloseCurrentPopup();
        }
        if (ImGui::Button("10. Rocket Launch Pad Underweight / Wind-Shear Abort")) {
            switch_family(VehicleFamily::RocketSpacecraft);
            params.rocket_thrust_kn = 180.0f;
            params.wind_x_m_s = 22.0f;
            params.turbulence_pct = 45.0f;
            rebuild_geometry();
            ImGui::CloseCurrentPopup();
        }
        if (ImGui::Button("Close")) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }

    // Global CAD Command Palette + Configurable Keymap (Ctrl+K, F2/F3/F4/F6)
    const ImGuiIO &io = ImGui::GetIO();
    if (!io.WantTextInput) {
        if ((io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_K, false)) || ImGui::IsKeyPressed(ImGuiKey_F5, false)) {
            show_command_palette = true;
        }
        auto match_fkey = [](const std::string &k) -> bool {
            if (k == "F2") return ImGui::IsKeyPressed(ImGuiKey_F2, false);
            if (k == "F3") return ImGui::IsKeyPressed(ImGuiKey_F3, false);
            if (k == "F4") return ImGui::IsKeyPressed(ImGuiKey_F4, false);
            if (k == "F6") return ImGui::IsKeyPressed(ImGuiKey_F6, false);
            if (k == "F7") return ImGui::IsKeyPressed(ImGuiKey_F7, false);
            if (k == "F8") return ImGui::IsKeyPressed(ImGuiKey_F8, false);
            return false;
        };
        if (match_fkey(key_cut_view)) {
            section_cut.enabled = !section_cut.enabled;
            if (section_cut.enabled) recenter_section_cut();
        }
        if (match_fkey(key_zebra)) {
            shading_mode = (shading_mode == ShadingMode::ZebraStripes) ? ShadingMode::ShadedEdges : ShadingMode::ZebraStripes;
            rebuild_geometry();
        }
        if (match_fkey(key_viscous_cfd)) run_viscous_3d_cfd_cpp();
        if (match_fkey(key_nl_fea)) run_nonlinear_fea_cpp();
    }

    if (show_command_palette) {
        ImGui::OpenPopup("Command Palette & Keymap");
        show_command_palette = false;
    }
    if (ImGui::BeginPopupModal("Command Palette & Keymap", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::InputTextWithHint("##cmd_search", "Search command (CFD, FEA, Zebra, V&V, AMR, Cut, PDM)...", palette_query, sizeof(palette_query));
        ImGui::Separator();
        std::string q_low = palette_query;
        for (char &ch : q_low) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        auto match_cmd = [&](const char *lbl) -> bool {
            if (q_low.empty()) return true;
            std::string l_low = lbl;
            for (char &ch : l_low) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
            return l_low.find(q_low) != std::string::npos;
        };
        if (match_cmd("Solve 3D Viscous Navier-Stokes CFD") && ImGui::Selectable("Solve 3D Viscous Navier-Stokes CFD")) {
            run_viscous_3d_cfd_cpp();
            ImGui::CloseCurrentPopup();
        }
        if (match_cmd("Run Nonlinear Composite & Impact FEA") && ImGui::Selectable("Run Nonlinear Composite & Impact FEA")) {
            run_nonlinear_fea_cpp();
            ImGui::CloseCurrentPopup();
        }
        if (match_cmd("Open MMS / GCI / AMR / Adjoint V&V Suite") && ImGui::Selectable("Open MMS / GCI / AMR / Adjoint V&V Suite")) {
            params.show_engineering_suites = true;
            params.suites_active_tab = 3;
            ImGui::CloseCurrentPopup();
        }
        if (match_cmd("Toggle Class-A Zebra Reflection Stripes") && ImGui::Selectable("Toggle Class-A Zebra Reflection Stripes")) {
            shading_mode = (shading_mode == ShadingMode::ZebraStripes) ? ShadingMode::ShadedEdges : ShadingMode::ZebraStripes;
            rebuild_geometry();
            ImGui::CloseCurrentPopup();
        }
        if (match_cmd("Toggle 3D Section / Cut View") && ImGui::Selectable("Toggle 3D Section / Cut View")) {
            section_cut.enabled = !section_cut.enabled;
            if (section_cut.enabled) recenter_section_cut();
            ImGui::CloseCurrentPopup();
        }
        if (match_cmd("Load 2,000-Part GPU-Instanced Assembly") && ImGui::Selectable("Load 2,000-Part GPU-Instanced Assembly")) {
            switch_family(VehicleFamily::Benchmark2000);
            ImGui::CloseCurrentPopup();
        }
        ImGui::Separator();
        const auto kpath = (lab::resolve_writable_state_dir(repo_root_, "config") / "keymap.json").string();
        ImGui::TextDisabled("Customizable Keybindings (%s):", kpath.c_str());
        char b_cut[16], b_zeb[16], b_cfd[16], b_fea[16];
        std::snprintf(b_cut, sizeof(b_cut), "%s", key_cut_view.c_str());
        std::snprintf(b_zeb, sizeof(b_zeb), "%s", key_zebra.c_str());
        std::snprintf(b_cfd, sizeof(b_cfd), "%s", key_viscous_cfd.c_str());
        std::snprintf(b_fea, sizeof(b_fea), "%s", key_nl_fea.c_str());
        if (ImGui::InputText("Cut View Key", b_cut, sizeof(b_cut))) key_cut_view = b_cut;
        if (ImGui::InputText("Zebra Key", b_zeb, sizeof(b_zeb))) key_zebra = b_zeb;
        if (ImGui::InputText("Viscous CFD Key", b_cfd, sizeof(b_cfd))) key_viscous_cfd = b_cfd;
        if (ImGui::InputText("Nonlinear FEA Key", b_fea, sizeof(b_fea))) key_nl_fea = b_fea;
        if (ImGui::Button("Save Keymap")) {
            save_keymap();
            export_banner = "Saved custom keybindings -> " + kpath;
        }
        ImGui::SameLine();
        if (ImGui::Button("Close")) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
}

void AppWorkbench::draw_rc_hud() {
    const ImGuiViewport *vp = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(ImVec2(vp->WorkPos.x + vp->WorkSize.x * 0.24f, vp->WorkPos.y + vp->WorkSize.y - 252.0f), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(360.0f, 235.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Virtual Dual-Stick & USB RC Transmitter", &params.show_rc_hud)) {
        ImGui::End();
        return;
    }
    const ImVec2 pad_sz(110.0f, 110.0f);
    ImDrawList *dl = ImGui::GetWindowDrawList();
    auto draw_gimbal = [&](const char *id, const char *lbl, float &ax_x, float &ax_y, bool y_unipolar) -> bool {
        bool mod = false;
        ImGui::BeginGroup();
        ImGui::TextDisabled("%s", lbl);
        const ImVec2 p0 = ImGui::GetCursorScreenPos();
        const ImVec2 p1(p0.x + pad_sz.x, p0.y + pad_sz.y);
        dl->AddRectFilled(p0, p1, IM_COL32(244, 247, 252, 255), 6.0f);
        dl->AddRect(p0, p1, IM_COL32(175, 190, 210, 255), 6.0f);
        const ImVec2 ctr(0.5f * (p0.x + p1.x), 0.5f * (p0.y + p1.y));
        dl->AddLine(ImVec2(p0.x + 6, ctr.y), ImVec2(p1.x - 6, ctr.y), IM_COL32(215, 224, 236, 255));
        dl->AddLine(ImVec2(ctr.x, p0.y + 6), ImVec2(ctr.x, p1.y - 6), IM_COL32(215, 224, 236, 255));
        const float ny = y_unipolar ? (1.0f - 2.0f * std::clamp(ax_y, 0.0f, 1.0f)) : (-std::clamp(ax_y, -1.0f, 1.0f));
        const ImVec2 knob(ctr.x + std::clamp(ax_x, -1.0f, 1.0f) * (pad_sz.x * 0.42f), ctr.y + ny * (pad_sz.y * 0.42f));
        dl->AddCircleFilled(knob, 9.0f, IM_COL32(37, 99, 235, 255));
        ImGui::InvisibleButton(id, pad_sz);
        if (ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Left)) {
            const ImVec2 mp = ImGui::GetIO().MousePos;
            ax_x = std::clamp((mp.x - ctr.x) / (pad_sz.x * 0.42f), -1.0f, 1.0f);
            const float dy = std::clamp((mp.y - ctr.y) / (pad_sz.y * 0.42f), -1.0f, 1.0f);
            ax_y = y_unipolar ? std::clamp(0.5f * (1.0f - dy), 0.0f, 1.0f) : (-dy);
            mod = true;
        }
        ImGui::EndGroup();
        return mod;
    };

    bool rc_changed = draw_gimbal("##rc_left", "THR / YAW (L)", params.rc_yaw, params.rc_throttle, true);
    ImGui::SameLine(0.0f, 22.0f);
    rc_changed |= draw_gimbal("##rc_right", "PITCH / ROLL (R)", params.rc_roll, params.rc_pitch, false);
    if (rc_changed) {
        params.rotor_rpm = 1800.0f + params.rc_throttle * 11200.0f;
        params.jet_throttle_pct = 20.0f + params.rc_throttle * 85.0f;
        rebuild_geometry();
    }
    ImGui::Checkbox("USB HID Joystick", &params.use_usb_joystick);
    ImGui::SameLine();
    if (ImGui::SmallButton("Center Sticks")) {
        params.rc_yaw = 0.0f; params.rc_pitch = 0.0f; params.rc_roll = 0.0f;
        rebuild_geometry();
    }
    if (params.family == VehicleFamily::CargoUAV) {
        ImGui::SameLine();
        if (ImGui::SmallButton(params.payload_released ? "Re-Hook Cargo" : "Drop Cargo")) {
            params.payload_released = !params.payload_released;
            rebuild_geometry();
        }
    }
    ImGui::Text("PWM us: THR %d | YAW %d | PIT %d | ROL %d",
                1000 + static_cast<int>(params.rc_throttle * 1000.0f),
                1500 + static_cast<int>(params.rc_yaw * 500.0f),
                1500 + static_cast<int>(params.rc_pitch * 500.0f),
                1500 + static_cast<int>(params.rc_roll * 500.0f));
    ImGui::End();
}

} // namespace aerolab
