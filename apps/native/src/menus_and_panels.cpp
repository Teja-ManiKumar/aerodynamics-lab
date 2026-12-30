#include "app_workbench.hpp"
#include "logo_assets.hpp"
#include "viewport_post_and_sharing.hpp"
#include "lab/unstructured_poly_fvm.hpp"
#include "lab/thermal_physics.hpp"
#include "lab/engineering_document.hpp"

#include "imgui.h"
#include "imgui_internal.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <numbers>
#include <sstream>

namespace aerolab {

// Convert via the shortest decimal representation that round-trips to
// the original float. A double stepper can then reverse decimal increments
// without adding the input float's binary representation error twice.
double precision_edit_value(float value) {
    if (!std::isfinite(value)) return value;
    char text[48];
    const auto out = std::to_chars(text, text + sizeof(text), value);
    if (out.ec != std::errc{}) return value;
    double decimal = value;
    const auto in = std::from_chars(text, out.ptr, decimal);
    return in.ec == std::errc{} && in.ptr == out.ptr ? decimal : value;
}

namespace {

constexpr float kPi = std::numbers::pi_v<float>;

// ImGui records maximum drag distance only on frames with the button down.
// A quick movement can arrive in the same frame as the button-up event.
bool released_drag(ImGuiMouseButton button) {
    const auto &io = ImGui::GetIO();
    if (!io.MouseReleased[button] || !ImGui::IsMousePosValid()) return false;
    const auto origin = io.MouseClickedPos[button];
    return ImGui::IsMouseDragPastThreshold(button) ||
           std::hypot(io.MousePos.x - origin.x, io.MousePos.y - origin.y) >= io.MouseDragThreshold;
}

void draw_input_source(const char *source, double low, double high, const char *unit) {
    ImGui::TextDisabled("[%s]", source);
    if (!ImGui::IsItemHovered()) return;
    const char *description = source;
    if (std::strcmp(source, "Cat") == 0) description = "Matches the selected catalog part";
    if (std::strcmp(source, "Design") == 0) description = "Design value without a matching catalog specification";
    ImGui::SetTooltip("%s\nRange %.4g to %.4g %s", description, low, high, unit);
}

void draw_range_warning(bool rejected, bool changed, double low, double high, const char *unit) {
    // The input itself reverts on the next frame. Keep the reason visible
    // for keyboard edits, even when the pointer is outside the field.
    const ImGuiID id = ImGui::GetID("range_warning_until");
    auto *storage = ImGui::GetStateStorage();
    const float now = static_cast<float>(ImGui::GetTime());
    if (rejected || changed) storage->SetFloat(id, changed ? 0.0f : now + 3.0f);
    if (now < storage->GetFloat(id)) {
        ImGui::TextColored(ImVec4(0.86f, 0.22f, 0.12f, 1.0f),
                           "Rejected. Enter %.4g to %.4g %s.", low, high, unit);
    }
}

bool edit_precision_float(const char *label, float *val, float min_v, float max_v,
                          float step, const char *unit_lbl, const char *fmt,
                          const char *prov_badge, float reset_val, bool *undo_triggered = nullptr,
                          const std::function<void()> &on_before_edit = nullptr) {
    ImGui::PushID(label);
    bool changed = false;
    ImGui::AlignTextToFramePadding();
    draw_input_source(prov_badge, min_v, max_v, unit_lbl);
    ImGui::SameLine();
    const float avail_w = ImGui::GetContentRegionAvail().x;
    const float input_w = std::max(84.0f, std::min(148.0f, avail_w * 0.44f));
    ImGui::SetNextItemWidth(input_w);
    double tmp = precision_edit_value(*val);
    const double delta = precision_edit_value(step);
    const bool edited = ImGui::InputDouble("##val", &tmp, delta, delta * 5.0, fmt,
                                           ImGuiInputTextFlags_EnterReturnsTrue);
    bool rejected_out_of_range = false;
    if (edited || ImGui::IsItemDeactivatedAfterEdit()) {
        if (!std::isfinite(tmp) || tmp < precision_edit_value(min_v) || tmp > precision_edit_value(max_v)) {
            rejected_out_of_range = true;
        } else if (const float next = static_cast<float>(tmp); next != *val) {
            if (undo_triggered && !*undo_triggered && on_before_edit) {
                on_before_edit();
                *undo_triggered = true;
            }
            *val = next;
            changed = true;
        }
    }
    if (unit_lbl && unit_lbl[0] != '\0') {
        ImGui::SameLine();
        ImGui::TextDisabled("%s", unit_lbl);
    }
    if (std::abs(*val - reset_val) > std::max(1e-5f, 1e-4f * std::abs(reset_val))) {
        ImGui::SameLine();
        if (ImGui::SmallButton("R")) {
            if (undo_triggered && !*undo_triggered && on_before_edit) {
                on_before_edit();
                *undo_triggered = true;
            }
            *val = std::clamp(reset_val, min_v, max_v);
            changed = true;
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("Reset %s to %.4g %s", label, reset_val, unit_lbl);
        }
    }
    ImGui::SameLine();
    ImGui::TextUnformatted(label);
    draw_range_warning(rejected_out_of_range, changed, min_v, max_v, unit_lbl);
    ImGui::PopID();
    return changed;
}

bool edit_precision_int(const char *label, int *val, int min_v, int max_v,
                        const char *unit_lbl, const char *prov_badge, int reset_val,
                        const std::function<void()> &before_edit) {
    ImGui::PushID(label);
    bool changed = false;
    ImGui::AlignTextToFramePadding();
    draw_input_source(prov_badge, min_v, max_v, unit_lbl);
    ImGui::SameLine();
    const float avail_w = ImGui::GetContentRegionAvail().x;
    ImGui::SetNextItemWidth(std::max(84.0f, std::min(130.0f, avail_w * 0.40f)));
    int tmp = *val;
    bool rejected_out_of_range = false;
    if (ImGui::InputInt("##ival", &tmp, 1, 2)) {
        if (tmp < min_v || tmp > max_v) {
            rejected_out_of_range = true;
        } else if (tmp != *val) {
            before_edit();
            *val = tmp;
            changed = true;
        }
    }
    if (unit_lbl && unit_lbl[0] != '\0') {
        ImGui::SameLine();
        ImGui::TextDisabled("%s", unit_lbl);
    }
    if (*val != reset_val) {
        ImGui::SameLine();
        if (ImGui::SmallButton("R")) {
            before_edit();
            *val = std::clamp(reset_val, min_v, max_v);
            changed = true;
        }
    }
    ImGui::SameLine();
    ImGui::TextUnformatted(label);
    draw_range_warning(rejected_out_of_range, changed, min_v, max_v, unit_lbl);
    ImGui::PopID();
    return changed;
}

void draw_polar_plot(const LiveEvidenceSummary &ev) {
    if (ev.rocket_traj_t_s.size() >= 2 && ev.rocket_traj_t_s.back() > 0.0f &&
        ev.rocket_traj_alt_km.size() == ev.rocket_traj_t_s.size() &&
        ev.rocket_traj_q_kpa.size() == ev.rocket_traj_t_s.size()) {
        ImGui::TextWrapped("Illustrative ascent. Altitude in km (blue), dynamic pressure in kPa (orange).");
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
        const float t_max = ev.rocket_traj_t_s.back();
        float alt_max = 0.0f, q_max = 0.0f;
        for (float a : ev.rocket_traj_alt_km) alt_max = std::max(alt_max, a);
        for (float qk : ev.rocket_traj_q_kpa) q_max = std::max(q_max, qk);

        for (std::size_t i = 0; i + 1 < ev.rocket_traj_t_s.size(); ++i) {
            const float u0 = ev.rocket_traj_t_s[i] / t_max;
            const float u1 = ev.rocket_traj_t_s[i + 1] / t_max;
            const float va0 = std::clamp(ev.rocket_traj_alt_km[i] / std::max(0.001f, alt_max), 0.0f, 1.0f);
            const float va1 = std::clamp(ev.rocket_traj_alt_km[i + 1] / std::max(0.001f, alt_max), 0.0f, 1.0f);
            dl->AddLine(ImVec2(gx0 + u0 * (gx1 - gx0), gy1 - va0 * (gy1 - gy0)),
                        ImVec2(gx0 + u1 * (gx1 - gx0), gy1 - va1 * (gy1 - gy0)),
                        IM_COL32(37, 99, 235, 255), 2.2f);
            const float vq0 = std::clamp(ev.rocket_traj_q_kpa[i] / std::max(0.001f, q_max), 0.0f, 1.0f);
            const float vq1 = std::clamp(ev.rocket_traj_q_kpa[i + 1] / std::max(0.001f, q_max), 0.0f, 1.0f);
            dl->AddLine(ImVec2(gx0 + u0 * (gx1 - gx0), gy1 - vq0 * (gy1 - gy0)),
                        ImVec2(gx0 + u1 * (gx1 - gx0), gy1 - vq1 * (gy1 - gy0)),
                        IM_COL32(234, 88, 12, 255), 2.0f);
        }
        char top_lbl[32], q_lbl[32], end_lbl[32];
        std::snprintf(end_lbl, sizeof(end_lbl), "%.0fs", t_max);
        std::snprintf(top_lbl, sizeof(top_lbl), "%.0fkm", alt_max);
        std::snprintf(q_lbl, sizeof(q_lbl), "MaxQ %.0fkPa", q_max);
        dl->AddText(ImVec2(p0.x + 3.0f, gy0), IM_COL32(37, 99, 235, 255), top_lbl);
        dl->AddText(ImVec2(gx1 - 76.0f, gy0), IM_COL32(234, 88, 12, 255), q_lbl);
        dl->AddText(ImVec2(gx0, p1.y - 16.0f), IM_COL32(95, 108, 125, 255), "0s");
        dl->AddText(ImVec2(gx1 - 36.0f, p1.y - 16.0f), IM_COL32(95, 108, 125, 255), end_lbl);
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

bool draw_interactive_2d_sketch_canvas(CustomPartParams &part, const std::function<void()> &before_edit) {
    ImGui::TextWrapped(part.is_stadium() ? "Rounded plate (XY) - drag the blue handle" :
                                         "Length and width envelope - drag the blue handle");
    const ImVec2 size(std::max(100.0f, ImGui::GetContentRegionAvail().x), 140.0f);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    const ImVec2 p1(p0.x + size.x, p0.y + size.y);
    ImDrawList *dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(p0, p1, IM_COL32(252, 253, 255, 255), 4.0f);
    dl->AddRect(p0, p1, IM_COL32(198, 208, 222, 255), 4.0f);
    const float ox = p0.x + 18.0f;
    const float oy = 0.5f * (p0.y + p1.y);
    const float scale = std::min((size.x - 36.0f) / 0.60f, (size.y - 36.0f) / 0.25f);
    const float length = part.length_m * scale;
    const float half = 0.5f * part.width_m * scale;
    const ImVec2 handle(ox + length, oy - half);
    const auto *error = part.stadium_error();
    dl->PushClipRect(p0, p1, true);
    if (!error && std::isfinite(length) && std::isfinite(half) && length > 0 && half > 0) {
        const ImVec2 lo(ox, oy - half), hi(ox + length, oy + half);
        const float radius = part.is_stadium() ? half : 0.f;
        dl->AddRectFilled(lo, hi, IM_COL32(219, 234, 254, 180), radius);
        dl->AddRect(lo, hi, IM_COL32(37, 99, 235, 255), radius, 0, 1.8f);
        if (part.is_stadium() && part.hole_radius_m > 0) {
            dl->AddCircle(ImVec2(ox + 0.5f * length, oy), part.hole_radius_m * scale,
                          IM_COL32(220, 38, 38, 255), 32, 1.5f);
        }
        dl->AddCircleFilled(handle, 5.5f, IM_COL32(37, 99, 235, 255));
    }
    dl->PopClipRect();
    ImGui::InvisibleButton("##sketch2d_canvas", size);
    auto *storage = ImGui::GetStateStorage();
    const auto drag = ImGui::GetID("##sketch2d_drag");
    const auto saved = ImGui::GetID("##sketch2d_saved");
    if (ImGui::IsItemActivated()) {
        const auto pos = ImGui::GetIO().MousePos;
        storage->SetBool(drag, !error && std::hypot(pos.x - handle.x, pos.y - handle.y) <= 10.f);
        storage->SetBool(saved, false);
    }
    bool changed = false;
    if (ImGui::IsItemActive() && storage->GetBool(drag) && ImGui::IsMouseDragging(ImGuiMouseButton_Left)) {
        const auto pos = ImGui::GetIO().MousePos;
        const float l = std::clamp((pos.x - ox) / scale, 0.04f, 0.60f);
        const float w = std::clamp(2.f * (oy - pos.y) / scale, 0.015f, 0.25f);
        if (part.is_stadium() && (l < w || w <= 2.f * part.hole_radius_m)) {
            ImGui::SetTooltip("Length must cover the width and the bore must fit inside the plate.");
        } else if (part.length_m != l || part.width_m != w) {
            if (!storage->GetBool(saved)) {
                before_edit();
                storage->SetBool(saved, true);
            }
            part.length_m = l;
            part.width_m = w;
            changed = true;
        }
    }
    if (error) ImGui::TextWrapped("%s", error);
    else ImGui::Text("%.2f x %.2f mm", part.length_m * 1000.0f, part.width_m * 1000.0f);
    return changed;
}

bool draw_view_cube_and_triad(ImDrawList *dl, ImVec2 vp_pos, ImVec2 vp_size,
                              CameraOrbitState &cam, ViewportLayout layout,
                              GraphicsSettings &gfx, bool &measure_active,
                              bool &fit_requested, bool &toggle_4view_req) {
    bool consumed_click = false;

    // 1. Bottom-left RGB Axis Triad
    const ImVec2 origin(vp_pos.x + 42.0f, vp_pos.y + vp_size.y - 42.0f);
    const float yaw = cam.yaw_deg * kPi / 180.0f;
    const float pitch = cam.pitch_deg * kPi / 180.0f;
    auto proj_dir = [&](float dx, float dy, float dz, float scale = 28.0f) -> ImVec2 {
        const float cx = -std::sin(yaw) * dx + std::cos(yaw) * dy;
        const float cy = -std::sin(pitch) * (std::cos(yaw) * dx + std::sin(yaw) * dy) + std::cos(pitch) * dz;
        return ImVec2(origin.x + cx * scale, origin.y - cy * scale);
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

    // 3. Top-right Interactive 3D View Cube + Projection / Fit / Measure Bar
    const float panel_w = 212.0f;
    const float panel_h = 98.0f;
    const ImVec2 vc_pos(vp_pos.x + vp_size.x - panel_w - 10.0f, vp_pos.y + 10.0f);
    dl->AddRectFilled(vc_pos, ImVec2(vc_pos.x + panel_w, vc_pos.y + panel_h), IM_COL32(252, 253, 255, 236), 6.0f);
    dl->AddRect(vc_pos, ImVec2(vc_pos.x + panel_w, vc_pos.y + panel_h), IM_COL32(185, 198, 214, 255), 6.0f);

    // 3D Live Wireframe View Cube on left side of widget
    const ImVec2 cube_c(vc_pos.x + 34.0f, vc_pos.y + 36.0f);
    auto cube_pt = [&](float x, float y, float z) -> ImVec2 {
        const float cx = -std::sin(yaw) * x + std::cos(yaw) * y;
        const float cy = -std::sin(pitch) * (std::cos(yaw) * x + std::sin(yaw) * y) + std::cos(pitch) * z;
        return ImVec2(cube_c.x + cx * 18.0f, cube_c.y - cy * 18.0f);
    };
    const ImVec2 cv[8] = {
        cube_pt(-1,-1,-1), cube_pt(1,-1,-1), cube_pt(1,1,-1), cube_pt(-1,1,-1),
        cube_pt(-1,-1, 1), cube_pt(1,-1, 1), cube_pt(1,1, 1), cube_pt(-1,1, 1),
    };
    const int c_edges[12][2] = {{0,1},{1,2},{2,3},{3,0},{4,5},{5,6},{6,7},{7,4},{0,4},{1,5},{2,6},{3,7}};
    for (int e = 0; e < 12; ++e) {
        const bool top_face = (e >= 4 && e < 8);
        dl->AddLine(cv[c_edges[e][0]], cv[c_edges[e][1]],
                    top_face ? IM_COL32(37, 99, 235, 220) : IM_COL32(71, 85, 105, 200), top_face ? 1.8f : 1.3f);
    }
    const ImVec2 z_lbl = cube_pt(0, 0, 1.35f);
    dl->AddText(ImVec2(z_lbl.x - 4.0f, z_lbl.y - 6.0f), IM_COL32(37, 99, 235, 255), "Z");

    const ImVec2 mp = ImGui::GetIO().MousePos;
    auto hit_btn = [&](ImVec2 b0, ImVec2 b1, const char *lbl, bool active) -> bool {
        const bool hov = mp.x >= b0.x && mp.x <= b1.x && mp.y >= b0.y && mp.y <= b1.y;
        const ImU32 bg = active ? IM_COL32(37, 99, 235, 255) : (hov ? IM_COL32(219, 234, 254, 255) : IM_COL32(238, 242, 247, 255));
        const ImU32 fg = active ? IM_COL32(255, 255, 255, 255) : IM_COL32(30, 41, 59, 255);
        dl->AddRectFilled(b0, b1, bg, 3.0f);
        dl->AddText(ImVec2(b0.x + 5.0f, b0.y + 3.0f), fg, lbl);
        if (hov && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
            consumed_click = true;
            return true;
        }
        return false;
    };

    const float fx = vc_pos.x + 68.0f;
    const float fy = vc_pos.y + 6.0f;
    struct ViewPreset { const char *lbl; float yaw; float pitch; };
    const ViewPreset vps[6] = {
        {"Top",   0.0f,  86.0f}, {"Front", 0.0f,  2.0f},  {"Iso",  42.0f, 28.0f},
        {"Side", 90.0f,  2.0f},  {"Back", 180.0f, 2.0f},  {"Bot",   0.0f,-84.0f},
    };
    for (int i = 0; i < 6; ++i) {
        const int col = i % 3;
        const int row = i / 3;
        const ImVec2 b0(fx + col * 46.0f, fy + row * 24.0f);
        const ImVec2 b1(b0.x + 42.0f, b0.y + 20.0f);
        const bool near_v = (std::abs(cam.yaw_deg - vps[i].yaw) < 2.0f && std::abs(cam.pitch_deg - vps[i].pitch) < 2.0f);
        if (hit_btn(b0, b1, vps[i].lbl, near_v)) {
            cam.yaw_deg = vps[i].yaw;
            cam.pitch_deg = vps[i].pitch;
        }
    }

    const float by = vc_pos.y + 56.0f;
    if (hit_btn(ImVec2(vc_pos.x + 8.0f, by), ImVec2(vc_pos.x + 62.0f, by + 20.0f),
                gfx.perspective_projection ? "Persp" : "Ortho", !gfx.perspective_projection)) {
        gfx.perspective_projection = !gfx.perspective_projection;
    }
    if (hit_btn(ImVec2(vc_pos.x + 66.0f, by), ImVec2(vc_pos.x + 106.0f, by + 20.0f), "Fit", false)) {
        fit_requested = true;
    }
    if (hit_btn(ImVec2(vc_pos.x + 110.0f, by), ImVec2(vc_pos.x + 162.0f, by + 20.0f), "Meas", measure_active)) {
        measure_active = !measure_active;
    }
    if (hit_btn(ImVec2(vc_pos.x + 166.0f, by), ImVec2(vc_pos.x + 204.0f, by + 20.0f),
                layout == ViewportLayout::Single3D ? "4V" : "1V", layout == ViewportLayout::Ortho4View)) {
        toggle_4view_req = true;
    }
    dl->AddText(ImVec2(vc_pos.x + 10.0f, vc_pos.y + 80.0f), IM_COL32(100, 116, 139, 255),
                measure_active ? "Click 2 pts in 3D to measure" : "Click part to select | F=Fit");

    if (mp.x >= vc_pos.x && mp.x <= vc_pos.x + panel_w &&
        mp.y >= vc_pos.y && mp.y <= vc_pos.y + panel_h &&
        ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
        consumed_click = true;
    }
    return consumed_click;
}

std::string short_sha(const std::string &s) {
    return (s.size() > 10) ? s.substr(0, 10) : (s.empty() ? std::string("-") : s);
}

const char *validity_badge_text(ComponentValidityKind vk) {
    switch (vk) {
    case ComponentValidityKind::ExactBrep: return "B-Rep";
    case ComponentValidityKind::ProceduralParametric: return "Param";
    case ComponentValidityKind::ImportedMesh: return "Mesh";
    case ComponentValidityKind::DecorativeOverlay: return "Decor";
    case ComponentValidityKind::Suppressed: return "Supp";
    }
    return "Param";
}

} // namespace

void AppWorkbench::draw_menu_bar() {
    if (!ImGui::BeginMenuBar()) return;

    if (ImGui::BeginMenu("File")) {
        if (ImGui::MenuItem("New Project (Templates)...", "Ctrl+N")) show_new_project_modal = true;
        if (ImGui::BeginMenu("New From Vehicle Template")) {
            if (ImGui::MenuItem("Multirotor")) request_new_project(VehicleFamily::Multirotor);
            if (ImGui::MenuItem("Fixed-Wing Airplane")) request_new_project(VehicleFamily::FixedWing);
            if (ImGui::MenuItem("Helicopter")) request_new_project(VehicleFamily::Helicopter);
            if (ImGui::MenuItem("VTOL Tiltrotor")) request_new_project(VehicleFamily::VTOL);
            if (ImGui::MenuItem("Twin-Float Seaplane")) request_new_project(VehicleFamily::Seaplane);
            if (ImGui::MenuItem("Swept Jet Aircraft")) request_new_project(VehicleFamily::Jet);
            if (ImGui::MenuItem("Insect Micro-Flapper MAV")) request_new_project(VehicleFamily::InsectFlapper);
            if (ImGui::MenuItem("Morphing-Wing Flyer (PigeonBot)")) request_new_project(VehicleFamily::MorphingWing);
            if (ImGui::MenuItem("Cargo Slung-Load Hex (Carrier)")) request_new_project(VehicleFamily::CargoUAV);
            if (ImGui::MenuItem("VTOL Tailsitter (dRehmFlight)")) request_new_project(VehicleFamily::Tailsitter);
            if (ImGui::MenuItem("Swept Flying Wing (Project-Air)")) request_new_project(VehicleFamily::FlyingWing);
            if (ImGui::MenuItem("2-Stage Rocket / Hypersonic (Phase 4)")) request_new_project(VehicleFamily::RocketSpacecraft);
            if (ImGui::MenuItem("Transonic Airliner (NASA CRM)")) request_new_project(VehicleFamily::Airliner);
            if (ImGui::MenuItem("Blank / Custom Part Sketch")) request_new_project(VehicleFamily::CustomPart);
            ImGui::EndMenu();
        }
        ImGui::Separator();
        if (ImGui::MenuItem("Open Project (.json)...", "Ctrl+O")) {
            request_open_project_dialog();
        }
        if (ImGui::MenuItem("Save Project", "Ctrl+S")) {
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
                        request_version_restore(*it);
                    }
                }
            }
            ImGui::EndMenu();
        }
        if (ImGui::MenuItem("Restore Project Recovery Snapshot")) {
            request_recovery_restore();
        }
        ImGui::Separator();
        if (ImGui::MenuItem("Build Exact Part STEP/STL/DXF (OCCT Worker)")) {
            if (params.family == VehicleFamily::CustomPart && params.active_part.freeform_mode) {
                trigger_freeform_occt_build();
            } else {
                ipc_->launch_python_command("build-custom-part",
                                            ipc_->build_part_payload_json(params, ipc_->exports_dir()));
                show_part_export_modal = true;
            }
        }
        if (ImGui::MenuItem("Export 2D Wing Drawing (SVG / DXF)")) {
            ipc_->launch_python_command("export-drawing",
                                        ipc_->build_drawing_payload_json(params, ipc_->exports_dir()));
        }
        if (ImGui::MenuItem("Export Orthographic Mesh Preview (.svg)")) {
            const auto out_dir = ipc_->exports_dir();
            std::error_code ec;
            lab::create_directories_long_safe(out_dir, ec);
            const auto svg_p = (out_dir / "vehicle_blueprint_gdnt.svg").string();
            if (export_vehicle_blueprint_svg(params, scene, evidence, svg_p)) {
                export_banner = "Saved orthographic mesh preview: " + svg_p;
            } else {
                export_banner = "Mesh preview export failed";
            }
        }
        if (ImGui::MenuItem("Export Example Block Drawing + Section A-A + PMI")) {
            ipc_->launch_python_command("drawing-mbd",
                                        ipc_->build_example_drawing_mbd_payload_json(ipc_->exports_dir() / "example_block"));
        }
        if (ImGui::MenuItem("Export Assembly Bounding Boxes (XCAF STEP)")) {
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
            const auto payload = ipc_->build_ewis_payload_json(params, evidence, ipc_->exports_dir() / "ewis");
            if (payload.empty()) export_banner = "Harness export requires an available current estimate.";
            else ipc_->launch_python_command("ewis-harness", payload);
        }
        if (ImGui::MenuItem("Export Example PCB (IDF 3.0, STEP, DRC)")) {
            ipc_->launch_python_command("ecad-mcad",
                                        ipc_->build_example_ecad_payload_json(ipc_->exports_dir() / "example_pcb"));
        }
        if (ImGui::MenuItem("Export Traceable HTML Engineering Report (.html)")) {
            const auto rep_p = lab::resolve_writable_state_dir(repo_root_, "reports") / "aerodynamics_lab_report.html";
            const auto report = build_engineering_report_request(rep_p);
            export_banner = ipc_->launch_python_command("export-html-report", lab::json::serialize_pretty(report))
                ? "Requested HTML engineering report -> " + rep_p.string()
                : "Could not start HTML report export.";
        }
        if (ImGui::MenuItem("Save Session Python Macro (.py)")) {
            const auto mpath = lab::resolve_writable_state_dir(repo_root_, "journals") / "session_macro.py";
            if (save_macro_script(mpath, export_banner)) {
                export_banner = "Saved SDK screening macro (CFD speed and angle only) -> " + mpath.string();
            }
        }
        ImGui::Separator();
        if (ImGui::MenuItem("Exit")) {
            request_app_exit_guarded();
        }
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu("Edit")) {
        if (ImGui::MenuItem("Undo", "Ctrl+Z", false, !undo_stack_.empty())) undo();
        if (ImGui::MenuItem("Redo", "Ctrl+Y", false, !redo_stack_.empty())) redo();
        ImGui::Separator();
        if (ImGui::MenuItem("Fit Selection or Scene", "F")) {
            fit_camera_to_selection_or_scene(selected_part_idx >= 0);
        }
        if (ImGui::MenuItem("Reset Camera View")) {
            camera = CameraOrbitState{};
        }
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu("View")) {
        if (ImGui::MenuItem("Single 3D Viewport", nullptr, viewport_layout == ViewportLayout::Single3D))
            viewport_layout = ViewportLayout::Single3D;
        if (ImGui::MenuItem("4-Quadrant Engineering View (Top/Side/Front/Iso)", nullptr, viewport_layout == ViewportLayout::Ortho4View))
            viewport_layout = ViewportLayout::Ortho4View;
        if (ImGui::MenuItem("Perspective Projection", nullptr, graphics.perspective_projection))
            graphics.perspective_projection = true;
        if (ImGui::MenuItem("Orthographic Projection", nullptr, !graphics.perspective_projection))
            graphics.perspective_projection = false;
        ImGui::Separator();
        if (ImGui::MenuItem("Shaded + CAD Edges", nullptr, shading_mode == ShadingMode::ShadedEdges)) {
            shading_mode = ShadingMode::ShadedEdges;
            rebuild_geometry();
        }
        if (ImGui::MenuItem("Shaded Smooth", nullptr, shading_mode == ShadingMode::ShadedOnly)) {
            shading_mode = ShadingMode::ShadedOnly;
            rebuild_geometry();
        }
        if (ImGui::MenuItem("Wireframe", nullptr, shading_mode == ShadingMode::Wireframe)) {
            shading_mode = ShadingMode::Wireframe;
            rebuild_geometry();
        }
        if (ImGui::MenuItem("Aerodynamic Cp Contour", nullptr, shading_mode == ShadingMode::SurfaceCp)) {
            shading_mode = ShadingMode::SurfaceCp;
            rebuild_geometry();
        }
        if (ImGui::MenuItem("Structural Von Mises Stress Heatmap", nullptr, shading_mode == ShadingMode::StressVonMises)) {
            shading_mode = ShadingMode::StressVonMises;
            rebuild_geometry();
        }
        if (ImGui::MenuItem("Class-A Zebra Reflection Stripes", keys.zebra.c_str(), shading_mode == ShadingMode::ZebraStripes)) {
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
        if (ImGui::MenuItem("Graphics & Rendering Settings...", nullptr)) {
            show_graphics_settings_modal = true;
        }
        if (ImGui::BeginMenu("Graphics Quality Preset")) {
            if (ImGui::MenuItem("Low (No MSAA, No SSAO)", nullptr, graphics.preset == GraphicsQualityPreset::Low))
                apply_graphics_preset(GraphicsQualityPreset::Low);
            if (ImGui::MenuItem("Medium (2x MSAA, Shadows)", nullptr, graphics.preset == GraphicsQualityPreset::Medium))
                apply_graphics_preset(GraphicsQualityPreset::Medium);
            if (ImGui::MenuItem("High (4x MSAA, SSAO, Shadows)", nullptr, graphics.preset == GraphicsQualityPreset::High))
                apply_graphics_preset(GraphicsQualityPreset::High);
            ImGui::EndMenu();
        }
        ImGui::Separator();
        if (ImGui::MenuItem("Section / Cut View (3D Clip Plane)", keys.cut.c_str(), section_cut.enabled)) {
            section_cut.enabled = !section_cut.enabled;
            if (section_cut.enabled) recenter_section_cut();
        }
        ImGui::MenuItem("Flip Section Cut Side", nullptr, &section_cut.flip, section_cut.enabled);
        ImGui::MenuItem("Show Section Plane Frame", nullptr, &section_cut.show_plane_guide, section_cut.enabled);
        ImGui::MenuItem("Show Solid Section Hatch Caps", nullptr, &graphics.enable_section_caps, section_cut.enabled);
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
        if (ImGui::MenuItem("Reset Docking Window Layout")) {
            reset_dock_layout_requested = true;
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
            new_part_sketch(SketchShapeKind::FreeformBrep);
        }
        ImGui::Separator();
        if (ImGui::MenuItem("New Rounded Plate / Arm Sketch")) {
            new_part_sketch(SketchShapeKind::RoundedPlate);
        }
        if (ImGui::MenuItem("New Ducted Shroud / Ring Sketch")) {
            new_part_sketch(SketchShapeKind::RingDuct);
        }
        if (ImGui::MenuItem("New NACA Airfoil Rib Sketch")) {
            new_part_sketch(SketchShapeKind::AirfoilSection);
        }
        ImGui::Separator();
        if (ImGui::MenuItem("New Custom Propeller Blade")) {
            new_part_sketch(SketchShapeKind::CustomPropeller);
        }
        if (ImGui::MenuItem("New Custom Body Shell")) {
            new_part_sketch(SketchShapeKind::CustomBodyShell);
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
        if (ImGui::MenuItem("Measure Distance & Angle (2 Points)", nullptr, measure_ui.active)) {
            set_measure_active(!measure_ui.active);
        }
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu("Aero")) {
        if (ImGui::MenuItem("Enable Cp Pressure Surface View")) {
            shading_mode = ShadingMode::SurfaceCp;
            rebuild_geometry();
        }
        if (ImGui::MenuItem("Run Python VLM + Wingbox Screening")) {
            trigger_embedded_cfd_fea_solve();
        }
        if (ImGui::MenuItem("Run Native 3D Viscous CFD (C++20)", keys.flow.c_str())) {
            run_viscous_3d_cfd_cpp();
        }
        if (ImGui::MenuItem("Run Native Nonlinear C3D8 FEA (C++20)", keys.structural.c_str())) {
            run_nonlinear_fea_cpp();
        }
        if (ImGui::MenuItem("Run Conformal 3D Coupled CFD/FEA (C++20)")) {
            run_conformal_3d_arbitrary_solve_cpp();
        }
        if (ImGui::MenuItem("Run Lifting-Line / Fixed-Wing Solver (Python)")) {
            ipc_->launch_python_command("fixed-wing-sim", ipc_->build_project_payload_json(params));
        }
        if (ImGui::MenuItem("Evaluate Assembly Layout & BOM")) {
            ipc_->launch_python_command("layout-bom", ipc_->build_project_payload_json(params));
        }
        if (ImGui::MenuItem("Run Multiphysics Audit (Acoustics / VRS / Cav / RCS)")) {
            auto request = lab::json::parse(ipc_->build_project_payload_json(params));
            if (!request || !(evidence.total_mass_kg > 0.0) || !std::isfinite(evidence.total_mass_kg)) {
                export_banner = "Multiphysics audit refused. Check project inputs and assembly mass.";
            } else {
                request->set("mass_kg", evidence.total_mass_kg);
                if (ipc_->launch_python_command("multiphysics-audit", lab::json::serialize_pretty(*request)))
                    export_banner.clear();
                else export_banner = "Could not start multiphysics audit.";
            }
        }
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu("Flight")) {
        if (ImGui::MenuItem("Run 6-DoF RK4 Flight Simulation (C++20)")) {
            export_banner.clear();
            ipc_->run_cpp_rk4_multirotor(params, evidence, &analysis_scene);
            if (viewport_) viewport_->upload_trajectory_path(evidence.traj_pos_m);
        }
        if (ImGui::MenuItem("Run 6-DoF Fixed-Wing Mission (Python Worker)")) {
            const auto request = ipc_->build_fixed_wing_flight_json(params, evidence);
            if (request.empty()) export_banner = "Fixed-wing mission refused. Check assembly mass and inertia.";
            else if (ipc_->launch_python_command("6dof-fixed-wing", request)) {
                export_banner = evidence.inertia_tensor_valid
                    ? "Fixed-wing screening with assembly inertia tensor, estimated thrust and starting altitude."
                    : "Fixed-wing screening with estimated inertia, thrust and starting altitude.";
            } else export_banner = "Could not start fixed-wing worker.";
        }
        const bool vtol = params.family == VehicleFamily::VTOL;
        const bool helicopter = params.family == VehicleFamily::Helicopter;
        const bool run_vtol = ImGui::MenuItem("Run VTOL Transition Corridor", nullptr, false, vtol);
        const bool run_heli = ImGui::MenuItem("Run Helicopter Autorotation Sim", nullptr, false, helicopter);
        if (run_vtol || run_heli) {
            const auto request = ipc_->build_rotorcraft_flight_json(params, evidence, analysis_scene.reference_area_m2);
            if (request.empty()) export_banner = "Flight refused. Check assembly mass, geometry and propulsion inputs.";
            else if (!ipc_->launch_python_command(vtol ? "vtol-transition" : "autorotation-sim", request))
                export_banner = "Could not start rotorcraft worker.";
            else export_banner = vtol
                ? "Screening with estimated rotor thrust and a prescribed 90 to 0 degree tilt schedule. Cruise thrust is untested."
                : "Screening from 32 m with estimated rotor inertia, 8 m flare and 950 RPM limit. Negative vertical speed is descent.";
        }
        if (ImGui::MenuItem("Run Rain Check (Icing Inputs Required)")) {
            if (!ipc_->launch_python_command("adverse-weather", ipc_->build_project_payload_json(params)))
                export_banner = "Could not start weather worker.";
            else
                export_banner.clear();
        }
        ImGui::Separator();
        if (ImGui::MenuItem("HIL Software Probe (MAVLink Codec and Port List)")) {
            if (ipc_->launch_python_command("hil-probe", "{\"mode\": \"live_serial\", \"rc_throttle\": 0.58}"))
                export_banner.clear();
            else export_banner = "Could not start HIL software probe.";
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
        if (ImGui::MenuItem("Run Twin % Source Comparison", nullptr, false, params.family != VehicleFamily::CustomPart)) {
            open_comparison_ = true;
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
        if (ImGui::MenuItem("Visual Control Node Editor (C99)", nullptr, params.open_node_editor)) {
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
        bool no_py = ipc_ && ipc_->no_python_mode();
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
        if (ImGui::MenuItem("Command Palette", "Ctrl+K")) show_command_palette = true;
        if (ImGui::MenuItem("About Aerodynamics Lab")) show_about_modal = true;
        ImGui::EndMenu();
    }

    ImGui::EndMenuBar();
}

void AppWorkbench::draw_quick_toolstrip() {
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(8.0f, 4.0f));
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(6.0f, 4.0f));

    // Row 1: Primary Professional CAD Workbench Context Switcher
    const struct { const char *lbl; UiContextMode mode; const char *focus_win; } contexts[] = {
        {"Project",     UiContextMode::Project,     "Parameters & Evidence"},
        {"Design",      UiContextMode::Design,      "Parameters & Evidence"},
        {"Assembly",    UiContextMode::Assembly,    "Parameters & Evidence"},
        {"Simulation",  UiContextMode::Simulation,  "Simulation Setup"},
        {"Results",     UiContextMode::Results,     "Results & Lineage"},
        {"Experiments", UiContextMode::Experiments, "Results & Lineage"},
    };
    for (int i = 0; i < 6; ++i) {
        if (i > 0) ImGui::SameLine();
        const bool active = (ui_context == contexts[i].mode);
        if (active) {
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.14f, 0.38f, 0.90f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 1.0f, 1.0f, 1.0f));
        }
        if (ImGui::Button(contexts[i].lbl)) {
            ui_context = contexts[i].mode;
            ImGui::SetWindowFocus(contexts[i].focus_win);
        }
        if (active) ImGui::PopStyleColor(2);
    }

    ImGui::SameLine(0.0f, 16.0f);
    static const char *kTemplateNames[] = {
        "Multirotor", "Fixed-Wing", "Helicopter", "VTOL Tiltrotor", "Custom Part", "Bench-200",
        "Seaplane", "Swept Jet", "Insect MAV", "Morph Wing", "Cargo UAV", "Tailsitter",
        "Flying Wing", "Rocket", "Airliner", "Human Scale", "Bench-2000"
    };
    int fam_i = std::clamp(static_cast<int>(params.family), 0, 16);
    ImGui::SetNextItemWidth(135.0f);
    if (ImGui::Combo("##VehicleTemplate", &fam_i, kTemplateNames, 17)) {
        switch_family(static_cast<VehicleFamily>(fam_i));
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("Switch active aircraft or part family (preserves project identity)");

    ImGui::SameLine();
    if (ImGui::Button("Cmd Palette (Ctrl+K)")) show_command_palette = true;

    ImGui::SameLine();
    const char *q_lbl = (graphics.preset == GraphicsQualityPreset::Low)
                            ? "Gfx: Low"
                            : ((graphics.preset == GraphicsQualityPreset::Medium)
                                   ? "Gfx: Med"
                                   : ((graphics.preset == GraphicsQualityPreset::High) ? "Gfx: High" : "Gfx: Custom"));
    if (ImGui::Button(q_lbl)) show_graphics_settings_modal = true;
    if (ImGui::IsItemHovered()) {
        ImGui::SetTooltip("Configure MSAA, SSAO, Shadows, Colormap & Projection (Presentation only)");
    }

    ImGui::SameLine();
    const bool dirty = has_unsaved_changes();
    const bool never_saved = doc_meta.active_file_path.empty();
    ImVec4 save_col = dirty ? ImVec4(0.80f, 0.42f, 0.04f, 1.0f)
                            : (never_saved ? ImVec4(0.45f, 0.48f, 0.54f, 1.0f)
                                           : ImVec4(0.10f, 0.52f, 0.25f, 1.0f));
    char save_badge[64];
    if (never_saved) {
        std::snprintf(save_badge, sizeof(save_badge), dirty ? "[Unsaved Draft · Rev %d]" : "[Never Saved · Rev %d]",
                      doc_meta.document_revision);
    } else {
        std::snprintf(save_badge, sizeof(save_badge), dirty ? "[Unsaved Edits · Rev %d]" : "[Saved · Rev %d]",
                      doc_meta.document_revision);
    }
    ImGui::TextColored(save_col, "%s", save_badge);

    // Row 2: Focused Action Strip per Active Workbench Context
    if (ui_context == UiContextMode::Project) {
        if (ImGui::Button("New Project...")) show_new_project_modal = true;
        ImGui::SameLine();
        if (ImGui::Button("Open...")) request_open_project_dialog();
        ImGui::SameLine();
        if (ImGui::Button("Save")) {
            if (!doc_meta.active_file_path.empty()) save_project_file(doc_meta.active_file_path);
            else {
                const auto path = native_save_file_dialog("project.v2.json", "JSON Project", "json");
                if (!path.empty()) save_project_file(std::filesystem::path(path));
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("Save Version")) save_version_snapshot("Manual snapshot");
        ImGui::SameLine();
        if (ImGui::Button("Reset Dock Layout")) reset_dock_layout_requested = true;
    } else if (ui_context == UiContextMode::Design) {
        if (ImGui::Button(freeform_ui.open_window ? "Sketch Studio: ON" : "Sketch Studio")) {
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
        if (ImGui::Button(measure_ui.active ? "Measure: ON" : "Measure")) {
            set_measure_active(!measure_ui.active);
        }
        ImGui::SameLine();
        if (ImGui::Button(section_cut.enabled ? "Section Cut: ON" : "Section Cut")) {
            section_cut.enabled = !section_cut.enabled;
            if (section_cut.enabled) recenter_section_cut();
        }
        ImGui::SameLine();
        if (ImGui::Button("Build OCCT B-Rep")) trigger_freeform_occt_build();
        ImGui::SameLine();
        if (ImGui::Button(shading_mode == ShadingMode::ZebraStripes ? "Zebra: ON" : "Zebra")) {
            shading_mode = (shading_mode == ShadingMode::ZebraStripes) ? ShadingMode::ShadedEdges : ShadingMode::ZebraStripes;
            rebuild_geometry();
        }
    } else if (ui_context == UiContextMode::Assembly) {
        if (ImGui::Button(lib_mates_ui.open_library_window ? "Library: ON" : "Part Library (170)")) {
            lib_mates_ui.open_library_window = !lib_mates_ui.open_library_window;
        }
        ImGui::SameLine();
        if (ImGui::Button(lib_mates_ui.open_mates_window ? "Mates: ON" : "Mechanical Mates")) {
            lib_mates_ui.open_mates_window = !lib_mates_ui.open_mates_window;
        }
        ImGui::SameLine();
        if (ImGui::Button(params.explode_factor > 0.1f ? "Assemble" : "Explode (Presentation)")) {
            set_explode_factor(params.explode_factor > 0.1f ? 0.0f : 1.0f);
        }
        ImGui::SameLine();
        if (ImGui::Button(params.motion_study_active ? "Motion: ON" : "Kinematics Study")) {
            params.motion_study_active = !params.motion_study_active;
        }
        ImGui::SameLine();
        if (!hidden_solid_ids.empty() || isolated_solid_idx >= 0) {
            if (ImGui::Button("Show All Bodies")) {
                hidden_solid_ids.clear();
                isolated_solid_idx = -1;
                if (viewport_) viewport_->set_hidden_solids(hidden_solid_ids);
            }
            ImGui::SameLine();
        }
        if (ImGui::Button("Fit Selected (F)")) fit_camera_to_selection_or_scene(selected_part_idx >= 0);
    } else if (ui_context == UiContextMode::Simulation) {
        if (ImGui::Button("Python VLM + Wingbox")) trigger_embedded_cfd_fea_solve();
        ImGui::SameLine();
        if (ImGui::Button("Native 3D Viscous CFD")) run_viscous_3d_cfd_cpp();
        ImGui::SameLine();
        if (ImGui::Button("Native Nonlinear FEA")) run_nonlinear_fea_cpp();
        ImGui::SameLine();
        if (ImGui::Button("Conformal 3D Coupled")) run_conformal_3d_arbitrary_solve_cpp();
        ImGui::SameLine();
        if (ImGui::Button("6-DoF RK4 Flight")) {
            export_banner.clear();
            ipc_->run_cpp_rk4_multirotor(params, evidence, &analysis_scene);
            if (viewport_) viewport_->upload_trajectory_path(evidence.traj_pos_m);
        }
        ImGui::SameLine();
        const char *pick_acts[] = {"Sketch", "FEA SPC", "FEA Load"};
        ImGui::SetNextItemWidth(98.0f);
        ImGui::Combo("##PickBC", &params.pick_face_action, pick_acts, IM_ARRAYSIZE(pick_acts));
    } else if (ui_context == UiContextMode::Results) {
        const struct { const char *lbl; ShadingMode m; } s_modes[] = {
            {"Shaded", ShadingMode::ShadedEdges},
            {"Cp", ShadingMode::SurfaceCp},
            {"VM Stress", ShadingMode::StressVonMises},
            {"y+", ShadingMode::ViscousYPlusThermal},
            {"Damage", ShadingMode::PlasticCompositeDamage},
            {"Curv", ShadingMode::SurfaceCurvature},
        };
        for (int i = 0; i < 6; ++i) {
            if (i > 0) ImGui::SameLine();
            const bool act = (shading_mode == s_modes[i].m);
            if (act) {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.14f, 0.38f, 0.90f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 1.0f, 1.0f, 1.0f));
            }
            if (ImGui::Button(s_modes[i].lbl)) {
                shading_mode = s_modes[i].m;
                rebuild_geometry();
            }
            if (act) ImGui::PopStyleColor(2);
        }
        ImGui::SameLine();
        if (ImGui::Button(section_cut.enabled ? "Section: ON" : "Section Cut")) {
            section_cut.enabled = !section_cut.enabled;
            if (section_cut.enabled) recenter_section_cut();
        }
        ImGui::SameLine();
        if (ImGui::Button(viewport_layout == ViewportLayout::Single3D ? "4-View" : "Single 3D")) {
            viewport_layout = (viewport_layout == ViewportLayout::Single3D) ? ViewportLayout::Ortho4View : ViewportLayout::Single3D;
        }
    } else {
        if (ImGui::Button("Stress Boundary Search")) {
            show_boundary_search_window = !show_boundary_search_window;
            if (show_boundary_search_window) boundary_dirty = true;
        }
        ImGui::SameLine();
        if (ImGui::Button("Failure Atlas")) show_failure_atlas_modal = true;
        ImGui::SameLine();
        if (ImGui::Button("V&V Suite")) { params.show_engineering_suites = true; params.suites_active_tab = 3; }
        ImGui::SameLine();
        if (ImGui::Button(params.show_rc_hud ? "RC HUD: ON" : "RC Stick")) params.show_rc_hud = !params.show_rc_hud;
        ImGui::SameLine();
        if (ImGui::Button(params.open_unified_workflow ? "Workflow: ON" : "CAE Workflow")) params.open_unified_workflow = !params.open_unified_workflow;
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
    ImGui::Text("%s", params.project_name.c_str());
    ImGui::TextDisabled("ID %s | Rev %d | Eng %s | %s",
                        doc_meta.project_id.empty() ? "-" : doc_meta.project_id.substr(0, 8).c_str(),
                        doc_meta.document_revision,
                        short_sha(doc_meta.engineering_input_sha256).c_str(),
                        doc_meta.active_file_path.empty() ? "DRAFT(unsaved)" : (has_unsaved_changes() ? "MODIFIED*" : "SAVED"));
    ImGui::Separator();

    if (!last_failed_feature_id.empty()) {
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.84f, 0.16f, 0.16f, 1.0f));
        ImGui::TextWrapped("FAILED FEATURE [%s]: %s", last_failed_feature_id.c_str(), last_failed_feature_msg.c_str());
        ImGui::PopStyleColor();
        if (brep_cache.last_valid_available) {
            ImGui::TextWrapped("Previous exact B-Rep retained as history (design %016llx).",
                               static_cast<unsigned long long>(brep_cache.last_valid_rev_hash));
        }
        ImGui::Separator();
    }

    if (ImGui::CollapsingHeader("Parametric Feature Timeline", ImGuiTreeNodeFlags_DefaultOpen)) {
        for (std::size_t i = 0; i < feature_tree.size(); ++i) {
            auto &node = feature_tree[i];
            ImGui::PushID(static_cast<int>(i));
            const bool is_fail = node.failed || (!last_failed_feature_id.empty() && node.id == last_failed_feature_id);
            if (is_fail) {
                ImGui::TextColored(ImVec4(0.84f, 0.16f, 0.16f, 1.0f), "[FAIL %s] %s", node.kind.c_str(), node.label.c_str());
                if (ImGui::IsItemHovered() && !node.error_detail.empty()) {
                    ImGui::SetTooltip("%s", node.error_detail.c_str());
                }
            } else if (node.suppressed) {
                ImGui::TextDisabled("[SUPP %s] %s", node.kind.c_str(), node.label.c_str());
            } else {
                ImGui::BulletText("[%s] %s", node.kind.c_str(), node.label.c_str());
            }
            ImGui::PopID();
        }
        ImGui::BeginDisabled(undo_stack_.empty());
        if (ImGui::Button("Undo", ImVec2(64, 0))) undo();
        ImGui::EndDisabled();
        ImGui::SameLine();
        ImGui::BeginDisabled(redo_stack_.empty());
        if (ImGui::Button("Redo", ImVec2(64, 0))) redo();
        ImGui::EndDisabled();
    }

    ImGui::Spacing();
    if (ImGui::CollapsingHeader("Bodies & Assembly Occurrences", ImGuiTreeNodeFlags_DefaultOpen)) {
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
                        char label[176];
                        std::snprintf(label, sizeof(label), "[%s] %s (%.3f kg)##p%d",
                                      validity_badge_text(part.validity), part.name.c_str(), part.mass_kg, i);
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
                ImGui::PushID(1000 + i);
                const bool is_hidden = (part.solid_id != 0 && hidden_solid_ids.count(part.solid_id) != 0);
                if (part.solid_id != 0) {
                    if (ImGui::SmallButton(is_hidden ? "Off" : "On")) {
                        if (is_hidden) hidden_solid_ids.erase(part.solid_id);
                        else hidden_solid_ids.insert(part.solid_id);
                        if (viewport_) viewport_->set_hidden_solids(hidden_solid_ids);
                    }
                    ImGui::SameLine();
                }
                const ImVec4 badge = (part.validity == ComponentValidityKind::ExactBrep)
                                         ? ImVec4(0.10f, 0.58f, 0.34f, 1.0f)
                                         : (part.validity == ComponentValidityKind::DecorativeOverlay
                                                ? ImVec4(0.75f, 0.45f, 0.12f, 1.0f)
                                                : ImVec4(0.18f, 0.44f, 0.86f, 1.0f));
                ImGui::ColorButton("##p_swatch", badge, ImGuiColorEditFlags_NoTooltip | ImGuiColorEditFlags_NoPicker, ImVec2(10.0f, 10.0f));
                ImGui::SameLine();
                char label[176];
                std::snprintf(label, sizeof(label), "[%s] %s (%.3f kg)",
                              validity_badge_text(part.validity), part.name.c_str(), part.mass_kg);
                if (ImGui::Selectable(label, selected_part_idx == i)) {
                    selected_part_idx = (selected_part_idx == i) ? -1 : i;
                    update_selection_presentation();
                }
                if (ImGui::BeginPopupContextItem()) {
                    if (ImGui::MenuItem("Fit Camera to Body")) {
                        selected_part_idx = i;
                        update_selection_presentation();
                        fit_camera_to_selection_or_scene(true);
                    }
                    if (part.solid_id != 0 && ImGui::MenuItem(isolated_solid_idx == i ? "Show All Bodies" : "Isolate Body")) {
                        if (isolated_solid_idx == i) {
                            hidden_solid_ids.clear();
                            isolated_solid_idx = -1;
                        } else {
                            hidden_solid_ids.clear();
                            for (const auto &other : scene.assembly_parts) {
                                if (other.solid_id != 0 && other.solid_id != part.solid_id) {
                                    hidden_solid_ids.insert(other.solid_id);
                                }
                            }
                            isolated_solid_idx = i;
                        }
                        if (viewport_) viewport_->set_hidden_solids(hidden_solid_ids);
                    }
                    ImGui::EndPopup();
                }
                ImGui::PopID();
            }
        }
    }

    ImGui::Spacing();
    if (ImGui::GetActiveID() != appearance_edit_id_) appearance_edit_id_ = 0;
    if (ImGui::CollapsingHeader("Visual Appearances (Display Only)")) {
        auto custom_part_appearance = params.custom_part_appearance;
        ImGui::TextDisabled("Separates surface finish from structural E/nu.");
        const char *app_presets[] = {"Anodized Aluminum", "Matte Carbon", "Titanium Satin", "Gloss Paint", "Canopy Glass"};
        int ap_idx = 0;
        if (custom_part_appearance.preset_id == "matte_carbon") ap_idx = 1;
        else if (custom_part_appearance.preset_id == "titanium") ap_idx = 2;
        else if (custom_part_appearance.preset_id == "gloss_paint") ap_idx = 3;
        else if (custom_part_appearance.preset_id == "canopy_glass") ap_idx = 4;
        bool app_changed = false;
        if (ImGui::Combo("Finish", &ap_idx, app_presets, 5)) {
            if (ap_idx == 0) { custom_part_appearance = {"anodized_alu", {0.72f,0.76f,0.82f}, 0.72f, 0.28f, 0.04f, 1.0f}; }
            else if (ap_idx == 1) { custom_part_appearance = {"matte_carbon", {0.16f,0.18f,0.22f}, 0.12f, 0.52f, 0.04f, 1.0f}; }
            else if (ap_idx == 2) { custom_part_appearance = {"titanium", {0.62f,0.60f,0.58f}, 0.85f, 0.30f, 0.04f, 1.0f}; }
            else if (ap_idx == 3) { custom_part_appearance = {"gloss_paint", {0.18f,0.44f,0.88f}, 0.05f, 0.16f, 0.04f, 1.0f}; }
            else { custom_part_appearance = {"canopy_glass", {0.20f,0.42f,0.75f}, 0.0f, 0.06f, 0.05f, 0.36f}; }
            app_changed = true;
        }
        app_changed |= ImGui::ColorEdit3("Tint", custom_part_appearance.base_color.data(), ImGuiColorEditFlags_NoInputs);
        app_changed |= ImGui::SliderFloat("Metal", &custom_part_appearance.metalness, 0.0f, 1.0f, "%.2f");
        app_changed |= ImGui::SliderFloat("Rough", &custom_part_appearance.roughness, 0.04f, 0.95f, "%.2f");
        app_changed |= ImGui::SliderFloat("Alpha", &custom_part_appearance.opacity, 0.12f, 1.0f, "%.2f");
        if (app_changed) {
            const ImGuiID active = ImGui::GetActiveID();
            if (!active || active != appearance_edit_id_) push_undo_snapshot();
            appearance_edit_id_ = active;
            params.custom_part_appearance = custom_part_appearance;
            rebuild_geometry();
        }
    }

    ImGui::Spacing();
    if (ImGui::CollapsingHeader("Worker Status", ImGuiTreeNodeFlags_DefaultOpen)) {
        const auto st = ipc_->snapshot_status();
        const bool historical = !st.revision_id.empty() && st.revision_id != doc_meta.revision_id;
        const auto st_col = historical ? ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled)
            : st.running ? ImVec4(0.12f, 0.36f, 0.78f, 1.0f)
            : st.last_ok ? ImGui::GetStyleColorVec4(ImGuiCol_Text) : ImVec4(0.80f, 0.16f, 0.16f, 1.0f);
        ImGui::TextColored(st_col, "[%s]%s", worker_lifecycle_state_name(st.lifecycle_state),
                           historical ? " Previous revision" : "");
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
    if (evidence.has_trajectory && !evidence.traj_pos_m.empty() &&
        evidence.traj_pos_m.size() == evidence.traj_t_s.size() &&
        evidence.traj_pos_m.size() == evidence.traj_quat_wxyz.size()) {
        if (evidence.playing) {
            evidence.playback_time_s += dt_s;
            if (evidence.playback_time_s > evidence.duration_s) evidence.playback_time_s = 0.0f;
        }
        const auto &times = evidence.traj_t_s;
        const double t = evidence.playback_time_s >= evidence.duration_s ? times.back() : evidence.playback_time_s;
        const auto upper = std::upper_bound(times.begin(), times.end(), t);
        const auto idx = upper == times.begin() ? 0 : static_cast<std::size_t>(upper - times.begin() - 1);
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
            ImGui::SetNextItemWidth(std::max(100.0f, std::min(190.0f, ImGui::GetContentRegionAvail().x - 280.0f)));
            ImGui::SliderFloat("##cut_offset", &section_cut.offset_m, bmin[a] - pad, bmax[a] + pad, "%.3f m");
            ImGui::SameLine();
            ImGui::Checkbox("Flip", &section_cut.flip);
            ImGui::SameLine();
            ImGui::Checkbox("Frame", &section_cut.show_plane_guide);
            ImGui::SameLine();
            ImGui::Checkbox("Caps", &graphics.enable_section_caps);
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
    const bool sampled_pressure = !cfd_fea_cache.viewed_pressure_cp.empty();
    viewport_->set_hidden_solids(hidden_solid_ids);
    viewport_->render(last_vp_w_, last_vp_h_, camera, viewport_layout, shading_mode, dark_canvas,
                      show_wake, show_cog, evidence.center_of_mass_m, v_pos, v_quat,
                      cfd_fea_cache.has_field, section_cut,
                      !sampled_pressure && params.show_isosurface, !sampled_pressure && params.show_velocity_vectors,
                      params.show_transform_gizmo, gizmo_anchor, params.gizmo_axis,
                      &graphics, &scene.scalar_tf);

    const ImVec2 vp_pos = ImGui::GetCursorScreenPos();
    const ImVec2 vp_size(static_cast<float>(last_vp_w_), static_cast<float>(last_vp_h_));
    ImGui::Image(static_cast<ImTextureID>(viewport_->texture_id()), vp_size, ImVec2(0, 1), ImVec2(1, 0));
    const bool vp_hovered = ImGui::IsItemHovered();

    bool fit_req = false;
    bool toggle_4v_req = false;
    bool measure_requested = measure_ui.active;
    const bool vc_consumed = draw_view_cube_and_triad(
        ImGui::GetWindowDrawList(), vp_pos, vp_size, camera, viewport_layout, graphics,
        measure_requested, fit_req, toggle_4v_req);
    if (measure_requested != measure_ui.active) set_measure_active(measure_requested);
    if (fit_req) fit_camera_to_selection_or_scene(selected_part_idx >= 0);
    if (toggle_4v_req) {
        viewport_layout = (viewport_layout == ViewportLayout::Single3D) ? ViewportLayout::Ortho4View : ViewportLayout::Single3D;
    }

    for (int button = 0; button < 3; ++button) {
        if (ImGui::GetIO().MouseClicked[button]) viewport_pressed_[button] = vp_hovered && !vc_consumed;
    }
    if (ImGui::GetIO().MouseClicked[ImGuiMouseButton_Left]) {
        dragging_gizmo_ax = -1;
    }

    if (vp_hovered) {
        const ImGuiIO &io = ImGui::GetIO();
        if (!io.WantTextInput && (io.KeyMods == ImGuiMod_Ctrl || io.KeyMods == (ImGuiMod_Ctrl | ImGuiMod_Shift)) &&
            ImGui::IsKeyPressed(ImGuiKey_Z, false)) {
            if (io.KeyShift) redo();
            else undo();
            export_banner = io.KeyShift ? "Redo applied (Ctrl+Shift+Z)" : "Undo applied (Ctrl+Z)";
        } else if (!io.WantTextInput && io.KeyMods == ImGuiMod_Ctrl && ImGui::IsKeyPressed(ImGuiKey_Y, false)) {
            redo();
            export_banner = "Redo applied (Ctrl+Y)";
        }
        if (!io.WantTextInput && !io.KeyMods && ImGui::IsKeyPressed(ImGuiKey_F, false) && viewport_) {
            fit_camera_to_selection_or_scene(selected_part_idx >= 0);
        }
        if (!io.WantTextInput && !io.KeyMods && ImGui::IsKeyPressed(ImGuiKey_M, false)) {
            set_measure_active(!measure_ui.active);
        }
        if (!io.WantTextInput && !io.KeyMods && ImGui::IsKeyPressed(ImGuiKey_O, false)) {
            graphics.perspective_projection = !graphics.perspective_projection;
        }
        if (!vc_consumed && freeform_ui.canvas_3d_sketch_mode) {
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
                    const float raw_u = u, raw_v = v;
                    float best_d2 = 0.008f * 0.008f;
                    for (const auto &ent : params.active_part.freeform_sketch.entities) {
                        const std::array<float, 2> ea{ent.x0, ent.y0};
                        const std::array<float, 2> eb{ent.x1, ent.y1};
                        for (const auto &pt : {ea, eb}) {
                            const float d2 = (raw_u - pt[0])*(raw_u - pt[0]) + (raw_v - pt[1])*(raw_v - pt[1]);
                            if (d2 < best_d2) { best_d2 = d2; u = pt[0]; v = pt[1]; freeform_ui.active_snap_tag = "END"; }
                        }
                        if (ent.kind == FreeformEntityKind::Line) {
                            const float mx_ = 0.5f * (ent.x0 + ent.x1);
                            const float my_ = 0.5f * (ent.y0 + ent.y1);
                            const float d2 = (raw_u - mx_)*(raw_u - mx_) + (raw_v - my_)*(raw_v - my_);
                            if (d2 < best_d2) { best_d2 = d2; u = mx_; v = my_; freeform_ui.active_snap_tag = "MID"; }
                        }
                    }
                    if (freeform_ui.active_snap_tag.empty() && !freeform_ui.pending_pts.empty()) {
                        const auto &p0 = freeform_ui.pending_pts.back();
                        // Repeated clicks in the start cell must not turn grid rounding into a new edge.
                        const float g = std::max(0.001f, freeform_ui.grid_step_m);
                        if (freeform_ui.snap_grid && std::round(u / g) * g == p0[0] &&
                            std::round(v / g) * g == p0[1]) {
                            u = p0[0]; v = p0[1]; freeform_ui.active_snap_tag = "START";
                        } else if (std::abs(u - p0[0]) < 0.006f) { u = p0[0]; freeform_ui.active_snap_tag = "VERT"; }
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
                        } else if (const auto p0 = freeform_ui.pending_pts.back();
                                   !(std::hypot(u - p0[0], v - p0[1]) >= 0.002f)) {
                            export_banner = "Choose a second point at least 2 mm away.";
                        } else {
                            push_undo_snapshot();
                            FreeformSketchEntity ent;
                            ent.id = "sk3d_" + std::to_string(params.active_part.freeform_sketch.entities.size());
                            ent.kind = (freeform_ui.active_tool == SketchTool::DrawCircle) ? FreeformEntityKind::Circle : FreeformEntityKind::Line;
                            ent.x0 = p0[0]; ent.y0 = p0[1];
                            ent.x1 = u; ent.y1 = v;
                            ent.radius = std::hypot(u - p0[0], v - p0[1]);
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
                    if (!io.WantTextInput && !io.KeyMods && ImGui::IsKeyPressed(ImGuiKey_D, false)) {
                        ImGui::OpenPopup("##LiveSketchDimPopup");
                    }
                    if (ImGui::IsMouseClicked(ImGuiMouseButton_Right)) {
                        freeform_ui.pending_pts.clear();
                    }
                }
            }
        }
        if (!vc_consumed && (freeform_ui.pick_face_mode || io.KeyCtrl) && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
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
        } else if (!vc_consumed && params.show_transform_gizmo && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
            const int ax = pick_gizmo_axis_under_cursor(
                camera, viewport_layout, last_vp_w_, last_vp_h_,
                io.MousePos.x - vp_pos.x, io.MousePos.y - vp_pos.y, gizmo_anchor);
            if (ax >= 0 && ax <= 2) {
                params.gizmo_axis = ax;
                dragging_gizmo_ax = ax;
                gizmo_depth_saved_ = false;
            }
        }

        const bool drag_l = viewport_pressed_[ImGuiMouseButton_Left] &&
                            (ImGui::IsMouseDragging(ImGuiMouseButton_Left) || released_drag(ImGuiMouseButton_Left));
        if (!vc_consumed && dragging_gizmo_ax >= 0 && drag_l) {
            const float delta_m = (io.MouseDelta.x - io.MouseDelta.y) * 0.004f;
            if (dragging_gizmo_ax == 2 && params.active_part.freeform_mode && !params.active_part.freeform_features.empty()) {
                auto &ft = params.active_part.freeform_features.back();
                const float depth = std::clamp(ft.depth_m + delta_m, 0.002f, 0.50f);
                if (depth != ft.depth_m) {
                    if (!gizmo_depth_saved_) push_undo_snapshot();
                    gizmo_depth_saved_ = true;
                    ft.depth_m = depth;
                    rebuild_geometry();
                }
                export_banner = "3D Push-Pull Depth: " + std::to_string(static_cast<int>(ft.depth_m * 1000.0f)) + " mm";
            } else {
                params.transform_offset_m[dragging_gizmo_ax] =
                    std::clamp(params.transform_offset_m[dragging_gizmo_ax] + delta_m, -2.0f, 2.0f);
            }
        } else if (!vc_consumed) {
            if (viewport_pressed_[ImGuiMouseButton_Left] && !drag_l && dragging_gizmo_ax < 0 &&
                ImGui::IsMouseReleased(ImGuiMouseButton_Left) &&
                io.MouseDragMaxDistanceSqr[0] < 16.0f &&
                !freeform_ui.pick_face_mode && !io.KeyCtrl && !freeform_ui.canvas_3d_sketch_mode &&
                viewport_layout == ViewportLayout::Single3D) {
                const float u_n = (io.MousePos.x - vp_pos.x) / std::max(1.0f, vp_size.x);
                const float v_n = (io.MousePos.y - vp_pos.y) / std::max(1.0f, vp_size.y);
                execute_viewport_pick(u_n, v_n, measure_ui.active);
            }

            const bool drag_r = viewport_pressed_[ImGuiMouseButton_Right] &&
                                (ImGui::IsMouseDragging(ImGuiMouseButton_Right) || released_drag(ImGuiMouseButton_Right));
            const bool drag_m = viewport_pressed_[ImGuiMouseButton_Middle] &&
                                (ImGui::IsMouseDragging(ImGuiMouseButton_Middle) || released_drag(ImGuiMouseButton_Middle));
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
                camera.pitch_deg = std::clamp(camera.pitch_deg + io.MouseDelta.y * 0.40f, -85.0f, 85.0f);
            } else if (do_pan) {
                const float yaw_r = camera.yaw_deg * kPi / 180.0f;
                const float scale = 0.0022f * camera.distance_m;
                camera.target_m[0] += (-std::sin(yaw_r) * io.MouseDelta.x) * scale;
                camera.target_m[1] += (std::cos(yaw_r) * io.MouseDelta.x) * scale;
                camera.target_m[2] += io.MouseDelta.y * scale;
            } else if (do_zoom_drag) {
                camera.distance_m = std::clamp(camera.distance_m * (1.0f + io.MouseDelta.y * 0.008f), 0.18f, 14.0f);
            }
        }
        if (io.MouseWheel != 0.0f) {
            camera.distance_m = std::clamp(camera.distance_m * std::pow(0.90f, io.MouseWheel), 0.18f, 14.0f);
        }
        if (io.KeyAlt && cfd_fea_cache.has_field) {
            const auto h_probe = pick_face_under_cursor(
                scene, brep_cache, camera, viewport_layout, last_vp_w_, last_vp_h_,
                io.MousePos.x - vp_pos.x, io.MousePos.y - vp_pos.y);
            if (h_probe.hit) {
                float local_val = std::numeric_limits<float>::quiet_NaN();
                float best_d2 = 1e30f;
                for (const auto &v : scene.vertices) {
                    const float d2 = (v.px - h_probe.hit_pos_m[0]) * (v.px - h_probe.hit_pos_m[0]) +
                                     (v.py - h_probe.hit_pos_m[1]) * (v.py - h_probe.hit_pos_m[1]) +
                                     (v.pz - h_probe.hit_pos_m[2]) * (v.pz - h_probe.hit_pos_m[2]);
                    if (d2 < best_d2) { best_d2 = d2; local_val = v.cp; }
                }
                ImGui::BeginTooltip();
                ImGui::Text("Field Probe | Face #%d | XYZ=(%.3f, %.3f, %.3f) m",
                            h_probe.face_id, h_probe.hit_pos_m[0], h_probe.hit_pos_m[1], h_probe.hit_pos_m[2]);
                if (scene.scalar_tf.is_global_only) {
                    ImGui::Text("%s: Global Summary = %.4g (local contour N/A)",
                                scene.scalar_tf.field_label.c_str(), cfd_fea_cache.global_damage_fi);
                } else if (std::isfinite(local_val) && scene.scalar_tf.available) {
                    const float t_n = (local_val - scene.scalar_tf.disp_min) /
                                      std::max(1e-8f, scene.scalar_tf.disp_max - scene.scalar_tf.disp_min);
                    const auto rgb = eval_scientific_colormap(scene.scalar_tf.preset, t_n);
                    ImGui::ColorButton("##probe_sw", ImVec4(rgb[0], rgb[1], rgb[2], 1.0f), ImGuiColorEditFlags_NoPicker, ImVec2(12, 12));
                    ImGui::SameLine();
                    ImGui::Text("%s = %.4g %s%s", scene.scalar_tf.field_label.c_str(), local_val,
                                scene.scalar_tf.units_label.c_str(),
                                (local_val < scene.scalar_tf.disp_min || local_val > scene.scalar_tf.disp_max) ? " [CLAMPED]" : "");
                } else {
                    ImGui::TextDisabled("%s: Unmeasured / NaN", scene.scalar_tf.field_label.c_str());
                }
                ImGui::EndTooltip();
            }
        }
    }

    // Measurement overlay
    if (measure_ui.active && measure_ui.has_p0 && viewport_layout == ViewportLayout::Single3D) {
        ImDrawList *vdl = ImGui::GetWindowDrawList();
        const Mat4 vp_mat = mat4_mul(
            build_camera_proj(last_vp_w_, last_vp_h_, camera, graphics.perspective_projection),
            build_camera_view(camera));
        auto proj_w = [&](const std::array<float, 3> &wp) -> ImVec2 {
            const float cx = vp_mat.m[0]*wp[0] + vp_mat.m[4]*wp[1] + vp_mat.m[8]*wp[2] + vp_mat.m[12];
            const float cy = vp_mat.m[1]*wp[0] + vp_mat.m[5]*wp[1] + vp_mat.m[9]*wp[2] + vp_mat.m[13];
            const float cw = std::max(1e-4f, vp_mat.m[3]*wp[0] + vp_mat.m[7]*wp[1] + vp_mat.m[11]*wp[2] + vp_mat.m[15]);
            return ImVec2(vp_pos.x + 0.5f * (cx / cw + 1.0f) * vp_size.x, vp_pos.y + 0.5f * (1.0f - cy / cw) * vp_size.y);
        };
        const ImVec2 s0 = proj_w(measure_ui.p0);
        vdl->AddCircleFilled(s0, 5.5f, IM_COL32(234, 88, 12, 255));
        if (measure_ui.has_p1) {
            const ImVec2 s1 = proj_w(measure_ui.p1);
            vdl->AddLine(s0, s1, IM_COL32(234, 88, 12, 255), 2.4f);
            vdl->AddCircleFilled(s1, 5.5f, IM_COL32(234, 88, 12, 255));
            const ImVec2 mid(0.5f * (s0.x + s1.x), 0.5f * (s0.y + s1.y));
            char mbuf[64];
            std::snprintf(mbuf, sizeof(mbuf), "%.2f mm | %.1f deg", measure_ui.last_distance_m * 1000.0f, measure_ui.last_angle_deg);
            vdl->AddRectFilled(ImVec2(mid.x + 6.0f, mid.y - 20.0f), ImVec2(mid.x + 148.0f, mid.y), IM_COL32(15, 23, 42, 230), 4.0f);
            vdl->AddText(ImVec2(mid.x + 12.0f, mid.y - 17.0f), IM_COL32(255, 255, 255, 255), mbuf);
        }
    }

    draw_pfd_hud_overlay(params, evidence, vp_pos.x, vp_pos.y, vp_size.x, vp_size.y);

    if (freeform_ui.canvas_3d_sketch_mode) {
        ImDrawList *vdl = ImGui::GetWindowDrawList();
        const float sub_w = (viewport_layout == ViewportLayout::Single3D) ? vp_size.x : 0.5f * vp_size.x;
        const float sub_h = (viewport_layout == ViewportLayout::Single3D) ? vp_size.y : 0.5f * vp_size.y;
        const Mat4 vp_mat = mat4_mul(
            build_camera_proj(static_cast<int>(sub_w), static_cast<int>(sub_h), camera, graphics.perspective_projection),
            build_camera_view(camera));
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
            const bool circle = freeform_ui.active_tool == SketchTool::DrawCircle;
            ImGui::TextUnformatted(circle ? "Radius (mm)" : "Length (mm)");
            ImGui::SetNextItemWidth(135.0f);
            ImGui::InputFloat("##DimMM", &freeform_ui.dim_input_mm, 1.0f, 10.0f, "%.3f");
            const bool started = !freeform_ui.pending_pts.empty() && freeform_ui.has_hover_uv;
            const auto p0 = started ? freeform_ui.pending_pts.back() : std::array<float, 2>{};
            const float dx = freeform_ui.hover_sketch_uv[0] - p0[0];
            const float dy = freeform_ui.hover_sketch_uv[1] - p0[1];
            const float length = std::hypot(dx, dy);
            const float target = freeform_ui.dim_input_mm * 0.001f;
            const bool valid = started && std::isfinite(length) && length > 0.0f &&
                               std::isfinite(target) && target >= 0.002f;
            ImGui::BeginDisabled(!valid);
            if (ImGui::Button("Apply")) {
                const std::array<float, 2> p1{p0[0] + (dx / length) * target, p0[1] + (dy / length) * target};
                push_undo_snapshot();
                FreeformSketchEntity ent;
                ent.id = "sk3d_" + std::to_string(params.active_part.freeform_sketch.entities.size());
                ent.kind = circle ? FreeformEntityKind::Circle : FreeformEntityKind::Line;
                ent.x0 = p0[0]; ent.y0 = p0[1]; ent.x1 = p1[0]; ent.y1 = p1[1]; ent.radius = target;
                params.active_part.freeform_sketch.entities.push_back(ent);
                params.active_part.freeform_mode = true;
                params.active_part.sketch_kind = SketchShapeKind::FreeformBrep;
                if (params.family == VehicleFamily::Multirotor) params.attach_custom_part = true;
                solve_sketch_constraints_cpp(params.active_part.freeform_sketch);
                freeform_ui.pending_pts.clear();
                if (!circle) freeform_ui.pending_pts.push_back(p1);
                rebuild_geometry();
                ImGui::CloseCurrentPopup();
            }
            ImGui::EndDisabled();
            if (!started || !(length > 0.0f)) ImGui::TextUnformatted("Choose a start point and direction first.");
            else if (!valid) ImGui::TextUnformatted("Enter a finite dimension of at least 2 mm.");
            ImGui::EndPopup();
        }
    }

    // Unified Authoritative Scientific Scalar Colorbar (exact LUT parity with ViewportGL shader)
    if (shading_mode == ShadingMode::SurfaceCp || shading_mode == ShadingMode::StressVonMises ||
        shading_mode == ShadingMode::ViscousYPlusThermal || shading_mode == ShadingMode::PlasticCompositeDamage ||
        shading_mode == ShadingMode::SurfaceCurvature || (!sampled_pressure && params.show_isosurface)) {
        ImDrawList *vdl = ImGui::GetWindowDrawList();
        const auto &tf = scene.scalar_tf;
        const float bx = vp_pos.x + vp_size.x - 146.0f;
        const float by = vp_pos.y + 132.0f;
        const float bw = 16.0f, bh = 148.0f;
        const float box_h = tf.is_global_only ? 72.0f : (bh + 56.0f);
        vdl->AddRectFilled(ImVec2(bx - 10.0f, by - 26.0f), ImVec2(bx + 136.0f, by + box_h), IM_COL32(252, 253, 255, 236), 6.0f);
        vdl->AddRect(ImVec2(bx - 10.0f, by - 26.0f), ImVec2(bx + 136.0f, by + box_h), IM_COL32(185, 198, 214, 255), 6.0f);

        char hdr_buf[64];
        if (!cfd_fea_cache.final_pressure_cp.empty() && tf.field == ScalarFieldId::Cp) {
            const auto &rans = cfd_fea_cache.last_unstruct_rans;
            const double time_s = sampled_pressure
                ? rans.transient_samples[cfd_fea_cache.viewed_pressure_frame].time_s : rans.sim_time_s;
            std::snprintf(hdr_buf, sizeof(hdr_buf), "Cp at %.3g s", time_s);
        } else {
            std::snprintf(hdr_buf, sizeof(hdr_buf), "%s (%s)", tf.field_label.c_str(), tf.units_label.c_str());
        }
        vdl->AddText(ImVec2(bx - 4.0f, by - 20.0f), IM_COL32(15, 23, 42, 255), hdr_buf);

        if (tf.is_global_only) {
            vdl->AddText(ImVec2(bx - 4.0f, by + 2.0f), IM_COL32(180, 83, 9, 255), "Global Scalar Only");
            char gbuf[64];
            if (cfd_fea_cache.global_damage_fi > 0.0 && cfd_fea_cache.global_damage_fi < 1e-2) {
                std::snprintf(gbuf, sizeof(gbuf), "Peak FI = %.3e", cfd_fea_cache.global_damage_fi);
            } else {
                std::snprintf(gbuf, sizeof(gbuf), "Peak FI = %.4g", cfd_fea_cache.global_damage_fi);
            }
            vdl->AddText(ImVec2(bx - 4.0f, by + 20.0f), IM_COL32(15, 23, 42, 255), gbuf);
            vdl->AddText(ImVec2(bx - 4.0f, by + 38.0f), IM_COL32(100, 116, 139, 255), "No per-face map");
        } else if (!tf.available) {
            vdl->AddText(ImVec2(bx - 4.0f, by + 4.0f), IM_COL32(100, 116, 139, 255), "Field Not Solved");
        } else {
            const int bands = 32;
            for (int b = 0; b < bands; ++b) {
                const float t0 = 1.0f - static_cast<float>(b) / bands;
                const float t1 = 1.0f - static_cast<float>(b + 1) / bands;
                const auto rgb = eval_scientific_colormap(tf.preset, 0.5f * (t0 + t1));
                const ImU32 col = IM_COL32(
                    static_cast<int>(std::clamp(rgb[0], 0.0f, 1.0f) * 255.0f),
                    static_cast<int>(std::clamp(rgb[1], 0.0f, 1.0f) * 255.0f),
                    static_cast<int>(std::clamp(rgb[2], 0.0f, 1.0f) * 255.0f),
                    255);
                vdl->AddRectFilled(ImVec2(bx, by + (1.0f - t0) * bh), ImVec2(bx + bw, by + (1.0f - t1) * bh + 0.5f), col);
            }
            vdl->AddRect(ImVec2(bx, by), ImVec2(bx + bw, by + bh), IM_COL32(30, 41, 59, 255));

            auto fmt_legend = [](char *buf, std::size_t cap, float val) {
                const float av = std::abs(val);
                if (av > 0.0f && av < 0.01f) std::snprintf(buf, cap, "%.2e", val);
                else std::snprintf(buf, cap, "%.2f", val);
            };
            char s_max[24], s_mid[24], s_min[24], s_stat[48];
            fmt_legend(s_max, sizeof(s_max), tf.disp_max);
            fmt_legend(s_mid, sizeof(s_mid), 0.5f * (tf.disp_max + tf.disp_min));
            fmt_legend(s_min, sizeof(s_min), tf.disp_min);
            vdl->AddText(ImVec2(bx + bw + 6.0f, by - 4.0f), IM_COL32(15, 23, 42, 255), s_max);
            vdl->AddText(ImVec2(bx + bw + 6.0f, by + 0.5f * bh - 6.0f), IM_COL32(15, 23, 42, 255), s_mid);
            vdl->AddText(ImVec2(bx + bw + 6.0f, by + bh - 10.0f), IM_COL32(15, 23, 42, 255), s_min);
            std::snprintf(s_stat, sizeof(s_stat), "NaN:%d Clp:%d", tf.nan_count, tf.below_min_count + tf.above_max_count);
            vdl->AddText(ImVec2(bx - 4.0f, by + bh + 6.0f), IM_COL32(71, 85, 105, 255), s_stat);
            vdl->AddText(ImVec2(bx - 4.0f, by + bh + 22.0f), IM_COL32(100, 116, 139, 255),
                         tf.unlit_scientific ? "Unlit LUT | Alt=Probe" : "Lit LUT | Alt=Probe");
        }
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
            evidence.clear_trajectory();
            if (viewport_) {
                viewport_->upload_trajectory_path({});
            }
        }
    }

    ImGui::End();
    ImGui::PopStyleVar();
}

void AppWorkbench::draw_right_inspector() {
    const auto catalog = powertrain_catalog_match(params);
    ImGui::Begin("Parameters & Evidence", nullptr, ImGuiWindowFlags_HorizontalScrollbar);
    ImGui::PushTextWrapPos(0.0f);
    if (selected_part_idx >= 0 && selected_part_idx < static_cast<int>(scene.assembly_parts.size())) {
        const auto &sel = scene.assembly_parts[selected_part_idx];
        ImGui::TextColored(ImVec4(0.14f, 0.38f, 0.90f, 1.0f), "Selected Body: %s", sel.name.c_str());
        ImGui::TextDisabled("Category: %s | Validity: %s | Mass: %.4f kg",
                            sel.category.c_str(), sel.provenance.c_str(), sel.mass_kg);
        ImGui::Text("Center: (%.3f, %.3f, %.3f) m | Half-Ext: (%.3f, %.3f, %.3f) m",
                    sel.position_m[0], sel.position_m[1], sel.position_m[2],
                    sel.half_extents_m[0], sel.half_extents_m[1], sel.half_extents_m[2]);
        if (ImGui::SmallButton("Fit Selected")) fit_camera_to_selection_or_scene(true);
        ImGui::SameLine();
        if (ImGui::SmallButton("Clear Selection")) { selected_part_idx = -1; update_selection_presentation(); }
        ImGui::Separator();
    }

    const int previous_human_mode = params.human_scale_mode;
    bool changed = false;
    bool undo_done = false;
    auto before_edit = [this]() { push_undo_snapshot(); };
    auto explode_slider = [this]() {
        constexpr auto label = "Explode (Presentation Only)";
        ImGui::SetNextItemWidth(-ImGui::CalcTextSize(label).x - ImGui::GetStyle().ItemInnerSpacing.x);
        float factor = params.explode_factor;
        if (ImGui::SliderFloat(label, &factor, 0.0f, 1.5f, "%.2f")) set_explode_factor(factor);
    };
    auto edit_combo = [this](const char *label, int &value, const auto &items) {
        int next = value;
        if (!ImGui::Combo(label, &next, items, IM_ARRAYSIZE(items))) return false;
        push_undo_snapshot();
        value = next;
        return true;
    };
    auto edit_checkbox = [this](const char *label, bool *value) {
        bool next = *value;
        if (!ImGui::Checkbox(label, &next)) return false;
        push_undo_snapshot();
        *value = next;
        return true;
    };

    if (ImGui::CollapsingHeader("Precision Design Parameters", ImGuiTreeNodeFlags_DefaultOpen)) {
        if (params.family == VehicleFamily::Multirotor) {
            changed |= edit_precision_int("Rotors", &params.rotor_count, 1, 32, "ea", "User", 4, before_edit);
            changed |= edit_precision_float("Arm Length", &params.arm_length_m, 0.025f, 5.00f, 0.01f, "m", "%.3f", "User", 0.25f, &undo_done, before_edit);
            if (!params.has_custom_rotors()) {
                changed |= edit_precision_float("Prop Diameter", &params.prop_diameter_m, 0.030f, 3.50f, 0.01f, "m", "%.3f", "User", 0.254f, &undo_done, before_edit);
                changed |= edit_precision_float("Blade Pitch", &params.prop_pitch_deg, 4.0f, 36.0f, 0.5f, "deg", "%.1f", "User", 14.0f, &undo_done, before_edit);
                changed |= edit_precision_int("Prop Blades", &params.prop_blades, 2, 6, "ea", "User", 2, before_edit);
            }
        } else if (params.family == VehicleFamily::CargoUAV) {
            changed |= edit_precision_float("Arm Length", &params.arm_length_m, 0.12f, 4.00f, 0.02f, "m", "%.3f", "User", 0.45f, &undo_done, before_edit);
            changed |= edit_precision_float("Cargo Mass", &params.cargo_mass_kg, 0.0f, 500.0f, 0.25f, "kg", "%.2f", "User", 2.0f, &undo_done, before_edit);
            changed |= edit_precision_float("Cable Length", &params.cable_length_m, 0.10f, 15.00f, 0.1f, "m", "%.2f", "User", 1.2f, &undo_done, before_edit);
            changed |= edit_checkbox("Release Slung Parcel", &params.payload_released);
        } else if (params.family == VehicleFamily::Tailsitter) {
            changed |= edit_precision_float("Wingspan", &params.wingspan_m, 0.15f, 12.00f, 0.05f, "m", "%.2f", "User", 1.0f, &undo_done, before_edit);
            changed |= edit_precision_float("Transition Pitch", &params.transition_pitch_deg, 0.0f, 90.0f, 2.0f, "deg", "%.0f", "User", 85.0f, &undo_done, before_edit);
            changed |= edit_precision_float("Duct Area Ratio", &params.duct_area_ratio, 1.0f, 1.80f, 0.02f, "-", "%.2f", "User", 1.15f, &undo_done, before_edit);
            changed |= edit_precision_float("Prop Diameter", &params.prop_diameter_m, 0.05f, 2.50f, 0.01f, "m", "%.3f", "User", 0.22f, &undo_done, before_edit);
        } else if (params.family == VehicleFamily::FixedWing || params.family == VehicleFamily::VTOL ||
                   params.family == VehicleFamily::Seaplane || params.family == VehicleFamily::Jet ||
                   params.family == VehicleFamily::FlyingWing || params.family == VehicleFamily::Airliner) {
            changed |= edit_precision_float("Wingspan", &params.wingspan_m, 0.08f, 65.0f, 0.05f, "m", "%.2f", "User", 1.40f, &undo_done, before_edit);
            changed |= edit_precision_float("Root Chord", &params.root_chord_m, 0.015f, 12.0f, 0.01f, "m", "%.3f", "User", 0.26f, &undo_done, before_edit);
            changed |= edit_precision_float("Tip Chord", &params.tip_chord_m, 0.008f, 9.0f, 0.01f, "m", "%.3f", "User", 0.16f, &undo_done, before_edit);
            changed |= edit_precision_float("Sweep", &params.sweep_deg, -20.0f, 60.0f, 1.0f, "deg", "%.1f", "User", 8.0f, &undo_done, before_edit);
            changed |= edit_precision_float("Dihedral", &params.dihedral_deg, -10.0f, 20.0f, 0.5f, "deg", "%.1f", "User", 3.0f, &undo_done, before_edit);
            changed |= edit_precision_float("Washout Twist", &params.twist_tip_deg, -8.0f, 6.0f, 0.5f, "deg", "%.1f", "User", -2.0f, &undo_done, before_edit);
            if (params.family == VehicleFamily::VTOL) {
                changed |= edit_precision_float("Rotor Tilt", &params.vtol_tilt_deg, 0.0f, 90.0f, 2.0f, "deg", "%.0f", "User", 0.0f, &undo_done, before_edit);
            }
            if (params.family == VehicleFamily::Seaplane) {
                changed |= edit_precision_float("Float Beam", &params.float_beam_m, 0.06f, 0.30f, 0.01f, "m", "%.3f", "User", 0.12f, &undo_done, before_edit);
                changed |= edit_precision_float("Deadrise", &params.float_deadrise_deg, 8.0f, 30.0f, 1.0f, "deg", "%.0f", "User", 18.0f, &undo_done, before_edit);
                changed |= edit_precision_float("Water Chop", &params.water_chop_m, 0.0f, 0.20f, 0.01f, "m", "%.3f", "User", 0.0f, &undo_done, before_edit);
            }
            if (params.family == VehicleFamily::Jet) {
                changed |= edit_precision_float("Jet Throt", &params.jet_throttle_pct, 20.0f, 105.0f, 5.0f, "%", "%.0f", "User", 85.0f, &undo_done, before_edit);
                const bool turbine = params.hardware_catalog_idx == 4 || params.hardware_catalog_idx == 5;
                if (turbine) {
                    if (edit_checkbox("Afterburner (1.54x Wet)", &params.jet_afterburner)) {
                        if (params.jet_afterburner) params.jet_ramjet = false;
                        changed = true;
                    }
                    if (edit_checkbox("Ramjet M2-6", &params.jet_ramjet)) {
                        if (params.jet_ramjet) params.jet_afterburner = false;
                        changed = true;
                    }
                }
                changed |= edit_precision_float("Wing t/c", &params.wing_tc_ratio, 0.04f, 0.16f, 0.005f, "-", "%.3f", "User", 0.08f, &undo_done, before_edit);
                changed |= edit_precision_float("Intake Area", &params.intake_area_m2, 0.0010f, 0.0100f, 0.0005f, "m2", "%.4f", "User", 0.0035f, &undo_done, before_edit);
                changed |= edit_precision_float("Nozzle Ae/At", &params.nozzle_area_ratio, 0.75f, 2.00f, 0.05f, "-", "%.2f", "User", 1.10f, &undo_done, before_edit);
                if (turbine) changed |= edit_precision_float("Fuel Mass", &params.fuel_mass_kg, 0.10f, 4.00f, 0.10f, "kg", "%.2f", "User", 1.20f, &undo_done, before_edit);
            } else if (params.family == VehicleFamily::Airliner) {
                changed |= edit_precision_float("Cruise Throt", &params.jet_throttle_pct, 20.0f, 105.0f, 5.0f, "%", "%.0f", "User", 82.0f, &undo_done, before_edit);
                changed |= edit_precision_float("Wing t/c", &params.wing_tc_ratio, 0.07f, 0.14f, 0.005f, "-", "%.3f", "User", 0.11f, &undo_done, before_edit);
            }
            if (params.family == VehicleFamily::Airliner || params.family == VehicleFamily::Jet)
                ImGui::TextDisabled("Wing t/c affects screening only.");
            const char *airfoils[] = {"2412", "0012", "4412", "23012", "6412"};
            ImGui::TextDisabled("NACA Section:");
            for (int a = 0; a < 5; ++a) {
                ImGui::SameLine();
                if (ImGui::SmallButton(airfoils[a]) && params.airfoil_code != airfoils[a]) {
                    before_edit();
                    params.airfoil_code = airfoils[a];
                    changed = true;
                }
            }
        } else if (params.family == VehicleFamily::InsectFlapper) {
            changed |= edit_precision_float("Span", &params.wingspan_m, 0.08f, 0.45f, 0.01f, "m", "%.3f", "User", 0.18f, &undo_done, before_edit);
            changed |= edit_precision_float("Flap Freq", &params.flap_freq_hz, 8.0f, 160.0f, 2.0f, "Hz", "%.0f", "User", 42.0f, &undo_done, before_edit);
            changed |= edit_precision_float("Stroke Amp", &params.stroke_amp_deg, 25.0f, 90.0f, 2.0f, "deg", "%.0f", "User", 60.0f, &undo_done, before_edit);
            changed |= edit_precision_float("Morph Tuck", &params.morph_tuck_pct, 0.0f, 80.0f, 5.0f, "%", "%.0f", "User", 0.0f, &undo_done, before_edit);
            changed |= edit_checkbox("Animate Wingbeat (Presentation)", &params.animate_flapping);
        } else if (params.family == VehicleFamily::MorphingWing) {
            changed |= edit_precision_float("Wingspan", &params.wingspan_m, 0.60f, 2.40f, 0.05f, "m", "%.2f", "User", 1.20f, &undo_done, before_edit);
            changed |= edit_precision_float("Morph Tuck", &params.morph_tuck_pct, 0.0f, 80.0f, 5.0f, "%", "%.0f", "User", 0.0f, &undo_done, before_edit);
            changed |= edit_precision_float("Wing Asym Roll", &params.wing_asymmetry_diff, -0.45f, 0.45f, 0.05f, "-", "%.2f", "User", 0.0f, &undo_done, before_edit);
            changed |= edit_precision_float("Tail Spread", &params.tail_spread_pct, 0.0f, 100.0f, 5.0f, "%", "%.0f", "User", 45.0f, &undo_done, before_edit);
            changed |= edit_precision_float("Tail Tilt", &params.tail_tilt_deg, -25.0f, 25.0f, 1.0f, "deg", "%.1f", "User", 0.0f, &undo_done, before_edit);
        } else if (params.family == VehicleFamily::Helicopter) {
            changed |= edit_precision_float("Main Rotor Dia", &params.main_rotor_diameter_m, 0.18f, 16.0f, 0.05f, "m", "%.2f", "User", 1.40f, &undo_done, before_edit);
            changed |= edit_precision_float("Tail Boom", &params.tail_boom_length_m, 0.12f, 12.0f, 0.05f, "m", "%.2f", "User", 0.78f, &undo_done, before_edit);
            changed |= edit_precision_int("Main Blades", &params.prop_blades, 2, 6, "ea", "User", 2, before_edit);
        } else if (params.family == VehicleFamily::HumanScale) {
            const char *hs_modes[] = {"Human-Scale eVTOL (N-1 + BRS)", "Daedalus HPA (Winged Cruise)", "Bio-Human Flapping (Hover Refusal)"};
            changed |= edit_combo("Phase 2 Study Mode", params.human_scale_mode, hs_modes);
            changed |= edit_precision_float("Pilot Assumed", &params.pilot_mass_kg, 40.0f, 135.0f, 1.0f, "kg", "%.1f", "Est", 78.0f, &undo_done, before_edit);
            if (params.human_scale_mode == 0) {
                changed |= edit_precision_int("Redundant Rotors", &params.rotor_count, 4, 32, "ea", "User", 8, before_edit);
                changed |= edit_precision_float("Arm Radius", &params.arm_length_m, 0.85f, 4.50f, 0.10f, "m", "%.2f", "User", 1.85f, &undo_done, before_edit);
                changed |= edit_precision_float("Rotor Dia", &params.prop_diameter_m, 0.45f, 3.00f, 0.05f, "m", "%.2f", "User", 1.20f, &undo_done, before_edit);
            } else {
                ImGui::TextDisabled("Retained power system mass included");
            }
            changed |= edit_precision_float("BRS Canopy", &params.brs_canopy_area_m2, 20.0f, 250.0f, 2.0f, "m2", "%.1f", "User", 65.0f, &undo_done, before_edit);
            changed |= edit_precision_float("BRS Deploy Alt", &params.brs_deploy_alt_m, 15.0f, 250.0f, 5.0f, "m", "%.0f", "User", 45.0f, &undo_done, before_edit);
            changed |= edit_precision_float("Seat Crush", &params.seat_stroke_m, 0.05f, 0.55f, 0.02f, "m", "%.2f", "User", 0.25f, &undo_done, before_edit);
        }

        if (params.family == VehicleFamily::CustomPart || params.attach_custom_part) {
            ImGui::Separator();
            changed |= draw_interactive_2d_sketch_canvas(params.active_part, before_edit);
            ImGui::Text("Custom Part Sketch & Solid Feature:");
            const char *kinds[] = {"Rounded Arm/Plate", "Ring Duct", "NACA Airfoil Rib",
                                   "Hex Mount", "Custom Propeller", "Custom Body Shell", "Freeform OCCT B-Rep"};
            int k = static_cast<int>(params.active_part.sketch_kind);
            if (ImGui::Combo("Sketch Profile", &k, kinds, 7)) {
                before_edit();
                params.active_part.sketch_kind = static_cast<SketchShapeKind>(k);
                params.active_part.freeform_mode = (params.active_part.sketch_kind == SketchShapeKind::FreeformBrep);
                if (params.active_part.freeform_mode) init_default_freeform_sketch(params.active_part);
                changed = true;
            }
            if (ImGui::Button("Open Freeform Constraint Sketcher")) {
                freeform_ui.open_window = true;
                init_default_freeform_sketch(params.active_part);
            }
            ImGui::SameLine();
            if (ImGui::Button("Build OCCT Solid")) {
                trigger_freeform_occt_build();
            }
            const bool shell_preview = params.family == VehicleFamily::CustomPart &&
                                       params.active_part.sketch_kind == SketchShapeKind::CustomBodyShell;
            const bool propeller_preview = params.has_custom_rotors() ||
                (params.family == VehicleFamily::CustomPart && params.active_part.sketch_kind == SketchShapeKind::CustomPropeller);
            static const CustomPartParams preset{};
            const bool use_template = propeller_preview || shell_preview;
            changed |= edit_precision_float(propeller_preview ? "Tip Diameter" : "Part Length", &params.active_part.length_m, 0.04f, 0.60f, 0.005f, "m", "%.4f", "User", use_template ? preset.length_m : 0.22f, &undo_done, before_edit);
            const char *width_label = shell_preview ? "Maximum Diameter" : (propeller_preview ? "Root Chord" : "Part Width");
            const char *thickness_label = shell_preview ? "Radial Wall Thickness" : (propeller_preview ? "Hub Length" : "Thickness");
            changed |= edit_precision_float(width_label, &params.active_part.width_m, 0.015f, 0.25f, 0.002f, "m", "%.4f", "User", use_template ? preset.width_m : 0.06f, &undo_done, before_edit);
            changed |= edit_precision_float(thickness_label, &params.active_part.thickness_m, 0.004f, 0.08f, 0.001f, "m", "%.4f", "User", shell_preview ? 0.005f : 0.012f, &undo_done, before_edit);
            if (!shell_preview && !propeller_preview) {
                changed |= edit_precision_float("Cut Hole R", &params.active_part.hole_radius_m, 0.0f, 0.06f, 0.001f, "m", "%.4f", "User", 0.014f, &undo_done, before_edit);
                changed |= edit_checkbox("360 deg Revolve", &params.active_part.revolve_360);
                changed |= edit_precision_int("Circular Pattern", &params.active_part.circular_pattern_count, 1, 8, "x", "User", 1, before_edit);
            }
            if (shell_preview) {
                ImGui::TextWrapped("Create an editable shell with two open ends from these dimensions.");
                const auto *shell_error = tapered_body_shell_input_error(params.active_part);
                if (shell_error) ImGui::TextWrapped("%s", shell_error);
                ImGui::BeginDisabled(shell_error != nullptr);
                if (ImGui::Button("Create Tapered Shell Sketch")) {
                    before_edit();
                    if (author_tapered_body_shell(params.active_part)) {
                        freeform_ui = FreeformSketchUiState{};
                        freeform_ui.open_window = true;
                        changed = true;
                    }
                }
                ImGui::EndDisabled();
            }
            if (propeller_preview) {
                changed |= edit_precision_float("Shaft Bore Radius", &params.active_part.hole_radius_m,
                    0.0f, 0.06f, 0.001f, "m", "%.4f", "User", 0.008f, &undo_done, before_edit);
                changed |= edit_precision_float("Root Section Angle", &params.prop_pitch_deg,
                    -36.0f, 36.0f, 0.5f, "deg", "%.1f", "User", 18.0f, &undo_done, before_edit);
                if (!params.has_custom_rotors()) {
                    ImGui::SliderFloat("Root-to-Tip Twist", &freeform_ui.propeller_twist_deg, -72.0f, 72.0f, "%.1f deg");
                    ImGui::Text("Tip Section Angle: %.1f deg", params.prop_pitch_deg + freeform_ui.propeller_twist_deg);
                    ImGui::TextWrapped("Twist applies only when you author the solid. Preview uses constant pitch.");
                }
                int blade_count = std::max(2, params.active_part.circular_pattern_count);
                if (edit_precision_int("Blade Count", &blade_count, 2, 6, "", "User", 2, before_edit)) {
                    params.active_part.circular_pattern_count = blade_count;
                    changed = true;
                }
                const auto *propeller_error = pitched_propeller_input_error(
                    params.active_part, params.prop_pitch_deg, params.has_custom_rotors() ? 0.0f : freeform_ui.propeller_twist_deg);
                if (propeller_error) ImGui::TextWrapped("%s", propeller_error);
                if (params.has_custom_rotors()) {
                    ImGui::TextWrapped("Custom rotor preview. Mass and performance are unvalidated estimates.");
                } else {
                    ImGui::BeginDisabled(propeller_error != nullptr);
                    if (ImGui::Button("Author Propeller")) {
                        before_edit();
                        if (author_pitched_propeller(params.active_part, params.prop_pitch_deg, freeform_ui.propeller_twist_deg)) {
                            freeform_ui = FreeformSketchUiState{};
                            freeform_ui.open_window = true;
                            changed = true;
                        }
                    }
                    ImGui::EndDisabled();
                }
            }
            if (params.family == VehicleFamily::CustomPart) {
                ImGui::BeginDisabled(propeller_preview && (freeform_ui.propeller_twist_deg != 0.0f ||
                    pitched_propeller_input_error(params.active_part, params.prop_pitch_deg)));
                if (ImGui::Button("Test Part in Multirotor Sim")) install_part_on_multirotor();
                ImGui::EndDisabled();
            }
        }

        if (params.family != VehicleFamily::RocketSpacecraft) {
            ImGui::Separator();
            if (params.family == VehicleFamily::HumanScale) {
                ImGui::TextDisabled("Human-scale power system (estimated)");
            } else {
                ImGui::TextDisabled("Preloaded Hardware (Select Only):");
                const char *hw_items[] = {"MN3508 + 6S 10Ah", "ECOII 2807 + 4S", "70mm 12B EDF 6S",
                                          "Micro Coreless 1S", "KingTech K-45G4 45N", "JetCat P100-RX 100N"};
                if (edit_combo("Catalog Power", params.hardware_catalog_idx, hw_items)) {
                    apply_powertrain_preset(params.hardware_catalog_idx);
                    changed = true;
                }
            }
            changed |= edit_precision_float("Frame Mass", &params.frame_mass_kg, 0.005f, 25000.0f, 0.05f, "kg", "%.3f", "User", 1.2f, &undo_done, before_edit);
            changed |= edit_precision_float("Motor Mass", &params.motor_mass_kg, 0.001f, 500.0f, 0.02f, "kg", "%.3f", catalog.motor_mass ? "Cat" : "Design", 0.35f, &undo_done, before_edit);
            const bool fuel_system = params.family == VehicleFamily::Jet &&
                (params.hardware_catalog_idx == 4 || params.hardware_catalog_idx == 5);
            changed |= edit_precision_float(fuel_system ? "Dry Tank + ECU" : "Battery Mass", &params.battery_mass_kg, 0.002f, 5000.0f, 0.05f, "kg", "%.3f", catalog.battery_mass ? "Cat" : "Design", 1.55f, &undo_done, before_edit);
            changed |= edit_precision_float("Payload Mass", &params.payload_mass_kg, 0.0f, 50000.0f, 0.05f, "kg", "%.2f", "User", 0.50f, &undo_done, before_edit);
            changed |= edit_precision_float("Alpha", &params.alpha_deg, -10.0f, 22.0f, 0.5f, "deg", "%.1f", "User", 4.0f, &undo_done, before_edit);
            const float max_spd = (params.family == VehicleFamily::Jet)
                                      ? (params.jet_ramjet ? 2800.0f : 850.0f)
                                      : (params.family == VehicleFamily::Airliner ? 420.0f : 120.0f);
            changed |= edit_precision_float("Airspeed", &params.airspeed_m_s, 0.5f, max_spd, 1.0f, "m/s", "%.1f", "User", 15.0f, &undo_done, before_edit);

            ImGui::Separator();
            const bool standalone = params.family == VehicleFamily::CustomPart;
            const bool has_part = standalone || params.attach_custom_part;
            const char *mat_ids[] = {"cfrp_quasi_iso", "alu_6061_t6", "ti_6al_4v", "steel_4130", "pa12_nylon", "pla_fdg"};
            const char *mat_labels[] = {
                "CFRP Quasi-Iso (E=45 GPa, 1550 kg/m3)",
                "Alu 6061-T6 (E=68.9 GPa, 2700 kg/m3)",
                "Ti-6Al-4V Grade 5 (E=113.8 GPa, 4430 kg/m3)",
                "Steel 4130 (E=205 GPa, 7850 kg/m3)",
                "Nylon PA12 (E=1.65 GPa, 1010 kg/m3)",
                "PLA Polymer (E=3.5 GPa, 1240 kg/m3)"
            };
            int mat_idx = -1;
            for (int mi = 0; mi < 6; ++mi) {
                if (params.structural_material_id == mat_ids[mi]) { mat_idx = mi; break; }
            }
            if (ImGui::Combo(standalone ? "Structural Material" : "Airframe Material", &mat_idx, mat_labels, 6)) {
                push_undo_snapshot();
                params.structural_material_id = mat_ids[mat_idx];
                lab::StructuralMaterialSpec ms{};
                if (lab::lookup_structural_material(params.structural_material_id, ms)) {
                    if (has_part) params.active_part.material_name = ms.name;
                    if (ms.category != "composite" && params.nonlinear_fea_mode == 2) {
                        params.nonlinear_fea_mode = 0;
                    }
                }
                changed = true;
            }
            lab::StructuralMaterialSpec active_material{};
            if (lab::lookup_structural_material(params.structural_material_id, active_material)) {
                ImGui::Text("%s (%s)\nE=%.2f GPa, Sy=%.0f MPa", standalone ? "Structural material" : "Airframe material",
                            active_material.id.c_str(), active_material.youngs_modulus_pa * 1e-9,
                            active_material.yield_strength_pa * 1e-6);
                if (!standalone) {
                    ImGui::TextWrapped("Airframe catalogue density: %.6g kg/m3", active_material.density_kg_m3);
                }
            } else {
                ImGui::TextWrapped("Unknown %s material: %s", standalone ? "structural" : "airframe",
                                   params.structural_material_id.c_str());
            }
            if (has_part) {
                const auto &part = params.active_part;
                ImGui::TextWrapped("Custom part density: %.6g kg/m3", part.density_kg_m3);
                ImGui::TextWrapped("Source: %s", part.density_source().c_str());
            }
            if (standalone && !analysis_scene.all_solid_materials_resolved) {
                for (const auto &region : analysis_scene.solid_regions) {
                    if (!region.participate_structural || region.material_resolved) continue;
                    ImGui::TextWrapped("Unresolved structural material for solid %u (%s).",
                                       region.solid_id, region.material_provenance.c_str());
                }
            }

            ImGui::Separator();
            const char *screw_sizes[] = {"M2 (ISO 4762)", "M2.5 (ISO 4762)", "M3 (ISO 4762)", "M4 (ISO 4762)", "M5 (ISO 4762)", "M6 (ISO 4762)"};
            changed |= edit_combo("Joint Screw", params.screw_size_idx, screw_sizes);
            changed |= edit_checkbox("Ti-6Al-4V Fasteners (BOM/Bolts only)", &params.titanium_screws);
            changed |= edit_precision_int("Power Wire", &params.wire_awg, 10, 22, "AWG", "User", 14, before_edit);
            explode_slider();
            changed |= edit_precision_float("RF Range", &params.rf_distance_km, 0.2f, 25.0f, 0.5f, "km", "%.1f", "User", 2.0f, &undo_done, before_edit);
            changed |= edit_checkbox("Stealth RCS Shaping", &params.stealth_shaping);
        }
        if (params.family == VehicleFamily::Helicopter) {
            changed |= edit_precision_float("Descent Rate", &params.heli_descent_m_s, -10.0f, 5.0f, 0.2f, "m/s", "%.1f", "User", 0.0f, &undo_done, before_edit);
        } else if (params.family == VehicleFamily::RocketSpacecraft) {
            changed |= edit_checkbox("Saturn V 3-Stage AS-506", &params.rocket_saturn_v_preset);
            if (params.rocket_saturn_v_preset) {
                ImGui::TextWrapped("Fixed three-stage inputs. The view is schematic. Clear the preset to edit the two-stage design.");
            } else {
                changed |= edit_precision_float("Payload Mass", &params.payload_mass_kg, 50.0f, 50000.0f, 50.0f, "kg", "%.0f", "User", 500.0f, &undo_done, before_edit);
                changed |= edit_precision_float("Stage 1 Prop", &params.rocket_stage1_prop_kg, 2000.0f, 35000.0f, 250.0f, "kg", "%.0f", "User", 12000.0f, &undo_done, before_edit);
                changed |= edit_precision_float("Thrust", &params.rocket_thrust_kn, 150.0f, 750.0f, 10.0f, "kN", "%.0f", "User", 280.0f, &undo_done, before_edit);
                changed |= edit_precision_float("Nose Heatshield R", &params.rocket_nose_radius_m, 0.15f, 1.60f, 0.05f, "m", "%.2f", "User", 0.45f, &undo_done, before_edit);
            }
            changed |= edit_precision_float("Re-entry", &params.reentry_speed_km_s, 2.0f, 11.2f, 0.2f, "km/s", "%.2f", "User", 7.8f, &undo_done, before_edit);
            explode_slider();
        }
    }

    ImGui::Spacing();
    const bool standalone_part = params.family == VehicleFamily::CustomPart;
    if (standalone_part) {
        if (ImGui::CollapsingHeader("Part Properties", ImGuiTreeNodeFlags_DefaultOpen)) {
            if (evidence.total_mass_kg > 0.0 && std::isfinite(evidence.total_mass_kg)) {
                if (params.unit_system == DisplayUnitSystem::AviationImperial)
                    ImGui::Text("Mass: %.4f lb", evidence.total_mass_kg * 2.20462);
                else
                    ImGui::Text("Mass: %.4f kg", evidence.total_mass_kg);
            } else {
                ImGui::TextDisabled("Mass unavailable");
            }
            ImGui::Text("Air density: %.3f kg/m3", evidence.air_density_kg_m3);
            if (evidence.cfd_fea_solved && std::isfinite(cfd_fea_cache.structural_fos))
                ImGui::Text("Yield ratio: %.3fx", cfd_fea_cache.structural_fos);
            else
                ImGui::TextDisabled("Yield ratio unavailable");
            ImGui::TextWrapped("Aerodynamic loads require a solved pressure field.");
        }
    } else if (ImGui::CollapsingHeader("C++20 Physics & Electronics", ImGuiTreeNodeFlags_DefaultOpen)) {
        auto fmt_compact = [](char *buf, std::size_t cap, double v) {
            const double av = std::abs(v);
            if (!std::isfinite(v)) std::snprintf(buf, cap, "N/A");
            else if (av > 0.0 && av < 0.01) std::snprintf(buf, cap, "%.2e", v);
            else std::snprintf(buf, cap, "%.3f", v);
        };
        char m_buf[24], tw_buf[24], l_buf[24], fos_buf[24], rho_buf[24];
        if (params.unit_system == DisplayUnitSystem::AviationImperial) {
            fmt_compact(m_buf, sizeof(m_buf), evidence.total_mass_kg * 2.20462);
            fmt_compact(tw_buf, sizeof(tw_buf), evidence.thrust_to_weight);
            fmt_compact(l_buf, sizeof(l_buf), evidence.lift_n * 0.224809);
            ImGui::Text("Mass: %s lb | T/W: %sx (Lift: %s lbf)", m_buf, tw_buf, l_buf);
            ImGui::Text("Span: %.2f ft | Speed: %.1f kts (%.1f ft/s)",
                        params.wingspan_m * 3.28084, params.airspeed_m_s * 1.94384, params.airspeed_m_s * 3.28084);
        } else {
            fmt_compact(m_buf, sizeof(m_buf), evidence.total_mass_kg);
            fmt_compact(tw_buf, sizeof(tw_buf), evidence.thrust_to_weight);
            ImGui::Text("Mass: %s kg | T/W: %sx", m_buf, tw_buf);
        }
        const bool invalid_jet = params.family == VehicleFamily::Jet && evidence.loaded_bus_voltage_v <= 0.0;
        const bool human_wing = params.family == VehicleFamily::HumanScale && params.human_scale_mode != 0;
        if (invalid_jet) {
            ImGui::TextWrapped("%s", evidence.status_detail.c_str());
        } else if (human_wing) {
            ImGui::TextDisabled("Wing study. Hover unavailable.");
        } else if (params.family == VehicleFamily::HumanScale && evidence.thrust_to_weight < 1.0) {
            ImGui::TextDisabled("Hover unavailable. T/W below 1.");
        } else if (uses_wing_propeller(params.family)) {
            ImGui::TextDisabled("Static T/W: UNVERIFIED_ESTIMATE");
            if (evidence.thrust_to_weight > 0.0 && evidence.loaded_bus_voltage_v >= evidence.cutoff_voltage_v)
                ImGui::Text("Cruise estimate: %.1f min", evidence.est_endurance_min);
            else
                ImGui::TextDisabled("Cruise endurance unavailable");
        } else if (params.family == VehicleFamily::Jet || params.family == VehicleFamily::Airliner) {
            ImGui::Text("Endurance estimate: %.1f min", evidence.est_endurance_min);
        } else if (params.family != VehicleFamily::RocketSpacecraft && params.family != VehicleFamily::CustomPart) {
            if (evidence.est_endurance_min > 0.0 && evidence.hover_throttle_pct <= 100.0)
                ImGui::Text("Throt: %.0f%% | Hover: %.0f min", evidence.hover_throttle_pct, evidence.est_endurance_min);
            else
                ImGui::TextWrapped("Hover unavailable. %s", evidence.status_detail.c_str());
        }
        if (!invalid_jet && !human_wing && params.family != VehicleFamily::RocketSpacecraft)
            ImGui::Text("Pack: %.1f V | %.1f A | %.0f C", evidence.loaded_bus_voltage_v, evidence.hover_or_cruise_current_a, evidence.motor_temp_c);
        fmt_compact(rho_buf, sizeof(rho_buf), evidence.air_density_kg_m3);
        const bool use_study = evidence.cfd_fea_solved || params.family == VehicleFamily::CustomPart;
        const bool have_ratio = evidence.cfd_fea_solved && std::isfinite(cfd_fea_cache.structural_fos);
        if (use_study && !have_ratio) std::snprintf(fos_buf, sizeof(fos_buf), "unavailable");
        else fmt_compact(fos_buf, sizeof(fos_buf), use_study ? cfd_fea_cache.structural_fos : evidence.structural_fos);
        ImGui::Text("Wind: %.1f %s | Rho: %s | %s: %s",
                    (params.unit_system == DisplayUnitSystem::AviationImperial) ? (evidence.wind_speed_m_s * 1.94384) : evidence.wind_speed_m_s,
                    (params.unit_system == DisplayUnitSystem::AviationImperial) ? "kts" : "m/s",
                    rho_buf, use_study ? "Yield ratio" : "Est. FoS", fos_buf);
        if (std::isfinite(evidence.bolt_shear_fos) && std::isfinite(evidence.wire_ampacity_a)) {
            ImGui::Text("Bolt: %.1fx (T=%.2fNm, Brg %.1fx)\nWire: %.2fV [<=%.0fA, x%.2f]",
                        evidence.bolt_shear_fos, evidence.bolt_torque_nm, evidence.bolt_bearing_fos,
                        evidence.wire_drop_v, evidence.wire_ampacity_a, evidence.harness_derating_factor);
        }
        if (std::isfinite(evidence.modal_f1_hz) && std::isfinite(evidence.rotor_1p_hz)) {
            ImGui::Text("Modal f1: %.0f Hz | 1P: %.0f Hz (%s)", evidence.modal_f1_hz, evidence.rotor_1p_hz,
                        evidence.resonance_safe ? "No Res" : "RES RISK");
        }
        if (params.family == VehicleFamily::RocketSpacecraft) {
            ImGui::Text("Delta-V estimate: %.0f m/s", evidence.rocket_dv_m_s);
            ImGui::Text("TPS: %.0f C | Kn: %.4f", evidence.rocket_tps_c, evidence.rocket_kn);
        } else if (std::isfinite(evidence.spl_dba)) {
            ImGui::Text("SPL: %.1f dBA | RF: %.1f dB | RCS: %.1f dBsm", evidence.spl_dba, evidence.rf_margin_db, evidence.rcs_dbsm);
        }
        if (params.family == VehicleFamily::Helicopter) {
            ImGui::Text("mu: %.2f | Gyro: %.1f Nm | VRS: %s", evidence.heli_mu, evidence.heli_gyro_nm, evidence.heli_vrs ? "FAIL" : "OK");
        } else if (params.family == VehicleFamily::Jet) {
            if (invalid_jet) ImGui::Text("M: %.2f | T_aw: %.0fC", evidence.mach, evidence.skin_temp_c);
            else ImGui::Text("M: %.2f | MDD: %.2f | eta_r: %.3f | T_aw: %.0fC", evidence.mach, evidence.m_dd, evidence.inlet_recovery_eta, evidence.skin_temp_c);
        } else if (params.family == VehicleFamily::Airliner) {
            ImGui::Text("M: %.2f | Cabin dP: %.1fkPa | Hoop FoS: %.2fx", evidence.mach, evidence.cabin_delta_p_kpa, evidence.hoop_fos);
        } else if (params.family == VehicleFamily::HumanScale) {
            if (!human_wing)
                ImGui::Text("N-1 T/W: %.2fx (%s)", evidence.human_n1_tw, evidence.human_n1_ok ? "OK" : "FAIL");
            ImGui::Text("BRS Sink: %.2f m/s (%s)", evidence.human_brs_sink_m_s, evidence.human_brs_ok ? "OK" : "FAIL");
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
        draw_polar_plot(evidence);
    }

    ImGui::Spacing();
    if (ImGui::CollapsingHeader("What-If Environment & Propulsion Inputs")) {
        if (ImGui::SmallButton("Nominal")) {
            switch_family(params.family);
            params.rain_mm_h = 0.0f; params.oat_c = 25.0f; params.wind_x_m_s = 0.0f; params.wind_y_m_s = 0.0f;
            params.turbulence_pct = 10.0f; params.mfg_tolerance_pct = 5.0f; params.altitude_asl_m = 0.0f;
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
        if (ImGui::SmallButton("Storm Wind")) {
            push_undo_snapshot();
            params.wind_x_m_s = 14.0f; params.wind_y_m_s = 6.0f; params.turbulence_pct = 35.0f; params.rain_mm_h = 25.0f;
            changed = true;
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("Find Limits...")) {
            show_boundary_search_window = true;
            boundary_dirty = true;
        }
        changed |= edit_precision_float("Wind X", &params.wind_x_m_s, -25.0f, 25.0f, 0.5f, "m/s", "%.1f", "User", 0.0f, &undo_done, before_edit);
        changed |= edit_precision_float("Wind Y", &params.wind_y_m_s, -25.0f, 25.0f, 0.5f, "m/s", "%.1f", "User", 0.0f, &undo_done, before_edit);
        changed |= edit_precision_float("Gust/Turb", &params.turbulence_pct, 0.0f, 50.0f, 2.0f, "%", "%.0f", "User", 10.0f, &undo_done, before_edit);
        changed |= edit_precision_float("Mfg Tol", &params.mfg_tolerance_pct, 0.0f, 25.0f, 1.0f, "%", "%.0f", "User", 5.0f, &undo_done, before_edit);
        const float max_alt = (params.family == VehicleFamily::Jet || params.family == VehicleFamily::Airliner ||
                               params.family == VehicleFamily::RocketSpacecraft) ? 35000.0f : 4000.0f;
        changed |= edit_precision_float("Alt ASL", &params.altitude_asl_m, 0.0f, max_alt, 50.0f, "m", "%.0f", "User", 0.0f, &undo_done, before_edit);
        const char *cooling_grades[] = {"Poor", "Medium", "Good"};
        changed |= edit_combo("Motor Cooling", params.motor_cooling_grade, cooling_grades);
        changed |= edit_precision_float("Rotor RPM", &params.rotor_rpm, 800.0f, 16000.0f, 100.0f, "RPM", "%.0f", "User", 5400.0f, &undo_done, before_edit);
        changed |= edit_precision_int("Cells", &params.battery_cells_s, 1, 12, "S", catalog.cells ? "Cat" : "Design", 6, before_edit);
        changed |= edit_precision_float("Cap", &params.battery_capacity_ah, 0.2f, 30.0f, 0.2f, "Ah", "%.2f", catalog.capacity ? "Cat" : "Design", 10.0f, &undo_done, before_edit);
        changed |= edit_precision_float("Pack R0", &params.battery_r0_ohm, 0.008f, 0.300f, 0.002f, "Ohm", "%.3f", catalog.resistance ? "Cat" : "Design", 0.025f, &undo_done, before_edit);
        changed |= edit_precision_float("Rain", &params.rain_mm_h, 0.0f, 80.0f, 5.0f, "mm/h", "%.0f", "User", 0.0f, &undo_done, before_edit);
        changed |= edit_precision_float("OAT", &params.oat_c, -20.0f, 45.0f, 1.0f, "C", "%.0f", "User", 25.0f, &undo_done, before_edit);
    }

    if (changed) {
        rebuild_geometry();
        if (params.family == VehicleFamily::HumanScale && params.human_scale_mode != previous_human_mode)
            fit_camera_to_selection_or_scene(false);
    }
    ImGui::PopTextWrapPos();
    ImGui::End();
}

void AppWorkbench::draw_simulation_panel() {
    ImGui::Begin("Simulation Setup", nullptr, ImGuiWindowFlags_HorizontalScrollbar);
    ImGui::PushTextWrapPos(0.0f);
    ImGui::Text("Authoritative Analysis Mesh & Pre-Flight Checks");
    ImGui::TextDisabled("Analysis SHA: %s | Engineering SHA: %s",
                        short_sha(analysis_scene.analysis_mesh_sha256).c_str(),
                        short_sha(doc_meta.engineering_input_sha256).c_str());

    const bool geom_ready = !analysis_scene.has_approximate_preview_geometry && !analysis_scene.indices.empty();
    ImGui::TextColored(geom_ready ? ImVec4(0.10f, 0.55f, 0.26f, 1.0f) : ImVec4(0.84f, 0.22f, 0.14f, 1.0f),
                       "1. Geometry Authority: %s",
                       geom_ready ? "Authoritative Assembled CAD Ready" : "Preview Only");
    if (!geom_ready && !analysis_scene.custom_part_validity_reason.empty()) {
        ImGui::TextWrapped("%s", analysis_scene.custom_part_validity_reason.c_str());
    }
    lab::StructuralMaterialSpec material{};
    if (lab::lookup_structural_material(params.structural_material_id, material)) {
        ImGui::TextColored(ImVec4(0.10f, 0.55f, 0.26f, 1.0f), "2. Structural Material: %s (E=%.2f GPa)",
                           material.id.c_str(), material.youngs_modulus_pa * 1e-9);
    } else {
        ImGui::TextColored(ImVec4(0.84f, 0.22f, 0.14f, 1.0f), "2. Unknown Structural Material: %s",
                           params.structural_material_id.c_str());
    }
    if (params.family == VehicleFamily::Multirotor) {
        ImGui::TextWrapped("Nonlinear FEA screens only the frame under self-weight and uniform thermal loading. "
                           "Material properties are estimates. Joint, payload, and propulsion loads are unavailable.");
    }
    ImGui::TextColored(ImVec4(0.10f, 0.42f, 0.80f, 1.0f),
                       "3. Explode/Display Isolation: Active (solve uses assembled analysis_scene)");
    ImGui::Separator();

    bool sim_changed = false;
    const auto edit = [&](auto &field, auto draw) {
        auto value = field;
        if (!draw(&value) || value == field) return false;
        if (!sim_changed) push_undo_snapshot();
        field = value;
        sim_changed = true;
        return true;
    };
    ImGui::PushItemWidth(std::max(100.0f, ImGui::GetContentRegionAvail().x -
        ImGui::CalcTextSize("CFD Turbulence Closure").x - ImGui::GetStyle().ItemInnerSpacing.x));
    const char *closures[] = {"Laminar", "RANS k-omega SST", "DDES SST (Transient)", "LES Smagorinsky"};
    edit(params.viscous_cfd_closure, [&](int *v) { return ImGui::Combo("CFD Turbulence Closure", v, closures, 4); });
    const char *tiers[] = {"Coarse (24x14x12)", "Medium (32x18x14)", "Fine (44x24x18)"};
    int grid = params.viscous_cfd_res;
    if (edit(grid, [&](int *v) { return ImGui::Combo("CFD Mesh Resolution", v, tiers, 3); })) {
        params.set_viscous_grid(grid);
    }
    edit(params.cfd_include_rotors, [](bool *v) { return ImGui::Checkbox("Include Rotor Actuator Disks", v); });
    const bool frame_flow = params.family == VehicleFamily::Multirotor;
    if (frame_flow) {
        const char *conformal_tiers[] = {"Coarse (14x9x8)", "Medium (20x12x10)", "Fine (96x64x64)"};
        edit(params.conformal_mesh_tier, [&](int *v) { return ImGui::Combo("Conformal Mesh Budget", v, conformal_tiers, 3); });
        if (params.conformal_mesh_tier == 2) {
            ImGui::TextWrapped("Fine conformal flow uses stationary CAD surfaces and separate cells for fluid fragments.");
        }
    }
    const char *fea_modes[] = {"Total Lagrangian (Isotropic)", "J2 Elasto-Plasticity", "Progressive Composite CDM",
                               "Explicit Bird-Strike & Penalty Contact"};
    edit(params.nonlinear_fea_mode, [&](int *v) { return ImGui::Combo("Nonlinear FEA Law", v, fea_modes, IM_ARRAYSIZE(fea_modes)); });
    ImGui::PopItemWidth();
    if (sim_changed) rebuild_geometry();
    ImGui::Separator();

    ImGui::TextDisabled("Solver");
    const bool busy = is_native_solver_busy();
    ImGui::BeginDisabled(busy);
    if (params.has_cad_flow_port_picks()) {
        ImGui::TextWrapped("This project has saved CAD inlet/outlet picks. External CFD uses the farfield boundary "
                           "around the model. Clear the picks to run CFD.");
        if (ImGui::Button("Clear Saved CFD Face Picks", ImVec2(-1.0f, 0.0f))) {
            push_undo_snapshot();
            params.cfd_inlet_face_ids.clear();
            params.cfd_outlet_face_ids.clear();
            rebuild_geometry();
            export_banner = "Cleared saved CFD face picks.";
        }
    }
    if (ImGui::Button("Run Python VLM + Wingbox Screening", ImVec2(-1.0f, 0.0f))) trigger_embedded_cfd_fea_solve();
    if (ImGui::Button("Run Native 3D Viscous CFD (C++20 Cut-Cell FVM)", ImVec2(-1.0f, 0.0f))) run_viscous_3d_cfd_cpp();
    if (ImGui::Button("Run Native Nonlinear C3D8 FEA (C++20)", ImVec2(-1.0f, 0.0f))) run_nonlinear_fea_cpp();
    if (ImGui::Button(frame_flow ? "Run Conformal 3D Flow" : "Run Conformal 3D Coupled CFD + FEA", ImVec2(-1.0f, 0.0f)))
        run_conformal_3d_arbitrary_solve_cpp();
    if (ImGui::Button("Run Conformal Transient Flow", ImVec2(-1.0f, 0.0f)))
        run_conformal_transient_flow();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Sample three time steps from stationary-geometry flow. DEVELOPMENT / UNVALIDATED.");
    ImGui::EndDisabled();
    if (busy) {
        ImGui::ProgressBar(cfd_fea_cache.cfd_progress_frac, ImVec2(-1.0f, 16.0f));
        if (ImGui::Button("Cancel Running Native Solver", ImVec2(-1.0f, 0.0f))) cfd_cancel_flag.store(true);
    } else if (!cfd_fea_cache.viscous_mesh_failure_detail.empty()) {
        ImGui::Separator();
        ImGui::TextWrapped("%s", cfd_fea_cache.cfd_mesh_refusal_reason.c_str());
        if (frame_flow && geom_ready) {
            ImGui::TextWrapped("Fine conformal flow can mesh separate fluid fragments and screen pressure on stationary CAD surfaces. "
                               "This excludes rotor actuator forcing and structural loads. Convergence is checked separately.");
            if (ImGui::Button("Run Fine Conformal Flow (stationary CAD)", ImVec2(-1.0f, 0.0f))) {
                if (params.conformal_mesh_tier != 2) {
                    push_undo_snapshot();
                    params.conformal_mesh_tier = 2;
                }
                rebuild_geometry();
                run_conformal_3d_arbitrary_solve_cpp();
            }
        }
        ImGui::TextWrapped("%s", cfd_fea_cache.viscous_mesh_failure_detail.c_str());
    }
    const auto &conformal_mesh = cfd_fea_cache.last_cfd_mesh;
    if (conformal_mesh.split_bricks_partitioned > 0) {
        ImGui::TextWrapped("Conformal mesh partitioned %d background cells. Volume error %.2f%%. Wall-area error %.2f%%.",
                           conformal_mesh.split_bricks_partitioned, conformal_mesh.volume_error_rel * 100.0,
                           conformal_mesh.area_error_rel * 100.0);
    }

    ImGui::PopTextWrapPos();
    ImGui::End();
}

void AppWorkbench::draw_transient_pressure_control() {
    const auto &cache = cfd_fea_cache;
    const auto &rans = cache.last_unstruct_rans;
    const auto &samples = rans.transient_samples;
    if (samples.empty() || cache.final_pressure_cp.empty() || cache.cfd_running ||
        !current_transient_record(cache.active_study_id)) return;

    ImGui::TextUnformatted("Surface pressure coefficient by time");
    const int frame = cache.viewed_pressure_frame;
    int requested_frame = frame;
    char preview[64] = "Final result";
    if (frame >= 0) {
        const auto &sample = samples[static_cast<std::size_t>(frame)];
        std::snprintf(preview, sizeof(preview), "Step %d  |  %.6g s", sample.step, sample.time_s);
    }
    ImGui::SetNextItemWidth(-1.0f);
    if (ImGui::BeginCombo("##Surface pressure by time", preview)) {
        if (ImGui::Selectable("Final result", frame == -1)) requested_frame = -1;
        for (std::size_t i = 0; i < samples.size(); ++i) {
            const auto &sample = samples[i];
            char label[64];
            std::snprintf(label, sizeof(label), "Step %d  |  %.6g s", sample.step, sample.time_s);
            const int index = static_cast<int>(i);
            if (ImGui::Selectable(label, frame == index)) requested_frame = index;
        }
        ImGui::EndCombo();
    }
    if (requested_frame != frame && !select_transient_pressure_frame(requested_frame))
        export_banner = "Pressure frame unavailable for this study and analysis mesh.";
    if (cache.viewed_pressure_frame >= 0) {
        ImGui::TextWrapped("Cp projected from wall-adjacent cells. Final-state overlays are hidden.");
    } else {
        ImGui::TextWrapped("Final state at %.6g s. Cp projected from wall-adjacent cells.", rans.sim_time_s);
    }
}

void AppWorkbench::draw_results_panel() {
    ImGui::Begin("Results & Lineage");
    const auto available_width = ImGui::GetContentRegionAvail().x;
    const float full_width = std::max(
        ImGui::CalcTextSize("Study Run History & Lineage").x + ImGui::GetFrameHeight(),
        ImGui::CalcTextSize("Run Boundary Search (Modes 1-5)").x + 2.0f * ImGui::GetStyle().FramePadding.x);
    const bool compact = available_width < full_width;
    ImGui::TextWrapped("Colormap & Range Presentation Controls");
    if (params.show_isosurface && cfd_fea_cache.viewed_pressure_cp.empty() &&
        !cfd_fea_cache.isosurface_indices.empty()) {
        ImGui::TextWrapped("Pressure isosurface: Cp = %.4g", params.iso_threshold);
    }
    ImGui::TextUnformatted("Colormap LUT");
    ImGui::SetNextItemWidth(-1.0f);
    const char *cmaps[] = {"ParaView Cool-Warm", "Viridis", "Plasma", "Turbo"};
    int cm_i = static_cast<int>(graphics.colormap);
    if (ImGui::Combo("##Colormap LUT", &cm_i, cmaps, 4)) {
        graphics.colormap = static_cast<ColormapPreset>(cm_i);
        rebuild_geometry();
    }
    if (ImGui::Checkbox(compact ? "Unlit Scientific###Unlit Scientific Coloring" : "Unlit Scientific Coloring",
                        &graphics.unlit_scientific)) rebuild_geometry();
    if (ImGui::GetContentRegionAvail().x >= ImGui::CalcTextSize("Unlit Scientific ColoringLock Manual Range").x + 3 * ImGui::GetFrameHeight()) ImGui::SameLine();
    if (ImGui::Checkbox("Lock Manual Range", &params.lock_scalar_range)) rebuild_geometry();
    if (params.lock_scalar_range) {
        ImGui::TextUnformatted("Disp Range");
        ImGui::SetNextItemWidth(-ImGui::GetStyle().ItemInnerSpacing.x - 1.0f);
        if (ImGui::DragFloatRange2("##Disp Range", &params.scalar_range_min, &params.scalar_range_max,
                                   0.05f, -5.0f, 1000.0f, "%.2f", "%.2f", ImGuiSliderFlags_AlwaysClamp)) {
            rebuild_geometry();
        }
    }
    if (cfd_fea_cache.has_field) {
        const auto &study = cfd_fea_cache;
        const char *load = study.has_conformal_fea ? study.last_conformal_fea_res.load_source_label.c_str()
                         : study.has_nonlinear_fea ? study.nonlinear_res.load_source_label.c_str()
                         : "Unavailable";
        ImGui::TextWrapped("Active CFD: %s | Structural: %s | Load Source: %s",
                           study.aero_solver_label.empty() ? "Unavailable" : study.aero_solver_label.c_str(),
                           study.structural_solver_label.empty() ? "Unavailable" : study.structural_solver_label.c_str(),
                           load);
        if (!study.last_unstruct_rans.transient_samples.empty() && !study.cfd_result_sha256.empty()) {
            draw_transient_pressure_control();
            ImGui::BeginDisabled(study.cfd_running);
            if (ImGui::Button("Export Transient Flow (.pvd)", ImVec2(-1.0f, 0.0f))) export_conformal_transient_flow();
            ImGui::EndDisabled();
        } else if (study.last_unstruct_rans.valid && !study.cfd_result_sha256.empty()) {
            ImGui::BeginDisabled(study.cfd_running);
            if (ImGui::Button("Export Conformal Flow (.vtu)", ImVec2(-1.0f, 0.0f))) {
                export_conformal_flow_field();
            }
            ImGui::EndDisabled();
        }
        if (study.last_conformal_potential.valid && !study.cfd_result_sha256.empty()) {
            ImGui::BeginDisabled(study.cfd_running);
            if (ImGui::Button("Export Potential Screening (.vtu)", ImVec2(-1.0f, 0.0f))) {
                export_conformal_flow_field(true);
            }
            ImGui::EndDisabled();
        }
        if (!cfd_fea_cache.cfd_source_study_id.empty()) {
            ImGui::PushTextWrapPos(0.0f);
            ImGui::TextDisabled("Coupled from CFD Study: %s", short_sha(cfd_fea_cache.cfd_source_study_id).c_str());
            ImGui::PopTextWrapPos();
        }
    }
    ImGui::Separator();

    if (ImGui::CollapsingHeader(compact ? "Study History###Study Run History & Lineage" :
                                        "Study Run History & Lineage", ImGuiTreeNodeFlags_DefaultOpen)) {
        ImGui::PushTextWrapPos(0.0f);
        if (study_history.empty()) {
            ImGui::TextDisabled("No CFD or FEA studies executed in this project session yet.");
        } else {
            // The ordinary dock is narrower than five readable columns. Wrap full study and source IDs.
            for (auto it = study_history.rbegin(); it != study_history.rend(); ++it) {
                const auto index = static_cast<std::size_t>(it.base() - study_history.begin() - 1);
                const std::string_view identity = study_evidence_status(index);
                const char *method = it->kind == "Conformal Transient Flow" ? "TIMED"
                    : it->iterative_status == "NOT_APPLICABLE" ? "DIRECT"
                                   : it->iterative_status == "UNKNOWN" ? "UNKNOWN"
                                   : it->converged ? "CONVERGED" : "NON-CONV";
                const bool complete = identity == "CURRENT" && it->execution_status == "COMPLETED";
                ImGui::Spacing();
                ImGui::Separator();
                ImGui::TextColored(complete ? ImVec4(0.07f, 0.43f, 0.23f, 1.0f) : ImVec4(0.67f, 0.33f, 0.05f, 1.0f),
                                   "r%d | %.*s | %s | %s", it->document_revision,
                                   static_cast<int>(identity.size()), identity.data(),
                                   it->execution_status.c_str(), method);
                ImGui::TextUnformatted(it->kind.c_str());
                ImGui::TextUnformatted(it->solver_label.c_str());
                if (!it->fluid_iterative_status.empty()) {
                    ImGui::TextWrapped("Fluid convergence %s", it->fluid_iterative_status.c_str());
                }
                if (!it->structural_iterative_status.empty()) {
                    ImGui::TextWrapped("Structural convergence %s", it->structural_iterative_status.c_str());
                    if (it->structural_iterative_status != "CONVERGED" &&
                        it->structural_iterative_status != "NOT_APPLICABLE" && !it->structural_termination.empty()) {
                        ImGui::TextWrapped("Structural termination %s", it->structural_termination.c_str());
                    }
                }
                ImGui::Text("Study %s", it->study_id.c_str());
                if (identity == "BOUNDARY UNVERIFIED") {
                    ImGui::TextWrapped("The recorded inputs contain unsupported CAD inlet/outlet picks.");
                }
                if (study_mesh_recheck_pending(index)) {
                    ImGui::TextWrapped("Rebuild exact CAD to check the recorded analysis mesh.");
                }
                const auto pressure_lineage = study_pressure_lineage_status(index);
                if (!pressure_lineage.empty()) {
                    ImGui::Text("Pressure lineage: %.*s", static_cast<int>(pressure_lineage.size()), pressure_lineage.data());
                }
                if (!it->cfd_source_study_id.empty()) {
                    ImGui::Text("Recorded source CFD %s", it->cfd_source_study_id.c_str());
                }
                if (complete && it->kind == "Conformal Transient Flow" &&
                    cfd_fea_cache.active_study_id != it->study_id) {
                    ImGui::PushID(it->study_id.c_str());
                    ImGui::BeginDisabled(native_solver_busy_.load() || cfd_fea_cache.cfd_running);
                    if (ImGui::Button("Replay Saved Timed Flow")) replay_conformal_transient_flow(it->study_id);
                    ImGui::EndDisabled();
                    ImGui::PopID();
                }
                ImGui::Text("Field at publication %s",
                                    it->field_available ? "available" : "unconfirmed");
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip("Engineering input %s\\nPhysical acceptance unverified",
                                      it->engineering_input_sha256.c_str());
                }
            }
        }
        ImGui::PopTextWrapPos();
    }
    ImGui::Spacing();
    if (ImGui::CollapsingHeader(compact ? "Evidence###Virtual vs Real Evidence" : "Virtual vs Real Evidence",
                               ImGuiTreeNodeFlags_DefaultOpen)) {
        ImGui::PushTextWrapPos(0.0f);
        const ImVec4 badge_col = (evidence.validation_status == "FAIL")
                                     ? ImVec4(0.82f, 0.16f, 0.16f, 1.0f)
                                     : ((evidence.validation_status == "UNVALIDATED_CUSTOM" || evidence.validation_status == "OUT_OF_ENVELOPE")
                                            ? ImVec4(0.75f, 0.45f, 0.08f, 1.0f)
                                            : ImVec4(0.10f, 0.42f, 0.80f, 1.0f));
        ImGui::TextColored(badge_col, "Overall Evidence Status: %s", evidence.validation_status.c_str());
        char ready_buf[72];
        if (evidence.monte_carlo_trials > 0) {
            const double fraction = static_cast<double>(evidence.monte_carlo_passed) / evidence.monte_carlo_trials;
            std::snprintf(ready_buf, sizeof(ready_buf), "Sampled Margin Check (%d/%d): %.1f%%",
                          evidence.monte_carlo_passed, evidence.monte_carlo_trials, 100.0 * fraction);
            ImGui::TextUnformatted(ready_buf);
            ImGui::ProgressBar(static_cast<float>(fraction), ImVec2(-1.0f, ImGui::GetFrameHeight()), "");
        } else {
            ImGui::TextDisabled("Sampled margin check not run");
        }
        ImGui::TextDisabled("Live estimate. Use Twin Comparison for a measured match.");
        ImGui::TextWrapped("%s", evidence.status_detail.c_str());
        ImGui::PopTextWrapPos();
        if (ImGui::Button(compact ? "Boundary Search###Run Boundary Search (Modes 1-5)" :
                                  "Run Boundary Search (Modes 1-5)")) {
            show_boundary_search_window = true;
            boundary_dirty = true;
        }
    }
    ImGui::End();
}

void AppWorkbench::draw_source_comparison() {
    constexpr auto title = "Twin comparison - measured altitude";
    if (open_comparison_) {
        open_comparison_ = false;
        measurement_path_.front() = '\0';
        ImGui::OpenPopup(title);
    }
    if (!ImGui::BeginPopupModal(title, nullptr, ImGuiWindowFlags_AlwaysAutoResize)) return;
    const auto &hash = doc_meta.engineering_input_sha256;
    if (!evidence.has_trajectory || evidence.flight_termination != "COMPLETED" ||
        hash.empty() || evidence.flight_input_sha256 != hash) {
        ImGui::TextUnformatted("UNVALIDATED. No current completed flight to compare.");
        ImGui::TextUnformatted("Run a 6-DoF flight for this design, then select a measured altitude record.");
    } else {
        ImGui::TextUnformatted("DEVELOPMENT only. Supply a measured altitude JSON for this flight.");
        ImGui::TextUnformatted("Use local Z up in meters and elapsed seconds from the flight start.");
        ImGui::Text("Engineering input SHA-256  %.12s...", hash.c_str());
        ImGui::SameLine();
        if (ImGui::SmallButton("Copy hash")) ImGui::SetClipboardText(hash.c_str());
        ImGui::SetNextItemWidth(420.0f);
        ImGui::InputText("JSON path", measurement_path_.data(), measurement_path_.size());
#ifdef _WIN32
        ImGui::SameLine();
        if (ImGui::Button("Browse...")) {
            const auto path = native_open_file_dialog("Measured altitude", "json");
            if (!path.empty() && path.size() < measurement_path_.size())
                std::copy_n(path.c_str(), path.size() + 1, measurement_path_.data());
        }
#endif
        ImGui::BeginDisabled(ipc_->is_busy() || !measurement_path_.front());
        if (ImGui::Button("Compare altitude")) {
            const std::string_view utf8(measurement_path_.data());
            const std::filesystem::path path(std::u8string(utf8.begin(), utf8.end()));
            std::error_code ec;
            const auto size = std::filesystem::file_size(path, ec);
            if (ec || size == 0 || size > 4 * 1024 * 1024) {
                export_banner = "UNVALIDATED. Select a readable measurement JSON up to 4 MiB.";
            } else {
                std::ifstream file(path, std::ios::binary);
                std::string bytes(static_cast<std::size_t>(size), '\0');
                if (!file.read(bytes.data(), static_cast<std::streamsize>(size)) || file.peek() != EOF) bytes.clear();
                const auto request = WorkerIPC::build_compare_payload_json(evidence, hash, bytes);
                if (request.empty()) export_banner = "UNVALIDATED. Check the measurement format and flight identity.";
                else if (!ipc_->launch_python_command("compare-source", request)) export_banner = "Could not start comparison.";
                else export_banner.clear();
            }
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
    }
    if (ImGui::Button("Close")) ImGui::CloseCurrentPopup();
    ImGui::EndPopup();
}

void AppWorkbench::draw_modals() {
    draw_source_comparison();
    if (show_new_project_modal) {
        ImGui::OpenPopup("New Project & Template Picker");
        show_new_project_modal = false;
    }
    if (ImGui::BeginPopupModal("New Project & Template Picker", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::Text("Select starting configuration for your Aerodynamics Lab project:");
        ImGui::Separator();
        const struct { const char *name; const char *desc; VehicleFamily fam; } cards[] = {
            {"Quadcopter Multirotor",   "Parametric X-frame arms, BEMT rotors & 2-RC battery", VehicleFamily::Multirotor},
            {"Fixed-Wing Aircraft",     "NACA wing loft, Prandtl LLT & tail surfaces",       VehicleFamily::FixedWing},
            {"Tiltrotor VTOL",          "Twin/quad tilting ducts with hover-to-cruise",      VehicleFamily::VTOL},
            {"Transonic Swept Jet",     "Turbofan / afterburner wave-drag & Mach envelope",  VehicleFamily::Jet},
            {"Blank / Custom OCCT Part","Parametric & freeform B-Rep part designer studio",  VehicleFamily::CustomPart},
        };
        for (int i = 0; i < 5; ++i) {
            ImGui::PushID(i);
            if (ImGui::Button(cards[i].name, ImVec2(220.0f, 0.0f))) {
                request_new_project(cards[i].fam);
                ImGui::CloseCurrentPopup();
            }
            ImGui::SameLine();
            ImGui::TextDisabled("%s", cards[i].desc);
            ImGui::PopID();
        }
        ImGui::Separator();
        if (ImGui::Button("Cancel", ImVec2(100.0f, 0.0f))) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }

    if (show_unsaved_guard_modal) {
        ImGui::OpenPopup("Unsaved Changes Guard");
        show_unsaved_guard_modal = false;
    }
    if (ImGui::BeginPopupModal("Unsaved Changes Guard", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::Text("Current project has unsaved design or study changes.");
        const bool recovering = pending_lifecycle_action == PendingLifecycleAction::RestoreRecovery;
        if (recovering)
            ImGui::TextDisabled("Saving would replace the recovery snapshot. Cancel to keep your edits.");
        else
            ImGui::TextDisabled("Save before continuing to avoid losing your revision.");
        ImGui::Separator();
        if (!recovering && ImGui::Button("Save & Continue")) {
            bool saved = false;
            if (!doc_meta.active_file_path.empty()) saved = save_project_file(doc_meta.active_file_path);
            else {
                const auto path = native_save_file_dialog("project.v2.json", "JSON Project", "json");
                if (!path.empty()) saved = save_project_file(std::filesystem::path(path));
            }
            if (saved) finish_pending_action();
            else cancel_pending_action();
            ImGui::CloseCurrentPopup();
        }
        if (!recovering) ImGui::SameLine();
        if (ImGui::Button(recovering ? "Discard Changes & Recover" : "Discard Changes")) {
            finish_pending_action();
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel")) {
            cancel_pending_action();
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }

    if (show_graphics_settings_modal) {
        ImGui::OpenPopup("Graphics & Rendering Settings");
        show_graphics_settings_modal = false;
    }
    if (ImGui::BeginPopupModal("Graphics & Rendering Settings", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::Text("Presentation Quality & Scientific Display Controls");
        ImGui::TextDisabled("Guaranteed isolated: Graphics settings never alter analysis geometry or physics.");
        ImGui::Separator();
        if (ImGui::Button("Low Preset")) apply_graphics_preset(GraphicsQualityPreset::Low);
        ImGui::SameLine();
        if (ImGui::Button("Medium Preset")) apply_graphics_preset(GraphicsQualityPreset::Medium);
        ImGui::SameLine();
        if (ImGui::Button("High Preset")) apply_graphics_preset(GraphicsQualityPreset::High);

        bool gmod = false;
        const int msaa_opts[3] = {0, 2, 4};
        const char *msaa_names[3] = {"Off (0x)", "2x MSAA", "4x MSAA"};
        int cur_msaa = (graphics.msaa_samples >= 4) ? 2 : (graphics.msaa_samples >= 2 ? 1 : 0);
        if (ImGui::Combo("Antialiasing", &cur_msaa, msaa_names, 3)) {
            graphics.msaa_samples = msaa_opts[cur_msaa];
            graphics.preset = GraphicsQualityPreset::Custom;
        }
        if (viewport_) {
            ImGui::TextDisabled("Driver active MSAA: %dx | SSAO active: %s",
                                viewport_->actual_msaa_samples(),
                                viewport_->ssao_active() ? "Yes" : "No");
        }
        if (ImGui::Checkbox("Screen-Space Ambient Occlusion (SSAO)", &graphics.enable_ssao)) gmod = true;
        if (graphics.enable_ssao) {
            ImGui::SliderFloat("SSAO Radius (m)", &graphics.ssao_radius_m, 0.015f, 0.25f, "%.3f");
            ImGui::SliderFloat("SSAO Strength", &graphics.ssao_strength, 0.1f, 0.9f, "%.2f");
        }
        if (ImGui::Checkbox("Directional PCF Shadows", &graphics.enable_shadows)) gmod = true;
        if (ImGui::Checkbox("Studio Floor Reflections", &graphics.enable_reflections)) gmod = true;
        if (ImGui::Checkbox("Alpha-Blended Transparency", &graphics.enable_transparency)) gmod = true;
        if (ImGui::Checkbox("Section-Cut Cross-Section Hatch Caps", &graphics.enable_section_caps)) gmod = true;
        ImGui::Checkbox("Perspective Projection (Off = Orthographic)", &graphics.perspective_projection);
        if (ImGui::SliderFloat("Visual Tessellation Scale (Display Only)", &graphics.visual_tessellation_scale, 0.5f, 2.0f, "%.2f")) {
            graphics.preset = GraphicsQualityPreset::Custom;
            rebuild_geometry();
        }
        if (gmod) graphics.preset = GraphicsQualityPreset::Custom;
        ImGui::Separator();
        if (ImGui::Button("Close", ImVec2(110.0f, 0.0f))) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }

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
        ImGui::BeginDisabled(params.family == VehicleFamily::CustomPart);
        if (ImGui::Button("Run Twin % Source Comparison")) {
            open_comparison_ = true;
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndDisabled();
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
    if (ImGui::IsPopupOpen("CAD Part Build Worker")) {
        const float width = std::min(480.0f, ImGui::GetMainViewport()->WorkSize.x * 0.9f);
        ImGui::SetNextWindowSize(ImVec2(width, 0.0f));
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
        ImGui::Text("Capabilities: Parametric & OCCT CAD, Live 3D Section Cut, C3D8 FEA, Fluid-Mesh CFD, 6-DoF RK4");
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
            params.intake_area_m2 = 0.0012f; params.jet_throttle_pct = 104.0f; params.motor_cooling_grade = 0; params.oat_c = 42.0f;
            rebuild_geometry(); ImGui::CloseCurrentPopup();
        }
        if (ImGui::Button("2. Jet Supersonic Wave Drag & Mach Cone (M~1.42)")) {
            switch_family(VehicleFamily::Jet);
            apply_powertrain_preset(5); params.airspeed_m_s = 485.0f; params.jet_throttle_pct = 100.0f;
            rebuild_geometry(); ImGui::CloseCurrentPopup();
        }
        if (ImGui::Button("3. Cargo Slung-Load Over-Blowback & Overload")) {
            switch_family(VehicleFamily::CargoUAV);
            params.cargo_mass_kg = 7.5f; params.airspeed_m_s = 25.0f;
            rebuild_geometry(); ImGui::CloseCurrentPopup();
        }
        if (ImGui::Button("4. Flying Wing Low-Sweep Pitch Tumble")) {
            switch_family(VehicleFamily::FlyingWing);
            params.sweep_deg = 6.0f;
            rebuild_geometry(); ImGui::CloseCurrentPopup();
        }
        if (ImGui::Button("5. Tailsitter Transition Stall")) {
            switch_family(VehicleFamily::Tailsitter);
            params.rotor_rpm = 1900.0f; params.airspeed_m_s = 2.0f;
            rebuild_geometry(); ImGui::CloseCurrentPopup();
        }
        if (ImGui::Button("6. Multirotor Tip Clash + M2 Bolt Shear + 22AWG Burn")) {
            switch_family(VehicleFamily::Multirotor);
            params.arm_length_m = 0.14f; params.prop_diameter_m = 0.50f; params.screw_size_idx = 0; params.wire_awg = 22;
            rebuild_geometry(); ImGui::CloseCurrentPopup();
        }
        if (ImGui::Button("7. Seaplane Choppy-Water Hump Lock")) {
            switch_family(VehicleFamily::Seaplane);
            params.rotor_rpm = 1800.0f; params.water_chop_m = 0.18f;
            rebuild_geometry(); ImGui::CloseCurrentPopup();
        }
        if (ImGui::Button("8. Helicopter Vortex Ring State (VRS Descent)")) {
            switch_family(VehicleFamily::Helicopter);
            params.rotor_rpm = 1450.0f; params.airspeed_m_s = 1.2f; params.heli_descent_m_s = -2.1f;
            rebuild_geometry(); ImGui::CloseCurrentPopup();
        }
        if (ImGui::Button("9. X-15A-2 Mach 6.7 Skin Thermal Burn (>1100C)")) {
            switch_family(VehicleFamily::Jet);
            apply_powertrain_preset(5); params.jet_ramjet = true;
            params.altitude_asl_m = 31120.0f; params.airspeed_m_s = 2020.0f; params.jet_throttle_pct = 100.0f;
            rebuild_geometry(); ImGui::CloseCurrentPopup();
        }
        if (ImGui::Button("10. Rocket Launch Pad Underweight / Wind-Shear Abort")) {
            switch_family(VehicleFamily::RocketSpacecraft);
            params.rocket_thrust_kn = 180.0f; params.wind_x_m_s = 22.0f; params.turbulence_pct = 45.0f;
            rebuild_geometry(); ImGui::CloseCurrentPopup();
        }
        if (ImGui::Button("Close")) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }

    const ImGuiIO &io = ImGui::GetIO();
    if (!io.WantTextInput && !ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopup)) {
        if (io.KeyMods == ImGuiMod_Ctrl && ImGui::IsKeyPressed(ImGuiKey_N, false)) {
            show_new_project_modal = true;
        }
        if (io.KeyMods == ImGuiMod_Ctrl && ImGui::IsKeyPressed(ImGuiKey_O, false)) {
            request_open_project_dialog();
        }
        if (io.KeyMods == ImGuiMod_Ctrl && ImGui::IsKeyPressed(ImGuiKey_S, false)) {
            if (!doc_meta.active_file_path.empty()) {
                save_project_file_detailed(doc_meta.active_file_path);
            } else {
                const auto path = native_save_file_dialog("project.v2.json", "JSON Project", "json");
                if (!path.empty()) save_project_file_detailed(std::filesystem::path(path));
            }
        }
        if ((io.KeyMods == ImGuiMod_Ctrl && ImGui::IsKeyPressed(ImGuiKey_K, false)) ||
            (!io.KeyMods && ImGui::IsKeyPressed(ImGuiKey_F5, false))) {
            show_command_palette = true;
        }
        // A modified function key belongs to the OS or to a different chord.
        // In particular, Alt+F4 must never append a study during shutdown.
        auto match_fkey = [&](const std::string &binding) {
            for (int i = ImGuiKey_F2; i <= ImGuiKey_F8; ++i) {
                const auto key = static_cast<ImGuiKey>(i);
                if (ImGui::IsKeyPressed(key, false) &&
                    FunctionKeys::matches(binding, ImGui::GetKeyName(key), io.KeyMods)) return true;
            }
            return false;
        };
        if (match_fkey(keys.cut)) {
            section_cut.enabled = !section_cut.enabled;
            if (section_cut.enabled) recenter_section_cut();
        }
        if (match_fkey(keys.zebra)) {
            shading_mode = (shading_mode == ShadingMode::ZebraStripes) ? ShadingMode::ShadedEdges : ShadingMode::ZebraStripes;
            rebuild_geometry();
        }
        if (match_fkey(keys.flow)) run_viscous_3d_cfd_cpp();
        if (match_fkey(keys.structural)) run_nonlinear_fea_cpp();
    }

    if (show_command_palette) {
        ImGui::OpenPopup("Command Palette & Keymap");
        show_command_palette = false;
    }
    if (ImGui::BeginPopupModal("Command Palette & Keymap", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::InputTextWithHint("##cmd_search", "Search command (CFD, FEA, Measure, Fit, Graphics, Zebra, V&V, Cut)...",
                                 palette_query, sizeof(palette_query));
        ImGui::Separator();
        std::string q_low = palette_query;
        for (char &ch : q_low) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        auto match_cmd = [&](const char *lbl) -> bool {
            if (q_low.empty()) return true;
            std::string l_low = lbl;
            for (char &ch : l_low) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
            return l_low.find(q_low) != std::string::npos;
        };
        if (match_cmd("New Project (Templates)") && ImGui::Selectable("New Project (Templates)...")) {
            show_new_project_modal = true;
            ImGui::CloseCurrentPopup();
        }
        if (match_cmd("Solve 3D Viscous Navier-Stokes CFD") && ImGui::Selectable("Solve 3D Viscous Navier-Stokes CFD")) {
            run_viscous_3d_cfd_cpp();
            ImGui::CloseCurrentPopup();
        }
        if (match_cmd("Run Nonlinear Composite & Impact FEA") && ImGui::Selectable("Run Nonlinear Composite & Impact FEA")) {
            run_nonlinear_fea_cpp();
            ImGui::CloseCurrentPopup();
        }
        if (match_cmd("Run Conformal 3D Coupled CFD/FEA") && ImGui::Selectable("Run Conformal 3D Coupled CFD/FEA")) {
            run_conformal_3d_arbitrary_solve_cpp();
            ImGui::CloseCurrentPopup();
        }
        if (match_cmd("Fit Selection or Scene (F)") && ImGui::Selectable("Fit Selection or Scene (F)")) {
            fit_camera_to_selection_or_scene(selected_part_idx >= 0);
            ImGui::CloseCurrentPopup();
        }
        if (match_cmd("Measure 3D Distance & Angle (M)") && ImGui::Selectable("Measure 3D Distance & Angle (M)")) {
            set_measure_active(!measure_ui.active);
            ImGui::CloseCurrentPopup();
        }
        if (match_cmd("Graphics & Rendering Settings") && ImGui::Selectable("Graphics & Rendering Settings")) {
            show_graphics_settings_modal = true;
            ImGui::CloseCurrentPopup();
        }
        if (match_cmd("Reset Docking Layout") && ImGui::Selectable("Reset Docking Layout")) {
            reset_dock_layout_requested = true;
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
        ImGui::TextDisabled("Choosing an assigned key swaps the two shortcuts.");
        auto bind = [&](const char *label, std::string &binding) {
            if (ImGui::BeginCombo(label, binding.c_str())) {
                for (const auto *choice : FunctionKeys::allowed) {
                    if (ImGui::Selectable(choice, binding == choice)) keys.rebind(binding, choice);
                }
                ImGui::EndCombo();
            }
        };
        bind("Cut View Key", keys.cut);
        bind("Zebra Key", keys.zebra);
        bind("Viscous CFD Key", keys.flow);
        bind("Nonlinear FEA Key", keys.structural);
        if (ImGui::Button("Save Keymap")) {
            export_banner = save_keymap() ? "Saved custom keybindings -> " + kpath
                                          : "Keymap save failed. Shortcut changes are in memory only.";
        }
        ImGui::SameLine();
        if (ImGui::Button("Close")) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
}

void AppWorkbench::draw_rc_hud() {
    const ImGuiViewport *vp = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(ImVec2(vp->WorkPos.x + vp->WorkSize.x * 0.24f, vp->WorkPos.y + vp->WorkSize.y - 252.0f), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(410.0f, 248.0f), ImGuiCond_FirstUseEver);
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
        auto *storage = ImGui::GetStateStorage();
        const auto saved = ImGui::GetID(id);
        if (ImGui::IsItemActivated()) storage->SetBool(saved, false);
        if ((ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Left)) ||
            (ImGui::IsItemDeactivated() && released_drag(ImGuiMouseButton_Left))) {
            const ImVec2 mp = ImGui::GetIO().MousePos;
            const float x = std::clamp((mp.x - ctr.x) / (pad_sz.x * 0.42f), -1.0f, 1.0f);
            const float dy = std::clamp((mp.y - ctr.y) / (pad_sz.y * 0.42f), -1.0f, 1.0f);
            const float y = y_unipolar ? 0.5f * (1.0f - dy) : -dy;
            mod = ax_x != x || ax_y != y;
            if (mod && !storage->GetBool(saved)) {
                push_undo_snapshot();
                storage->SetBool(saved, true);
            }
            ax_x = x;
            ax_y = y;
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
    if (ImGui::SmallButton("Center Sticks") &&
        (params.rc_yaw != 0.0f || params.rc_pitch != 0.0f || params.rc_roll != 0.0f)) {
        push_undo_snapshot();
        params.rc_yaw = 0.0f; params.rc_pitch = 0.0f; params.rc_roll = 0.0f;
        rebuild_geometry();
    }
    if (params.family == VehicleFamily::CargoUAV) {
        ImGui::SameLine();
        if (ImGui::SmallButton(params.payload_released ? "Re-Hook Cargo" : "Drop Cargo")) {
            push_undo_snapshot();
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
