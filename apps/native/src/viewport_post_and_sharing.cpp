#include "viewport_post_and_sharing.hpp"
#include "pro_panels_ui.hpp"
#include "app_workbench.hpp"
#include "cad_mesh_builder.hpp"
#include "lab/industrial_extensions.hpp"
#include "lab/ecosystem_bridges.hpp"
#include "lab/fea_enterprise_pro.hpp"
#include "lab/peer_bundle.hpp"
#include "lab/engineering_document.hpp"

#include <imgui.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <numbers>
#include <sstream>

namespace aerolab {

static void populate_scene_from_brep(const lab::BrepBody &b, GeneratedCADScene &dst_scene, ViewportGL *vp) {
    dst_scene.vertices.clear();
    dst_scene.vertices.reserve(b.verts.size());
    for (const auto &v : b.verts) {
        dst_scene.vertices.push_back({v[0], v[1], v[2], 0.0f, 0.0f, 0.0f, 0.72f, 0.78f, 0.86f, 0.0f});
    }
    dst_scene.indices = b.indices;
    dst_scene.tri_face_ids = b.tri_face_ids;
    for (std::size_t t = 0; t + 2 < dst_scene.indices.size(); t += 3) {
        const std::uint32_t i0 = dst_scene.indices[t + 0];
        const std::uint32_t i1 = dst_scene.indices[t + 1];
        const std::uint32_t i2 = dst_scene.indices[t + 2];
        if (i0 >= dst_scene.vertices.size() || i1 >= dst_scene.vertices.size() || i2 >= dst_scene.vertices.size()) continue;
        const auto &a = dst_scene.vertices[i0], &vb = dst_scene.vertices[i1], &c = dst_scene.vertices[i2];
        const float ux = vb.px - a.px, uy = vb.py - a.py, uz = vb.pz - a.pz;
        const float wx = c.px - a.px, wy = c.py - a.py, wz = c.pz - a.pz;
        const float nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx;
        for (std::uint32_t idx : {i0, i1, i2}) {
            dst_scene.vertices[idx].nx += nx;
            dst_scene.vertices[idx].ny += ny;
            dst_scene.vertices[idx].nz += nz;
        }
    }
    for (auto &vx : dst_scene.vertices) {
        const float nlen = std::sqrt(vx.nx * vx.nx + vx.ny * vx.ny + vx.nz * vx.nz);
        if (nlen > 1e-8f) {
            vx.nx /= nlen;
            vx.ny /= nlen;
            vx.nz /= nlen;
        } else {
            vx.nz = 1.0f;
        }
    }
    if (vp) vp->upload_scene(dst_scene);
}

namespace {
constexpr float kPi = 3.14159265f;

std::array<float, 2> project_point_vp(
    const Mat4 &vp,
    const std::array<float, 3> &p,
    float vx,
    float vy,
    float vw,
    float vh) {
    const float clip_x = vp.m[0] * p[0] + vp.m[4] * p[1] + vp.m[8] * p[2] + vp.m[12];
    const float clip_y = vp.m[1] * p[0] + vp.m[5] * p[1] + vp.m[9] * p[2] + vp.m[13];
    const float clip_w = std::max(1e-4f, vp.m[3] * p[0] + vp.m[7] * p[1] + vp.m[11] * p[2] + vp.m[15]);
    const float ndc_x = clip_x / clip_w;
    const float ndc_y = clip_y / clip_w;
    return {vx + 0.5f * (ndc_x + 1.0f) * vw, vy + 0.5f * (1.0f - ndc_y) * vh};
}

float point_seg_dist2(float px, float py, float ax, float ay, float bx, float by) {
    const float abx = bx - ax, aby = by - ay;
    const float len2 = abx * abx + aby * aby;
    if (len2 < 1e-6f) return (px - ax) * (px - ax) + (py - ay) * (py - ay);
    const float t = std::clamp(((px - ax) * abx + (py - ay) * aby) / len2, 0.0f, 1.0f);
    const float cx = ax + t * abx, cy = ay + t * aby;
    return (px - cx) * (px - cx) + (py - cy) * (py - cy);
}

void emit_marching_tet(
    const std::array<std::array<float, 3>, 4> &pts,
    const std::array<float, 4> &vals,
    float iso_val,
    float cr,
    float cg,
    float cb,
    std::vector<MeshVertex> &verts,
    std::vector<std::uint32_t> &indices) {
    int mask = 0;
    for (int i = 0; i < 4; ++i) if (vals[i] < iso_val) mask |= (1 << i);
    if (mask == 0 || mask == 15) return;

    auto interp = [&](int a, int b) -> MeshVertex {
        const float denom = vals[b] - vals[a];
        const float t = (std::abs(denom) > 1e-6f) ? std::clamp((iso_val - vals[a]) / denom, 0.0f, 1.0f) : 0.5f;
        MeshVertex mv{};
        mv.px = pts[a][0] + t * (pts[b][0] - pts[a][0]);
        mv.py = pts[a][1] + t * (pts[b][1] - pts[a][1]);
        mv.pz = pts[a][2] + t * (pts[b][2] - pts[a][2]);
        mv.r = cr; mv.g = cg; mv.b = cb; mv.cp = iso_val;
        return mv;
    };
    auto push_tri = [&](MeshVertex v0, MeshVertex v1, MeshVertex v2) {
        const float ux = v1.px - v0.px, uy = v1.py - v0.py, uz = v1.pz - v0.pz;
        const float vx = v2.px - v0.px, vy = v2.py - v0.py, vz = v2.pz - v0.pz;
        float nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
        const float nl = std::max(1e-5f, std::sqrt(nx * nx + ny * ny + nz * nz));
        nx /= nl; ny /= nl; nz /= nl;
        v0.nx = v1.nx = v2.nx = nx;
        v0.ny = v1.ny = v2.ny = ny;
        v0.nz = v1.nz = v2.nz = nz;
        const std::uint32_t base = static_cast<std::uint32_t>(verts.size());
        verts.push_back(v0); verts.push_back(v1); verts.push_back(v2);
        indices.insert(indices.end(), {base, base + 1, base + 2});
    };

    std::vector<int> ins, outs;
    for (int i = 0; i < 4; ++i) {
        if (mask & (1 << i)) ins.push_back(i);
        else outs.push_back(i);
    }
    if (ins.size() == 1 || outs.size() == 1) {
        const int solo = (ins.size() == 1) ? ins[0] : outs[0];
        const auto &others = (ins.size() == 1) ? outs : ins;
        push_tri(interp(solo, others[0]), interp(solo, others[1]), interp(solo, others[2]));
    } else {
        const auto p00 = interp(ins[0], outs[0]);
        const auto p01 = interp(ins[0], outs[1]);
        const auto p10 = interp(ins[1], outs[0]);
        const auto p11 = interp(ins[1], outs[1]);
        push_tri(p00, p01, p11);
        push_tri(p00, p11, p10);
    }
}

} // namespace

int pick_gizmo_axis_under_cursor(
    const CameraOrbitState &cam,
    ViewportLayout layout,
    int vp_w,
    int vp_h,
    float mouse_x,
    float mouse_y,
    const std::array<float, 3> &gizmo_anchor,
    float arm_len_m) {
    if (vp_w <= 10 || vp_h <= 10) return -1;
    const float yaw = cam.yaw_deg * kPi / 180.0f;
    const float pitch = std::clamp(cam.pitch_deg, -85.0f, 85.0f) * kPi / 180.0f;
    const std::array<float, 3> eye{
        cam.target_m[0] + cam.distance_m * std::cos(pitch) * std::cos(yaw),
        cam.target_m[1] + cam.distance_m * std::cos(pitch) * std::sin(yaw),
        cam.target_m[2] + cam.distance_m * std::sin(pitch),
    };
    const float sub_w = (layout == ViewportLayout::Single3D) ? static_cast<float>(vp_w) : 0.5f * static_cast<float>(vp_w);
    const float sub_h = (layout == ViewportLayout::Single3D) ? static_cast<float>(vp_h) : 0.5f * static_cast<float>(vp_h);
    const float sub_x = (layout == ViewportLayout::Single3D) ? 0.0f : sub_w;
    const float sub_y = (layout == ViewportLayout::Single3D) ? 0.0f : sub_h;

    const Mat4 proj = mat4_perspective(42.0f * kPi / 180.0f, sub_w / std::max(1.0f, sub_h), 0.04f, 80.0f);
    const Mat4 vp = mat4_mul(proj, mat4_look_at(eye, cam.target_m, {0.0f, 0.0f, 1.0f}));
    const auto o2d = project_point_vp(vp, gizmo_anchor, sub_x, sub_y, sub_w, sub_h);

    int best_ax = -1;
    float best_d2 = 225.0f; // 15 px threshold
    for (int ax = 0; ax < 3; ++ax) {
        std::array<float, 3> tip = gizmo_anchor;
        tip[ax] += arm_len_m;
        const auto t2d = project_point_vp(vp, tip, sub_x, sub_y, sub_w, sub_h);
        const float d2 = point_seg_dist2(mouse_x, mouse_y, o2d[0], o2d[1], t2d[0], t2d[1]);
        if (d2 < best_d2) {
            best_d2 = d2;
            best_ax = ax;
        }
    }
    return best_ax;
}

void build_volume_marching_tets_isosurface(
    const GeneratedCADScene &scene,
    const AircraftDesignParams &params,
    EmbeddedCfdFeaCache &cache,
    ViewportGL *viewport) {
    cache.isosurface_verts.clear();
    cache.isosurface_indices.clear();

    const float thr = params.iso_threshold;
    const float span_col = std::max(0.05f, params.scalar_range_max - params.scalar_range_min);
    const float tnorm = std::clamp((thr - params.scalar_range_min) / span_col, 0.0f, 1.0f);
    const float cr = std::clamp(1.6f * tnorm, 0.1f, 0.95f);
    const float cg = std::clamp(1.0f - std::abs(tnorm - 0.5f) * 1.6f, 0.15f, 0.92f);
    const float cb = std::clamp(1.6f * (1.0f - tnorm), 0.1f, 0.95f);

    const bool current = params.show_isosurface && cache.has_field && std::isfinite(thr) &&
                         cache.design_rev_hash == compute_design_revision_hash(params);
    if (current && cache.has_viscous_3d) {
        const auto iso = lab::extract_cfd_isosurface_marching_tets(cache.viscous_res, 1, thr);
        for (std::size_t i = 0; i < iso.verts.size(); ++i) {
            const auto &p = iso.verts[i];
            const auto &n = iso.normals[i];
            cache.isosurface_verts.push_back({p[0], p[1], p[2], n[0], n[1], n[2], cr, cg, cb, thr});
        }
        cache.isosurface_indices = iso.indices;
    } else if (current && cache.last_cfd_mesh.valid && cache.last_unstruct_rans.valid &&
               !cache.last_unstruct_rans.nonfinite_detected && params.airspeed_m_s >= 1.0f &&
               cache.last_unstruct_rans.cell_p_pa.size() == cache.last_cfd_mesh.cells.size()) {
        const auto &mesh = cache.last_cfd_mesh;
        const auto &rans = cache.last_unstruct_rans;
        const std::size_t nn = mesh.nodes_m.size();
        // Use the conformal study's freestream pressure and Mach definition, q = gamma p M² / 2.
        const double p_inf = lab::UnstructuredCompRansConfig{}.static_pressure_pa;
        const double temp = std::max(180.0, 273.15 + static_cast<double>(params.oat_c));
        const double mach = params.airspeed_m_s / std::sqrt(1.4 * 287.052874 * temp);
        const double q_dyn = 0.7 * p_inf * mach * mach;
        std::vector<float> node_cp(nn, 0.0f);
        std::vector<int> node_cnt(nn, 0);
        for (std::size_t ci = 0; ci < mesh.cells.size(); ++ci) {
            const float cp_c = static_cast<float>((rans.cell_p_pa[ci] - p_inf) / q_dyn);
            for (auto nid : mesh.cells[ci].node_indices) {
                if (nid < nn) {
                    node_cp[nid] += cp_c;
                    ++node_cnt[nid];
                }
            }
        }
        for (std::size_t i = 0; i < nn; ++i) {
            if (node_cnt[i] > 0) node_cp[i] /= static_cast<float>(node_cnt[i]);
        }

        for (const auto &c : mesh.cells) {
            if (std::any_of(c.node_indices.begin(), c.node_indices.end(),
                            [&](auto id) { return id >= nn || !std::isfinite(node_cp[id]); })) continue;
            if (c.node_indices.size() == 8) {
                const std::uint32_t h[8]{
                    c.node_indices[0], c.node_indices[1], c.node_indices[2], c.node_indices[3],
                    c.node_indices[4], c.node_indices[5], c.node_indices[6], c.node_indices[7],
                };
                const int tets[5][4]{
                    {0, 1, 3, 4}, {1, 2, 3, 6}, {1, 4, 5, 6}, {3, 4, 6, 7}, {1, 3, 4, 6},
                };
                for (const auto &t : tets) {
                    emit_marching_tet(
                        {mesh.nodes_m[h[t[0]]], mesh.nodes_m[h[t[1]]], mesh.nodes_m[h[t[2]]], mesh.nodes_m[h[t[3]]]},
                        {node_cp[h[t[0]]], node_cp[h[t[1]]], node_cp[h[t[2]]], node_cp[h[t[3]]]},
                        thr, cr, cg, cb, cache.isosurface_verts, cache.isosurface_indices);
                }
            } else if (c.node_indices.size() == 6) {
                const std::uint32_t p[6]{c.node_indices[0], c.node_indices[1], c.node_indices[2], c.node_indices[3], c.node_indices[4], c.node_indices[5]};
                const int ptets[3][4]{{0, 1, 2, 3}, {1, 2, 3, 4}, {2, 3, 4, 5}};
                for (const auto &t : ptets) {
                    emit_marching_tet(
                        {mesh.nodes_m[p[t[0]]], mesh.nodes_m[p[t[1]]], mesh.nodes_m[p[t[2]]], mesh.nodes_m[p[t[3]]]},
                        {node_cp[p[t[0]]], node_cp[p[t[1]]], node_cp[p[t[2]]], node_cp[p[t[3]]]},
                        thr, cr, cg, cb, cache.isosurface_verts, cache.isosurface_indices);
                }
            }
        }
    }

    if (viewport) viewport->upload_isosurface(cache.isosurface_verts, cache.isosurface_indices);
}

void draw_interactive_xy_chart(
    const char *id,
    const char *x_lbl,
    const char *y_lbl,
    const std::vector<float> &xs,
    const std::vector<float> &y1,
    const std::vector<float> &y2,
    const char *s1_name,
    const char *s2_name,
    float height_px) {
    if (xs.empty() || y1.empty()) return;
    static std::map<std::string, float> zoom_map;
    float &zoom = zoom_map[id];
    if (zoom <= 0.1f) zoom = 1.0f;

    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float w = std::max(180.0f, avail.x);
    const ImVec2 org = ImGui::GetCursorScreenPos();
    const ImVec2 sz(w, height_px);
    ImDrawList *dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(org, ImVec2(org.x + sz.x, org.y + sz.y), IM_COL32(248, 250, 252, 255), 4.0f);
    dl->AddRect(org, ImVec2(org.x + sz.x, org.y + sz.y), IM_COL32(203, 213, 225, 255), 4.0f);

    const float pad_l = 42.0f, pad_r = 12.0f, pad_t = 18.0f, pad_b = 22.0f;
    const float pw = std::max(40.0f, sz.x - pad_l - pad_r);
    const float ph = std::max(30.0f, sz.y - pad_t - pad_b);
    const ImVec2 p0(org.x + pad_l, org.y + pad_t);
    const ImVec2 p1(p0.x + pw, p0.y + ph);

    float xmin = *std::min_element(xs.begin(), xs.end());
    float xmax = *std::max_element(xs.begin(), xs.end());
    float ymin = *std::min_element(y1.begin(), y1.end());
    float ymax = *std::max_element(y1.begin(), y1.end());
    if (!y2.empty()) {
        ymin = std::min(ymin, *std::min_element(y2.begin(), y2.end()));
        ymax = std::max(ymax, *std::max_element(y2.begin(), y2.end()));
    }
    if (xmax - xmin < 1e-4f) { xmin -= 1.0f; xmax += 1.0f; }
    if (ymax - ymin < 1e-4f) { ymin -= 0.5f; ymax += 0.5f; }
    const float xmid = 0.5f * (xmin + xmax), ymid = 0.5f * (ymin + ymax);
    const float hx = 0.55f * (xmax - xmin) / zoom, hy = 0.58f * (ymax - ymin) / zoom;
    xmin = xmid - hx; xmax = xmid + hx; ymin = ymid - hy; ymax = ymid + hy;

    for (int g = 0; g <= 4; ++g) {
        const float f = static_cast<float>(g) / 4.0f;
        const float gx = p0.x + f * pw;
        const float gy = p1.y - f * ph;
        dl->AddLine(ImVec2(gx, p0.y), ImVec2(gx, p1.y), IM_COL32(226, 232, 240, 255));
        dl->AddLine(ImVec2(p0.x, gy), ImVec2(p1.x, gy), IM_COL32(226, 232, 240, 255));
        char ybuf[16]; std::snprintf(ybuf, sizeof(ybuf), "%.2f", ymin + f * (ymax - ymin));
        dl->AddText(ImVec2(org.x + 4.0f, gy - 6.0f), IM_COL32(71, 85, 105, 255), ybuf);
        if (g % 2 == 0) {
            char xbuf[16]; std::snprintf(xbuf, sizeof(xbuf), "%.1f", xmin + f * (xmax - xmin));
            dl->AddText(ImVec2(gx - 12.0f, p1.y + 3.0f), IM_COL32(71, 85, 105, 255), xbuf);
        }
    }
    auto map_pt = [&](float xv, float yv) -> ImVec2 {
        const float tx = std::clamp((xv - xmin) / (xmax - xmin), 0.0f, 1.0f);
        const float ty = std::clamp((yv - ymin) / (ymax - ymin), 0.0f, 1.0f);
        return ImVec2(p0.x + tx * pw, p1.y - ty * ph);
    };
    const std::size_t n = std::min(xs.size(), y1.size());
    for (std::size_t i = 0; i + 1 < n; ++i) {
        dl->AddLine(map_pt(xs[i], y1[i]), map_pt(xs[i + 1], y1[i + 1]), IM_COL32(37, 99, 235, 255), 2.2f);
        dl->AddCircleFilled(map_pt(xs[i], y1[i]), 3.0f, IM_COL32(37, 99, 235, 255));
    }
    if (n > 0) dl->AddCircleFilled(map_pt(xs[n - 1], y1[n - 1]), 3.0f, IM_COL32(37, 99, 235, 255));

    const std::size_t n2 = std::min(xs.size(), y2.size());
    for (std::size_t i = 0; i + 1 < n2; ++i) {
        dl->AddLine(map_pt(xs[i], y2[i]), map_pt(xs[i + 1], y2[i + 1]), IM_COL32(220, 38, 38, 255), 2.0f);
    }
    dl->AddText(ImVec2(p0.x + 6.0f, org.y + 2.0f), IM_COL32(15, 23, 42, 255),
                (std::string(y_lbl) + " vs " + x_lbl + "  [" + s1_name + (y2.empty() ? "]" : std::string(" / ") + s2_name + "]")).c_str());

    ImGui::InvisibleButton(id, sz);
    if (ImGui::IsItemHovered()) {
        const ImGuiIO &io = ImGui::GetIO();
        if (io.MouseWheel != 0.0f) {
            zoom = std::clamp(zoom * std::pow(1.12f, io.MouseWheel), 0.5f, 6.0f);
        }
        const float ux = std::clamp((io.MousePos.x - p0.x) / pw, 0.0f, 1.0f);
        const float x_curs = xmin + ux * (xmax - xmin);
        std::size_t best_i = 0;
        float best_d = 1e9f;
        for (std::size_t i = 0; i < n; ++i) {
            const float d = std::abs(xs[i] - x_curs);
            if (d < best_d) { best_d = d; best_i = i; }
        }
        const ImVec2 hp = map_pt(xs[best_i], y1[best_i]);
        dl->AddLine(ImVec2(hp.x, p0.y), ImVec2(hp.x, p1.y), IM_COL32(100, 116, 139, 180));
        dl->AddCircle(hp, 5.5f, IM_COL32(234, 88, 12, 255), 16, 2.0f);
        ImGui::BeginTooltip();
        ImGui::Text("%s=%.2f | %s=%.4f", x_lbl, xs[best_i], s1_name, y1[best_i]);
        if (best_i < n2) ImGui::Text("%s=%.4f", s2_name, y2[best_i]);
        ImGui::TextDisabled("Scroll wheel to zoom (%.1fx)", zoom);
        ImGui::EndTooltip();
    }
}

void draw_live_polar_and_convergence_window(
    AircraftDesignParams &params,
    EmbeddedCfdFeaCache &cache,
    std::atomic<bool> &cfd_cancel_flag,
    std::string &export_banner) {
    if (!params.open_polar_convergence) return;
    ImGui::SetNextWindowSize(ImVec2(580.0f, 540.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Live VLM Polars & CFD Convergence Monitor", &params.open_polar_convergence)) {
        ImGui::End();
        return;
    }

    // Recompute instantaneous <1ms C++20 3D VLM polar
    lab::LiveVlmWingSpec ws;
    ws.wingspan_m = params.wingspan_m;
    ws.root_chord_m = params.root_chord_m;
    ws.tip_chord_m = params.tip_chord_m;
    ws.sweep_deg = params.sweep_deg;
    ws.dihedral_deg = params.dihedral_deg;
    ws.twist_tip_deg = params.twist_tip_deg;
    ws.airspeed_m_s = std::max(0.0f, params.airspeed_m_s);
    ws.temperature_k = std::max(180.0, 273.15 + static_cast<double>(params.oat_c));
    ws.alpha_deg = params.alpha_deg;
    cache.live_vlm_polar = lab::solve_vlm_live_polar(ws);

    const auto &vp = cache.live_vlm_polar;
    ImGui::TextWrapped("Isolated wing screening (unvalidated). Uses wing parameters only.");
    ImGui::TextWrapped("Live VLM (%.2f ms)  CL=%.3f  CD=%.4f  L/D=%.1f  e=%.3f  SM=%.1f%% MAC",
                vp.elapsed_ms, vp.cl, vp.cd_total, vp.cl / std::max(1e-5, vp.cd_total), vp.oswald_e, vp.static_margin_pct);
    ImGui::BeginDisabled(!vp.valid || vp.alpha_sweep_deg.empty());
    if (ImGui::SmallButton("Export Polar CSV")) {
        const auto path = lab::resolve_writable_state_dir({}, "exports") / "vlm_polar.csv";
        std::ostringstream pf;
        pf << "alpha_deg,CL,CD,Cm,scope,physical_validation_status\n";
        for (std::size_t i = 0; i < vp.alpha_sweep_deg.size(); ++i) {
            pf << vp.alpha_sweep_deg[i] << "," << vp.cl_sweep[i] << "," << vp.cd_sweep[i] << "," << vp.cm_sweep[i]
               << ",ISOLATED_WING,UNVALIDATED\n";
        }
        const auto label = path.u8string();
        export_banner = pf && lab::atomic_write_file(path, pf.str()).ok
            ? "Exported isolated wing polar to " + std::string(label.begin(), label.end())
            : "Polar export failed. Check the export directory.";
    }
    ImGui::EndDisabled();
    if (!vp.cl_sweep.empty()) {
        std::vector<float> cd_scaled(vp.cd_sweep.size());
        for (std::size_t i = 0; i < vp.cd_sweep.size(); ++i) cd_scaled[i] = 10.0f * vp.cd_sweep[i];
        draw_interactive_xy_chart("##PolarChart", "Alpha(deg)", "CL / 10*CD",
                                  vp.alpha_sweep_deg, vp.cl_sweep, cd_scaled, "CL", "10*CD", 145.0f);
    }

    ImGui::Separator();
    if (cache.cfd_running) {
        ImGui::ProgressBar(cache.cfd_progress_frac, ImVec2(-110.0f, 0.0f), "LU-SGS Solve");
        ImGui::SameLine();
        if (ImGui::Button("Cancel CFD")) {
            cfd_cancel_flag.store(true);
        }
    } else {
        ImGui::Text("3D RANS Convergence History (%zu iterations)", cache.live_residuals.size());
    }
    if (!cache.live_residuals.empty()) {
        const auto &last_r = cache.live_residuals.back();
        ImGui::TextWrapped("Latest Iter %d: log10(Mass)=%.2f log10(Mom)=%.2f log10(E)=%.2f | CL=%.3f CD=%.4f",
                    last_r.iter, last_r.log10_mass_res, last_r.log10_mom_res, last_r.log10_energy_res,
                    last_r.cl, last_r.cd);
        std::vector<float> iters, r_mass, r_mom;
        for (std::size_t i = 0; i < cache.live_residuals.size(); ++i) {
            iters.push_back(static_cast<float>(cache.live_residuals[i].iter));
            r_mass.push_back(static_cast<float>(cache.live_residuals[i].log10_mass_res));
            r_mom.push_back(static_cast<float>(cache.live_residuals[i].log10_mom_res));
        }
        draw_interactive_xy_chart("##ResChart", "Iter", "log10(Residual)",
                                  iters, r_mass, r_mom, "Mass", "Momentum", 125.0f);
    }
    ImGui::End();
}

namespace {

struct HubPackItem {
    std::string id;
    std::string title;
    std::string author;
    std::string validation_status;
    std::string summary;
    std::string download_url;
};

std::vector<HubPackItem> parse_hub_index_json(const std::string &text) {
    const auto doc = lab::json::parse(text);
    const auto *packs = doc ? doc->find("packs") : nullptr;
    if (!packs || !packs->is_array()) return {};
    std::vector<HubPackItem> items;
    std::set<std::string> seen;
    for (const auto &pack : *packs->as_array()) {
        auto field = [&](const char *key) {
            const auto *v = pack.find(key);
            return v ? v->get_string() : std::string{};
        };
        HubPackItem item{field("id"), field("title"), field("author_handle"),
                         field("validation_status"), field("summary"), field("download_url")};
        constexpr auto allowed = "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-";
        if (item.id.empty() || item.id.size() > 80 || item.id.find_first_not_of(allowed) != std::string::npos ||
            !seen.insert(item.id).second || item.title.empty()) return {};
        items.push_back(std::move(item));
    }
    return items;
}

bool read_wing_seed(const std::string &text, AircraftDesignParams &wing) {
    const auto seed = lab::json::parse(text);
    auto number = [&](const char *key, float &out) {
        const auto *value = seed ? seed->find(key) : nullptr;
        return value && value->try_float(out) && std::isfinite(out);
    };
    wing.family = VehicleFamily::FixedWing;
    return number("wingspan_m", wing.wingspan_m) && wing.wingspan_m > 0 &&
           number("root_chord_m", wing.root_chord_m) && wing.root_chord_m > 0 &&
           number("tip_chord_m", wing.tip_chord_m) && wing.tip_chord_m > 0 &&
           number("sweep_deg", wing.sweep_deg) && std::abs(wing.sweep_deg) < 90;
}

} // namespace

bool AppWorkbench::request_peer_fork(const std::string &path) {
    const auto archive = lab::import_and_verify_aerobundle_file(path);
    if (!archive.valid || !archive.integrity_verified) {
        export_banner = archive.status_message;
        return false;
    }
    auto candidate = std::make_unique<PeerDesign>();
    const auto &files = archive.files;
    if (const auto full = files.find("design/project_full.json"); full != files.end()) {
        std::string error;
        auto &source = candidate->source;
        if (!WorkerIPC::load_document_v2_json(full->second, candidate->design, source,
                                               nullptr, nullptr, nullptr, nullptr, &error)) {
            export_banner = "Cannot load bundled design: " + error;
            return false;
        }
        if (!source.geometry_assets.empty()) {
            export_banner = "Cannot fork a design that requires external geometry assets.";
            return false;
        }
        source.evidence_records.clear();
        source.authoritative_doc.set("evidence_records", lab::json::Array{});
    } else {
        const auto seed = files.find("design/params.json");
        if (seed == files.end() || !read_wing_seed(seed->second, candidate->design)) {
            export_banner = "Bundle has no complete project or valid wing seed.";
            return false;
        }
        candidate->wing_seed = true;
        if (archive.manifest.project_name.empty() || archive.manifest.project_name.size() > 235) {
            export_banner = "Invalid starter project name.";
            return false;
        }
        candidate->design.project_name = archive.manifest.project_name + " (wing geometry only)";
    }
    candidate->digest = archive.bundle_sha256;
    candidate->hashes = archive.manifest.file_sha256;
    pending_peer_ = std::move(candidate);
    request_lifecycle_action(PendingLifecycleAction::ForkBundle);
    return true;
}

void AppWorkbench::finish_peer_fork() {
    auto fork = std::move(pending_peer_);
    if (!fork) return;
    auto &design = fork->design;
    new_project(design.family);
    if (fork->wing_seed) {
        params.project_name = design.project_name;
        params.wingspan_m = design.wingspan_m;
        params.root_chord_m = design.root_chord_m;
        params.tip_chord_m = design.tip_chord_m;
        params.sweep_deg = design.sweep_deg;
    } else {
        params = std::move(design);
        auto &source = fork->source;
        source.forked_from_project_id = source.project_id;
        source.forked_from_revision_id = source.revision_id;
        source.project_id = doc_meta.project_id;
        source.revision_id = doc_meta.revision_id;
        source.recovery_session_id = doc_meta.recovery_session_id;
        source.parent_revision_id.clear();
        source.document_revision = 1;
        source.created_utc.clear();
        source.updated_utc.clear();
        doc_meta = std::move(source);
    }
    params.open_peer_sharing = false;
    params.use_usb_joystick = false;
    last_engineering_rev_hash_ = 0;
    last_saved_doc_sha_.clear();
    restored_without_saved_baseline_ = true;
    rebuild_geometry();
    remember_peer_bundle(fork->digest, fork->hashes);
    export_banner = fork->wing_seed ? "Forked wing geometry only. No study results imported."
                                    : "Forked verified design into a new draft. No study results imported.";
}

void AppWorkbench::remember_peer_bundle(const std::string &digest, const std::map<std::string, std::string> &hashes) {
    // Compare member digests instead of retaining two potentially large CAD archives.
    lab::PeerBundleArchive next;
    next.valid = true;
    next.files = hashes;
    peer_diff_ = peer_snapshot_.valid ? lab::compare_aerobundles(peer_snapshot_, next) : lab::PeerBundleDiff{};
    peer_snapshot_ = std::move(next);
    peer_parent_sha_ = digest;
}

bool AppWorkbench::export_peer_bundle(const std::string &path, const std::string &author, const std::string &note) {
    const auto &mesh = analysis_scene;
    auto refuse = [&](const std::string &reason) {
        export_banner = "Bundle export failed: " + reason;
        return false;
    };
    if (path.empty() || std::filesystem::path(path).extension() != ".aerobundle")
        return refuse("choose an .aerobundle destination.");
    if (!doc_meta.geometry_assets.empty()) return refuse("external geometry assets cannot be embedded.");
    if (mesh.vertices.empty() || mesh.indices.empty() || mesh.indices.size() % 3 ||
        std::any_of(mesh.indices.begin(), mesh.indices.end(), [&](auto i) { return i >= mesh.vertices.size(); }))
        return refuse("no valid assembled mesh.");
    lab::PeerBundleManifest man;
    man.project_name = params.project_name;
    man.author_handle = author;
    man.note = note;
    if (!peer_parent_sha_.empty()) {
        man.parent_sha256 = peer_parent_sha_;
        man.ancestry.push_back(peer_parent_sha_);
    }
    auto doc = lab::json::parse(WorkerIPC::build_document_v2_json(params, doc_meta));
    if (!doc) return refuse("invalid engineering document.");
    doc->set("evidence_records", lab::json::Array{});
    if (auto *prefs = doc->find_mut("presentation_preferences")) {
        prefs->set("open_peer_sharing", false);
        prefs->set("pdm_status_line", "");
        prefs->set("pdm_user", "");
    }
    std::string category, message;
    if (!lab::validate_v2_document_strict(*doc, &category, &message)) return refuse(message);
    lab::BrepBody body;
    body.verts.reserve(mesh.vertices.size());
    for (const auto &v : mesh.vertices) body.verts.push_back({v.px, v.py, v.pz});
    body.indices = mesh.indices;
    const auto controls = compile_active_controls(params);
    std::map<std::string, std::string> payload;
    payload.emplace("design/project_full.json", lab::json::serialize_pretty(*doc));
    payload.emplace("cad/active_scene.step", lab::export_brep_to_step_ap214(body, params.project_name));
    if (params.family == VehicleFamily::FixedWing || params.family == VehicleFamily::FlyingWing) {
        payload.emplace("cad/model.vsp3", lab::export_openvsp_vsp3_cpp(params.project_name, params.wingspan_m,
            params.root_chord_m, params.tip_chord_m, params.sweep_deg, params.installed_prop_diameter_m()));
    }
    payload.emplace("controls/status.txt", controls.summary);
    if (controls.valid) {
        payload.emplace("controls/aero_ctrl_graph.c", controls.source_c);
        payload.emplace("controls/aero_ctrl_graph.h", controls.header_h);
    }
    std::string digest;
    if (!lab::export_aerobundle_file(path, man, payload, &digest)) return refuse("cannot write file.");
    const auto check = lab::import_and_verify_aerobundle_file(path);
    if (!check.valid || check.bundle_sha256 != digest) return refuse("read-back verification failed.");
    remember_peer_bundle(digest, check.manifest.file_sha256);
    export_banner = "Exported .aerobundle SHA-256: " + digest.substr(0, 16) + "... (" +
                    std::to_string(mesh.indices.size() / 3) + " assembled triangles, no study results)";
    return true;
}

void AppWorkbench::draw_peer_sharing_and_hub_window() {
    auto *ipc = ipc_.get();
    if (!params.open_peer_sharing) return;
    ImGui::SetNextWindowSize(ImVec2(660.0f, 520.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Serverless Peer Sharing (.aerobundle) & Community Hub", &params.open_peer_sharing)) {
        ImGui::End();
        return;
    }

    static char author_buf[64] = "aerolab_engineer";
    static char note_buf[128] = "Assembly and control graph preview";
    static char local_path_buf[4096] = "";
    static char remote_url_buf[256] = "https://raw.githubusercontent.com/Teja-ManiKumar/aerodynamics-lab/main/data/community_hub_index.json";
    static std::string status_line;
    static std::string status_project;
    if (status_project != doc_meta.project_id) {
        status_project = doc_meta.project_id;
        status_line = "Local handoff. Checksums verify file integrity only.";
    }
    static std::vector<HubPackItem> hub_packs;
    static bool hub_init = false;
    if (!hub_init) {
        hub_init = true;
        if (local_path_buf[0] == '\0') {
            const auto def_bundle = (ipc ? ipc->exports_dir() : lab::resolve_writable_state_dir({}, "exports")) / "shared_peer.aerobundle";
            std::snprintf(local_path_buf, sizeof(local_path_buf), "%s", def_bundle.string().c_str());
        }
        const auto root_dir = ipc ? ipc->repo_root() : detect_repo_root();
        std::ifstream hifs(lab::to_fs_path(root_dir / "data" / "community_hub_index.json"));
        if (hifs.is_open()) {
            const std::string htxt((std::istreambuf_iterator<char>(hifs)), std::istreambuf_iterator<char>());
            hub_packs = parse_hub_index_json(htxt);
        }
    }

    ImGui::InputText("Author Handle", author_buf, sizeof(author_buf));
    ImGui::InputText("Handoff Note", note_buf, sizeof(note_buf));
    ImGui::InputText("Local Bundle Path", local_path_buf, sizeof(local_path_buf));

    if (ImGui::Button("Export Complete .aerobundle (C++20 SHA-256)")) {
        export_peer_bundle(local_path_buf, author_buf, note_buf);
        status_line = export_banner;
    }
    ImGui::SameLine();
    if (ImGui::Button("Import & Verify .aerobundle")) {
        request_peer_fork(local_path_buf);
        status_line = show_unsaved_guard_modal ? "Design verified. Fork requires confirmation." : export_banner;
    }

    ImGui::Separator();
    ImGui::InputText("Community Hub Index URL", remote_url_buf, sizeof(remote_url_buf));
    if (ImGui::Button("Refresh Online Hub Catalog")) {
        const auto fr = lab::fetch_https_optional(remote_url_buf);
        if (fr.ok) {
            auto parsed = parse_hub_index_json(fr.body);
            if (parsed.empty()) {
                status_line = "Invalid catalog. Previous entries retained.";
            } else {
                hub_packs = std::move(parsed);
                status_line = "Refreshed community catalog (" + std::to_string(hub_packs.size()) + " packs)";
            }
        } else {
            status_line = fr.error_msg + " (previous catalog retained)";
        }
    }
    if (!hub_packs.empty()) {
        ImGui::BeginChild("CommunityHubList", ImVec2(0.0f, 155.0f), true);
        for (const auto &pk : hub_packs) {
            ImGui::PushID(pk.id.c_str());
            ImGui::Text("%s  [%s | @%s]", pk.title.c_str(), pk.validation_status.c_str(), pk.author.c_str());
            ImGui::TextDisabled("%s", pk.summary.c_str());
            if (ImGui::SmallButton("Load & Fork Starter Pack")) {
                const auto filename = pk.id + ".aerobundle";
                const auto local = (ipc ? ipc->repo_root() : detect_repo_root()) / "examples" / "bundles" / filename;
                std::error_code ec;
                if (std::filesystem::is_regular_file(local, ec)) {
                    request_peer_fork(local.string());
                } else if (pk.download_url.starts_with("https://")) {
                    const auto download = lab::fetch_https_optional(pk.download_url);
                    const auto cache = lab::resolve_writable_state_dir({}, "cache") / "hub_cache" / filename;
                    if (!download.ok) export_banner = download.error_msg;
                    else if (!lab::atomic_write_file(cache, download.body).ok) export_banner = "Cannot cache starter.";
                    else request_peer_fork(cache.string());
                } else {
                    export_banner = "Starter unavailable locally and no HTTPS download provided.";
                }
                status_line = show_unsaved_guard_modal ? "Starter verified. Fork requires confirmation." : export_banner;
            }
            ImGui::Separator();
            ImGui::PopID();
        }
        ImGui::EndChild();
    }
    ImGui::TextWrapped("%s", status_line.c_str());
    if (peer_diff_.valid) {
        ImGui::Text("Handoff Diff: +%d added, ~%d modified, -%d removed", peer_diff_.added, peer_diff_.modified, peer_diff_.removed);
    }
    ImGui::End();
}

bool import_external_file_cpp(
    const std::string &file_path,
    AircraftDesignParams &params,
    GeneratedCADScene &scene,
    EmbeddedCfdFeaCache &cache,
    ViewportGL *viewport,
    std::string &export_banner,
    const std::function<void()> &rebuild_cb) {
    std::ifstream ifs(file_path, std::ios::binary);
    if (!ifs.is_open()) {
        export_banner = "Cannot open dropped file: " + file_path;
        return false;
    }
    const std::string ext = std::filesystem::path(file_path).extension().string();
    std::string ext_l = ext;
    for (char &c : ext_l) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));

    const std::string txt((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    if (ext_l == ".vsp3") {
        const auto vsp = lab::parse_openvsp_vsp3_cpp(txt);
        if (vsp.valid && (vsp.wingspan_m > 0.05 || vsp.fuselage_length_m > 0.05 || vsp.prop_diameter_m > 0.03)) {
            params.family = VehicleFamily::FixedWing;
            if (vsp.wingspan_m > 0.05) params.wingspan_m = static_cast<float>(vsp.wingspan_m);
            if (vsp.root_chord_m > 0.01) params.root_chord_m = static_cast<float>(vsp.root_chord_m);
            if (vsp.tip_chord_m > 0.01) params.tip_chord_m = static_cast<float>(vsp.tip_chord_m);
            if (vsp.fuselage_length_m > 0.05) params.fuselage_length_m = static_cast<float>(vsp.fuselage_length_m);
            if (vsp.fuselage_radius_m > 0.01) params.fuselage_radius_m = static_cast<float>(vsp.fuselage_radius_m);
            if (vsp.prop_diameter_m > 0.03) params.prop_diameter_m = static_cast<float>(vsp.prop_diameter_m);
            if (vsp.prop_blades >= 2) params.prop_blades = vsp.prop_blades;
            params.sweep_deg = static_cast<float>(vsp.sweep_deg);
            rebuild_cb();
            export_banner = "C++20 Imported OpenVSP .vsp3 (" + std::to_string(vsp.component_count) + " comps): span=" +
                            std::to_string(vsp.wingspan_m) + "m fuse=" + std::to_string(vsp.fuselage_length_m) + "m";
            return true;
        }
    } else if (ext_l == ".msh") {
        const auto fmesh = lab::parse_fluent_msh_ascii(txt);
        if (fmesh.valid) {
            cache.last_cfd_mesh = fmesh;
            cache.n_fluid_cells = static_cast<int>(fmesh.cells.size());
            export_banner = "C++20 Imported Fluent .msh: cells=" + std::to_string(fmesh.cells.size()) + " wall_faces=" + std::to_string(fmesh.wall_faces);
            return true;
        }
    } else if (ext_l == ".bdf" || ext_l == ".dat" || ext_l == ".inp") {
        const auto deck = lab::parse_external_fea_deck(txt);
        if (deck.valid) {
            const auto fres = lab::solve_external_fea_deck(deck);
            cache.has_field = fres.valid;
            cache.n_solid_elems = fres.n_elements;
            cache.max_disp_mm = fres.max_disp_mm;
            cache.peak_vm_mpa = fres.peak_von_mises_mpa;
            export_banner = "C++20 Solved FEA Deck: elems=" + std::to_string(fres.n_elements) + " VM=" + std::to_string(fres.peak_von_mises_mpa) + " MPa";
            return fres.valid;
        }
    } else if (ext_l == ".step" || ext_l == ".stp") {
        const auto b = lab::import_step_ap214_to_mesh(txt);
        if (b.valid) {
            populate_scene_from_brep(b, scene, viewport);
            export_banner = "C++20 Imported STEP B-Rep: vol=" + std::to_string(b.volume_m3) + " m^3, faces=" + std::to_string(b.n_faces);
            return true;
        }
    } else if (ext_l == ".pol") {
        const auto pol = lab::parse_xfoil_polar_cpp(txt);
        if (pol.valid) {
            export_banner = "Preview of supplied XFOIL samples (" + pol.airfoil + "): CLmax=" + std::to_string(pol.cl_max) + " L/Dmax=" + std::to_string(pol.ld_max);
            return true;
        }
    } else if (ext_l == ".param") {
        const auto ap = lab::parse_ardupilot_param_cpp(txt);
        if (ap.valid) {
            export_banner = "C++20 Imported ArduPilot .param (" + std::to_string(ap.samples) + " params, RLL_P=" + std::to_string(ap.roll_p) + ")";
            return true;
        }
    } else if (ext_l == ".csv") {
        const auto lg = lab::parse_flight_telemetry_csv_cpp(txt);
        if (lg.valid) {
            export_banner = "Log preview " + lg.format + " (" + std::to_string(lg.samples) + " rows, mean sample rate=" + std::to_string(lg.loop_rate_hz) + " Hz)";
            return true;
        }
    }
    export_banner = "Unsupported or empty dropped file: " + file_path;
    return false;
}

} // namespace aerolab
