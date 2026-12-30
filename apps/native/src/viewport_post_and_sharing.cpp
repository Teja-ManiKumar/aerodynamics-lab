#include "viewport_post_and_sharing.hpp"
#include "pro_panels_ui.hpp"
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

std::vector<HubPackItem> parse_hub_index_json(const std::string &json_txt) {
    std::vector<HubPackItem> items;
    auto extr_field = [](const std::string &obj, const char *key) -> std::string {
        const std::string pat = std::string("\"") + key + "\"";
        const auto p = obj.find(pat);
        if (p == std::string::npos) return {};
        const auto col = obj.find(':', p + pat.size());
        if (col == std::string::npos) return {};
        const auto q0 = obj.find('"', col + 1);
        if (q0 == std::string::npos) return {};
        const auto q1 = obj.find('"', q0 + 1);
        return (q1 != std::string::npos) ? obj.substr(q0 + 1, q1 - q0 - 1) : std::string{};
    };
    std::size_t pos = json_txt.find("\"packs\"");
    if (pos == std::string::npos) pos = 0;
    while (true) {
        const auto p_id = json_txt.find("\"id\"", pos);
        if (p_id == std::string::npos) break;
        const auto b0 = json_txt.rfind('{', p_id);
        const auto b1 = json_txt.find('}', p_id);
        if (b0 == std::string::npos || b1 == std::string::npos) break;
        const std::string obj = json_txt.substr(b0, b1 - b0 + 1);
        pos = b1 + 1;
        HubPackItem it;
        it.id = extr_field(obj, "id");
        it.title = extr_field(obj, "title");
        it.author = extr_field(obj, "author_handle");
        it.validation_status = extr_field(obj, "validation_status");
        it.summary = extr_field(obj, "summary");
        it.download_url = extr_field(obj, "download_url");
        if (!it.id.empty()) items.push_back(std::move(it));
    }
    return items;
}

bool apply_aerobundle_archive(
    const lab::PeerBundleArchive &arch,
    AircraftDesignParams &params,
    GeneratedCADScene &scene,
    EmbeddedCfdFeaCache &cache,
    ViewportGL *viewport,
    const std::function<void()> &rebuild_cb,
    std::string &out_msg) {
    if (!arch.valid || !arch.integrity_verified) {
        out_msg = arch.status_message;
        return false;
    }
    bool applied_full = false;
    auto it_full = arch.files.find("design/project_full.json");
    if (it_full != arch.files.end()) {
        AircraftDesignParams loaded = params;
        if (WorkerIPC::load_project_payload_json(it_full->second, loaded)) {
            params = std::move(loaded);
            applied_full = true;
        }
    }
    if (!applied_full) {
        auto it_p = arch.files.find("design/params.json");
        if (it_p != arch.files.end()) {
            const auto &pj = it_p->second;
            auto rd_f = [&](const char *k, float &dst) {
                const auto p = pj.find(k);
                if (p != std::string::npos) {
                    const auto col = pj.find(':', p);
                    if (col != std::string::npos) try { dst = std::stof(pj.substr(col + 1)); } catch (...) {}
                }
            };
            rd_f("\"wingspan_m\"", params.wingspan_m);
            rd_f("\"root_chord_m\"", params.root_chord_m);
            rd_f("\"tip_chord_m\"", params.tip_chord_m);
            rd_f("\"sweep_deg\"", params.sweep_deg);
            rd_f("\"airspeed_m_s\"", params.airspeed_m_s);
            rd_f("\"alpha_deg\"", params.alpha_deg);
        }
    }
    if (auto it_r = arch.files.find("results/cae_evidence.json"); it_r != arch.files.end()) {
        const auto &rj = it_r->second;
        auto rd_d = [&](const char *k, double &dst) {
            const auto p = rj.find(k);
            if (p != std::string::npos) {
                const auto col = rj.find(':', p);
                if (col != std::string::npos) try { dst = std::stod(rj.substr(col + 1)); } catch (...) {}
            }
        };
        rd_d("\"integrated_cl\"", cache.integrated_cl);
        rd_d("\"integrated_cd\"", cache.integrated_cd);
        rd_d("\"peak_vm_mpa\"", cache.peak_vm_mpa);
        rd_d("\"max_disp_mm\"", cache.max_disp_mm);
    }
    if (!applied_full && arch.files.count("cad/active_scene.step")) {
        const auto b = lab::import_step_ap214_to_mesh(arch.files.at("cad/active_scene.step"));
        if (b.valid && scene.vertices.empty()) {
            populate_scene_from_brep(b, scene, viewport);
        }
    }
    rebuild_cb();
    out_msg = "Loaded verified .aerobundle '" + arch.manifest.project_name + "' [@" + arch.manifest.author_handle +
              ", " + arch.manifest.validation_status + "] (" + std::to_string(arch.files.size()) + " entries)";
    return true;
}

} // namespace

void draw_peer_sharing_and_hub_window(
    AircraftDesignParams &params,
    const GeneratedCADScene &scene,
    EmbeddedCfdFeaCache &cache,
    WorkerIPC *ipc,
    std::string &export_banner,
    const std::function<void()> &rebuild_cb) {
    if (!params.open_peer_sharing) return;
    ImGui::SetNextWindowSize(ImVec2(660.0f, 520.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Serverless Peer Sharing (.aerobundle) & Community Hub", &params.open_peer_sharing)) {
        ImGui::End();
        return;
    }

    static char author_buf[64] = "aerolab_engineer";
    static char note_buf[128] = "Assembly and control graph preview";
    static char local_path_buf[256] = "";
    static char remote_url_buf[256] = "https://raw.githubusercontent.com/Teja-ManiKumar/aerodynamics-lab/main/data/community_hub_index.json";
    static std::string last_bundle_sha = "root";
    static std::string status_line = "Zero-server P2P handoff ready ($0/mo — share via GitHub/Drive/Discord/USB)";
    static lab::PeerBundleArchive base_arch{}, next_arch{};
    static lab::PeerBundleDiff last_diff{};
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
        lab::PeerBundleManifest man;
        man.project_name = params.project_name;
        man.author_handle = author_buf;
        man.note = note_buf;
        man.validation_status = cache.has_field ? "DEVELOPMENT" : "UNVALIDATED_CUSTOM";
        man.parent_sha256 = last_bundle_sha;
        if (last_bundle_sha != "root") man.ancestry.push_back(last_bundle_sha);

        const auto ctrl_rep = compile_active_controls(params);
        lab::BrepBody scene_brep;
        const std::size_t max_tris = std::min<std::size_t>(scene.indices.size() / 3, 1200);
        if (!scene.vertices.empty() && max_tris > 0) {
            scene_brep.verts.reserve(scene.vertices.size());
            for (const auto &v : scene.vertices) scene_brep.verts.push_back({v.px, v.py, v.pz});
            scene_brep.indices.assign(scene.indices.begin(), scene.indices.begin() + static_cast<std::ptrdiff_t>(max_tris * 3));
        } else {
            scene_brep = lab::brep_extrude_profile(
                {{0, 0}, {params.root_chord_m, 0}, {params.tip_chord_m, params.wingspan_m * 0.5}, {0, params.wingspan_m * 0.5}}, 0.025);
        }
        const std::string step_str = lab::export_brep_to_step_ap214(scene_brep, params.project_name);
        const std::string full_proj_json = ipc ? ipc->build_project_payload_json(params) : std::string("{}");

        std::ostringstream ps, rs;
        ps << "{\"wingspan_m\": " << params.wingspan_m << ", \"root_chord_m\": " << params.root_chord_m
           << ", \"tip_chord_m\": " << params.tip_chord_m << ", \"sweep_deg\": " << params.sweep_deg
           << ", \"airspeed_m_s\": " << params.airspeed_m_s << ", \"alpha_deg\": " << params.alpha_deg
           << ", \"assembly_parts\": " << scene.assembly_parts.size()
           << ", \"mates\": " << params.mechanical_mates.size() << "}\n";
        auto num_or_null = [](double v) -> std::string {
            if (!std::isfinite(v)) return "null";
            std::ostringstream s;
            s << v;
            return s.str();
        };
        rs << "{\"validation_status\": \"" << man.validation_status
           << "\", \"integrated_cl\": " << num_or_null(cache.integrated_cl)
           << ", \"integrated_cd\": " << num_or_null(cache.integrated_cd)
           << ", \"peak_vm_mpa\": " << num_or_null(cache.peak_vm_mpa)
           << ", \"max_disp_mm\": " << num_or_null(cache.max_disp_mm)
           << ", \"n_fluid_cells\": " << cache.n_fluid_cells
           << ", \"n_solid_elems\": " << cache.n_solid_elems << "}\n";

        std::filesystem::path outp(local_path_buf);
        if (outp.has_parent_path()) std::filesystem::create_directories(outp.parent_path());
        std::string new_sha;
        std::map<std::string, std::string> payload{
                {"design/project_full.json", full_proj_json},
                {"design/params.json", ps.str()},
                {"cad/active_scene.step", step_str},
                {"cad/model.vsp3", lab::export_openvsp_vsp3_cpp(params.project_name, params.wingspan_m, params.root_chord_m, params.tip_chord_m, params.sweep_deg, params.installed_prop_diameter_m())},
                {"controls/status.txt", ctrl_rep.summary},
                {"results/cae_evidence.json", rs.str()},
        };
        if (ctrl_rep.valid) {
            payload.emplace("controls/aero_ctrl_graph.c", ctrl_rep.source_c);
            payload.emplace("controls/aero_ctrl_graph.h", ctrl_rep.header_h);
        }
        if (lab::export_aerobundle_file(local_path_buf, man, payload, &new_sha)) {
            base_arch = next_arch;
            next_arch = lab::import_and_verify_aerobundle_file(local_path_buf);
            last_bundle_sha = new_sha;
            status_line = "Exported .aerobundle SHA-256: " + new_sha.substr(0, 16) + "... (" + std::to_string(scene.indices.size() / 3) + " tris)";
            export_banner = status_line;
        }
    }
    ImGui::SameLine();
    if (ImGui::Button("Import & Verify .aerobundle")) {
        base_arch = next_arch;
        next_arch = lab::import_and_verify_aerobundle_file(local_path_buf);
        GeneratedCADScene dummy_sc = scene;
        if (apply_aerobundle_archive(next_arch, params, dummy_sc, cache, nullptr, rebuild_cb, status_line)) {
            if (base_arch.valid) last_diff = lab::compare_aerobundles(base_arch, next_arch);
            export_banner = status_line;
        }
    }

    ImGui::Separator();
    ImGui::InputText("Community Hub Index URL", remote_url_buf, sizeof(remote_url_buf));
    if (ImGui::Button("Refresh Online Hub Catalog")) {
        const auto fr = lab::fetch_https_optional(remote_url_buf);
        if (fr.ok) {
            auto parsed = parse_hub_index_json(fr.body);
            if (!parsed.empty()) hub_packs = std::move(parsed);
            status_line = "Refreshed HTTPS Community Hub (" + std::to_string(hub_packs.size()) + " packs)";
        } else {
            status_line = fr.error_msg + " (showing local catalog)";
        }
    }
    if (!hub_packs.empty()) {
        ImGui::BeginChild("CommunityHubList", ImVec2(0.0f, 155.0f), true);
        for (const auto &pk : hub_packs) {
            ImGui::PushID(pk.id.c_str());
            ImGui::Text("%s  [%s | @%s]", pk.title.c_str(), pk.validation_status.c_str(), pk.author.c_str());
            ImGui::TextDisabled("%s", pk.summary.c_str());
            if (ImGui::SmallButton("Load & Fork Starter Pack")) {
                std::string chosen_path = "examples/bundles/" + pk.id + ".aerobundle";
                if (!std::filesystem::exists(chosen_path)) {
                    const auto dl_res = lab::fetch_https_optional(pk.download_url);
                    if (dl_res.ok && !dl_res.body.empty()) {
                        const auto hub_dir = lab::resolve_writable_state_dir({}, "cache") / "hub_cache";
                        std::error_code hec;
                        lab::create_directories_long_safe(hub_dir, hec);
                        chosen_path = (hub_dir / (pk.id + ".aerobundle")).string();
                        std::ofstream bfs(lab::to_fs_path(chosen_path), std::ios::binary | std::ios::trunc);
                        bfs.write(dl_res.body.data(), static_cast<std::streamsize>(dl_res.body.size()));
                    }
                }
                base_arch = next_arch;
                next_arch = lab::import_and_verify_aerobundle_file(chosen_path);
                GeneratedCADScene dummy_sc = scene;
                apply_aerobundle_archive(next_arch, params, dummy_sc, cache, nullptr, rebuild_cb, status_line);
                if (base_arch.valid && next_arch.valid) last_diff = lab::compare_aerobundles(base_arch, next_arch);
                export_banner = status_line;
            }
            ImGui::Separator();
            ImGui::PopID();
        }
        ImGui::EndChild();
    }
    ImGui::TextWrapped("%s", status_line.c_str());
    if (last_diff.valid) {
        ImGui::Text("Handoff Diff: +%d added, ~%d modified, -%d removed", last_diff.added, last_diff.modified, last_diff.removed);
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

    if (ext_l == ".aerobundle" || ext_l == ".zip") {
        const auto b = lab::import_and_verify_aerobundle_file(file_path);
        return apply_aerobundle_archive(b, params, scene, cache, viewport, rebuild_cb, export_banner);
    }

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
