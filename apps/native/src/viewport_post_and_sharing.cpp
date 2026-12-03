#include "viewport_post_and_sharing.hpp"
#include "lab/ecosystem_bridges.hpp"
#include "lab/fea_enterprise_pro.hpp"
#include "lab/peer_bundle.hpp"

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

    // Prefer genuine 3D Volumetric Marching Tetrahedra when solved volume cells exist
    if (cache.last_cfd_mesh.valid && cache.last_unstruct_rans.valid &&
        cache.last_unstruct_rans.cell_p_pa.size() == cache.last_cfd_mesh.cells.size()) {
        const auto &mesh = cache.last_cfd_mesh;
        const auto &rans = cache.last_unstruct_rans;
        const std::size_t nn = mesh.nodes_m.size();
        const float q_dyn = std::max(50.0f, 0.5f * 1.225f * params.airspeed_m_s * params.airspeed_m_s);

        std::vector<float> node_cp(nn, 0.0f);
        std::vector<int> node_cnt(nn, 0);
        for (std::size_t ci = 0; ci < mesh.cells.size(); ++ci) {
            const float cp_c = static_cast<float>((rans.cell_p_pa[ci] - 101325.0) / q_dyn);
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
            if (c.node_indices.size() >= 8) {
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

void draw_live_polar_and_convergence_window(
    AircraftDesignParams &params,
    EmbeddedCfdFeaCache &cache,
    std::atomic<bool> &cfd_cancel_flag) {
    if (!params.open_polar_convergence) return;
    ImGui::SetNextWindowSize(ImVec2(520.0f, 380.0f), ImGuiCond_FirstUseEver);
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
    ws.airspeed_m_s = params.airspeed_m_s;
    ws.alpha_deg = params.alpha_deg;
    cache.live_vlm_polar = lab::solve_vlm_live_polar(ws);

    const auto &vp = cache.live_vlm_polar;
    ImGui::Text("C++20 Live VLM (%.2f ms): CL=%.3f  CD=%.4f  e=%.3f  Static Margin=%.1f%% MAC",
                vp.elapsed_ms, vp.cl, vp.cd_total, vp.oswald_e, vp.static_margin_pct);
    if (!vp.cl_sweep.empty()) {
        ImGui::PlotLines("CL (alpha -6..+16)", vp.cl_sweep.data(), static_cast<int>(vp.cl_sweep.size()),
                         0, nullptr, -0.4f, 1.5f, ImVec2(-1.0f, 75.0f));
        ImGui::PlotLines("CD (alpha -6..+16)", vp.cd_sweep.data(), static_cast<int>(vp.cd_sweep.size()),
                         0, nullptr, 0.0f, 0.25f, ImVec2(-1.0f, 65.0f));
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
        std::vector<float> r_mass, r_en;
        for (const auto &pt : cache.live_residuals) {
            r_mass.push_back(static_cast<float>(pt.log10_mass_res));
            r_en.push_back(static_cast<float>(pt.log10_energy_res));
        }
        ImGui::PlotLines("log10(Mass Res)", r_mass.data(), static_cast<int>(r_mass.size()),
                         0, nullptr, -6.0f, 1.0f, ImVec2(-1.0f, 70.0f));
    }
    ImGui::End();
}

void draw_peer_sharing_and_hub_window(
    AircraftDesignParams &params,
    const GeneratedCADScene &scene,
    std::string &export_banner,
    const std::function<void()> &rebuild_cb) {
    if (!params.open_peer_sharing) return;
    ImGui::SetNextWindowSize(ImVec2(580.0f, 430.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Serverless Peer Sharing (.aerobundle) & Community Hub", &params.open_peer_sharing)) {
        ImGui::End();
        return;
    }

    static char author_buf[64] = "aerolab_engineer";
    static char note_buf[128] = "Swept wing + MISRA-C flight law handoff";
    static char local_path_buf[256] = ".local/shared_peer.aerobundle";
    static char remote_url_buf[256] = "https://raw.githubusercontent.com/god88844-hub/aerodynamics-lab/main/data/community_hub_index.json";
    static std::string last_bundle_sha = "root";
    static std::string status_line = "Zero-server P2P handoff ready ($0/mo — share via GitHub/Drive/Discord/USB)";
    static lab::PeerBundleArchive base_arch{}, next_arch{};
    static lab::PeerBundleDiff last_diff{};

    ImGui::InputText("Author Handle", author_buf, sizeof(author_buf));
    ImGui::InputText("Handoff Note", note_buf, sizeof(note_buf));
    ImGui::InputText("Local Bundle Path", local_path_buf, sizeof(local_path_buf));

    if (ImGui::Button("Export .aerobundle (C++20 SHA-256)")) {
        lab::PeerBundleManifest man;
        man.project_name = params.project_name;
        man.author_handle = author_buf;
        man.note = note_buf;
        man.validation_status = "UNVALIDATED_CUSTOM";
        man.parent_sha256 = last_bundle_sha;
        if (last_bundle_sha != "root") man.ancestry.push_back(last_bundle_sha);

        // Compile active ControlGraph & generate STEP geometry purely in C++20
        lab::ControlGraphSpec gs;
        gs.name = params.project_name;
        for (const auto &cn : params.ctrl_nodes) {
            lab::ControlBlockSpec bs{cn.block_id, cn.kind, {}, cn.p0, cn.p1, cn.p2, 0.0, {}, {}};
            for (int iid : {cn.in0, cn.in1, cn.in2, cn.in3}) {
                if (iid >= 0) {
                    for (const auto &other : params.ctrl_nodes) {
                        if (other.id == iid) bs.inputs.push_back(other.block_id);
                    }
                }
            }
            gs.blocks.push_back(bs);
        }
        const auto ctrl_rep = lab::compile_control_graph_c99(gs);
        const auto box = lab::brep_extrude_profile({{0, 0}, {params.root_chord_m, 0}, {params.tip_chord_m, params.wingspan_m * 0.5}, {0, params.wingspan_m * 0.5}}, 0.025);
        const std::string step_str = lab::export_brep_to_step_ap214(box, params.project_name);

        std::ostringstream ps;
        ps << "{\"wingspan_m\": " << params.wingspan_m << ", \"root_chord_m\": " << params.root_chord_m
           << ", \"tip_chord_m\": " << params.tip_chord_m << ", \"sweep_deg\": " << params.sweep_deg
           << ", \"airspeed_m_s\": " << params.airspeed_m_s << ", \"alpha_deg\": " << params.alpha_deg << "}\n";

        std::filesystem::path outp(local_path_buf);
        if (outp.has_parent_path()) std::filesystem::create_directories(outp.parent_path());
        std::string new_sha;
        if (lab::export_aerobundle_file(local_path_buf, man, {
                {"design/params.json", ps.str()},
                {"cad/model.step", step_str},
                {"controls/aero_ctrl_graph.c", ctrl_rep.source_c},
            }, &new_sha)) {
            base_arch = next_arch;
            next_arch = lab::import_and_verify_aerobundle_file(local_path_buf);
            last_bundle_sha = new_sha;
            status_line = "Exported signed .aerobundle SHA-256: " + new_sha.substr(0, 16) + "... (" + std::to_string(scene.indices.size() / 3) + " tris)";
            export_banner = status_line;
        }
    }
    ImGui::SameLine();
    if (ImGui::Button("Import & Verify .aerobundle")) {
        base_arch = next_arch;
        next_arch = lab::import_and_verify_aerobundle_file(local_path_buf);
        if (next_arch.valid && next_arch.integrity_verified) {
            status_line = "Verified peer bundle from @" + next_arch.manifest.author_handle + " (" + next_arch.status_message + ")";
            if (base_arch.valid) last_diff = lab::compare_aerobundles(base_arch, next_arch);
            // Apply numeric wing params from design/params.json seamlessly
            if (next_arch.files.count("design/params.json")) {
                const auto &pj = next_arch.files["design/params.json"];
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
                rebuild_cb();
            }
        } else {
            status_line = next_arch.status_message;
        }
    }

    ImGui::Separator();
    ImGui::InputText("Online Hub / URL", remote_url_buf, sizeof(remote_url_buf));
    if (ImGui::Button("Fetch Online Hub / Peer URL (Optional)")) {
        const auto fr = lab::fetch_https_optional(remote_url_buf);
        status_line = fr.ok ? ("Fetched " + std::to_string(fr.body.size()) + " bytes cleanly via HTTPS") : fr.error_msg;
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
        export_banner = b.valid ? ("Loaded verified peer bundle: " + b.manifest.project_name + " [@" + b.manifest.author_handle + "]")
                                : b.status_message;
        return b.valid;
    }

    const std::string txt((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    if (ext_l == ".vsp3") {
        const auto vsp = lab::parse_openvsp_vsp3_cpp(txt);
        if (vsp.valid && vsp.wingspan_m > 0.05) {
            params.family = VehicleFamily::FixedWing;
            params.wingspan_m = static_cast<float>(vsp.wingspan_m);
            if (vsp.root_chord_m > 0.01) params.root_chord_m = static_cast<float>(vsp.root_chord_m);
            if (vsp.tip_chord_m > 0.01) params.tip_chord_m = static_cast<float>(vsp.tip_chord_m);
            params.sweep_deg = static_cast<float>(vsp.sweep_deg);
            rebuild_cb();
            export_banner = "C++20 Imported OpenVSP .vsp3: span=" + std::to_string(vsp.wingspan_m) + "m AR=" + std::to_string(vsp.aspect_ratio);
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
            scene.vertices.clear();
            scene.indices = b.indices;
            scene.tri_face_ids = b.tri_face_ids;
            for (const auto &v : b.verts) {
                scene.vertices.push_back({v[0], v[1], v[2], 0, 0, 1, 0.72f, 0.78f, 0.86f, 0.0f});
            }
            if (viewport) viewport->upload_scene(scene);
            export_banner = "C++20 Imported STEP B-Rep: vol=" + std::to_string(b.volume_m3) + " m^3, faces=" + std::to_string(b.n_faces);
            return true;
        }
    } else if (ext_l == ".pol") {
        const auto pol = lab::parse_xfoil_polar_cpp(txt);
        if (pol.valid) {
            export_banner = "C++20 Imported XFOIL Polar (" + pol.airfoil + "): CLmax=" + std::to_string(pol.cl_max) + " L/Dmax=" + std::to_string(pol.ld_max);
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
            export_banner = "C++20 Imported " + lg.format + " (" + std::to_string(lg.samples) + " rows, rate=" + std::to_string(lg.loop_rate_hz) + " Hz)";
            return true;
        }
    }
    export_banner = "Unsupported or empty dropped file: " + file_path;
    return false;
}

} // namespace aerolab
