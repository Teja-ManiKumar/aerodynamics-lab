#pragma once

#include "cad_types.hpp"
#include "viewport_gl.hpp"
#include "worker_ipc.hpp"

#include <atomic>
#include <functional>
#include <string>
#include <vector>

namespace aerolab {

// Screen-space ray picking against the 3D XYZ Transform Gizmo axes (0=X, 1=Y, 2=Z, -1=none).
int pick_gizmo_axis_under_cursor(
    const CameraOrbitState &cam,
    ViewportLayout layout,
    int vp_w,
    int vp_h,
    float mouse_x,
    float mouse_y,
    const std::array<float, 3> &gizmo_anchor,
    float arm_len_m = 0.28f);

// True 3D Volumetric Cell Marching-Tetrahedra Iso-Surface builder from UnstructuredCompRansResult + ConformalCfdMesh.
void build_volume_marching_tets_isosurface(
    const GeneratedCADScene &scene,
    const AircraftDesignParams &params,
    EmbeddedCfdFeaCache &cache,
    ViewportGL *viewport);

// Live <1ms C++20 VLM Polars + Live CFD Residual Convergence Monitor + Cancel button.
void draw_live_polar_and_convergence_window(
    AircraftDesignParams &params,
    EmbeddedCfdFeaCache &cache,
    std::atomic<bool> &cfd_cancel_flag,
    std::string &export_banner);

// Serverless $0/month .aerobundle Peer Sharing, Ancestry Diff & Static Community Hub browser.
void draw_peer_sharing_and_hub_window(
    AircraftDesignParams &params,
    const GeneratedCADScene &scene,
    EmbeddedCfdFeaCache &cache,
    WorkerIPC *ipc,
    std::string &export_banner,
    const std::function<void()> &rebuild_cb);

// Zero-Python C++20 multi-format importer for Drag-and-Drop & File Open (.step/.stl/.vsp3/.msh/.bdf/.pol/.param/.csv/.aerobundle).
bool import_external_file_cpp(
    const std::string &file_path,
    AircraftDesignParams &params,
    GeneratedCADScene &scene,
    EmbeddedCfdFeaCache &cache,
    ViewportGL *viewport,
    std::string &export_banner,
    const std::function<void()> &rebuild_cb);

} // namespace aerolab
