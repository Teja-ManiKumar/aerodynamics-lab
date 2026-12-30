#pragma once

#include "cad_types.hpp"
#include "lab/live_aero_vlm_cad.hpp"
#include "lab/control_compiler_pro.hpp"
#include "freeform_sketch_cad.hpp"
#include "viewport_gl.hpp"
#include "worker_ipc.hpp"

#include <functional>
#include <vector>
#include <string>

namespace aerolab {

void rebuild_isosurface_and_vectors(
    const GeneratedCADScene &scene,
    const AircraftDesignParams &params,
    EmbeddedCfdFeaCache &cache,
    ViewportGL *viewport);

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
    const std::function<void()> &run_conformal_cb,
    const std::function<void()> &export_viscous_pvd,
    const std::function<void()> &draw_transient_pressure);

lab::ControlCompileReport compile_active_controls(const AircraftDesignParams &params);

void draw_control_node_editor_window(
    AircraftDesignParams &params,
    WorkerIPC *ipc,
    std::string &export_banner);

struct DrawingSheetState {
    struct Balloon { std::string label; float nx, ny; };
    std::string project_id;
    char title[128]{};
    std::vector<Balloon> balloons;
    std::string projected_mesh;
    float extent_m = 0;
    std::array<std::vector<lab::HlrProjectedSegment>, 3> projections;
};

void draw_y145_drawing_sheet_window(
    DrawingSheetState &sheet,
    const std::string &project_id,
    AircraftDesignParams &params,
    const GeneratedCADScene &scene,
    WorkerIPC *ipc,
    std::string &export_banner);

void draw_parametric_variables_window(
    AircraftDesignParams &params,
    const std::function<void()> &push_undo_cb,
    const std::function<void()> &rebuild_cb);

// Validate all native batch instructions before solving or opening the destination.
struct WingBatchPlan {
    std::string variable;
    double span_m = 0.0;
    double speed_m_s = 0.0;
    double alpha_deg = 0.0;
    double sweep_deg = 0.0;
    std::vector<double> samples;
    bool fsi = false;
    bool csv = false;
    std::string error;
};

WingBatchPlan parse_wing_batch(const AircraftDesignParams &params, const std::string &script);

void draw_python_console_window(
    AircraftDesignParams &params,
    WorkerIPC *ipc,
    std::string &export_banner);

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
    const std::function<void()> &run_conformal_cb);

} // namespace aerolab
