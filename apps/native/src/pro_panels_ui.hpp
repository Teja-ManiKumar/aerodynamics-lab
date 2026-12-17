#pragma once

#include "cad_types.hpp"
#include "lab/control_compiler_pro.hpp"
#include "freeform_sketch_cad.hpp"
#include "viewport_gl.hpp"
#include "worker_ipc.hpp"

#include <functional>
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
    const std::function<void()> &run_conformal_cb);

lab::ControlCompileReport compile_active_controls(const AircraftDesignParams &params);

void draw_control_node_editor_window(
    AircraftDesignParams &params,
    WorkerIPC *ipc,
    std::string &export_banner);

void draw_y145_drawing_sheet_window(
    AircraftDesignParams &params,
    const GeneratedCADScene &scene,
    WorkerIPC *ipc,
    std::string &export_banner);

void draw_parametric_variables_window(
    AircraftDesignParams &params,
    const std::function<void()> &push_undo_cb,
    const std::function<void()> &rebuild_cb);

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
