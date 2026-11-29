#pragma once

#include "cad_types.hpp"

#include <functional>
#include <string>

namespace aerolab {

class WorkerIPC;

void draw_engineering_suites_window(
    AircraftDesignParams &params,
    const LiveEvidenceSummary &evidence,
    WorkerIPC *ipc,
    std::string &export_banner,
    const std::function<void()> &push_undo,
    const std::function<void()> &rebuild_geometry);

void draw_pfd_hud_overlay(
    const AircraftDesignParams &params,
    const LiveEvidenceSummary &evidence,
    float vp_x,
    float vp_y,
    float vp_w,
    float vp_h);

} // namespace aerolab
