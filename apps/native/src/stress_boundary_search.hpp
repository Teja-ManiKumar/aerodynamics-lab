#pragma once

#include "cad_types.hpp"

#include <functional>
#include <string>
#include <vector>

namespace aerolab {

struct DesignLimitAuditItem {
    std::string component_or_law;
    std::string limit_rule;
    double actual_value = 0.0;
    double limit_value = 0.0;
    double margin_pct = 0.0; // Positive = safe margin; negative = limit violated
    bool violated = false;
};

struct ModeVerdictSummary {
    int mode_id = 1;
    std::string mode_name;
    std::string condition_desc;
    bool passed = true;
    std::string first_breaker;
    double min_margin_pct = 0.0;
    AircraftDesignParams tested_params;
    LiveEvidenceSummary result;
};

struct FailureOnsetEvent {
    int sequence_order = 1;
    double wind_m_s = 0.0;
    double turbulence_pct = 0.0;
    double oat_c = 25.0;
    double altitude_m = 0.0;
    double rain_mm_h = 0.0;
    double severity_ratio = 0.0;
    std::string failure_mode;
    std::string detail;
    AircraftDesignParams failure_params;
};

struct AxisBoundaryResult {
    std::string axis_name;
    std::string unit;
    bool survived_entire_range = false;
    double sweep_min = 0.0;
    double sweep_max = 0.0;
    double max_safe_value = 0.0;
    double first_fail_value = 0.0;
    std::string first_failure_mode;
};

struct EnvironmentalBoundaryReport {
    bool valid = false;
    bool include_optional_mode5 = false;
    std::vector<ModeVerdictSummary> modes;
    std::vector<DesignLimitAuditItem> mode4_limits;
    std::vector<AxisBoundaryResult> axis_boundaries;
    std::vector<FailureOnsetEvent> failure_sequence;

    double wind_limit_m_s = 0.0;
    double gust_peak_limit_m_s = 0.0;
    double combined_storm_limit_idx = 0.0;
    double altitude_ceiling_m = 0.0;
    double oat_hot_limit_c = 0.0;
    double rain_limit_mm_h = 0.0;

    std::string earliest_failure_summary = "Not evaluated";
    AircraftDesignParams worst_boundary_params;
};

/// Audits every applicable engineering limit of `summary` against `params` independently
/// so multi-failure ordering can be tracked cleanly.
std::vector<DesignLimitAuditItem> audit_design_limits(const AircraftDesignParams &params,
                                                      const LiveEvidenceSummary &summary);

/// Runs Modes 1..5 (and optional manufacturing/fault stress in Mode 5 when enabled) plus
/// single-axis and coupled worst-case progressive environmental boundary discovery.
EnvironmentalBoundaryReport run_progressive_environmental_boundary_search(
    const AircraftDesignParams &base_params,
    const GeneratedCADScene &scene,
    const EmbeddedCfdFeaCache *cfd_fea = nullptr,
    bool include_mode5_optional = false);

/// Exports the environmental boundary report and Modes 1..5 verdicts to a standalone CSV file.
bool export_boundary_report_csv(const EnvironmentalBoundaryReport &report, const std::string &csv_path);

/// Renders the interactive "Progressive Environmental Stress & Modes 1-5" workbench window.
void draw_boundary_search_window(
    bool &open_flag,
    bool &include_mode5,
    AircraftDesignParams &params,
    const GeneratedCADScene &scene,
    const EmbeddedCfdFeaCache *cfd_fea,
    EnvironmentalBoundaryReport &report,
    bool &dirty_flag,
    std::string &export_banner,
    const std::function<void()> &push_undo,
    const std::function<void()> &rebuild_geometry);

} // namespace aerolab
