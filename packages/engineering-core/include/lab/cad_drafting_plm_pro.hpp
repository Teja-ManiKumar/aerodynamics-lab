#pragma once

#include <array>
#include <string>
#include <vector>

namespace lab {

struct OctreeLodBenchmarkResult {
    bool valid = false;
    int total_parts = 50000;
    int visible_parts = 0;
    int lod0_parts = 0;
    int lod1_parts = 0;
    int lod2_parts = 0;
    int octree_nodes = 0;
    double lru_resident_mib = 0.0;
    double frustum_cull_ms = 0.0;
    bool under_16ms_budget = false;
};

struct ToleranceContributor {
    std::string label;
    double nominal_mm = 0.0;
    double tol_plus_mm = 0.05;
    double tol_minus_mm = 0.05;
    int sign = 1; // +1 additive, -1 subtractive gap
};

struct ToleranceStackupResult {
    bool valid = false;
    double nominal_gap_mm = 0.0; // Midpoint of the signed worst-case interval.
    double worst_case_plus_minus_mm = 0.0;
    double rss_3sigma_plus_minus_mm = 0.0;
    double min_gap_wc_mm = 0.0;
    double cpk_rss = 0.0; // One-sided lower capability index when defined.
    bool rss_passes_zero_interference = false;
    bool cpk_rss_defined = false;
};

struct BomBalloonEntry {
    int item_no = 1;
    std::string part_name;
    int qty = 1;
    std::string material;
};

struct IsoDrawingResult {
    bool valid = false;
    std::string svg_content;
    int views_generated = 4; // Front, Top, Side, Section A-A
    int balloons_placed = 0;
    bool has_gdt_frame = true;
    bool has_weld_symbol = true;
};

// 50,000-Part Heterogeneous Assembly Spatial Octree Out-of-Core LoD Culling & LRU Memory Budget Benchmark
OctreeLodBenchmarkResult benchmark_50k_assembly_octree_lod(int n_parts = 50000);

// Scalar signed tolerance chain. RSS assumes independent contributors whose
// tolerance half-widths each represent three standard deviations.
ToleranceStackupResult solve_tolerance_stackup_1d_3d(
    const std::vector<ToleranceContributor> &chain,
    double spec_min_clearance_mm = 0.05);

// Automated ISO 128 / ASME Y14.5 Multi-View (Front/Top/Side/Section A-A) + Datum/GD&T + Weld + BOM Balloon SVG Generator
IsoDrawingResult generate_iso_y14_5_production_drawing(
    const std::string &part_title,
    std::array<double, 3> size_mm,
    const std::vector<BomBalloonEntry> &bom,
    const std::string &out_svg_path = "");

} // namespace lab
