#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace lab {

struct ConvergentEditResult {
    bool valid = false;
    int merged_facets = 0;
    int boundary_edges = 0;
    int non_manifold_edges = 0;
    int degenerate_facets = 0;
    double base_volume_cm3 = 0.0;
    double edited_volume_cm3 = 0.0;
    double volume_delta_pct = 0.0;
    bool watertight = false;
};

struct ClassAMicronSculptResult {
    bool valid = false;
    int control_pts_u = 5;
    int control_pts_v = 5;
    double rms_fit_error_um = 0.0;
    double max_g1_kink_deg = 0.0;
    bool micron_tolerance_ok = false;
};

struct PmiFaiItem {
    int balloon_id = 0;
    std::string characteristic;
    std::string view_plane;
    std::string gdt_symbol;
    double nominal_mm = 0.0;
    double tol_plus_mm = 0.0;
    double tol_minus_mm = 0.0;
    double measured_mm = 0.0;
    bool measurement_supplied = false;
    bool in_tolerance = false;
};

struct PmiFaiResult {
    bool valid = false;
    int total_characteristics = 0;
    int measured_characteristics = 0;
    int passed_characteristics = 0;
    std::vector<PmiFaiItem> fai_table;
    bool as9102_complete = false;
    std::string status = "UNMEASURED_PLAN_ONLY";
};

struct AeroSheetMetalResult {
    bool valid = false;
    double developed_blank_mm = 0.0;
    double joggle_runout_mm = 0.0;
    double rib_flange_buckling_fos = 0.0;
    double min_bend_radius_mm = 0.0;
    bool bend_ok = false;
};

struct RoutingDrcResult {
    bool valid = false;
    int nodes_routed = 0;
    double total_run_length_m = 0.0;
    double min_achieved_bend_r_mm = 0.0;
    double pressure_drop_kpa = 0.0;
    int drc_violations = 0;
    std::vector<std::array<double, 3>> waypoints_m;
    bool drc_passed = false;
};

struct KnowledgeRuleCheck {
    std::string rule_id;
    std::string description;
    double actual_value = 0.0;
    double limit_value = 0.0;
    bool passed = true;
};

struct KnowledgewareAuditResult {
    bool valid = false;
    int total_rules = 0;
    int passed_rules = 0;
    bool all_passed = false;
    std::vector<KnowledgeRuleCheck> checks;
};

// Convergent hybrid Facet + B-Rep CSG union & Synchronous face push/pull volume calculation on arbitrary mesh
ConvergentEditResult solve_convergent_synchronous_edit_on_mesh(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const std::vector<int> &tri_face_ids,
    int target_face_id,
    double pull_offset_mm = 4.0);
ConvergentEditResult solve_convergent_synchronous_edit(double pull_offset_mm = 4.0, double boss_radius_mm = 18.0);

// Micron-tolerance 5x5 Class-A Bezier control-point fit + G1/G2 sculpting on arbitrary surface vertices
ClassAMicronSculptResult sculpt_class_a_bezier_surface_on_mesh(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const std::vector<int> &tri_face_ids,
    int target_face_id,
    double sculpt_bump_um = 4.5);
ClassAMicronSculptResult sculpt_class_a_bezier_surface(double crown_height_mm = 12.0, double sculpt_bump_um = 4.5);

// Bidirectional 2D Drawing -> 3D MBD PMI View Migration + AS9102 First Article Inspection (FAI) from live CAD bounds/faces.
// Without measured_overrides_mm, builds characteristic plan only with as9102_complete=false (never synthesizes measurements).
PmiFaiResult convert_2d_drawing_to_3d_pmi_and_fai_from_bounds(
    std::array<double, 3> bmin_m,
    std::array<double, 3> bmax_m,
    int n_cyl_faces = 2,
    int n_planar_faces = 4,
    const std::vector<double> &measured_overrides_mm = {});
PmiFaiResult convert_2d_drawing_to_3d_pmi_and_fai(
    double span_mm = 1650.0,
    double root_chord_mm = 280.0,
    const std::vector<double> &measured_overrides_mm = {});

// Aerospace Sheet Metal (aero rib/flange, skin joggle, non-straight brake bend & K-factor)
AeroSheetMetalResult solve_aerospace_sheet_metal_features(double thickness_mm = 1.6, double joggle_depth_mm = 2.0, double flange_h_mm = 22.0);

// 2D Schematic-Driven 3D Routing with Obstacle A* & Live Multi-Discipline DRC (Bend Radius, Flow, Interference)
RoutingDrcResult solve_schematic_to_3d_routing_drc(double tube_od_mm = 10.0, double flow_lpm = 6.5, double min_bend_mult = 3.0);

// No-Code Aerospace Knowledgeware Quality Rules Engine (spar, e/D edge distance, flutter, C-rate, bend radius)
KnowledgewareAuditResult evaluate_knowledgeware_rules(double edge_dist_ratio = 2.0, double flutter_ratio = 1.45, double c_rate = 3.2, double bend_r_t = 2.5);

} // namespace lab
