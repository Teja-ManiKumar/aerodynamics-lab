#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace lab {

struct LiveVlmWingSpec {
    double wingspan_m = 1.65;
    double root_chord_m = 0.28;
    double tip_chord_m = 0.16;
    double sweep_deg = 12.0;
    double dihedral_deg = 4.5;
    double twist_tip_deg = -2.5;
    double camber_pct = 2.0;
    double airspeed_m_s = 25.0;
    double rho_kg_m3 = 1.225;
    double alpha_deg = 4.0;
    double cg_x_frac = 0.28;
    int n_span = 14;
};

struct LivePolarResult {
    bool valid = false;
    double elapsed_ms = 0.0;
    double s_ref_m2 = 0.0;
    double mac_m = 0.0;
    double aspect_ratio = 0.0;
    double cl = 0.0;
    double cd_induced = 0.0;
    double cd_total = 0.0;
    double cm_cg = 0.0;
    double oswald_e = 0.85;
    double static_margin_pct = 10.0;
    std::vector<double> span_y_m;
    std::vector<double> span_cl;
    std::vector<float> alpha_sweep_deg;
    std::vector<float> cl_sweep;
    std::vector<float> cd_sweep;
    std::vector<float> cm_sweep;
};

struct BrepVertex {
    std::array<double, 3> pos_m{0.0, 0.0, 0.0};
};

struct BrepTri {
    std::uint32_t i0 = 0, i1 = 0, i2 = 0;
    int face_id = 0;
};

struct BrepEdge {
    std::uint32_t v0 = 0, v1 = 0;
    int face_a = 0;
    int face_b = -1;
};

struct BrepBody {
    bool valid = false;
    bool euler_watertight = false;
    int euler_characteristic = 2; // V - E + F
    int n_faces = 0;
    double volume_m3 = 0.0;
    double surface_area_m2 = 0.0;
    std::array<double, 3> cog_m{0.0, 0.0, 0.0};
    std::vector<std::array<float, 3>> verts;
    std::vector<std::uint32_t> indices;
    std::vector<int> tri_face_ids;
    std::vector<BrepEdge> crease_edges;
    std::string kernel_tag = "C++20_HalfEdge_BRep";
};

struct HlrProjectedSegment {
    std::array<float, 2> p0{0.0f, 0.0f};
    std::array<float, 2> p1{0.0f, 0.0f};
    bool hidden = false;
    int face_id = 0;
};

struct ParametricHardwareEntry {
    std::string sku;
    std::string category;
    std::string standard;
    double nominal_mm = 3.0;
    double length_mm = 12.0;
    double mass_g = 1.5;
};

// Instantaneous <10 ms C++20 3D Vortex-Lattice Method (VLM) lift, induced drag, static margin & alpha sweep.
LivePolarResult solve_vlm_live_polar(const LiveVlmWingSpec &spec);

// Evaluate rational bicubic NURBS surface patch S(u, v) cleanly in C++20.
std::array<double, 3> evaluate_nurbs_surface(
    const std::vector<std::vector<std::array<double, 4>>> &ctrl_net_xyzw,
    double u,
    double v);

// In-process C++20 Half-Edge B-Rep operations (Extrude, Revolve, Loft, Fillet with rolling-ball clamping).
enum class BrepBoolOp {
    Union = 0,
    Cut = 1,
    Intersect = 2,
};

BrepBody brep_extrude_profile(const std::vector<std::array<double, 2>> &poly_xy, double depth_m);
BrepBody brep_revolve_profile(const std::vector<std::array<double, 2>> &poly_rz, double angle_deg = 360.0, int segs = 28);
BrepBody brep_loft_profiles(const std::vector<std::vector<std::array<double, 3>>> &sections);
BrepBody brep_fillet_edges(const BrepBody &body, double radius_m = 0.005, bool auto_clamp = true);
BrepBody brep_variable_fillet_edges(const BrepBody &body, double radius_start_m = 0.002, double radius_end_m = 0.008, bool auto_clamp = true);
BrepBody brep_shell_solid(const BrepBody &body, double thickness_m = 0.003);
BrepBody brep_heal_solid(const BrepBody &body, double weld_eps_m = 1e-5);
BrepBody brep_boolean_op(const BrepBody &a, const BrepBody &b, BrepBoolOp op, int grid_res = 22);
bool has_direct_cpp_occt_kernel();

// Native C++20 STEP AP214 ASCII B-Rep export and import (zero Python subprocess required).
std::string export_brep_to_step_ap214(const BrepBody &body, const std::string &part_name = "AerolabPart");
BrepBody import_step_ap214_to_mesh(const std::string &step_text);

// Native C++20 BVH-raycast Hidden-Line Removal (HLR) orthographic view projector for associative 2D drawings.
std::vector<HlrProjectedSegment> project_orthographic_hlr(
    const BrepBody &body,
    int view_axis = 2); // 0=Front(+X), 1=Side(+Y), 2=Top(+Z)

// Expanded parametric C++ hardware catalog (1,250+ ISO/AN/MS/NAS/Bearing/UAV items).
std::vector<ParametricHardwareEntry> generate_parametric_hardware_catalog();

} // namespace lab
