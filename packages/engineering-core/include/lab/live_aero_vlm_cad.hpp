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
    double temperature_k = 288.15;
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
    double sound_speed_m_s = 0.0;
    double cd_inviscid_trefftz = 0.0;
    double cd_empirical_profile = 0.0;
    std::string inviscid_model_label = "3D_Prandtl_Weissinger_Horseshoe_VLM";
    std::string viscous_stall_caveat = "Empirical_Kirchhoff_Stall_Past13Deg_And_Assumed_Cd0_014";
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
    int nurbs_surfaces_parsed = 0;
    int analytic_surfaces_parsed = 0;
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

// Coupled 2-Way Aero-Structural FSI + Electro-Thermal Propulsion Mission Loop (C++20)
struct CoupledFsiThermalConfig {
    LiveVlmWingSpec aero;
    double youngs_modulus_pa = 70.0e9;
    double spar_thickness_m = 0.008;
    double ambient_temp_k = 293.15;
    double battery_r0_ohm = 0.032;
    double motor_r_ohm = 0.045;
    double mission_duration_s = 120.0;
    double prop_efficiency = 0.74;
};

struct CoupledFsiThermalResult {
    bool valid = false;
    bool fsi_converged = false;
    int fsi_iterations = 0;
    double wingtip_deflection_mm = 0.0;
    double elastic_tip_twist_deg = 0.0;
    double rigid_cl = 0.0;
    double aeroelastic_cl = 0.0;
    double flutter_q_ratio = 1.0;
    double peak_battery_temp_c = 20.0;
    double peak_motor_temp_c = 20.0;
    double end_voltage_v = 22.2;
    double thrust_derate_pct = 0.0;
};

CoupledFsiThermalResult solve_coupled_fsi_thermal_mission(const CoupledFsiThermalConfig &cfg);

// Expanded parametric C++ hardware catalog (1,250+ ISO/AN/MS/NAS/Bearing/UAV items).
std::vector<ParametricHardwareEntry> generate_parametric_hardware_catalog();

} // namespace lab
