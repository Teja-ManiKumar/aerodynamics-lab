#pragma once

#include "lab/mechanical_mates.hpp"
#include "lab/standard_library.hpp"
#include "lab/flight_sciences_ext.hpp"
#include "lab/controls_and_systems.hpp"
#include "lab/subsystems_and_survivability.hpp"
#include "lab/whole_aircraft.hpp"
#include "lab/viscous_3d_cfd.hpp"
#include "lab/nonlinear_fea.hpp"
#include "lab/fea_enterprise_pro.hpp"
#include "lab/spatial_bvh.hpp"
#include "lab/industrial_extensions.hpp"
#include "lab/live_aero_vlm_cad.hpp"
#include "lab/unstructured_compressible_rans.hpp"
#include "lab/cfd_multiphysics_pro.hpp"
#include "lab/control_compiler_pro.hpp"
#include "lab/engineering_document.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace aerolab {

enum class VehicleFamily {
    Multirotor = 0,
    FixedWing = 1,
    Helicopter = 2,
    VTOL = 3,
    CustomPart = 4,
    Benchmark200 = 5,
    Seaplane = 6,
    Jet = 7,
    InsectFlapper = 8,
    MorphingWing = 9,
    CargoUAV = 10,
    Tailsitter = 11,
    FlyingWing = 12,
    RocketSpacecraft = 13,
    Airliner = 14,
    HumanScale = 15,
    Benchmark2000 = 16,
};

enum class ViewportLayout {
    Single3D = 0,
    Ortho4View = 1,
};

enum class ShadingMode {
    ShadedEdges = 0,
    ShadedOnly = 1,
    Wireframe = 2,
    SurfaceCp = 3,
    StressVonMises = 4,
    ZebraStripes = 5,
    SurfaceCurvature = 6,
    PlasticCompositeDamage = 7,
    ViscousYPlusThermal = 8,
};

enum class UiContextMode {
    Project = 0,
    Design = 1,
    Assembly = 2,
    Simulation = 3,
    Results = 4,
    Experiments = 5,
};

enum class GraphicsQualityPreset {
    Low = 0,
    Medium = 1,
    High = 2,
    Custom = 3,
};

enum class ColormapPreset {
    ParaViewCoolWarm = 0,
    Viridis = 1,
    Plasma = 2,
    Turbo = 3,
};

enum class ScalarFieldId {
    None = 0,
    Cp = 1,
    StressVonMises = 2,
    WallYPlus = 3,
    CurvatureH = 4,
    PlasticStrain = 5,
    DamageGlobalSummary = 6,
};

enum class ComponentValidityKind {
    ExactBrep = 0,
    ProceduralParametric = 1,
    ImportedMesh = 2,
    DecorativeOverlay = 3,
    Suppressed = 4,
};

struct PbrAppearance {
    std::string preset_id = "anodized_alu";
    std::array<float, 3> base_color{0.72f, 0.76f, 0.82f}; // sRGB 0..1 UI tint
    float metalness = 0.35f;
    float roughness = 0.38f;
    float f0 = 0.04f;
    float opacity = 1.0f;
};

struct GraphicsSettings {
    GraphicsQualityPreset preset = GraphicsQualityPreset::High;
    bool enable_shadows = true;
    int msaa_samples = 4; // 0, 2, 4
    bool enable_ssao = true;
    float ssao_radius_m = 0.06f;
    float ssao_strength = 0.48f;
    bool enable_reflections = true;
    bool enable_transparency = true;
    bool enable_section_caps = true;
    bool enable_decorative_overlays = true;
    float visual_tessellation_scale = 1.0f; // presentation-only multiplier [0.5..2.0], NEVER affects analysis
    bool perspective_projection = true;
    ColormapPreset colormap = ColormapPreset::ParaViewCoolWarm;
    bool unlit_scientific = true;
    bool auto_scalar_range = true;
};

struct ScalarTransferFunction {
    ScalarFieldId field = ScalarFieldId::None;
    ColormapPreset preset = ColormapPreset::ParaViewCoolWarm;
    float data_min = -1.2f;
    float data_max = 1.0f;
    float disp_min = -1.2f;
    float disp_max = 1.0f;
    int valid_count = 0;
    int nan_count = 0;
    int below_min_count = 0;
    int above_max_count = 0;
    bool available = false;
    bool is_global_only = false;
    bool unlit_scientific = true;
    std::string field_label = "Cp";
    std::string units_label = "-";
    std::string status_note;
};

enum class DisplayUnitSystem {
    MetricSI = 0,
    AviationImperial = 1,
};

enum class CadNavPreset {
    Standard = 0,
    Fusion360 = 1,
    SolidWorks = 2,
    Blender = 3,
    SiemensNX = 4,
};

struct VisualCtrlNodeState {
    bool operator==(const VisualCtrlNodeState &) const = default;
    int id = 0;
    std::string block_id;
    std::string kind;
    float x = 40.0f;
    float y = 80.0f;
    double p0 = 1.0;
    double p1 = 0.0;
    double p2 = 0.0;
    int in0 = -1;
    int in1 = -1;
    int in2 = -1;
    int in3 = -1;
};

enum class SketchShapeKind {
    RoundedPlate = 0,
    RingDuct = 1,
    AirfoilSection = 2,
    HexMount = 3,
    CustomPropeller = 4,
    CustomBodyShell = 5,
    FreeformBrep = 6,
};

enum class FreeformEntityKind { Line = 0, Circle = 1, Arc = 2, Spline = 3, Slot = 4, Polygon = 5 };
enum class FreeformConstraintKind {
    Horizontal = 0,
    Vertical = 1,
    Length = 2,
    Radius = 3,
    Fixed = 4,
    Coincident = 5,
    Perpendicular = 6,
    Parallel = 7,
    Tangent = 8,
    Equal = 9,
    Distance = 10,
    Collinear = 11,
    Symmetric = 12,
    Concentric = 13,
    Midpoint = 14,
    Angle = 15,
    CurvatureG3 = 16,
};
enum class FreeformOpKind {
    ExtrudeBoss = 0,
    ExtrudeCut = 1,
    Revolve = 2,
    Loft = 3,
    Fillet = 4,
    Chamfer = 5,
    Shell = 6,
    Sweep = 7,
    AeroLoft = 8,
    SubdivShell = 9,
    DirectPushPull = 10,
    SheetMetalFlange = 11,
    WeldmentFrame = 12,
    MirrorSolid = 13,
    LinearPattern3d = 14,
    TwistedLoft = 15,
};

struct FreeformSketchEntity {
    std::string id;
    FreeformEntityKind kind = FreeformEntityKind::Line;
    bool construction = false;
    bool closed = true;
    float x0 = 0.0f, y0 = 0.0f;
    float x1 = 0.06f, y1 = 0.0f;
    float radius = 0.015f;
    float start_deg = 0.0f, end_deg = 180.0f;
    std::vector<std::array<float, 2>> spline_pts;
    float width_m = 0.02f;
    int sides = 6;
};

struct FreeformSketchConstraint {
    FreeformConstraintKind kind = FreeformConstraintKind::Length;
    std::string a;
    std::string b;
    int pt_a = 0;
    int pt_b = 0;
    float value = 0.05f;
    float target_x = 0.0f, target_y = 0.0f;
    std::string axis;
};

struct WorkplaneSpec {
    std::string preset = "XY";
    int picked_face_id = -1;
    std::array<float, 3> origin_m{0.0f, 0.0f, 0.0f};
    std::array<float, 3> normal{0.0f, 0.0f, 1.0f};
    std::array<float, 3> u_axis{1.0f, 0.0f, 0.0f};
    std::array<float, 3> v_axis{0.0f, 1.0f, 0.0f};
    std::string face_topo_id;
};

enum class SketchConstraintStatus {
    UnderConstrained = 0,
    FullyConstrained = 1,
    RedundantlyConstrained = 2,
    Inconsistent = 3,
    Singular = 4,
};

inline const char *sketch_constraint_status_name(SketchConstraintStatus s) {
    switch (s) {
    case SketchConstraintStatus::UnderConstrained: return "UnderConstrained";
    case SketchConstraintStatus::FullyConstrained: return "FullyConstrained";
    case SketchConstraintStatus::RedundantlyConstrained: return "RedundantlyConstrained";
    case SketchConstraintStatus::Inconsistent: return "Inconsistent";
    case SketchConstraintStatus::Singular: return "Singular";
    }
    return "UnderConstrained";
}

enum class GeometryValidityStatus {
    ValidAuthoritative = 0,
    ApproximatePreview = 1,
    Pending = 2,
    Failed = 3,
    Unsupported = 4,
};

inline const char *geometry_validity_status_name(GeometryValidityStatus s) {
    switch (s) {
    case GeometryValidityStatus::ValidAuthoritative: return "ValidAuthoritative";
    case GeometryValidityStatus::ApproximatePreview: return "ApproximatePreview";
    case GeometryValidityStatus::Pending: return "Pending";
    case GeometryValidityStatus::Failed: return "Failed";
    case GeometryValidityStatus::Unsupported: return "Unsupported";
    }
    return "Pending";
}

struct FreeformSketchState {
    std::vector<FreeformSketchEntity> entities;
    std::vector<FreeformSketchConstraint> constraints;
    WorkplaneSpec workplane{};
    int dof = 0;
    int redundant_constraints = 0;
    bool converged = true;
    bool preserved_last_valid_on_fail = false;
    double max_residual = 0.0;
    SketchConstraintStatus constraint_status = SketchConstraintStatus::UnderConstrained;
    std::string solver_diagnostic;
};

struct FreeformCadFeature {
    FreeformOpKind op = FreeformOpKind::ExtrudeBoss;
    bool suppressed = false;
    bool symmetric = false;
    float depth_m = 0.030f;
    float angle_deg = 360.0f;
    float radius_m = 0.002f;
    float loft_offset_m = 0.060f;
    float loft_scale = 0.55f;
    std::vector<int> target_indices;
    FreeformSketchState sketch{};
    float k_factor = 0.44f;
    float flange_length_m = 0.025f;
    std::string mirror_plane = "YZ";
    int pattern_count = 3;
    std::array<float, 3> pattern_step_m{0.05f, 0.0f, 0.0f};
};

struct InsertedLibraryPart {
    std::string instance_id;
    std::string catalog_id;
    std::string name;
    std::string category;
    lab::StandardPartShape shape = lab::StandardPartShape::MotorCan;
    double mass_kg = 0.01;
    float od_mm = 20.0f;
    float id_mm = 5.0f;
    float length_mm = 20.0f;
    float width_mm = 20.0f;
    float height_mm = 10.0f;
    int blades = 2;
    float pitch_deg = 15.0f;
    std::array<float, 3> pos_m{0.0f, 0.0f, 0.0f};
    std::array<float, 3> rot_deg{0.0f, 0.0f, 0.0f};
    std::string attached_body_id = "chassis";
    std::string provenance = "UNVERIFIED_ESTIMATE";
    std::string part_def_id;
    std::string parent_instance_id;
    std::array<double, 4> orientation_wxyz{1.0, 0.0, 0.0, 0.0};
    bool has_orientation_quat = false;
};

struct CustomPartParams {
    std::string part_name = "Custom Motor Arm";
    SketchShapeKind sketch_kind = SketchShapeKind::RoundedPlate;
    float width_m = 0.048f;
    float length_m = 0.240f;
    float thickness_m = 0.012f;
    float hole_radius_m = 0.008f;
    bool revolve_360 = false;
    int circular_pattern_count = 1;
    std::string material_name = "Carbon Fiber CFRP";
    float density_kg_m3 = 1550.0f;
    bool custom_density_override = false;
    std::string density_provenance = "material_catalog:cfrp_quasi_iso";
    std::string density_source() const {
        if (custom_density_override && (density_provenance.empty() || density_provenance.starts_with("material_catalog:"))) {
            return "UNVERIFIED_ESTIMATE:project_custom_density_override";
        }
        return density_provenance;
    }
    bool freeform_mode = false;
    int picked_face_id = -1;
    WorkplaneSpec active_workplane{};
    FreeformSketchState freeform_sketch{};
    std::vector<FreeformCadFeature> freeform_features{};

    bool is_stadium() const {
        return sketch_kind == SketchShapeKind::RoundedPlate && !revolve_360;
    }

    int propeller_blades() const {
        return std::clamp(circular_pattern_count, 2, 6);
    }

    double propeller_preview_volume_m3() const {
        return propeller_blades() * (0.45 * 0.5 * length_m) * width_m * thickness_m;
    }

    bool is_radial_extrusion() const {
        return !revolve_360 &&
               (sketch_kind == SketchShapeKind::RingDuct || sketch_kind == SketchShapeKind::HexMount);
    }

    bool is_revolved_preset() const {
        return revolve_360 && sketch_kind != SketchShapeKind::CustomPropeller &&
               sketch_kind != SketchShapeKind::CustomBodyShell && sketch_kind != SketchShapeKind::FreeformBrep;
    }

    float revolution_outer_radius_m() const {
        return std::max(0.02f, std::max(0.01f, width_m) * 0.5f + std::max(0.02f, length_m) * 0.25f);
    }

    float revolution_inner_radius_m() const {
        return std::clamp(hole_radius_m, 0.002f, revolution_outer_radius_m() * 0.8f);
    }

    const char* extrusion_or_revolution_error() const {
        if (!is_revolved_preset() && sketch_kind != SketchShapeKind::AirfoilSection) return nullptr;
        if (!std::isfinite(length_m) || !std::isfinite(width_m) || !std::isfinite(thickness_m) ||
            length_m <= 0.0f || width_m <= 0.0f || thickness_m <= 0.0f ||
            !std::isfinite(hole_radius_m) || hole_radius_m < 0.0f)
            return "Part requires positive dimensions and a nonnegative bore radius";
        if (circular_pattern_count != 1)
            return "Overlapping part patterns require explicit placement before exact build";
        if (!revolve_360 && hole_radius_m > 0.0f && hole_radius_m <= 0.00005f)
            return "Airfoil rib bore radius must exceed 0.05 mm";
        return nullptr;
    }

    const char* unavailable_exact_preset() const {
        if (sketch_kind == SketchShapeKind::CustomPropeller)
            return "Custom propeller is a preview. Open it as a standalone part and use Author Propeller.";
        if (sketch_kind == SketchShapeKind::CustomBodyShell)
            return "Custom body shell is a preview. Open it as a standalone part and use Create Tapered Shell Sketch.";
        if (sketch_kind == SketchShapeKind::FreeformBrep &&
            (!freeform_mode || (freeform_features.empty() && freeform_sketch.entities.empty())))
            return "Freeform exact CAD requires an authored sketch or feature";
        return nullptr;
    }

    float radial_bore_radius_m() const {
        const float w = std::max(0.01f, width_m);
        const float l = std::max(0.02f, length_m);
        const float hr = std::clamp(hole_radius_m, 0.0f, 0.45f * std::min(w, l));
        if (sketch_kind == SketchShapeKind::RingDuct) {
            return std::max(0.004f, std::min(0.42f * w, hr > 1e-4f ? hr : 0.35f * w));
        }
        return hr > 1e-4f ? hr : 0.0f;
    }

    const char* radial_extrusion_error() const {
        if (!is_radial_extrusion()) return nullptr;
        if (!std::isfinite(length_m) || !std::isfinite(width_m) || !std::isfinite(thickness_m) ||
            length_m <= 0.0f || width_m <= 0.0f || thickness_m <= 0.0f ||
            !std::isfinite(hole_radius_m) || hole_radius_m < 0.0f)
            return "Radial extrusion requires positive dimensions and a nonnegative bore radius";
        if (circular_pattern_count != 1)
            return "Overlapping radial extrusion patterns require explicit placement before exact build";
        if (sketch_kind == SketchShapeKind::HexMount &&
            radial_bore_radius_m() >= std::max(0.01f, width_m) * 0.4330127019f)
            return "Hex mount bore must fit inside its six sides";
        return nullptr;
    }

    const char* stadium_error() const {
        if (!is_stadium()) return nullptr;
        if (!std::isfinite(length_m) || !std::isfinite(width_m) || !std::isfinite(thickness_m) ||
            width_m <= 0 || length_m < width_m || thickness_m <= 0)
            return "Rounded plate requires positive dimensions and length >= width";
        if (!std::isfinite(hole_radius_m) || hole_radius_m < 0 || hole_radius_m >= width_m * 0.5f)
            return "Rounded plate requires 0 <= bore radius < half the width";
        return nullptr;
    }

    const char* parametric_input_error() const {
        if (const char* error = stadium_error()) return error;
        if (const char* error = radial_extrusion_error()) return error;
        return extrusion_or_revolution_error();
    }
};

// A vehicle template owns its geometry, equipment and operating point.
// Switching aircraft must leave the project, environment and CAD edits intact.
struct AircraftPreset {
    std::string project_name = "Quad MN3508 Baseline";
    VehicleFamily family = VehicleFamily::Multirotor;

    // Multirotor / Rotor / VTOL frame
    int rotor_count = 4;
    float arm_length_m = 0.300f;
    float frame_width_m = 0.145f;
    float hub_height_m = 0.048f;
    float prop_diameter_m = 0.381f; // 15 in
    float prop_pitch_deg = 16.0f;
    int prop_blades = 2;
    float vtol_tilt_deg = 0.0f; // 0 = hover, 90 = cruise

    // Fixed-wing / Tail / Fuselage
    float wingspan_m = 1.65f;
    float root_chord_m = 0.28f;
    float tip_chord_m = 0.16f;
    float sweep_deg = 12.0f;
    float dihedral_deg = 4.5f;
    float twist_tip_deg = -2.5f;
    std::string airfoil_code = "2412";
    float fuselage_length_m = 1.12f;
    float fuselage_radius_m = 0.085f;

    // Helicopter main + tail rotor
    float main_rotor_diameter_m = 1.48f;
    float tail_boom_length_m = 0.88f;

    // Propulsion and operating point
    float battery_mass_kg = 1.55f;
    float payload_mass_kg = 0.35f;
    float frame_mass_kg = 1.20f;
    float motor_mass_kg = 0.103f;
    float battery_capacity_ah = 10.0f;
    float battery_r0_ohm = 0.025f;
    int battery_cells_s = 6;
    float rotor_rpm = 4800.0f;
    float alpha_deg = 5.5f;
    float airspeed_m_s = 18.0f;
    int motor_cooling_grade = 1;      // 0=Poor, 1=Medium, 2=Good (eCalc style)

    // Preloaded hardware catalog selector (designers invent airframe/wings/props/hulls, not motors/batteries/turbines)
    int hardware_catalog_idx = 0;     // 0=MN3508+6S, 1=ECOII+4S, 2=70mmEDF+6S, 3=MicroCoreless+1S, 4=KingTechK45, 5=JetCatP100

    std::string active_propulsion_part_id = "motor_mn3508_kv380";
    std::string active_battery_part_id = "bat_6s_10000_hv";

    // Seaplane / Hydrodynamics
    float float_beam_m = 0.14f;
    float float_deadrise_deg = 18.0f;
    float water_chop_m = 0.04f;

    // Jets / Compressible High-Speed & Coupled Cycle
    float jet_throttle_pct = 85.0f;
    float wing_tc_ratio = 0.09f;
    float intake_area_m2 = 0.0032f;
    float nozzle_area_ratio = 1.15f;
    float fuel_mass_kg = 0.85f;

    // Cargo Package Carrier & Creator Archetypes (Jays_rcgarage / dRehmFlight / Project-Air)
    float cargo_mass_kg = 1.80f;
    float cable_length_m = 1.20f;
    bool payload_released = false;
    float transition_pitch_deg = 70.0f;
    float duct_area_ratio = 1.0f;

    // Standards BOM: ISO 4762 Fasteners (0=M2, 1=M2.5, 2=M3, 3=M4, 4=M5, 5=M6) & AWG Wire
    int screw_size_idx = 2;
    bool titanium_screws = false;
    int wire_awg = 12;

    // Multiphysics: RF Telemetry, Stealth RCS & Helicopter VRS Descent
    float rf_distance_km = 2.5f;
    bool stealth_shaping = false;
    float heli_descent_m_s = 0.0f;

    bool vortex_generators = false;
    bool use_stealth_ram = true;
    float ram_thickness_mm = 1.8f;
    float lightning_ka = 200.0f;
    float orbit_target_alt_km = 35786.0f;
    float hyd_pressure_bar = 207.0f;
    int redundant_fcc_channels = 3;
    float initial_crack_mm = 1.2f;

    // Alternative Propulsion (Blackbird Speed / Neuronautics Toroidal / Ion EHD / Cyclorotor)
    int alt_prop_mode = 0; // 0=Conventional/Toroidal Prop, 1=Ion (EHD) Thruster, 2=Cyclorotor Drum
    bool toroidal_prop_enabled = false;
    float ehd_voltage_kv = 32.0f;
    float ehd_gap_mm = 25.0f;
    float cyclorotor_rpm = 1650.0f;

    // Bench-Calibrated Measured Hardware Overrides (mass scale, thrust stand, R0 IR meter)
    bool use_bench_calibration = false;
    float cal_measured_mass_kg = 0.0f;
    float cal_measured_max_thrust_n = 0.0f; // Project-wide thrust ceiling in N; zero means no declaration.
    float cal_measured_r0_ohm = 0.0f;
    float cal_measured_hover_a = 0.0f;

    // Phase 4: Multi-Stage Rockets, Orbital & Hypersonic Re-entry
    float rocket_stage1_prop_kg = 18500.0f;
    float rocket_stage2_prop_kg = 4200.0f;
    float rocket_isp1_s = 295.0f;
    float rocket_thrust_kn = 340.0f;
    float rocket_nose_radius_m = 0.85f;
    float reentry_speed_km_s = 7.65f;
    float reentry_alt_km = 68.0f;
    bool jet_afterburner = false;
    bool jet_ramjet = false;
    bool rocket_saturn_v_preset = false;

    // X-65 Active Flow Control & Universal Invention Composer
    bool afc_enabled = false;
    int afc_slots = 14;
    float afc_bleed_pct = 4.6f;
    bool afc_backup_flaps_locked = true;
    int inventor_preset_idx = 0; // 0=X-65 Fluidic Crane, 1=Hybrid Quad+AFC VTOL

    // Phase 2: Human-Scale & Crewed Systems (Pilot mass explicitly distinct from apparatus AUW)
    int human_scale_mode = 0; // 0=eVTOL Redundant, 1=Daedalus HPA, 2=Bio-Human Hover Study
    float pilot_mass_kg = 60.0f;
    float brs_canopy_area_m2 = 105.0f;
    float brs_deploy_alt_m = 80.0f;
    float seat_stroke_m = 0.28f;

    // Tiny Insect-Sized Flapping & Morphing MAV (Uncrewed)
    float flap_freq_hz = 40.0f;
    float stroke_amp_deg = 78.0f;
    float morph_tuck_pct = 0.0f;
    float wing_asymmetry_diff = 0.0f;
    float tail_spread_pct = 70.0f;
    float tail_tilt_deg = 5.0f;
    bool animate_flapping = false;
    float flap_anim_phase_rad = 0.0f;
};

struct AircraftDesignParams : AircraftPreset {
    // Project environment
    float rain_mm_h = 0.0f;
    float oat_c = 25.0f;
    float altitude_asl_m = 0.0f;
    float wind_x_m_s = 0.0f;
    float wind_y_m_s = 0.0f;
    float turbulence_pct = 10.0f;     // Gust / chaotic wind margin [0..50 %]
    float mfg_tolerance_pct = 5.0f;   // Manufacturing tolerance / defect margin [0..25 %]

    // Virtual Dual-Stick + USB HID RC Controller & Live Visual Motion / CAD Kinematics
    bool show_rc_hud = false;
    bool use_usb_joystick = false;
    float rc_throttle = 0.65f;
    float rc_yaw = 0.0f;
    float rc_pitch = 0.0f;
    float rc_roll = 0.0f;
    float spin_phase_rad = 0.0f;
    float explode_factor = 0.0f;
    bool motion_study_active = false;
    float motion_study_time_s = 0.0f;
    bool show_streamlines = true;

    // Extended Multi-Discipline Suites (Controls, Stealth/EMC, Subsystems, Sizing, CAM/Orbital)
    bool show_engineering_suites = false;
    int suites_active_tab = -1; // -1=user, 0=Viscous CFD, 1=NL FEA, 2=Class-A/PDM, 3=V&V/AMR/Adjoint, 4=Opt/PSD/Icing
    bool show_pfd_hud = false;
    DisplayUnitSystem unit_system = DisplayUnitSystem::MetricSI;
    PbrAppearance custom_part_appearance{};
    bool show_cfd_isosurface = false;
    int isosurface_field_kind = 1; // 0=Mach, 1=Cp
    float isosurface_value = -0.04f;
    std::array<float, 3> probe_pos_m{0.05f, 0.25f, 0.08f};

    // Editable Part Studio feature
    CustomPartParams active_part{};
    bool attach_custom_part = false;

    bool has_custom_rotors() const {
        return family == VehicleFamily::Multirotor && attach_custom_part &&
               active_part.sketch_kind == SketchShapeKind::CustomPropeller;
    }

    float installed_prop_diameter_m() const {
        return has_custom_rotors() ? active_part.length_m : prop_diameter_m;
    }

    int installed_prop_blades() const {
        return has_custom_rotors() ? active_part.propeller_blades() : prop_blades;
    }

    // Standard Part & Propulsion Library + Full Multi-Body Mechanical Mates
    std::vector<InsertedLibraryPart> inserted_parts{};
    std::vector<lab::RigidBodyNode> mate_bodies{};
    std::vector<lab::MechanicalMateSpec> mechanical_mates{};
    bool show_mate_gizmos = false;
    bool animate_mates = false;
    float mate_anim_time_s = 0.0f;

    // Full 3D Viscous CFD, Nonlinear/Composite FEA, Class-A Surfacing & Native PDM Vault controls
    std::string structural_material_id = "cfrp_quasi_iso";
    double structural_youngs_modulus_pa = 45.0e9;
    double structural_yield_mpa = 500.0;
    int viscous_cfd_closure = 1; // 0=Laminar, 1=RANS k-omega SST, 2=DDES Hybrid, 3=Smagorinsky LES
    int viscous_cfd_res = 1;     // 0=Coarse (24x14x12), 1=Medium (32x18x14), 2=Fine (44x24x18)
    static constexpr int viscous_grid_iterations(int tier) {
        return tier == 0 ? 240 : tier == 2 ? 720 : 420;
    }
    int viscous_cfd_max_iters = viscous_grid_iterations(viscous_cfd_res);
    void set_viscous_grid(int tier) {
        viscous_cfd_res = tier;
        viscous_cfd_max_iters = viscous_grid_iterations(tier);
    }
    float viscous_cfd_cont_tol = 5e-4f;
    float viscous_cfd_mom_tol = 1e-3f;
    float wall_heat_flux_w_m2 = 0.0f;
    float cfd_turbulence_intensity_pct = 1.5f;
    float cfd_wall_roughness_mm = 0.0f;
    float cfd_outlet_gauge_pa = 0.0f;
    bool cfd_include_rotors = true;
    int nonlinear_fea_mode = 2;  // 0=TotalLagrangian, 1=J2Plastic, 2=ProgressiveCompositeCDM, 3=BirdStrikeContact
    float fea_load_factor_g = 4.5f;
    float bird_velocity_m_s = 45.0f;
    float bird_mass_kg = 0.45f;
    bool show_class_a_gordon = false;
    std::vector<lab::CompositePlySpec> composite_plies{
        {"T700_EPOXY_UD", 0.0, 0.15},   {"T700_EPOXY_UD", 45.0, 0.15},
        {"T700_EPOXY_UD", -45.0, 0.15}, {"T700_EPOXY_UD", 90.0, 0.15},
        {"T700_EPOXY_UD", 90.0, 0.15},  {"T700_EPOXY_UD", -45.0, 0.15},
        {"T700_EPOXY_UD", 45.0, 0.15},  {"T700_EPOXY_UD", 0.0, 0.15},
    };
    std::string pdm_user = "lead_eng";
    std::string pdm_status_line = "Vault idle (Rev A IN_WORK)";

    // Arbitrary-3D Conformal Mesh & Viewport Face-Picked BC Assignments
    int pick_face_action = 0; // 0=SketchPlane, 1=FeaFixedSPC, 2=FeaLoadFace
    int conformal_mesh_tier = 1; // 0=Coarse, 1=Medium (~25k adaptive), 2=Fine
    std::vector<int> fea_fixed_face_ids{};
    std::vector<int> fea_loaded_face_ids{};
    std::vector<int> cfd_inlet_face_ids{};
    std::vector<int> cfd_outlet_face_ids{};
    bool has_cad_flow_port_picks() const {
        return !cfd_inlet_face_ids.empty() || !cfd_outlet_face_ids.empty();
    }

    // Interactive Post-Processing, Transform Gizmos & Pro Productivity Windows
    bool show_transform_gizmo = false;
    int gizmo_axis = 0; // 0=X, 1=Y, 2=Z
    std::array<float, 3> transform_offset_m{0.0f, 0.0f, 0.0f};
    bool show_isosurface = false;
    float iso_threshold = -0.35f;
    bool show_velocity_vectors = true;
    bool lock_scalar_range = false;
    float scalar_range_min = -1.2f;
    float scalar_range_max = 1.0f;
    bool open_unified_workflow = false;
    bool open_node_editor = false;
    bool open_drawing_sheet = false;
    bool open_variables_window = false;
    bool open_python_console = false;
    bool open_tutorial_gallery = false;
    bool open_polar_convergence = false;
    bool open_peer_sharing = false;
    CadNavPreset nav_preset = CadNavPreset::Standard;
    std::vector<VisualCtrlNodeState> ctrl_nodes{
        {0, "theta_ref", "input", 36.0f, 52.0f, 0.2, 0.0, 0.0, -1, -1, -1, -1},
        {1, "theta", "input", 36.0f, 134.0f, 0.0, 0.0, 0.0, -1, -1, -1, -1},
        {2, "airspeed", "input", 36.0f, 216.0f, 18.0, 0.0, 0.0, -1, -1, -1, -1},
        {3, "fsm_enable", "input", 36.0f, 294.0f, 1.0, 0.0, 0.0, -1, -1, -1, -1},
        {4, "err_sum", "sum", 210.0f, 92.0f, 1.0, -1.0, 0.0, 0, 1, -1, -1},
        {5, "kp_gain", "gain", 376.0f, 56.0f, 2.4, 0.0, 0.0, 4, -1, -1, -1},
        {6, "ki_int", "integrator", 376.0f, 146.0f, 0.45, -0.35, 0.35, 4, -1, -1, -1},
        {7, "pid_mix", "sum", 538.0f, 96.0f, 1.0, 1.0, 0.0, 5, 6, -1, -1},
        {8, "zero_cmd", "constant", 376.0f, 240.0f, 0.0, 0.0, 0.0, -1, -1, -1, -1},
        {9, "fsm_gate", "mode_switch", 698.0f, 152.0f, 8.0, 0.0, 0.0, 2, 3, 7, 8},
        {10, "act_sat", "saturation", 864.0f, 152.0f, -0.85, 0.85, 0.0, 9, -1, -1, -1},
    };
    int ctrl_output_node_id = 10;
};

struct FeatureNode {
    std::string id;
    std::string label;
    std::string kind; // "Sketch", "Extrude", "Revolve", "WingLoft", "RotorArray", "PartSwap", "Fuselage"
    bool suppressed = false;
    bool failed = false;
    std::string error_detail;
};

struct AssemblyPartSummary {
    std::string name;
    std::string category;
    double mass_kg = 0.0;
    std::array<double, 3> position_m{0.0, 0.0, 0.0};
    bool is_custom_part = false;
    std::array<float, 3> half_extents_m{0.03f, 0.03f, 0.03f};
    std::uint32_t solid_id = 0;
    bool visible = true;
    bool suppressed = false;
    ComponentValidityKind validity = ComponentValidityKind::ProceduralParametric;
    std::string provenance = "PARAMETRIC";
    PbrAppearance appearance{};
    std::uint32_t solid_count = 1;

    bool owns_solid(std::uint32_t id) const {
        return solid_id != 0 && id >= solid_id && id - solid_id < solid_count;
    }
};

struct MeshVertex {
    float px, py, pz;
    float nx, ny, nz;
    float r, g, b;
    float cp; // normalized pressure coefficient scalar [-1.5 .. 1.0]
};

struct EdgeVertex {
    float px, py, pz;
    float r, g, b;
};

struct BrepFaceMeta {
    int face_id = 0;
    std::string topo_id;
    std::string kind = "plane";
    double area_m2 = 0.0;
    std::array<float, 3> center_m{0.0f, 0.0f, 0.0f};
    std::array<float, 3> normal{0.0f, 0.0f, 1.0f};
    std::array<float, 3> u_axis{1.0f, 0.0f, 0.0f};
    std::array<float, 3> v_axis{0.0f, 1.0f, 0.0f};
};

struct FreeformBrepCache {
    bool has_occt_mesh = false;
    bool occt_exact_brep = false;
    GeometryValidityStatus validity_status = GeometryValidityStatus::Pending;
    std::uint64_t design_rev_hash = 0;
    std::vector<MeshVertex> vertices;
    std::vector<std::uint32_t> indices;
    std::vector<int> tri_face_ids;
    std::vector<EdgeVertex> edges;
    std::vector<BrepFaceMeta> faces;
    double volume_m3 = 0.0;
    double mass_kg = 0.0;
    std::array<double, 3> cog_m{0.0, 0.0, 0.0};
    std::string status_summary = "No OCCT B-rep build yet";
    std::string failure_reason;
    std::string failed_feature_id;
    std::uint64_t last_valid_rev_hash = 0;
    bool healing_applied = false;
    std::string healing_disclosure;
    std::vector<std::string> ambiguous_topo_refs;
    std::vector<std::string> unresolved_topo_refs;
    bool last_valid_available = false;
    std::uint64_t last_attempted_rev_hash = 0;
    std::vector<MeshVertex> last_valid_vertices;
    std::vector<std::uint32_t> last_valid_indices;
    std::vector<int> last_valid_tri_face_ids;
    std::vector<EdgeVertex> last_valid_edges;
    std::vector<BrepFaceMeta> last_valid_faces;
    double last_valid_volume_m3 = 0.0;
    double last_valid_mass_kg = 0.0;
    bool last_valid_healing_applied = false;
    std::string last_valid_healing_disclosure;
    std::array<double, 3> last_valid_cog_m{0.0, 0.0, 0.0};
};

struct EmbeddedCfdFeaCache {
    bool has_field = false;
    bool has_viscous_3d = false;
    bool has_nonlinear_fea = false;
    std::uint64_t design_rev_hash = 0;
    std::uint64_t document_revision = 0;
    std::string project_id;
    std::string engineering_input_sha256;
    std::string request_sha256;
    std::string result_sha256;
    std::string computational_mesh_sha256;
    std::string boundary_conditions_sha256;
    std::string analysis_mesh_sha256;
    std::vector<std::uint32_t> surface_to_analysis_triangle;
    std::string active_study_id;
    std::string cfd_result_sha256;
    std::string cfd_source_study_id;
    bool structural_loaded_from_cfd = false;
    std::string aero_solver_label;
    std::string structural_solver_label;
    std::string structural_material_id;
    double structural_youngs_modulus_pa = 0.0;
    int n_aero_panels = 0;
    int n_fluid_cells = 0;
    int n_boundary_cut_cells = 0;
    int n_actual_prism_cells = 0;
    int n_solid_elems = 0;
    std::string cfd_mesh_refusal_reason{};
    std::string viscous_mesh_failure_detail;
    double integrated_cl = std::numeric_limits<double>::quiet_NaN();
    double integrated_cd = std::numeric_limits<double>::quiet_NaN();
    double cfd_ref_dynamic_pressure_pa = 0.0;
    double cfd_ref_pressure_pa = 0.0;
    double peak_suction_cp = 0.0;
    double peak_vm_mpa = std::numeric_limits<double>::quiet_NaN();
    double max_disp_mm = std::numeric_limits<double>::quiet_NaN();
    double structural_fos = std::numeric_limits<double>::quiet_NaN();
    double min_y_plus_val = 0.0;
    double max_y_plus_val = 0.0;
    double global_damage_fi = 0.0;
    std::vector<float> panel_cp;
    std::vector<float> panel_vm_mpa;
    std::vector<float> panel_cf;
    std::vector<float> panel_y_plus;
    std::vector<float> panel_damage_fi;
    std::vector<float> panel_plastic_strain;
    std::vector<std::vector<std::array<float, 3>>> streamlines_3d;
    std::vector<EdgeVertex> velocity_cone_lines;
    std::vector<MeshVertex> isosurface_verts;
    std::vector<std::uint32_t> isosurface_indices;
    int viewed_pressure_frame = -1;
    std::vector<float> viewed_pressure_cp;
    std::vector<float> final_pressure_cp;
    const std::vector<float> &display_pressure_cp() const {
        if (!viewed_pressure_cp.empty()) return viewed_pressure_cp;
        return final_pressure_cp.empty() ? panel_cp : final_pressure_cp;
    }
    lab::ViscousCfdResult viscous_res{};
    lab::NonlinearFeaResult nonlinear_res{};
    lab::ArbitraryMeshFeaResult last_conformal_fea_res{};
    bool has_conformal_fea = false;
    lab::GordonSurfaceContinuity gordon_patch{};
    lab::ConformalCfdMesh last_cfd_mesh{};
    lab::ConformalCfdSolveResult last_conformal_potential{};
    lab::UnstructuredCompRansResult last_unstruct_rans{};
    lab::LivePolarResult live_vlm_polar{};
    std::vector<lab::LiveRansProgress> live_residuals{};
    bool cfd_running = false;
    float cfd_progress_frac = 0.0f;
    std::string status_summary = "C++20 VLM & HLLC/LU-SGS Ready";
};

struct RotorOccurrenceSpec {
    std::string id;
    std::array<double, 3> center_m{0.0, 0.0, 0.0};
    std::array<double, 3> thrust_axis{0.0, 0.0, 1.0};
    int spin_direction = 1; // +1 or -1
    double diameter_m = 0.381;
    int blade_count = 2;
    double torque_per_thrust_nm_n = 0.015;
};

struct SolidRegionMeta {
    std::uint32_t solid_id = 0;
    std::string role_name = "airframe_structure";
    std::string material_id = "cfrp_quasi_iso";
    double density_kg_m3 = 1550.0;
    double youngs_modulus_pa = 45.0e9;
    double poisson_ratio = 0.30;
    double thermal_expansion_per_k = 4.0e-6;
    bool participate_structural = true;
    std::string material_provenance = "EXPLICIT_AUTHORED_MATERIAL";
    bool material_resolved = true;
};

struct InstanceXform {
    float pos_m[3]{0.0f, 0.0f, 0.0f};
    float scale = 1.0f;
    float color[3]{0.72f, 0.76f, 0.82f};
};

struct GeneratedCADScene {
    std::vector<MeshVertex> vertices;
    std::vector<std::uint32_t> indices;
    std::vector<int> tri_face_ids;
    std::vector<EdgeVertex> cad_edges;
    // Index by solid ID. Edges before the first solid belong to ID zero.
    std::vector<std::size_t> solid_edge_offsets{0};
    void begin_solid() {
        ++active_solid_id;
        solid_edge_offsets.push_back(cad_edges.size());
    }
    std::vector<EdgeVertex> wake_lines;
    std::vector<EdgeVertex> path_lines;
    std::vector<MeshVertex> instance_proto_verts;
    std::vector<std::uint32_t> instance_proto_indices;
    std::vector<InstanceXform> instances;
    int bvh_overlap_pairs = 0;
    std::vector<AssemblyPartSummary> assembly_parts;
    double custom_part_volume_m3 = 0.0;
    double custom_part_mass_kg = 0.0;
    GeometryValidityStatus custom_part_validity = GeometryValidityStatus::ValidAuthoritative;
    std::string custom_part_validity_reason;
    bool has_authoritative_custom_mass = true;
    bool has_approximate_preview_geometry = false;
    double reference_area_m2 = 0.0;
    double aspect_ratio = 0.0;
    lab::MechanicalMatesSolution latest_mates_solution{};
    std::uint64_t geometry_version = 0;
    std::string analysis_mesh_sha256;
    std::string legacy_analysis_mesh_sha256;
    std::vector<std::uint32_t> surface_to_analysis_triangle;
    std::uint32_t active_solid_id = 0;
    std::vector<std::uint32_t> tri_solid_ids;
    std::vector<SolidRegionMeta> solid_regions;
    bool all_solid_materials_resolved = true;
    bool has_unrecognized_material_fallback = false;
    std::vector<RotorOccurrenceSpec> installed_rotors;
    std::vector<std::uint32_t> tri_translucent_flags;
    std::vector<float> tri_opacity;
    float custom_translucent_alpha = 0.36f;
    bool has_custom_pbr = false;
    float custom_pbr_metallic = 0.72f;
    float custom_pbr_roughness = 0.28f;
    ScalarTransferFunction scalar_tf{};
};

struct CameraOrbitState {
    float yaw_deg = 42.0f;
    float pitch_deg = 28.0f;
    float distance_m = 1.85f;
    std::array<float, 3> target_m{0.0f, 0.0f, 0.05f};
};

enum class SectionCutAxis {
    X = 0, // Fore-Aft station plane
    Y = 1, // Lateral / symmetry plane
    Z = 2, // Vertical / waterline plane
};

struct SectionCutState {
    bool enabled = false;
    SectionCutAxis axis = SectionCutAxis::Y;
    float offset_m = 0.0f;
    bool flip = false;
    bool show_plane_guide = true;

    // Local-space half-space (nx, ny, nz, d) keeping points where dot(n, p) + d >= 0.
    // Default (flip == false) slices off the camera-facing (+X/+Y/+Z) half so interior opens toward the iso eye.
    std::array<float, 4> plane_equation() const noexcept {
        const float s = flip ? 1.0f : -1.0f;
        const int a = static_cast<int>(axis);
        const float nx = (a == 0) ? s : 0.0f;
        const float ny = (a == 1) ? s : 0.0f;
        const float nz = (a == 2) ? s : 0.0f;
        return {nx, ny, nz, -s * offset_m};
    }
};

struct LiveEvidenceSummary {
    double total_mass_kg = 0.0;
    double modelled_mass_kg = 0.0;
    double mass_override_discrepancy_kg = 0.0;
    std::array<double, 3> center_of_mass_m{0.0, 0.0, 0.0};
    std::array<double, 9> inertia_about_cog_kg_m2{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    bool inertia_tensor_valid = false;
    bool inertia_mass_consistent = true;
    std::string inertia_provenance = "UNSPECIFIED";
    double nonstructural_lumped_mass_kg = 0.0;
    std::string nonstructural_mass_provenance = "NONE_INSTALLED";
    std::string flight_dynamics_model = "NOT_RUN";
    bool clearance_ok = true;
    double min_tip_clearance_m = 0.0;

    // Aero, Electronics & Stress KPIs
    double lift_n = 0.0;
    double drag_n = 0.0;
    double cl = 0.0;
    double cd = 0.0;
    double lift_to_drag = 0.0;
    double reynolds = 0.0;
    double mach = 0.0;
    double hover_or_cruise_current_a = 18.0;
    double loaded_bus_voltage_v = 24.7;
    double cutoff_voltage_v = 19.2;
    double est_endurance_min = 24.0;
    double rotor_tip_mach = 0.28;
    double thrust_to_weight = 2.0;
    double rotor_thrust_limit_n = 0.0;  // Static screening estimate including the project ceiling.
    double hover_throttle_pct = 44.0;
    double structural_fos = 3.2;
    double fem_peak_vm_mpa = 0.0;
    double fem_max_disp_mm = 0.0;
    int cfd_fluid_cells = 0;
    int cfd_aero_panels = 0;
    int fem_solid_elems = 0;
    bool cfd_fea_solved = false;
    std::string active_cfd_solver_method = "Not Solved";
    std::string active_struct_solver_method = "Analytical Beam Screening";
    int library_parts_count = 0;
    double library_parts_mass_kg = 0.0;
    int mates_active_count = 0;
    int mates_free_dof = 0;
    double mates_min_fos = 5.0;
    double mates_min_clearance_mm = 999.0;
    bool mates_limit_violated = false;
    bool mates_interference = false;
    std::string mates_summary = "Mates ready";
    double air_density_kg_m3 = 1.225;
    double wind_speed_m_s = 0.0;
    double motor_temp_c = 38.0;
    double m_dd = 0.0;
    double cd_wave = 0.0;
    double hump_resistance_n = 0.0;
    double strouhal = 0.0;
    double theodorsen_ck = 1.0;
    double wagner_phi = 1.0;
    double flex_tip_deflection_mm = 0.0;
    double first_bending_mode_hz = 0.0;
    double fatigue_stress_ratio = 0.0;
    double divergence_margin = 10.0;
    double yaw_damping_cn = 0.0;
    double roll_moment_nm = 0.0;
    double wing_flex_tip_m = 0.0;
    double inlet_recovery_eta = 0.985;
    double mach_cone_deg = 90.0;
    double trail_angle_deg = 0.0;
    double pendulum_hz = 0.0;
    double propwash_slip_m_s = 0.0;
    double bolt_shear_fos = 4.5;
    double wire_drop_v = 0.12;
    double wire_ampacity_a = 65.0;
    bool bolt_ok = true;
    bool wire_ok = true;
    double spl_dba = 68.0;
    double bpf_hz = 160.0;
    double sonic_boom_psf = 0.0;
    double heli_mu = 0.0;
    double heli_gyro_nm = 0.0;
    bool heli_vrs = false;
    double cavitation_sigma = 2.0;
    double rf_margin_db = 22.0;
    double rcs_dbsm = -12.0;
    double rocket_dv_m_s = 0.0;
    double rocket_tps_c = 0.0;
    double rocket_kn = 0.0;
    bool rocket_orbit_ok = false;
    double skin_temp_c = 25.0;
    double cabin_delta_p_kpa = 0.0;
    double hoop_fos = 5.0;
    double predicted_readiness_pct = 92.5;
    int monte_carlo_passed = 0;
    int monte_carlo_trials = 0;
    std::string monte_carlo_limiter = "None";
    double modal_f1_hz = 120.0;
    double rotor_1p_hz = 80.0;
    bool resonance_safe = true;
    double sens_prop_pct = 2.5;
    double sens_batt_r0_pct = 0.4;
    double sens_mass_pct = 3.0;
    double sens_wind_pct = 1.8;
    bool bench_calibrated = false;
    double human_n1_tw = 0.0;
    double human_brs_sink_m_s = 0.0;
    double human_seat_gz = 0.0;
    bool human_brs_ok = true;
    bool human_eiband_ok = true;
    bool human_n1_ok = true;
    double benchmark_match_pct = -1.0; // No source comparison in the live preview.
    std::string benchmark_source_tag = "Pinned UIUC + SIT + QDrone Ref (DEVELOPMENT)";
    std::string validation_status = "DEVELOPMENT"; // DEVELOPMENT | PHYSICAL_PENDING | UNVALIDATED_CUSTOM | FAIL
    std::string status_detail = "C++20 lab_core mass/CoG & Prandtl/BEMT analytical check active";

    // Cached 6-DoF RK4 trajectory
    bool has_trajectory = false;
    bool playing = false;
    float playback_time_s = 0.0f;
    float duration_s = 2.0f;
    double max_altitude_m = 0.0;
    double min_bus_voltage_v = std::numeric_limits<double>::quiet_NaN();
    std::vector<double> traj_t_s;
    std::vector<std::array<double, 3>> traj_pos_m;
    std::vector<std::array<double, 4>> traj_quat_wxyz;
    std::vector<std::array<double, 3>> traj_vel_world_m_s;
    std::vector<std::array<double, 3>> traj_omega_body_rad_s;
    // Empty optional fields mean unavailable in this model.
    std::vector<double> traj_soc_fraction;
    std::vector<double> traj_pack_temperature_c;
    std::vector<double> traj_electrical_energy_j;
    std::vector<double> traj_external_work_j;
    std::string flight_input_sha256;
    std::string flight_config_sha256;
    std::string flight_output_sha256;
    std::string flight_mesh_sha256;
    std::string flight_termination;
    int trajectory_digest_version = 0;

    void clear_trajectory() {
        playing = has_trajectory = false;
        playback_time_s = duration_s = 0.0f;
        min_bus_voltage_v = std::numeric_limits<double>::quiet_NaN();
        traj_t_s.clear();
        traj_pos_m.clear();
        traj_quat_wxyz.clear();
        traj_vel_world_m_s.clear();
        traj_omega_body_rad_s.clear();
        traj_soc_fraction.clear();
        traj_pack_temperature_c.clear();
        traj_electrical_energy_j.clear();
        traj_external_work_j.clear();
        flight_input_sha256.clear();
        flight_config_sha256.clear();
        flight_output_sha256.clear();
        flight_mesh_sha256.clear();
        flight_termination.clear();
        trajectory_digest_version = 0;
        result_sha256.clear();
    }

    // Curve samples for polar & rocket ascent charts
    std::vector<float> curve_alpha_deg;
    std::vector<float> curve_cl;
    std::vector<float> curve_cd;
    std::vector<float> rocket_traj_t_s;
    std::vector<float> rocket_traj_alt_km;
    std::vector<float> rocket_traj_q_kpa;

    // Extended Full-Spectrum Aerospace & Supporting Engineering Suites
    lab::OrbitalTransferResult ext_orbital{};
    lab::AreaRuleRansResult ext_aero{};
    lab::AdvancedPropulsionCycleResult ext_cycles{};
    lab::FlutterFractureResult ext_flutter{};
    lab::FlightDynamicsControlResult ext_controls{};
    lab::CarpetSizingSafetyResult ext_sizing{};
    lab::MfgVirtualTestResult ext_mfg{};
    lab::AircraftSubsystemsResult ext_subsystems{};
    lab::SignaturesEmcResult ext_signatures{};
    lab::FaultTolHmiMroResult ext_mro{};
    lab::AltPropulsionResult ext_alt_prop{};
    lab::ActiveFlowInventionParams afc_inputs{};
    lab::ActiveFlowInventionResult ext_afc_inventor{};
    double bolt_torque_nm = 0.0;
    double bolt_bearing_fos = 10.0;
    double harness_derating_factor = 1.0;
    double mates_swept_min_clearance_mm = 999.0;
    bool mates_swept_interference = false;
    std::string result_sha256;
};

struct DocumentIdentityMeta {
    std::string schema_id = "aeroforge.engineering_document.v2";
    std::string document_version = "2.0";
    std::string project_id;
    std::string revision_id;
    std::string parent_revision_id;
    std::string forked_from_project_id;
    std::string forked_from_revision_id;
    int document_revision = 1;
    std::string author = "lead_eng";
    std::string created_utc;
    std::string updated_utc;
    std::string migrated_from_version;
    bool legacy_uuid5_migrated = false;
    std::vector<std::string> legacy_migrated_items;
    std::string design_template;
    std::string benchmark_preset;
    std::string active_file_path;
    std::string source_asset_root;
    std::string engineering_input_sha256;
    std::string experiment_scenario = "hover-ideal";
    std::string experiment_backend_id = "lab_core";
    int experiment_seed = 0;
    lab::json::Value experiment_parameters{lab::json::Object{}};
    std::vector<lab::GeometryAssetSpec> geometry_assets;
    lab::json::Value legacy_parts{lab::json::Array{}};
    lab::json::Value legacy_rotors{lab::json::Array{}};
    std::vector<lab::DocumentEvidenceRecord> evidence_records;
    std::vector<std::string> unsupported_features;
    lab::SaveOperationResult last_save_result{};
    std::string recovery_session_id;
    std::uint64_t recovery_generation = 0;
    std::string loaded_target_file_path;
    std::string loaded_target_jcs_sha256;

    // Validated authoritative persistent V2 document + runtime baseline snapshot for lossless roundtrip.
    bool has_authoritative_doc = false;
    lab::json::Value authoritative_doc;
    lab::json::Value baseline_owned_state;
};

} // namespace aerolab
