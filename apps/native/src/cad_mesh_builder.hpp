#pragma once

#include "cad_types.hpp"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace aerolab {

bool multirotor_drive_available(const AircraftDesignParams &p, const GeneratedCADScene &scene);

// Single-prop wing templates share one disk definition across geometry and screening.
bool uses_wing_propeller(VehicleFamily family);
struct WingPropellerLayout {
    std::array<float, 3> hub_m;
    double wing_mass_kg;
};
WingPropellerLayout wing_propeller_layout(const AircraftDesignParams &params);
double wing_static_thrust_estimate_n(const AircraftDesignParams &params,
                                     const GeneratedCADScene &scene, double density_kg_m3);

struct AirfoilSectionPoint {
    float x; // chordwise [0..1]
    float z; // thickness/camber
};

enum class SceneBuildPurpose {
    Presentation = 0,
    Analysis = 1,
};

struct VtolDuctMount {
    std::array<float, 3> center_m{0.0f, 0.0f, 0.05f};
    float rotor_diameter_m = 0.381f;
    float tilt_deg = 0.0f;
    std::array<float, 3> thrust_dir{0.0f, 0.0f, 1.0f};
    bool is_front = true;
};

int compute_chordal_circle_segments(float radius_m, float max_sag_m = 0.0005f, float quality_scale = 1.0f,
                                    int min_segs = 12, int max_segs = 96);

std::vector<VtolDuctMount> compute_vtol_duct_mounts(const AircraftDesignParams &params);

ScalarTransferFunction compute_scalar_transfer_function(
    ShadingMode shading, const AircraftDesignParams &params, const EmbeddedCfdFeaCache *cfd_fea,
    const GraphicsSettings *gfx = nullptr);

std::vector<AirfoilSectionPoint> sample_naca4_airfoil(const std::string &code, int n_per_surface = 22);
// Closed, counterclockwise NACA 2412-derived rib polygon scaled to the authored width and chord.
// Empty if the specified central bore cannot be contained in the profile.
std::vector<std::array<float, 2>> airfoil_rib_profile(const CustomPartParams &part);

GeneratedCADScene build_cad_scene(const AircraftDesignParams &params, int selected_part_idx = -1,
                                  const FreeformBrepCache *brep = nullptr,
                                  const EmbeddedCfdFeaCache *cfd_fea = nullptr,
                                  ShadingMode shading = ShadingMode::ShadedEdges,
                                  SceneBuildPurpose purpose = SceneBuildPurpose::Presentation,
                                  const GraphicsSettings *gfx = nullptr,
                                  const PbrAppearance *custom_appearance = nullptr);

GeneratedCADScene build_cad_analysis_scene(const AircraftDesignParams &params,
                                           const FreeformBrepCache *brep = nullptr);

std::string compute_scene_mesh_sha256(const GeneratedCADScene &scene);

GeneratedCADScene build_200part_benchmark_scene(int selected_part_idx = -1);
GeneratedCADScene build_2000part_benchmark_scene(int selected_part_idx = -1);

void evaluate_live_physics_and_curves(const AircraftDesignParams &params, const GeneratedCADScene &scene,
                                      LiveEvidenceSummary &summary,
                                      const EmbeddedCfdFeaCache *cfd_fea = nullptr);

std::uint64_t compute_design_revision_hash(const AircraftDesignParams &params);

bool write_png_rgba(const std::string &path, int width, int height, const std::vector<std::uint8_t> &rgba_bottom_up);

bool export_vehicle_blueprint_svg(const AircraftDesignParams &params, const GeneratedCADScene &scene,
                                  const LiveEvidenceSummary &summary, const std::string &svg_path);

} // namespace aerolab
