#pragma once

#include "cad_types.hpp"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace aerolab {

struct AirfoilSectionPoint {
    float x; // chordwise [0..1]
    float z; // thickness/camber
};

enum class SceneBuildPurpose {
    Presentation = 0,
    Analysis = 1,
};

std::vector<AirfoilSectionPoint> sample_naca4_airfoil(const std::string &code, int n_per_surface = 22);

GeneratedCADScene build_cad_scene(const AircraftDesignParams &params, int selected_part_idx = -1,
                                  const FreeformBrepCache *brep = nullptr,
                                  const EmbeddedCfdFeaCache *cfd_fea = nullptr,
                                  ShadingMode shading = ShadingMode::ShadedEdges,
                                  SceneBuildPurpose purpose = SceneBuildPurpose::Presentation);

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
