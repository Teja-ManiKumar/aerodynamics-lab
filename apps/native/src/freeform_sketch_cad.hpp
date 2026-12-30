#pragma once

#include "cad_types.hpp"

#include <array>
#include <filesystem>
#include <functional>
#include <string>
#include <vector>

namespace aerolab {

enum class SketchTool {
    SelectDrag = 0,
    DrawLine = 1,
    DrawRect = 2,
    DrawCircle = 3,
    DrawArc = 4,
    DrawSpline = 5,
    DrawSlot = 6,
    DrawPolygon = 7,
};

struct FreeformSketchUiState {
    bool open_window = false;
    bool pick_face_mode = false;
    bool canvas_3d_sketch_mode = false;
    bool has_hover_uv = false;
    std::array<float, 2> hover_sketch_uv{0.0f, 0.0f};
    std::string active_snap_tag;
    SketchTool active_tool = SketchTool::SelectDrag;
    int selected_entity_idx = -1;
    int second_entity_idx = -1;
    int drag_entity_idx = -1;
    int drag_pt_idx = 0;
    bool drag_snapshot_saved = false;
    bool snap_grid = true;
    float grid_step_m = 0.005f;
    float dim_input_mm = 40.0f;
    float op_depth_mm = 30.0f;
    float op_angle_deg = 360.0f;
    float op_radius_mm = 2.0f;
    float op_loft_offset_mm = 60.0f;
    float op_loft_scale = 0.55f;
    float propeller_twist_deg = 0.0f;
    bool op_symmetric = false;
    int poly_sides = 6;
    float slot_width_mm = 16.0f;
    float k_factor = 0.44f;
    std::vector<std::array<float, 2>> pending_pts;
};

struct PickedFaceResult {
    bool hit = false;
    int face_id = -1;
    std::array<float, 3> hit_pos_m{0.0f, 0.0f, 0.0f};
    WorkplaneSpec workplane{};
};

void init_default_freeform_sketch(CustomPartParams &part);
void detach_picked_face(CustomPartParams &part);
const char *tapered_body_shell_input_error(const CustomPartParams &part);
bool author_tapered_body_shell(CustomPartParams &part);
struct PropellerLoftProfile {
    float hub_radius_m;
    float root_radius_m;
    float tip_station_m;
    static constexpr float tip_scale = 0.55f;
    std::vector<std::array<float, 2>> section;
};

PropellerLoftProfile propeller_loft_profile(const CustomPartParams &part, float pitch_deg, float twist_deg);
const char *pitched_propeller_input_error(const CustomPartParams &part, float pitch_deg, float twist_deg = 0.0f);
bool author_pitched_propeller(CustomPartParams &part, float pitch_deg, float twist_deg = 0.0f);

bool solve_sketch_constraints_cpp(FreeformSketchState &sketch);

PickedFaceResult pick_face_under_cursor(const GeneratedCADScene &scene, const FreeformBrepCache &brep,
                                        const CameraOrbitState &cam, ViewportLayout layout, int vp_w, int vp_h,
                                        float local_mx, float local_my);

std::string build_freeform_cad_payload_json(const CustomPartParams &part, const std::filesystem::path &mesh_out_path,
                                            const std::filesystem::path &export_dir,
                                            std::uint64_t design_rev_hash);

std::string build_part_occt_cad_payload_json(const CustomPartParams &part, const std::filesystem::path &mesh_out_path,
                                             const std::filesystem::path &export_dir,
                                             std::uint64_t design_rev_hash);

bool load_occt_mesh_json(const std::filesystem::path &mesh_json_path, FreeformBrepCache &cache,
                         const std::string &worker_failure = {});
bool restore_last_valid_brep_cache(FreeformBrepCache &cache);

std::string build_embedded_cfd_fea_payload_json(const AircraftDesignParams &params, const GeneratedCADScene &scene,
                                                const LiveEvidenceSummary &summary,
                                                const std::filesystem::path &field_out_path,
                                                const std::filesystem::path &export_dir);

bool load_embedded_cfd_fea_json(const std::filesystem::path &field_json_path, EmbeddedCfdFeaCache &cache);

std::string serialize_freeform_part_json(const CustomPartParams &part);
bool deserialize_freeform_part_json(const std::string &json_text, CustomPartParams &part);

void draw_freeform_sketcher_window(FreeformSketchUiState &ui, AircraftDesignParams &params,
                                   const FreeformBrepCache &brep,
                                   const std::function<void()> &on_push_undo,
                                   const std::function<void()> &on_rebuild_local,
                                   const std::function<void()> &on_build_occt);

} // namespace aerolab
