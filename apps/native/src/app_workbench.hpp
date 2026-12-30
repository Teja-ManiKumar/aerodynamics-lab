#pragma once

#include "cad_mesh_builder.hpp"
#include "cad_types.hpp"
#include "freeform_sketch_cad.hpp"
#include "library_and_mates_ui.hpp"
#include "engineering_suites_ui.hpp"
#include "stress_boundary_search.hpp"
#include "viewport_gl.hpp"
#include "worker_ipc.hpp"
#include "study_identity.hpp"
#include "pro_panels_ui.hpp"
#include "lab/peer_bundle.hpp"

#include <atomic>
#include <array>
#include <condition_variable>
#include <cstddef>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

struct GLFWwindow;

namespace aerolab {

double precision_edit_value(float value);

struct FunctionKeys {
    static constexpr std::array allowed{"F2", "F3", "F4", "F6", "F7", "F8"};
    std::string cut = "F2", zebra = "F3", flow = "F4", structural = "F6";

    bool valid() const;
    void rebind(std::string &binding, const std::string &choice);
    static bool matches(const std::string &binding, const std::string &pressed, int modifiers);
};

class AppWorkbench {
public:
    AppWorkbench() = default;
    ~AppWorkbench();

    bool init(gl33::Dispatch *gl, const std::filesystem::path &repo_root);
    void init_headless_for_tests(const std::filesystem::path &repo_root);
    void shutdown();

    void apply_light_cad_theme();
    void render_ui_and_scene(float dt_s, int fb_w, int fb_h);
    bool export_viewport_png(const std::string &path);
    lab::json::Value build_engineering_report_request(const std::filesystem::path &output) const;
    std::string_view study_evidence_status(std::size_t index) const;
    std::string_view study_pressure_lineage_status(std::size_t index) const;
    bool study_mesh_recheck_pending(std::size_t index) const;

    // State manipulation + undo/redo + Phase 2 Document Lifecycle
    void switch_family(VehicleFamily family);
    void install_part_on_multirotor();
    void new_part_sketch(SketchShapeKind kind);
    bool new_project(VehicleFamily family);
    bool open_project_file(const std::filesystem::path &path);
    lab::SaveOperationResult save_project_file_detailed(
        const std::filesystem::path &path,
        const lab::TransactionalFaultHook *fault_hook = nullptr,
        const lab::RecoveryFaultHook *rec_fault_hook = nullptr);
    bool save_project_file(const std::filesystem::path &path, const lab::TransactionalFaultHook *fault_hook = nullptr);
    bool save_project_copy_preserving_id(const std::filesystem::path &path);
    bool fork_project_to_file(const std::filesystem::path &path, const std::string &new_name = "");
    bool save_version_snapshot(const std::string &note = "");
    std::vector<lab::DocumentVersionEntry> list_versions() const;
    bool restore_version_snapshot(const lab::DocumentVersionEntry &entry);
    void push_undo_snapshot();
    void set_measure_active(bool active);
    void undo();
    void redo();
    void rebuild_geometry();
    void set_explode_factor(float factor);
    void update_selection_presentation();
    void reset_transient_results_and_replay(bool cancel_jobs = true);
    bool autosave_session();
    bool request_app_exit = false;
    bool restore_last_session();
    bool restore_recovery_for_project(const std::string &project_id);

    AircraftDesignParams params;
    DocumentIdentityMeta doc_meta;
    ViewportLayout viewport_layout = ViewportLayout::Single3D;
    ShadingMode shading_mode = ShadingMode::ShadedEdges;
    bool dark_canvas = false;
    bool show_wake = true;
    bool show_cog = true;
    int selected_part_idx = -1;
    int picked_tri_idx = -1;
    int picked_face_id_view = -1;
    std::uint32_t picked_solid_id_view = 0;

    UiContextMode ui_context = UiContextMode::Design;
    GraphicsSettings graphics{};
    std::set<std::uint32_t> hidden_solid_ids;
    int isolated_solid_idx = -1;

    struct StudyLineageRecord {
        std::string study_id;
        std::string kind;
        std::string solver_label;
        std::string engineering_input_sha256;
        std::string analysis_mesh_sha256;
        std::string request_sha256;
        std::string computational_mesh_sha256;
        std::string boundary_conditions_sha256;
        std::string result_sha256;
        std::string upstream_result_sha256;
        int result_digest_version = 0;
        std::string cfd_source_study_id;
        int document_revision = 1;
        std::string execution_status = "UNKNOWN";
        std::string iterative_status = "UNKNOWN";
        std::string fluid_iterative_status;
        std::string structural_iterative_status;
        std::string structural_termination;
        bool field_available = false;
        bool converged = false;
        bool accepted = false;
        std::string summary;
    };
    std::vector<StudyLineageRecord> study_history;

    struct MeasurementToolState {
        bool active = false;
        bool has_p0 = false;
        bool has_p1 = false;
        std::array<float, 3> p0{0.0f, 0.0f, 0.0f};
        std::array<float, 3> p1{0.0f, 0.0f, 0.0f};
        int face0 = -1;
        int face1 = -1;
        std::array<float, 3> n0{0.0f, 0.0f, 1.0f};
        std::array<float, 3> n1{0.0f, 0.0f, 1.0f};
        float last_distance_m = 0.0f;
        float last_angle_deg = 0.0f;
        std::string banner;
    };
    MeasurementToolState measure_ui{};

    bool show_new_project_modal = false;
    bool show_unsaved_guard_modal = false;
    bool show_graphics_settings_modal = false;
    bool reset_dock_layout_requested = false;
    enum class PendingLifecycleAction { None, NewProject, OpenProject, ExitApp, RestoreVersion, RestoreRecovery, ForkBundle };
    bool export_peer_bundle(const std::string &path, const std::string &author, const std::string &note);
    PendingLifecycleAction pending_lifecycle_action = PendingLifecycleAction::None;
    VehicleFamily pending_new_family = VehicleFamily::Multirotor;

    bool has_unsaved_changes() const;
    void request_new_project(VehicleFamily family);
    void request_open_project_dialog();
    void request_app_exit_guarded();
    void request_version_restore(const lab::DocumentVersionEntry &entry);
    void request_recovery_restore();
    void finish_pending_action();
    void cancel_pending_action();
    void apply_graphics_preset(GraphicsQualityPreset preset);
    void fit_camera_to_selection_or_scene(bool selected_only = false);
    void execute_viewport_pick(float u_norm, float v_norm, bool is_measure_click);

    std::string last_failed_feature_id;
    std::string last_failed_feature_msg;

    CameraOrbitState camera;
    SectionCutState section_cut;
    GeneratedCADScene scene;
    GeneratedCADScene analysis_scene;
    LiveEvidenceSummary evidence;
    std::vector<FeatureNode> feature_tree;
    FreeformBrepCache brep_cache;
    FreeformSketchUiState freeform_ui;
    EmbeddedCfdFeaCache cfd_fea_cache;
    LibraryAndMatesUiState lib_mates_ui;

    void trigger_freeform_occt_build();
    void trigger_embedded_cfd_fea_solve();
    void consume_screening_result();
    void run_viscous_3d_cfd_cpp();
    void run_nonlinear_fea_cpp();
    void run_conformal_3d_arbitrary_solve_cpp();
    void run_conformal_transient_flow();
    void replay_conformal_transient_flow(const std::string &study_id);
    std::filesystem::path export_conformal_transient_flow();
    bool select_transient_pressure_frame(int frame);
    void wait_for_native_solver();
    bool is_native_solver_busy() const { return native_solver_busy_.load(); }
    void set_no_python_mode(bool enabled);
    void on_files_dropped(const std::vector<std::string> &paths);
    void recenter_section_cut();
    WorkerIPC *worker() { return ipc_.get(); }
    const ViewportGL *viewport() const noexcept { return viewport_.get(); }
    std::uint64_t logo_texture_id() const { return static_cast<std::uint64_t>(logo_tex_); }

    std::uint64_t geometry_rebuild_count = 0;
    std::uint64_t selection_update_count = 0;
    double last_geometry_rebuild_ms = 0.0;
    double last_gpu_upload_ms = 0.0;
    double last_selection_update_ms = 0.0;

    std::atomic<bool> cfd_cancel_flag{false};

    // Modals (kept cleanly off the main toolbar)
    bool show_about_modal = false;
    bool show_verification_modal = false;
    bool show_part_export_modal = false;
    bool show_equations_modal = false;
    bool show_failure_atlas_modal = false;
    bool show_command_palette = false;
    EngineeringSuiteState engineering_suite;
    char palette_query[96]{};
    FunctionKeys keys;
    void load_or_init_keymap();
    bool save_keymap() const;
    void record_cfd_macro(double airspeed_m_s, double alpha_deg);
    bool save_macro_script(const std::filesystem::path &path, std::string &error) const;
    bool show_boundary_search_window = false;
    bool boundary_include_mode5 = false;
    bool boundary_dirty = true;
    EnvironmentalBoundaryReport boundary_report;
    std::string export_banner;

private:
    void request_lifecycle_action(PendingLifecycleAction action);
    lab::DocumentVersionEntry pending_version_;
    struct PeerDesign {
        AircraftDesignParams design;
        DocumentIdentityMeta source;
        bool wing_seed = false;
        std::string digest;
        std::map<std::string, std::string> hashes;
    };
    lab::PeerBundleArchive peer_snapshot_;
    lab::PeerBundleDiff peer_diff_;
    void remember_peer_bundle(const std::string &digest, const std::map<std::string, std::string> &hashes);
    std::unique_ptr<PeerDesign> pending_peer_;
    std::string peer_parent_sha_;
    void draw_peer_sharing_and_hub_window();
    bool request_peer_fork(const std::string &path);
    void finish_peer_fork();
    void apply_family(VehicleFamily family);
    void rebuild_display_mesh();
    void rebuild_presentation();
    void apply_powertrain_preset(int index);
    void rebuild_geometry(bool reopening_saved_project);
    struct CfdMacroInput {
        double airspeed_m_s;
        double alpha_deg;
    };
    std::vector<CfdMacroInput> macro_journal_;
    bool macro_overflow_ = false;
    unsigned int appearance_edit_id_ = 0;
    unsigned int control_edit_id_ = 0;
    bool viewport_pressed_[3]{};
    int dragging_gizmo_ax = -1;
    bool gizmo_depth_saved_ = false;
    void draw_menu_bar();
    void set_sketch_studio_open(bool open);
    void draw_quick_toolstrip();
    void draw_left_feature_tree();
    void draw_center_viewport(float dt_s);
    void draw_right_inspector();
    void draw_simulation_panel();
    void draw_results_panel();
    bool open_comparison_ = false;
    std::array<char, 1024> measurement_path_{};
    void draw_source_comparison();
    void draw_transient_pressure_control();
    void draw_rc_hud();
    void draw_modals();
    void sync_feature_tree();
    bool open_project_file_checked(const std::filesystem::path &path,
                                   const lab::DocumentVersionEntry *version);
    void prepare_project_replacement(const std::string &project_id);
    void restore_study_history();
    const lab::DocumentEvidenceRecord *current_retained_cfd_source(std::string_view solver_id) const;
    std::filesystem::path export_viscous_field(bool collection);
    std::filesystem::path export_conformal_flow_field(bool potential = false);
    const lab::DocumentEvidenceRecord *current_transient_record(std::string_view study_id) const;
    void run_conformal_flow(bool transient, std::string replay_study_id = {});
    void report_solver_refusal(std::string message, EmbeddedCfdFeaCache *diagnostics = nullptr);
    bool reject_preview_custom_geometry_for_solver(const char *solver_name);
    bool reject_unresolved_custom_structure(const char *solver_name);
    bool reject_saved_cad_flow_port_picks();
    std::string last_saved_doc_sha_;
    bool restored_without_saved_baseline_ = false;

    gl33::Dispatch *gl_ = nullptr;
    std::filesystem::path repo_root_;
    std::unique_ptr<ViewportGL> viewport_;
    std::unique_ptr<WorkerIPC> ipc_;
    std::optional<WorkerJobContext> queued_occt_;

    std::vector<AircraftDesignParams> undo_stack_;
    std::vector<AircraftDesignParams> redo_stack_;
    int last_vp_w_ = 960;
    int last_vp_h_ = 640;
    float autosave_accum_s_ = 0.0f;
    std::uint64_t last_autosaved_rev_ = 0;
    std::string last_autosaved_doc_sha_;
    std::uint64_t last_engineering_rev_hash_ = 0;
    gl33::GLuint logo_tex_ = 0;

    struct PendingNativeSolve {
        StudyContent content;
        enum class Kind { ViscousCfd, NonlinearFea, Conformal3D, ConformalTransient } kind = Kind::ViscousCfd;
        std::string project_id;
        std::string engineering_input_sha256;
        std::string analysis_mesh_sha256;
        std::uint64_t design_rev_hash = 0;
        std::uint64_t document_revision = 0;
        bool canceled = false;
        bool failed = false;
        bool fluid_participant_ok = true;
        bool rans_attempted = false;
        bool struct_participant_ok = true;
        std::string export_banner;
        std::string cfd_source_study_id;
        std::string replay_study_id;
        EmbeddedCfdFeaCache updated_cache;
        ShadingMode suggested_shading = ShadingMode::SurfaceCp;
        std::optional<CfdMacroInput> macro_input;
    };
    void apply_pending_native_solve(PendingNativeSolve &&done);
    void start_native_solver(std::function<void()> job);
    void wait_for_native_solver_idle();
    void stop_native_solver();
    std::mutex native_solver_mutex_;
    std::condition_variable_any native_solver_cv_;
    std::function<void()> native_solver_job_;
    std::jthread native_solver_thread_;
    std::atomic<bool> native_solver_busy_{false};
    std::optional<PendingNativeSolve> pending_native_solve_;
    std::vector<lab::LiveRansProgress> pending_live_residuals_;
    float pending_progress_frac_ = 0.0f;
    DrawingSheetState drawing_sheet_;
};

} // namespace aerolab
