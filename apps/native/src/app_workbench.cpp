#include "app_workbench.hpp"
#include "logo_assets.hpp"
#include "pro_panels_ui.hpp"
#include "viewport_post_and_sharing.hpp"
#include "lab/cfd_multiphysics_pro.hpp"
#include "lab/conformal_volume_mesher.hpp"
#include "lab/fea_enterprise_pro.hpp"
#include "lab/live_aero_vlm_cad.hpp"
#include "lab/thermal_physics.hpp"
#include "lab/standard_library.hpp"
#include "lab/unstructured_compressible_rans.hpp"

#include "imgui.h"
#include "imgui_internal.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <utility>

namespace aerolab {

bool AppWorkbench::init(gl33::Dispatch *gl, const std::filesystem::path &repo_root) {
    gl_ = gl;
    repo_root_ = repo_root;
    viewport_ = std::make_unique<ViewportGL>();
    if (!viewport_->init(gl_)) return false;
    if (gl_ && gl_->GenTextures) {
        gl_->GenTextures(1, &logo_tex_);
        gl_->BindTexture(gl33::GL_TEXTURE_2D_V, logo_tex_);
        gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_MIN_FILTER_V, gl33::GL_LINEAR_V);
        gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_MAG_FILTER_V, gl33::GL_LINEAR_V);
        gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_WRAP_S_V, gl33::GL_CLAMP_TO_EDGE_V);
        gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_WRAP_T_V, gl33::GL_CLAMP_TO_EDGE_V);
        gl_->TexImage2D(gl33::GL_TEXTURE_2D_V, 0, gl33::GL_RGBA8_V, kLogoEmblemSize, kLogoEmblemSize, 0,
                        gl33::GL_RGBA_V, gl33::GL_UNSIGNED_BYTE_V, logo_emblem_rgba());
        gl_->BindTexture(gl33::GL_TEXTURE_2D_V, 0);
    }
    ipc_ = std::make_unique<WorkerIPC>(repo_root_);
    doc_meta = DocumentIdentityMeta{};
    doc_meta.project_id = lab::generate_uuid_v4();
    doc_meta.revision_id = lab::generate_uuid_v4();
    doc_meta.recovery_session_id = lab::generate_uuid_v4();
    doc_meta.document_revision = 1;
    ipc_->set_active_project_context(doc_meta.project_id, doc_meta.revision_id, doc_meta.document_revision);
    if (params.family == VehicleFamily::Multirotor)
        params.nonlinear_fea_mode = static_cast<int>(lab::NonlinearFeaMode::TotalLagrangianElastic);
    init_default_mates_for_params(params);
    load_or_init_keymap();
    apply_light_cad_theme();
    rebuild_geometry();
    {
        const std::string txt = WorkerIPC::build_document_v2_json(
            params, doc_meta, &camera, &section_cut, shading_mode, viewport_layout);
        if (const auto parsed = lab::json::parse(txt); parsed.has_value()) {
            last_saved_doc_sha_ = lab::json::jcs_sha256_hex(*parsed);
        }
    }
    return true;
}

void AppWorkbench::init_headless_for_tests(const std::filesystem::path &repo_root) {
    repo_root_ = repo_root;
    {
        std::error_code ec;
        if (!repo_root_.empty() &&
            !std::filesystem::exists(repo_root_ / "package_manifest.json", ec) &&
            !std::filesystem::exists(repo_root_ / ".git", ec)) {
            if (lab::create_directories_long_safe(repo_root_, ec)) {
                std::ofstream marker(lab::to_fs_path(repo_root_ / ".aerolab_test_state_root"), std::ios::trunc);
                marker << "headless_test_state_root\n";
            }
        }
    }
    ipc_ = std::make_unique<WorkerIPC>(repo_root_);
    doc_meta = DocumentIdentityMeta{};
    doc_meta.project_id = lab::generate_uuid_v4();
    doc_meta.revision_id = lab::generate_uuid_v4();
    doc_meta.recovery_session_id = lab::generate_uuid_v4();
    doc_meta.document_revision = 1;
    ipc_->set_active_project_context(doc_meta.project_id, doc_meta.revision_id, doc_meta.document_revision);
    init_default_mates_for_params(params);
    rebuild_geometry();
}

AppWorkbench::~AppWorkbench() {
    stop_native_solver();
}

void AppWorkbench::shutdown() {
    cfd_cancel_flag.store(true);
    engineering_suite.verification.cancel_and_wait();
    if (ipc_) {
        ipc_->cancel_active_job();
    }
    stop_native_solver();
    autosave_session();
    if (ipc_) {
        ipc_->shutdown_worker();
    }
    if (gl_ && logo_tex_) {
        gl_->DeleteTextures(1, &logo_tex_);
        logo_tex_ = 0;
    }
    if (viewport_) {
        viewport_->shutdown();
        viewport_.reset();
    }
    ipc_.reset();
}

void AppWorkbench::recenter_section_cut() {
    if (!viewport_) return;
    std::array<float, 3> bmin{}, bmax{};
    viewport_->scene_bounds(bmin, bmax);
    const int a = static_cast<int>(section_cut.axis);
    section_cut.offset_m = 0.5f * (bmin[a] + bmax[a]);
}

namespace {

bool is_inside_immutable_versions_dir(const std::filesystem::path &state_dir, const std::filesystem::path &candidate) {
    std::error_code ec;
    const auto ver_root = std::filesystem::weakly_canonical(state_dir / "versions", ec);
    if (ec) return false;
    const auto cand_canon = std::filesystem::weakly_canonical(candidate, ec);
    if (ec) return false;
    const std::string vr = ver_root.generic_string();
    const std::string cp = cand_canon.generic_string();
    return cp.size() > vr.size() && cp.compare(0, vr.size(), vr) == 0 && cp[vr.size()] == '/';
}

std::uint64_t read_committed_recovery_gen(const std::filesystem::path &state_dir, const std::string &project_id) {
    if (!lab::is_valid_uuid(project_id)) return 0;
    const auto cpath = state_dir / "recovery" / project_id / "committed.v2.json";
    std::ifstream ifs(cpath, std::ios::binary);
    if (!ifs.is_open()) return 0;
    const std::string txt((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    const auto parsed = lab::json::parse(txt);
    if (!parsed.has_value()) return 0;
    std::int64_t g = 0;
    if (parsed->find("generation") && parsed->find("generation")->try_i64(g) && g > 0) {
        return static_cast<std::uint64_t>(g);
    }
    return 0;
}

} // namespace

bool AppWorkbench::autosave_session() {
    if (!ipc_) return false;
    if (!lab::is_valid_uuid(doc_meta.project_id)) {
        doc_meta.project_id = lab::generate_uuid_v4();
    }
    if (!lab::is_valid_uuid(doc_meta.revision_id)) {
        doc_meta.revision_id = lab::generate_uuid_v4();
    }
    if (!lab::is_valid_uuid(doc_meta.recovery_session_id)) {
        doc_meta.recovery_session_id = lab::generate_uuid_v4();
    }
    const std::uint64_t cur_rev = compute_design_revision_hash(params);
    const auto state_dir = lab::resolve_writable_state_dir(repo_root_, "state");
    const std::string text = WorkerIPC::build_document_v2_json(
        params, doc_meta, &camera, &section_cut, shading_mode, viewport_layout);
    auto parsed = lab::json::parse(text);
    if (!parsed.has_value()) return false;
    lab::reconcile_v2_evidence_staleness(*parsed);
    const std::string doc_sha = lab::json::jcs_sha256_hex(*parsed);
    const std::string eng_sha = lab::compute_v2_engineering_input_sha256(*parsed);
    doc_meta.engineering_input_sha256 = eng_sha;

    if (cur_rev == last_autosaved_rev_ && cur_rev != 0 && doc_sha == last_autosaved_doc_sha_) {
        return true;
    }

    const std::filesystem::path hint = doc_meta.active_file_path.empty()
                                           ? (state_dir / "untitled.aeroproj.json")
                                           : std::filesystem::path(doc_meta.active_file_path);
    const std::filesystem::path eff_asset_src =
        !doc_meta.source_asset_root.empty()
            ? std::filesystem::path(doc_meta.source_asset_root)
            : (doc_meta.active_file_path.empty() ? std::filesystem::path{} : std::filesystem::path(doc_meta.active_file_path).parent_path());

    std::string err;
    std::uint64_t new_gen = doc_meta.recovery_generation;
    if (lab::save_project_recovery_snapshot_cpp(
            state_dir, doc_meta.project_id, hint, text, doc_sha, eng_sha, &err,
            eff_asset_src, doc_meta.recovery_session_id, doc_meta.recovery_generation, true, &new_gen, nullptr)) {
        doc_meta.recovery_generation = new_gen;
        last_autosaved_rev_ = cur_rev;
        last_autosaved_doc_sha_ = doc_sha;
        return true;
    }
    export_banner = "Autosave recovery failed: " + err;
    return false;
}

void AppWorkbench::reset_transient_results_and_replay(bool cancel_jobs) {
    queued_occt_.reset();
    if (cancel_jobs) {
        cfd_cancel_flag.store(true);
        wait_for_native_solver_idle();
        std::lock_guard<std::mutex> lk(native_solver_mutex_);
        pending_native_solve_.reset();
        pending_live_residuals_.clear();
        pending_progress_frac_ = 0.0f;
    }
    cfd_fea_cache = EmbeddedCfdFeaCache{};
    brep_cache = FreeformBrepCache{};
    selected_part_idx = -1;
    evidence.playing = false;
    last_failed_feature_id.clear();
    last_failed_feature_msg.clear();
    export_banner.clear();
    measure_ui = MeasurementToolState{};
    evidence.playback_time_s = 0.0f;
    evidence.has_trajectory = false;
    evidence.clear_trajectory();
    boundary_report = EnvironmentalBoundaryReport{};
    boundary_dirty = true;
    if (viewport_) {
        viewport_->upload_trajectory_path({});
    }
}

void AppWorkbench::prepare_project_replacement(const std::string &project_id) {
    peer_parent_sha_.clear();
    if (project_id == doc_meta.project_id) {
        push_undo_snapshot();
    } else {
        // These stacks contain only parameters and cannot restore project ownership.
        undo_stack_.clear();
        redo_stack_.clear();
    }
    reset_transient_results_and_replay(true);
    picked_tri_idx = -1;
    picked_face_id_view = -1;
    picked_solid_id_view = 0;
    hidden_solid_ids.clear();
    isolated_solid_idx = -1;
}

bool AppWorkbench::restore_recovery_for_project(const std::string &project_id) {
    const auto state_dir = lab::resolve_writable_state_dir(repo_root_, "state");
    std::string text;
    std::string err;
    std::uint64_t rec_gen = 0;
    std::filesystem::path gen_dir;
    if (!lab::recover_project_snapshot_cpp(state_dir, project_id, text, &err, {}, &rec_gen, nullptr, &gen_dir)) {
        export_banner = "Recovery failed: " + err;
        return false;
    }
    AircraftDesignParams loaded{};
    DocumentIdentityMeta loaded_meta{};
    CameraOrbitState cam_cand = camera;
    SectionCutState sec_cand = section_cut;
    ShadingMode sh_cand = shading_mode;
    ViewportLayout vl_cand = viewport_layout;
    if (!WorkerIPC::load_document_v2_json(
            text, loaded, loaded_meta, &cam_cand, &sec_cand, &sh_cand, &vl_cand, &err, gen_dir)) {
        export_banner = "Recovery validation failed: " + err;
        return false;
    }
    prepare_project_replacement(loaded_meta.project_id);
    loaded_meta.recovery_session_id = lab::is_valid_uuid(doc_meta.recovery_session_id)
                                          ? doc_meta.recovery_session_id
                                          : lab::generate_uuid_v4();
    loaded_meta.recovery_generation = rec_gen;
    if (doc_meta.project_id == loaded_meta.project_id) {
        loaded_meta.active_file_path = doc_meta.active_file_path;
        loaded_meta.loaded_target_file_path = doc_meta.loaded_target_file_path;
        loaded_meta.loaded_target_jcs_sha256 = doc_meta.loaded_target_jcs_sha256;
    } else {
        last_saved_doc_sha_.clear();
    }
    restored_without_saved_baseline_ = last_saved_doc_sha_.empty();
    params = std::move(loaded);
    doc_meta = std::move(loaded_meta);
    if (ipc_) {
        ipc_->set_active_project_context(doc_meta.project_id, doc_meta.revision_id, doc_meta.document_revision);
    }
    camera = cam_cand;
    section_cut = sec_cand;
    shading_mode = sh_cand;
    viewport_layout = vl_cand;
    last_engineering_rev_hash_ = compute_design_revision_hash(params);
    rebuild_geometry(true);
    restore_study_history();
    export_banner = "Restored recovery snapshot for project " + doc_meta.project_id;
    return true;
}

bool AppWorkbench::restore_last_session() {
    if (lab::is_valid_uuid(doc_meta.project_id)) {
        const auto state_dir = lab::resolve_writable_state_dir(repo_root_, "state");
        // Fall back to the legacy single-file autosave when there is no project-scoped store.
        if (std::filesystem::exists(state_dir / "recovery" / doc_meta.project_id)) {
            return restore_recovery_for_project(doc_meta.project_id);
        }
    }
    const auto legacy_src = repo_root_ / ".local" / "recovery" / "autosave_session.json";
    std::ifstream ifs(legacy_src);
    if (!ifs.is_open()) {
        export_banner = "No crash-recovery autosave session found for current project.";
        return false;
    }
    std::string text((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    AircraftDesignParams loaded{};
    DocumentIdentityMeta loaded_meta{};
    std::string err;
    if (!text.empty() && WorkerIPC::load_document_v2_json(text, loaded, loaded_meta, nullptr, nullptr, nullptr, nullptr, &err)) {
        prepare_project_replacement(loaded_meta.project_id);
        last_saved_doc_sha_.clear();
        restored_without_saved_baseline_ = true;
        loaded_meta.recovery_session_id = lab::is_valid_uuid(doc_meta.recovery_session_id)
                                              ? doc_meta.recovery_session_id
                                              : lab::generate_uuid_v4();
        params = std::move(loaded);
        doc_meta = std::move(loaded_meta);
        if (ipc_) {
            ipc_->set_active_project_context(doc_meta.project_id, doc_meta.revision_id, doc_meta.document_revision);
        }
        last_engineering_rev_hash_ = compute_design_revision_hash(params);
        rebuild_geometry(true);
        restore_study_history();
        export_banner = "Restored and migrated legacy autosave session cleanly.";
        return true;
    }
    export_banner = "Autosave restore failed (corrupted snapshot): " + err;
    return false;
}

bool AppWorkbench::new_project(VehicleFamily family) {
    peer_parent_sha_.clear();
    reset_transient_results_and_replay(true);
    const DisplayUnitSystem keep_units = params.unit_system;
    params = AircraftDesignParams{};
    params.unit_system = keep_units;
    // Only a new project owns the environment. Family changes retain the user's test conditions.
    if (family == VehicleFamily::Airliner) params.altitude_asl_m = 12500.0f;
    if (family == VehicleFamily::Multirotor)
        params.nonlinear_fea_mode = static_cast<int>(lab::NonlinearFeaMode::TotalLagrangianElastic);
    freeform_ui = FreeformSketchUiState{};
    undo_stack_.clear();
    redo_stack_.clear();
    shading_mode = ShadingMode::ShadedEdges;
    last_engineering_rev_hash_ = 0;
    doc_meta = DocumentIdentityMeta{};
    doc_meta.project_id = lab::generate_uuid_v4();
    doc_meta.revision_id = lab::generate_uuid_v4();
    doc_meta.recovery_session_id = lab::generate_uuid_v4();
    doc_meta.document_revision = 1;
    last_autosaved_rev_ = 0;
    last_autosaved_doc_sha_.clear();
    last_saved_doc_sha_.clear();
    restored_without_saved_baseline_ = false;
    study_history.clear();
    hidden_solid_ids.clear();
    isolated_solid_idx = -1;
    if (ipc_) {
        ipc_->set_active_project_context(doc_meta.project_id, doc_meta.revision_id, doc_meta.document_revision);
    }
    switch_family(family);
    undo_stack_.clear();
    redo_stack_.clear();
    {
        const std::string txt = WorkerIPC::build_document_v2_json(
            params, doc_meta, &camera, &section_cut, shading_mode, viewport_layout);
        if (const auto parsed = lab::json::parse(txt); parsed.has_value()) {
            last_saved_doc_sha_ = lab::json::jcs_sha256_hex(*parsed);
        }
    }
    export_banner = "Created new project (" + doc_meta.project_id.substr(0, 8) + ")";
    return true;
}

bool AppWorkbench::open_project_file(const std::filesystem::path &path) {
    return open_project_file_checked(path, nullptr);
}

bool AppWorkbench::open_project_file_checked(const std::filesystem::path &path,
                                             const lab::DocumentVersionEntry *version) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs.is_open()) {
        export_banner = "Open failed (cannot read file): " + path.string();
        return false;
    }
    std::string text((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    const auto raw_disk = lab::json::parse(text);
    const std::string disk_digest = raw_disk ? lab::json::jcs_sha256_hex(*raw_disk) : std::string{};
    if (version && (disk_digest.empty() || disk_digest != version->document_sha256)) {
        export_banner = "Version restore failed: snapshot document digest does not match its index";
        return false;
    }
    AircraftDesignParams loaded{};
    DocumentIdentityMeta loaded_meta{};
    CameraOrbitState cam_cand = camera;
    SectionCutState sec_cand = section_cut;
    ShadingMode sh_cand = shading_mode;
    ViewportLayout vl_cand = viewport_layout;
    std::string err;
    if (text.empty() || !WorkerIPC::load_document_v2_json(
            text, loaded, loaded_meta, &cam_cand, &sec_cand, &sh_cand, &vl_cand, &err, path.parent_path())) {
        export_banner = "Open failed (" + (err.empty() ? std::string("corrupt or unsupported JSON") : err) + "): " + path.string();
        return false;
    }
    if (version && (loaded_meta.project_id != version->project_id ||
                    loaded_meta.revision_id != version->revision_id ||
                    loaded_meta.document_revision != version->document_revision)) {
        export_banner = "Version restore failed: snapshot identity does not match its index";
        return false;
    }
    prepare_project_replacement(loaded_meta.project_id);
    loaded_meta.active_file_path = path.string();
    loaded_meta.loaded_target_file_path = path.string();
    loaded_meta.loaded_target_jcs_sha256 = disk_digest;
    loaded_meta.source_asset_root = path.parent_path().string();
    loaded_meta.recovery_session_id = lab::is_valid_uuid(doc_meta.recovery_session_id)
                                          ? doc_meta.recovery_session_id
                                          : lab::generate_uuid_v4();
    const auto state_dir = lab::resolve_writable_state_dir(repo_root_, "state");
    loaded_meta.recovery_generation = read_committed_recovery_gen(state_dir, loaded_meta.project_id);
    params = std::move(loaded);
    doc_meta = std::move(loaded_meta);
    if (ipc_) {
        ipc_->set_active_project_context(doc_meta.project_id, doc_meta.revision_id, doc_meta.document_revision);
    }
    camera = cam_cand;
    section_cut = sec_cand;
    shading_mode = sh_cand;
    viewport_layout = vl_cand;
    last_engineering_rev_hash_ = compute_design_revision_hash(params);
    rebuild_geometry(true);
    restore_study_history();
    // Change detection uses the in-memory serialization. The conflict guard
    // separately keeps the original file digest, including for migrated files.
    const std::string saved = WorkerIPC::build_document_v2_json(
        params, doc_meta, &camera, &section_cut, shading_mode, viewport_layout);
    last_saved_doc_sha_.clear();
    if (const auto parsed = lab::json::parse(saved)) {
        last_saved_doc_sha_ = lab::json::jcs_sha256_hex(*parsed);
    }
    restored_without_saved_baseline_ = false;
    export_banner = "Opened v2.0 project [" + doc_meta.project_id.substr(0, 8) + "]: " + path.string();
    return true;
}

namespace {

struct ConformalParticipantStates {
    std::string_view fluid;
    std::string_view structure;

    bool incomplete() const {
        return fluid == "NOT_CONVERGED" || fluid == "UNAVAILABLE" ||
               structure == "NOT_CONVERGED" || structure == "UNAVAILABLE";
    }
};

ConformalParticipantStates conformal_participant_states(const lab::DocumentEvidenceRecord &record) {
    if (record.solver_id != "lab_core_conformal_3d") return {};
    const auto text = [&](const char *key) {
        const auto *value = record.metrics.find(key);
        return value ? value->get_string() : std::string{};
    };
    const auto state = [&](const char *key) -> std::string_view {
        const auto value = text(key);
        if (value == "CONVERGED") return "CONVERGED";
        if (value == "NOT_CONVERGED") return "NOT_CONVERGED";
        if (value == "UNAVAILABLE") return "UNAVAILABLE";
        if (value == "NOT_APPLICABLE") return "NOT_APPLICABLE";
        return {};
    };
    const auto explicitly_unavailable = [&](const char *key) {
        const auto *field = record.metrics.find(key);
        return field && field->is_bool() && !field->get_bool();
    };

    ConformalParticipantStates participants{
        state("fluid_iterative_convergence_status"), state("structural_iterative_convergence_status")};
    if (explicitly_unavailable("fluid_field_available") || participants.fluid == "NOT_APPLICABLE") {
        participants.fluid = "UNAVAILABLE";
    } else if (const auto termination = text("fluid_termination"); !termination.empty()) {
        if (termination != "CONVERGED" && termination != "POTENTIAL_CONVERGED") participants.fluid = "NOT_CONVERGED";
        else if (participants.fluid.empty()) participants.fluid = "CONVERGED";
    }
    const auto kind = text("kind_label");
    const auto termination = text("structural_termination");
    // Older records describe a flow-only run by its omitted structural participant.
    if (kind == "Conformal 3D Flow" || termination == "multirotor assembly joint and load transfer unavailable") {
        participants.structure = "NOT_APPLICABLE";
    } else if (explicitly_unavailable("structural_field_available") || participants.structure == "NOT_APPLICABLE") {
        participants.structure = "UNAVAILABLE";
    } else if (!termination.empty()) {
        if (termination != "CONVERGED" && termination != "CONVERGED_ZERO_RHS" &&
            termination != "CONVERGED_ALL_DOFS_PRESCRIBED") {
            participants.structure = "NOT_CONVERGED";
        } else if (participants.structure.empty()) {
            participants.structure = "CONVERGED";
        }
    }
    return participants;
}

std::string study_iterative_status(const lab::DocumentEvidenceRecord &record,
                                  ConformalParticipantStates participants) {
    // Historical Python screening stored field availability in "converged".
    if (record.solver_id == "python_vlm_fea_screening") return "NOT_APPLICABLE";
    if (participants.incomplete()) return "NOT_CONVERGED";
    const auto *converged = record.metrics.find("converged");
    const auto *field_avail = record.metrics.find("field_available");
    const bool missing_participant = record.solver_id == "lab_core_conformal_3d" &&
        (participants.fluid != "CONVERGED" ||
         (participants.structure != "CONVERGED" && participants.structure != "NOT_APPLICABLE"));
    const bool can_confirm = !missing_participant && (!field_avail || field_avail->get_bool());
    if (const auto *status = record.metrics.find("iterative_convergence_status")) {
        const auto value = status->get_string();
        if (value == "NOT_CONVERGED" || value == "NOT_APPLICABLE") {
            return value;
        }
        if (value == "CONVERGED" && can_confirm && (!converged || converged->get_bool())) {
            return value;
        }
    } else if (converged && converged->is_bool()) {
        if (!converged->get_bool()) return "NOT_CONVERGED";
        if (can_confirm) return "CONVERGED";
    }
    return "UNKNOWN";
}

std::string study_execution_status(const lab::DocumentEvidenceRecord &record,
                                   std::string_view iterative_status) {
    const auto *execution = record.metrics.find("execution_status");
    const auto status = execution ? execution->get_string("UNKNOWN") : "UNKNOWN";
    if (status == "COMPLETED" && record.solver_id == "lab_core_conformal_3d" &&
        iterative_status != "CONVERGED") {
        const auto *field = record.metrics.find("field_available");
        return field && field->get_bool() ? "PARTIAL" : "UNKNOWN";
    }
    return status;
}

std::string_view effective_evidence_status(const lab::DocumentEvidenceRecord &record,
                                           std::string_view active_input_sha256,
                                           bool has_cad_port_picks) {
    if (has_cad_port_picks && !active_input_sha256.empty() &&
        record.engineering_input_sha256 == active_input_sha256 &&
        (record.solver_id == "lab_core_conformal_3d" || record.solver_id == "lab_core_viscous_cfd" ||
         record.solver_id == "lab_core_conformal_transient" ||
         record.solver_id == "python_vlm_fea_screening")) {
        return "BOUNDARY UNVERIFIED";
    }
    if (record.status == "CURRENT" && (record.engineering_input_sha256.empty() ||
                                       record.engineering_input_sha256 != active_input_sha256)) {
        return "STALE";
    }
    return record.status;
}

constexpr auto kMeshRecheckPending = "analysis_mesh_recheck_pending";

bool mesh_recheck_pending(const lab::DocumentEvidenceRecord &record) {
    const auto *pending = record.metrics.find(kMeshRecheckPending);
    return record.status == "STALE" && pending && pending->get_bool();
}

std::string_view pressure_lineage_status(const std::vector<lab::DocumentEvidenceRecord> &records,
                                         std::size_t index) {
    const auto &study = records[index];
    const auto *source_id = study.metrics.find("cfd_source_study_id");
    const auto *upstream = study.metrics.find("upstream_result_sha256");
    const auto *load_source = study.metrics.find("load_source");
    const bool pressure_loaded = load_source &&
        load_source->get_string() == "CFD_Surface_Pressure_MomentConservingTransfer";
    // Coupled runs can calculate their own pressure internally without a separate source study.
    if (!source_id && !upstream && !(pressure_loaded && study.solver_id == "lab_core_nonlinear_fea")) return {};

    const auto id = source_id ? source_id->get_string() : std::string{};
    const auto digest = upstream ? upstream->get_string() : std::string{};
    if (id.empty() || digest.empty()) return "Missing source study ID or result digest";
    if (digest.size() != 64 || digest.find_first_not_of("0123456789abcdef") != std::string::npos) {
        return "Invalid source result digest";
    }
    if (id == study.evidence_id) return "Source points to this study";
    const lab::DocumentEvidenceRecord *source = nullptr;
    for (const auto &candidate : records) {
        if (candidate.evidence_id != id) continue;
        if (source) return "Duplicate source study ID";
        source = &candidate;
    }
    if (!source) return "Source study missing from project";
    if (source->solver_id != "lab_core_viscous_cfd" && source->solver_id != "lab_core_conformal_3d" &&
        source->solver_id != "python_vlm_fea_screening") return "Source study does not produce pressure";
    const auto *field = source->metrics.find("fluid_field_available");
    if (!field) field = source->metrics.find("field_available");
    if (field && field->is_bool() && !field->get_bool()) return "Source study has no pressure field";
    const auto *source_result = source->metrics.find("result_sha256");
    if (!source_result || source_result->get_string().empty()) return "Source study has no result digest";
    if (source_result->get_string() != digest) return "Source result digest mismatch";
    if (!study.engineering_input_sha256.empty() && !source->engineering_input_sha256.empty() &&
        study.engineering_input_sha256 != source->engineering_input_sha256) return "Source engineering input mismatch";
    const auto *source_mesh = source->metrics.find("analysis_mesh_sha256");
    const auto *study_mesh = study.metrics.find("analysis_mesh_sha256");
    if (source_mesh && study_mesh && !source_mesh->get_string().empty() && !study_mesh->get_string().empty() &&
        source_mesh->get_string() != study_mesh->get_string()) return "Source analysis mesh mismatch";
    const auto *source_scale = source->metrics.find("surface_cp_pressure_scale_pa");
    const auto *study_scale = study.metrics.find("surface_cp_pressure_scale_pa");
    if (source_scale && study_scale) {
        double parent = 0.0, child = 0.0;
        if (!source_scale->try_double(parent) || !study_scale->try_double(child) ||
            !std::isfinite(parent) || !std::isfinite(child) || parent <= 0.0 || parent != child) {
            return "Source surface Cp pressure scale mismatch";
        }
    }
    return "Matches recorded source";
}

std::string viscous_mesh_failure_detail(const lab::ViscousCfdResult &result) {
    std::ostringstream detail;
    detail.imbue(std::locale::classic());
    detail << std::fixed << std::setprecision(1);
    detail << "Grid " << result.nx << " x " << result.ny << " x " << result.nz << ".";
    if (std::isfinite(result.volume_error_rel) && std::isfinite(result.area_error_rel)) {
        detail << " Solid-volume error " << 100.0 * result.volume_error_rel
               << "% and wall-area error " << 100.0 * result.area_error_rel << "%.";
    }
    if (result.unresolved_component_count > 0) {
        detail << "\n" << result.unresolved_component_count << " of " << result.total_component_count
               << " components contain no interior grid point.";
        if (!result.unresolved_solid_ids.empty()) {
            detail << " Affected CAD solid IDs";
            const auto shown = std::min<std::size_t>(result.unresolved_solid_ids.size(), 8);
            for (std::size_t i = 0; i < shown; ++i) detail << ' ' << result.unresolved_solid_ids[i];
            if (shown < result.unresolved_solid_ids.size()) detail << " and " << result.unresolved_solid_ids.size() - shown << " more";
            detail << '.';
        }
    }
    if (result.split_cell_fragments_detected > 0) {
        detail << "\nThe mesh detected split fluid faces in " << result.split_cell_fragments_detected
               << " grid cells. Inspect the gaps and overlapping surfaces near these cell centers.";
        detail << std::setprecision(4);
        for (const auto &[i, j, k] : result.split_grid_bricks_sample) {
            detail << "\nCell (" << i << ", " << j << ", " << k << ") at ("
                   << 0.5 * (result.x_coords_m[i] + result.x_coords_m[i+1]) << ", "
                   << 0.5 * (result.y_coords_m[j] + result.y_coords_m[j+1]) << ", "
                   << 0.5 * (result.z_coords_m[k] + result.z_coords_m[k+1]) << ") m.";
        }
        detail << "\nIncrease clearance or prepare a simplified watertight fluid boundary before retrying.";
    } else if (result.unresolved_component_count > 0) {
        detail << "\nTry a finer grid or simplify the unresolved thin parts in a copy of the project.";
    }
    return detail.str();
}

} // namespace

std::string_view AppWorkbench::study_evidence_status(std::size_t index) const {
    // Both restore and publication append study rows in document evidence order.
    if (index >= study_history.size() || index >= doc_meta.evidence_records.size()) {
        return "UNKNOWN";
    }
    const auto &study = study_history[index];
    const auto &record = doc_meta.evidence_records[index];
    if (study.study_id != record.evidence_id || study.document_revision != record.document_revision) {
        return "UNKNOWN";
    }
    if (record.engineering_input_sha256.empty()) {
        return "NO INPUT ID";
    }
    return effective_evidence_status(record, doc_meta.engineering_input_sha256, params.has_cad_flow_port_picks());
}

std::string_view AppWorkbench::study_pressure_lineage_status(std::size_t index) const {
    if (index >= study_history.size() || index >= doc_meta.evidence_records.size() ||
        study_history[index].study_id != doc_meta.evidence_records[index].evidence_id) return {};
    return pressure_lineage_status(doc_meta.evidence_records, index);
}

bool AppWorkbench::study_mesh_recheck_pending(std::size_t index) const {
    return index < study_history.size() && index < doc_meta.evidence_records.size() &&
        study_history[index].study_id == doc_meta.evidence_records[index].evidence_id &&
        mesh_recheck_pending(doc_meta.evidence_records[index]);
}

const lab::DocumentEvidenceRecord *AppWorkbench::current_retained_cfd_source(std::string_view solver_id) const {
    const auto &cache = cfd_fea_cache;
    if (!cache.has_field || cache.cfd_running ||
        cache.project_id != doc_meta.project_id || params.has_cad_flow_port_picks() ||
        cache.design_rev_hash != compute_design_revision_hash(params) ||
        cache.analysis_mesh_sha256.empty() || cache.analysis_mesh_sha256 != analysis_scene.analysis_mesh_sha256 ||
        cache.engineering_input_sha256.empty() || cache.engineering_input_sha256 != doc_meta.engineering_input_sha256 ||
        cache.cfd_result_sha256.empty()) return nullptr;

    const auto document = lab::json::parse(
        WorkerIPC::build_document_v2_json(params, doc_meta, &camera, &section_cut, shading_mode, viewport_layout));
    if (!document || lab::compute_v2_engineering_input_sha256(*document) != cache.engineering_input_sha256) return nullptr;

    // A structural child can retain the field from its original CFD study.
    const auto &source_id = cache.cfd_source_study_id.empty() ? cache.active_study_id : cache.cfd_source_study_id;
    const auto source = std::find_if(doc_meta.evidence_records.begin(), doc_meta.evidence_records.end(),
                                    [&](const auto &record) { return record.evidence_id == source_id; });
    if (source == doc_meta.evidence_records.end() || source->solver_id != solver_id ||
        source->status != "CURRENT" || source->engineering_input_sha256 != cache.engineering_input_sha256) return nullptr;
    const auto *mesh = source->metrics.find("analysis_mesh_sha256");
    const auto *result = source->metrics.find("result_sha256");
    if (!mesh || mesh->get_string() != cache.analysis_mesh_sha256 ||
        !result || result->get_string() != cache.cfd_result_sha256) return nullptr;
    return &*source;
}

std::filesystem::path AppWorkbench::export_viscous_field(bool collection) {
    const auto &cache = cfd_fea_cache;
    const auto &field = cache.viscous_res;
    export_banner = "CFD export requires a current viscous study with a retained volume field.";
    if (!cache.has_viscous_3d) return {};
    const auto *source = current_retained_cfd_source("lab_core_viscous_cfd");
    if (!source) return {};
    const auto exports = ipc_ ? ipc_->exports_dir() : lab::resolve_writable_state_dir(repo_root_, "exports");
    const auto dir = exports / ("viscous-" + lab::generate_uuid_v4());
    const auto output = dir / (collection ? "field.pvd" : "field.vtk");
    const lab::ViscousFieldExportIdentity identity{
        source->evidence_id, source->engineering_input_sha256, cache.cfd_result_sha256};
    export_banner = "CFD export failed. Check the retained volume field and writable export directory.";
    if (collection) {
        const auto grid = dir / "field.vts";
        if (!lab::export_viscous_vts(field, grid, identity)) return {};
        // This collection represents one untimed sample.
        const std::string manifest =
            "<?xml version=\"1.0\"?>\n<VTKFile type=\"Collection\" version=\"0.1\" byte_order=\"LittleEndian\">\n"
            "  <!-- DEVELOPMENT | unvalidated | " + std::string(field.converged ? "CONVERGED" : "NOT CONVERGED") +
            " | study " + source->evidence_id + " | input " + source->engineering_input_sha256 +
            " | result " + cache.cfd_result_sha256 +
            " -->\n  <Collection><DataSet group=\"\" part=\"0\" file=\"field.vts\"/></Collection>\n</VTKFile>\n";
        if (!lab::atomic_write_file(output, manifest).ok) return {};
    } else if (!lab::export_viscous_vtk_legacy(field, output, identity)) {
        return {};
    }
    const auto label = output.u8string();
    export_banner = std::string("Unvalidated CFD snapshot ") + (field.converged ? "" : "(not converged) ") +
                    std::string(label.begin(), label.end());
    return output;
}

std::filesystem::path AppWorkbench::export_conformal_flow_field(bool potential) {
    const auto &cache = cfd_fea_cache;
    const auto &rans = cache.last_unstruct_rans;
    const auto &screening = cache.last_conformal_potential;
    const std::string solver = potential ? "Conformal Potential Screening" : "Conformal RANS";
    export_banner = "Export requires a current " + solver + " study with a retained volume field.";
    if (potential ? !screening.valid : !rans.valid) return {};
    const auto *source = current_retained_cfd_source("lab_core_conformal_3d");
    if (!source) return {};
    const auto *computational_mesh = source->metrics.find("computational_mesh_sha256");
    if (!computational_mesh) return {};
    const auto computational_mesh_sha = computational_mesh->get_string();
    std::string field_sha;
    if (potential) {
        const auto *recorded = source->metrics.find("potential_field_sha256");
        if (!recorded) return {};
        field_sha = recorded->get_string();
    }
    const lab::ConformalFlowVtuIdentity identity{
        source->evidence_id, source->engineering_input_sha256, cache.cfd_result_sha256,
        cache.analysis_mesh_sha256, computational_mesh_sha, field_sha};
    const auto exports = ipc_ ? ipc_->exports_dir() : lab::resolve_writable_state_dir(repo_root_, "exports");
    const auto dir = exports / ("conformal-" + lab::generate_uuid_v4());
    const auto pending = dir / "field.vtu.partial";
    const auto output = dir / "field.vtu";
    const auto pending_path = lab::to_fs_path(pending);
    std::error_code ec;
    const bool written = potential ? lab::export_conformal_potential_vtu(cache.last_cfd_mesh, screening, pending, identity)
                                   : lab::export_conformal_rans_vtu(cache.last_cfd_mesh, rans, pending, identity);
    if (written) {
        std::filesystem::rename(pending_path, lab::to_fs_path(output), ec);
        if (!ec) {
            const auto label = output.u8string();
            export_banner = "Unvalidated " + solver + " snapshot " +
                ((potential ? screening.converged : rans.converged) ? "" : "(fluid not converged) ") +
                std::string(label.begin(), label.end());
            return output;
        }
    }
    std::filesystem::remove(pending_path, ec);
    export_banner = "Conformal VTU export failed. Check the retained volume field and writable export directory.";
    return {};
}

std::filesystem::path AppWorkbench::export_conformal_transient_flow() {
    export_banner = "Export requires a current transient conformal study with retained time steps.";
    const auto *source = current_retained_cfd_source("lab_core_conformal_transient");
    if (!source) return {};
    const auto *mesh = source->metrics.find("computational_mesh_sha256");
    const auto *field = source->metrics.find("transient_field_sha256");
    if (!mesh || !field) return {};
    const auto mesh_sha = mesh->get_string();
    const auto field_sha = field->get_string();
    const auto &cache = cfd_fea_cache;
    const lab::ConformalFlowVtuIdentity identity{source->evidence_id, source->engineering_input_sha256,
        cache.cfd_result_sha256, cache.analysis_mesh_sha256, mesh_sha, field_sha};
    const auto exports = ipc_ ? ipc_->exports_dir() : lab::resolve_writable_state_dir(repo_root_, "exports");
    const auto destination = exports / ("transient-" + lab::generate_uuid_v4());
    export_banner = "Transient export failed. Check the stored field identity and export directory.";
    if (!lab::export_conformal_transient_pvd(cache.last_cfd_mesh, cache.last_unstruct_rans, destination, identity)) return {};
    const auto file = destination / "flow.pvd";
    const auto label = file.u8string();
    export_banner = "Unvalidated transient flow series " + std::string(label.begin(), label.end());
    return file;
}

// Preserve the solver's original panel loads and saved result identity. The
// viewport derives uncapped Cp from the selected cell pressures at every time.
static std::vector<float> project_transient_cp(const EmbeddedCfdFeaCache &cache,
                                               const std::vector<double> &pressures_pa) {
    const auto &rans = cache.last_unstruct_rans;
    const auto &cells = rans.transient_surface_cells;
    const double reference_pa = rans.transient_reference_pressure_pa;
    const double dynamic_pa = rans.surface_cp_pressure_scale_pa;
    if (!rans.valid || cells.empty() || pressures_pa.size() != cache.last_cfd_mesh.cells.size() ||
        cells.size() != cache.panel_cp.size() || !(reference_pa > 0.0) || !std::isfinite(reference_pa) ||
        !(dynamic_pa > 0.0) || !std::isfinite(dynamic_pa)) return {};
    std::vector<float> cp;
    cp.reserve(cells.size());
    for (const int cell : cells) {
        if (cell < 0 || static_cast<std::size_t>(cell) >= pressures_pa.size()) return {};
        const double pressure = pressures_pa[static_cast<std::size_t>(cell)];
        const double coefficient = (pressure - reference_pa) / dynamic_pa;
        if (!(pressure > 0.0) || !std::isfinite(coefficient) ||
            std::abs(coefficient) > std::numeric_limits<float>::max()) return {};
        cp.push_back(static_cast<float>(coefficient));
    }
    return cp;
}

bool AppWorkbench::select_transient_pressure_frame(int frame) {
    auto &cache = cfd_fea_cache;
    if (frame == -1) {
        cache.viewed_pressure_frame = -1;
        cache.viewed_pressure_cp.clear();
        rebuild_geometry();
        return true;
    }

    const auto &rans = cache.last_unstruct_rans;
    if (frame < 0 || static_cast<std::size_t>(frame) >= rans.transient_samples.size() ||
        cache.final_pressure_cp.empty() || cache.panel_cp.size() != analysis_scene.indices.size() / 3 ||
        !current_retained_cfd_source("lab_core_conformal_transient") ||
        !current_transient_record(cache.active_study_id)) return false;
    const auto &sample = rans.transient_samples[static_cast<std::size_t>(frame)];
    if (!(sample.time_s > 0.0) || !std::isfinite(sample.time_s)) return false;
    auto cp = project_transient_cp(cache, sample.pressure_pa);
    if (cp.empty()) return false;
    cache.viewed_pressure_cp = std::move(cp);
    cache.viewed_pressure_frame = frame;
    shading_mode = ShadingMode::SurfaceCp;
    rebuild_geometry();
    return cache.viewed_pressure_frame == frame;
}

const lab::DocumentEvidenceRecord *AppWorkbench::current_transient_record(std::string_view study_id) const {
    if (study_id.empty() || params.has_cad_flow_port_picks() || analysis_scene.analysis_mesh_sha256.empty()) return nullptr;
    const auto source = std::find_if(doc_meta.evidence_records.begin(), doc_meta.evidence_records.end(),
                                    [&](const auto &record) { return record.evidence_id == study_id; });
    if (source == doc_meta.evidence_records.end() || source->solver_id != "lab_core_conformal_transient" ||
        source->status != "CURRENT" || source->qualification_state != "DEVELOPMENT" ||
        source->engineering_input_sha256 != doc_meta.engineering_input_sha256) return nullptr;
    if (std::any_of(source + 1, doc_meta.evidence_records.end(),
                    [&](const auto &record) { return record.evidence_id == study_id; })) return nullptr;
    const auto matches = [&](const char *key, std::string_view expected) {
        const auto *value = source->metrics.find(key);
        return value && value->get_string() == expected;
    };
    if (!matches("analysis_mesh_sha256", analysis_scene.analysis_mesh_sha256) ||
        !matches("execution_status", "COMPLETED") || !matches("iterative_convergence_status", "NOT_APPLICABLE") ||
        !matches("physical_validation_status", "UNVALIDATED")) return nullptr;
    return &*source;
}

lab::json::Value AppWorkbench::build_engineering_report_request(const std::filesystem::path &output) const {
    lab::json::Value report{lab::json::Object{}};
    report.set("project_name", params.project_name);
    report.set("family", lab::classify_native_family_enum(static_cast<int>(params.family)).vehicle_family);
    report.set("output_html", output.generic_string());
    if (params.family != VehicleFamily::CustomPart) report.set("wingspan_m", static_cast<double>(params.wingspan_m));
    report.set("airspeed_m_s", static_cast<double>(params.airspeed_m_s));
    if (evidence.total_mass_kg > 0 && std::isfinite(evidence.total_mass_kg)) report.set("mass_kg", evidence.total_mass_kg);
    if (params.family != VehicleFamily::CustomPart) {
        if (std::isfinite(evidence.cl)) report.set("cl", evidence.cl);
        if (std::isfinite(evidence.cd)) report.set("cd", evidence.cd);
    }
    if (evidence.cfd_fea_solved && std::isfinite(cfd_fea_cache.structural_fos)) {
        report.set("structural_fos", cfd_fea_cache.structural_fos);
    }

    lab::json::Array rows;
    rows.reserve(doc_meta.evidence_records.size());
    for (std::size_t index = 0; index < doc_meta.evidence_records.size(); ++index) {
        const auto &record = doc_meta.evidence_records[index];
        std::string status(effective_evidence_status(
            record, doc_meta.engineering_input_sha256, params.has_cad_flow_port_picks()));

        std::string observation;
        const auto append = [&observation](const char *label, std::string_view value) {
            if (value.empty()) return;
            if (!observation.empty()) observation += '\n';
            observation += label;
            observation += ": ";
            observation += value;
        };
        append("Study ID", record.evidence_id);
        append("Solver ID", record.solver_id);
        append("Document revision", std::to_string(record.document_revision));
        append("Revision ID", record.revision_id);
        append("Engineering input SHA-256", record.engineering_input_sha256);
        const auto participants = conformal_participant_states(record);
        const auto iterative_status = study_iterative_status(record, participants);
        append("Iterative convergence", iterative_status);
        append("Fluid convergence", participants.fluid);
        append("Structural convergence", participants.structure);
        if (record.metrics.find("execution_status")) append("Execution", study_execution_status(record, iterative_status));
        if (status == "BOUNDARY UNVERIFIED") {
            append("Boundary conditions", "The recorded inputs contain unsupported CAD inlet/outlet picks.");
        }
        if (mesh_recheck_pending(record)) {
            append("Analysis mesh status", "Rebuild exact CAD to check the recorded analysis mesh");
        }
        append("Pressure lineage", pressure_lineage_status(doc_meta.evidence_records, index));
        append("Recorded summary", record.summary);
        const std::pair<const char *, const char *> fields[]{
            {"solver_label", "Solver"},
            {"fluid_termination", "Fluid termination"},
            {"structural_termination", "Structural termination"},
            {"load_source", "Load source"},
            {"mass_consistency_status", "Mass integration"},
            {"structural_element_type", "Structural discretization"},
            {"cfd_source_study_id", "Source CFD study ID"},
            {"upstream_result_sha256", "Upstream result SHA-256"},
            {"result_sha256", "Result SHA-256"},
            {"request_sha256", "Request SHA-256"},
            {"analysis_mesh_sha256", "Analysis mesh SHA-256"},
            {"computational_mesh_sha256", "Computational mesh SHA-256"},
            {"potential_field_sha256", "Potential field and mesh SHA-256"},
            {"transient_field_sha256", "Transient fields and mesh SHA-256"},
            {"boundary_conditions_sha256", "Boundary conditions SHA-256"},
            {"configuration_sha256", "Configuration SHA-256"},
            {"source_sha256", "Source SHA-256"},
            {"output_sha256", "Output SHA-256"},
        };
        for (const auto &[key, label] : fields) {
            if (const auto *value = record.metrics.find(key)) append(label, value->get_string());
        }
        if (const auto *value = record.metrics.find("transient_end_time_s"); value && value->is_number()) {
            append("Transient end time (s)", lab::json::serialize_jcs(*value));
        }
        double scale = 0.0;
        if (const auto *value = record.metrics.find("surface_cp_pressure_scale_pa");
            value && value->try_double(scale) && std::isfinite(scale) && scale > 0.0) {
            append("Surface Cp pressure scale (Pa)", lab::json::serialize_jcs(*value));
        }
        int version = 0;
        if (const auto *value = record.metrics.find("result_digest_version"); value && value->try_int(version)) {
            append("Result digest version", std::to_string(version));
        }
        const auto *kind = record.metrics.find("kind_label");
        rows.emplace_back(lab::json::Array{kind ? kind->get_string(record.solver_id) : record.solver_id,
                                           std::move(status), std::move(observation)});
    }
    report.set("vv_rows", std::move(rows));
    return report;
}

void AppWorkbench::restore_study_history() {
    study_history.clear();
    study_history.reserve(doc_meta.evidence_records.size());
    for (const auto &ev : doc_meta.evidence_records) {
        StudyLineageRecord rec;
        rec.study_id = ev.evidence_id;
        rec.kind = ev.solver_id;
        if (const auto *kl = ev.metrics.find("kind_label"); kl && kl->is_string() && !kl->get_string().empty()) {
            rec.kind = kl->get_string();
        }
        rec.solver_label = ev.solver_id;
        if (const auto *sl = ev.metrics.find("solver_label"); sl && sl->is_string() && !sl->get_string().empty()) {
            rec.solver_label = sl->get_string();
        }
        rec.engineering_input_sha256 = ev.engineering_input_sha256;
        if (const auto *am = ev.metrics.find("analysis_mesh_sha256"); am && am->is_string()) {
            rec.analysis_mesh_sha256 = am->get_string();
        }
        auto read_metric_text = [&](const char *name) {
            const auto *v = ev.metrics.find(name);
            return v ? v->get_string() : std::string{};
        };
        rec.request_sha256 = read_metric_text("request_sha256");
        rec.result_sha256 = read_metric_text("result_sha256");
        rec.boundary_conditions_sha256 = read_metric_text("boundary_conditions_sha256");
        rec.computational_mesh_sha256 = read_metric_text("computational_mesh_sha256");
        rec.upstream_result_sha256 = read_metric_text("upstream_result_sha256");
        if (const auto *v = ev.metrics.find("result_digest_version")) v->try_int(rec.result_digest_version);
        rec.document_revision = ev.document_revision;
        if (const auto *cid = ev.metrics.find("cfd_source_study_id"); cid && cid->is_string()) {
            rec.cfd_source_study_id = cid->get_string();
        }
        const auto participants = conformal_participant_states(ev);
        if (const auto* field = ev.metrics.find("field_available"))
            rec.field_available = field->get_bool();
        rec.iterative_status = study_iterative_status(ev, participants);
        rec.execution_status = study_execution_status(ev, rec.iterative_status);
        rec.fluid_iterative_status = participants.fluid;
        rec.structural_iterative_status = participants.structure;
        rec.structural_termination = read_metric_text("structural_termination");
        rec.converged = rec.iterative_status == "CONVERGED";
        // A project file cannot authenticate external physical approval.
        rec.accepted = false;
        rec.summary = "[Saved History] " + ev.summary;
        study_history.push_back(std::move(rec));
    }
}

lab::SaveOperationResult AppWorkbench::save_project_file_detailed(
    const std::filesystem::path &path,
    const lab::TransactionalFaultHook *fault_hook,
    const lab::RecoveryFaultHook *rec_fault_hook) {
    lab::SaveOperationResult out;
    const auto state_dir = lab::resolve_writable_state_dir(repo_root_, "state");
    if (is_inside_immutable_versions_dir(state_dir, path)) {
        out.status = lab::SaveStatus::Failed;
        out.detail = "Refused overwrite of immutable historical version snapshot: " + path.string();
        doc_meta.last_save_result = out;
        export_banner = "Save REFUSED: " + out.detail;
        return out;
    }
    if (!lab::is_valid_uuid(doc_meta.project_id)) doc_meta.project_id = lab::generate_uuid_v4();
    if (!lab::is_valid_uuid(doc_meta.revision_id)) doc_meta.revision_id = lab::generate_uuid_v4();
    if (!lab::is_valid_uuid(doc_meta.recovery_session_id)) doc_meta.recovery_session_id = lab::generate_uuid_v4();

    const std::string text = WorkerIPC::build_document_v2_json(
        params, doc_meta, &camera, &section_cut, shading_mode, viewport_layout);
    auto parsed = lab::json::parse(text);
    if (!parsed.has_value()) {
        out.status = lab::SaveStatus::Failed;
        out.detail = "Serialized document failed strict parse";
        doc_meta.last_save_result = out;
        export_banner = "Save FAILED: " + out.detail;
        return out;
    }
    const std::string doc_sha = lab::json::jcs_sha256_hex(*parsed);
    const std::string eng_sha = lab::compute_v2_engineering_input_sha256(*parsed);
    doc_meta.engineering_input_sha256 = eng_sha;

    const auto target_parent = path.parent_path().empty() ? std::filesystem::path(".") : path.parent_path();
    std::string lock_err;
    lab::ScopedProjectLock target_lock(target_parent / (".aerolab-" + doc_meta.project_id + ".lock"), &lock_err);
    if (!target_lock.locked()) {
        out.status = lab::SaveStatus::Failed;
        out.detail = "Could not acquire exclusive save lock: " + lock_err;
        doc_meta.last_save_result = out;
        export_banner = "Save FAILED (" + out.detail + ")";
        return out;
    }

    std::string conflict_err;
    if (!lab::check_project_write_conflict_cpp(
            state_dir, doc_meta.project_id, doc_meta.recovery_session_id, doc_meta.recovery_generation, true,
            path, doc_meta.loaded_target_file_path, doc_meta.loaded_target_jcs_sha256, &conflict_err)) {
        out.status = lab::SaveStatus::Failed;
        out.conflict_detected = true;
        out.main_document_saved = false;
        out.recovery_snapshot_saved = false;
        out.detail = conflict_err;
        doc_meta.last_save_result = out;
        export_banner = "Save CONFLICT REFUSED: " + conflict_err;
        return out;
    }

    const std::filesystem::path eff_asset_src =
        !doc_meta.source_asset_root.empty() ? std::filesystem::path(doc_meta.source_asset_root) : path.parent_path();
    const auto stage_res = lab::stage_document_assets_cpp(*parsed, eff_asset_src, path.parent_path(), false);
    if (!stage_res.ok) {
        out.status = lab::SaveStatus::Failed;
        out.detail = stage_res.error_message;
        doc_meta.last_save_result = out;
        export_banner = "Save FAILED (asset integrity error): " + stage_res.error_message;
        return out;
    }

    const auto wr = lab::atomic_write_file(path, text, fault_hook);
    if (!wr.ok) {
        out.status = lab::SaveStatus::Failed;
        out.detail = wr.error_message;
        doc_meta.last_save_result = out;
        export_banner = "Save FAILED (" + wr.error_message + "): " + path.string();
        return out;
    }

    out.main_document_saved = true;
    last_saved_doc_sha_ = doc_sha;
    restored_without_saved_baseline_ = false;
    doc_meta.active_file_path = path.string();
    doc_meta.loaded_target_file_path = path.string();
    doc_meta.loaded_target_jcs_sha256 = doc_sha;
    doc_meta.source_asset_root = path.parent_path().string();
    doc_meta.has_authoritative_doc = true;
    doc_meta.authoritative_doc = *parsed;
    doc_meta.baseline_owned_state = WorkerIPC::capture_owned_runtime_snapshot(
        params, doc_meta, &camera, &section_cut, shading_mode, viewport_layout);

    std::string rec_err;
    std::uint64_t new_gen = doc_meta.recovery_generation;
    const bool rec_ok = lab::save_project_recovery_snapshot_cpp(
        state_dir, doc_meta.project_id, path, text, doc_sha, eng_sha, &rec_err,
        path.parent_path(), doc_meta.recovery_session_id, doc_meta.recovery_generation, true, &new_gen, rec_fault_hook);
    if (!rec_ok) {
        out.status = lab::SaveStatus::PartialRecoveryFailed;
        out.recovery_snapshot_saved = false;
        out.detail = "Main document saved cleanly, but recovery snapshot failed: " + rec_err;
        doc_meta.last_save_result = out;
        export_banner = "Saved main document to " + path.string() + " [PARTIAL: recovery FAILED: " + rec_err + "]";
        return out;
    }

    doc_meta.recovery_generation = new_gen;
    last_autosaved_rev_ = compute_design_revision_hash(params);
    last_autosaved_doc_sha_ = doc_sha;
    out.status = lab::SaveStatus::CompleteSuccess;
    out.recovery_snapshot_saved = true;
    out.detail = "Main document, assets, and recovery snapshot verified";
    doc_meta.last_save_result = out;
    export_banner = "Saved project [" + doc_meta.project_id.substr(0, 8) + " rev " +
                    std::to_string(doc_meta.document_revision) + "] to " + path.string();
    return out;
}

bool AppWorkbench::save_project_file(const std::filesystem::path &path, const lab::TransactionalFaultHook *fault_hook) {
    const auto res = save_project_file_detailed(path, fault_hook, nullptr);
    return res.status == lab::SaveStatus::CompleteSuccess;
}

bool AppWorkbench::save_project_copy_preserving_id(const std::filesystem::path &path) {
    const auto state_dir = lab::resolve_writable_state_dir(repo_root_, "state");
    if (is_inside_immutable_versions_dir(state_dir, path)) {
        export_banner = "Save Copy REFUSED: cannot overwrite historical version snapshot";
        return false;
    }
    if (!lab::is_valid_uuid(doc_meta.project_id)) doc_meta.project_id = lab::generate_uuid_v4();
    if (!lab::is_valid_uuid(doc_meta.revision_id)) doc_meta.revision_id = lab::generate_uuid_v4();
    const std::string text = WorkerIPC::build_document_v2_json(
        params, doc_meta, &camera, &section_cut, shading_mode, viewport_layout);
    const auto parsed = lab::json::parse(text);
    if (!parsed.has_value()) {
        export_banner = "Save Copy FAILED: internal serialization parse error";
        return false;
    }
    const std::filesystem::path eff_asset_src =
        !doc_meta.source_asset_root.empty() ? std::filesystem::path(doc_meta.source_asset_root) : path.parent_path();
    const auto stage_res = lab::stage_document_assets_cpp(*parsed, eff_asset_src, path.parent_path(), false);
    if (!stage_res.ok) {
        export_banner = "Save Copy FAILED (asset integrity error): " + stage_res.error_message;
        return false;
    }
    const auto wr = lab::atomic_write_file(path, text);
    if (!wr.ok) {
        export_banner = "Save Copy FAILED (" + wr.error_message + "): " + path.string();
        return false;
    }
    export_banner = "Saved copy [" + doc_meta.project_id.substr(0, 8) + "] with verified assets to " + path.string();
    return true;
}

bool AppWorkbench::fork_project_to_file(const std::filesystem::path &path, const std::string &new_name) {
    const auto state_dir = lab::resolve_writable_state_dir(repo_root_, "state");
    if (is_inside_immutable_versions_dir(state_dir, path)) {
        export_banner = "Fork REFUSED: cannot overwrite historical version snapshot";
        return false;
    }
    if (!lab::is_valid_uuid(doc_meta.project_id)) doc_meta.project_id = lab::generate_uuid_v4();
    if (!lab::is_valid_uuid(doc_meta.revision_id)) doc_meta.revision_id = lab::generate_uuid_v4();
    DocumentIdentityMeta forked_meta = doc_meta;
    forked_meta.forked_from_project_id = doc_meta.project_id;
    forked_meta.forked_from_revision_id = doc_meta.revision_id;
    forked_meta.project_id = lab::generate_uuid_v4();
    forked_meta.parent_revision_id.clear();
    forked_meta.revision_id = lab::generate_uuid_v4();
    forked_meta.document_revision = 1;
    AircraftDesignParams forked_params = params;
    if (!new_name.empty()) {
        forked_params.project_name = new_name;
    } else if (forked_params.project_name.find("(Fork)") == std::string::npos) {
        forked_params.project_name += " (Fork)";
    }
    const std::string text = WorkerIPC::build_document_v2_json(
        forked_params, forked_meta, &camera, &section_cut, shading_mode, viewport_layout);
    const auto parsed = lab::json::parse(text);
    if (!parsed.has_value()) {
        export_banner = "Fork FAILED: serialized document invalid";
        return false;
    }
    const std::filesystem::path eff_asset_src =
        !doc_meta.source_asset_root.empty() ? std::filesystem::path(doc_meta.source_asset_root) : path.parent_path();
    const auto stage_res = lab::stage_document_assets_cpp(*parsed, eff_asset_src, path.parent_path(), false);
    if (!stage_res.ok) {
        export_banner = "Fork FAILED (asset integrity error): " + stage_res.error_message;
        return false;
    }
    const auto wr = lab::atomic_write_file(path, text);
    if (!wr.ok) {
        export_banner = "Fork FAILED (" + wr.error_message + "): " + path.string();
        return false;
    }
    export_banner = "Forked independent project [" + forked_meta.project_id.substr(0, 8) + "] from [" +
                    doc_meta.project_id.substr(0, 8) + "] to " + path.string();
    return true;
}

bool AppWorkbench::save_version_snapshot(const std::string &note) {
    if (!lab::is_valid_uuid(doc_meta.project_id)) doc_meta.project_id = lab::generate_uuid_v4();
    if (!lab::is_valid_uuid(doc_meta.revision_id)) doc_meta.revision_id = lab::generate_uuid_v4();
    const std::string text = WorkerIPC::build_document_v2_json(
        params, doc_meta, &camera, &section_cut, shading_mode, viewport_layout);
    const auto parsed = lab::json::parse(text);
    const std::string doc_sha = parsed.has_value() ? lab::json::jcs_sha256_hex(*parsed) : std::string{};
    const std::string eng_sha = parsed.has_value() ? lab::compute_v2_engineering_input_sha256(*parsed) : std::string{};
    doc_meta.engineering_input_sha256 = eng_sha;

    const auto state_dir = lab::resolve_writable_state_dir(repo_root_, "state");
    const std::filesystem::path eff_asset_src =
        !doc_meta.source_asset_root.empty()
            ? std::filesystem::path(doc_meta.source_asset_root)
            : (doc_meta.active_file_path.empty() ? std::filesystem::path{} : std::filesystem::path(doc_meta.active_file_path).parent_path());
    lab::DocumentVersionEntry entry;
    std::string err;
    if (!lab::save_project_version_snapshot_cpp(
            state_dir, doc_meta.project_id, params.project_name, doc_meta.revision_id,
            doc_meta.document_revision, text, doc_sha, eng_sha, note, &entry, &err, eff_asset_src)) {
        export_banner = "Version save FAILED: " + err;
        return false;
    }
    export_banner = "Saved version v" + std::to_string(entry.version) + " (" + entry.id + ")";
    return true;
}

std::vector<lab::DocumentVersionEntry> AppWorkbench::list_versions() const {
    if (!lab::is_valid_uuid(doc_meta.project_id)) return {};
    const auto state_dir = lab::resolve_writable_state_dir(repo_root_, "state");
    return lab::list_project_versions_cpp(state_dir, doc_meta.project_id);
}

bool AppWorkbench::restore_version_snapshot(const lab::DocumentVersionEntry &entry) {
    const auto state_dir = lab::resolve_writable_state_dir(repo_root_, "state");
    const std::filesystem::path id(entry.id);
    const auto expected_path = std::filesystem::path("versions") / entry.project_id / id / "project.v2.json";
    const auto full_path = state_dir / expected_path;
    if (!lab::is_valid_uuid(entry.project_id) || id.empty() || id.has_root_path() ||
        id.has_parent_path() || id == "." || id == ".." ||
        std::filesystem::path(entry.path) != expected_path ||
        !is_inside_immutable_versions_dir(state_dir, full_path)) {
        export_banner = "Version restore failed: invalid snapshot path";
        return false;
    }
    const std::string prev_active = doc_meta.active_file_path;
    const std::string prev_loaded_target = doc_meta.loaded_target_file_path;
    const std::string prev_loaded_sha = doc_meta.loaded_target_jcs_sha256;
    const std::string prev_pid = doc_meta.project_id;
    const auto prev_recovery_generation = doc_meta.recovery_generation;
    const std::string prev_saved_doc_sha = last_saved_doc_sha_;
    const bool prev_restored_without_baseline = restored_without_saved_baseline_;
    if (!open_project_file_checked(full_path, &entry)) {
        return false;
    }
    // Compare the working version against the primary document's saved state.
    // A detached restore still needs saving, even before the first edit.
    if (prev_pid == doc_meta.project_id) {
        // Restoring history does not adopt recovery edits committed by another session.
        doc_meta.recovery_generation = prev_recovery_generation;
        last_saved_doc_sha_ = prev_saved_doc_sha;
        restored_without_saved_baseline_ = prev_restored_without_baseline || prev_saved_doc_sha.empty();
    } else {
        last_saved_doc_sha_.clear();
        restored_without_saved_baseline_ = true;
    }
    // Critical safety invariant: restoring a historical version MUST NOT set active_file_path
    // to the immutable snapshot file inside versions/<project_id>/.
    if (prev_pid == doc_meta.project_id && !prev_active.empty() &&
        !is_inside_immutable_versions_dir(state_dir, std::filesystem::path(prev_active))) {
        doc_meta.active_file_path = prev_active;
        doc_meta.loaded_target_file_path = prev_loaded_target;
        doc_meta.loaded_target_jcs_sha256 = prev_loaded_sha;
    } else {
        doc_meta.active_file_path.clear();
        doc_meta.loaded_target_file_path.clear();
        doc_meta.loaded_target_jcs_sha256.clear();
    }
    doc_meta.source_asset_root = full_path.parent_path().string();
    export_banner = "Restored historical version v" + std::to_string(entry.version) +
                    " [" + entry.id + "] (historical snapshot remains read-only)";
    return true;
}

void AppWorkbench::apply_light_cad_theme() {
    ImGui::StyleColorsLight();
    ImGuiStyle &style = ImGui::GetStyle();
    style.WindowRounding = 0.0f;
    style.ChildRounding = 4.0f;
    style.FrameRounding = 4.0f;
    style.PopupRounding = 4.0f;
    style.TabRounding = 3.0f;
    style.FrameBorderSize = 1.0f;
    style.WindowBorderSize = 1.0f;
    style.WindowPadding = ImVec2(10.0f, 8.0f);
    style.ItemSpacing = ImVec2(8.0f, 6.0f);

    auto *colors = style.Colors;
    colors[ImGuiCol_WindowBg] = ImVec4(0.97f, 0.98f, 0.99f, 1.00f);
    colors[ImGuiCol_ChildBg] = ImVec4(1.00f, 1.00f, 1.00f, 1.00f);
    colors[ImGuiCol_PopupBg] = ImVec4(1.00f, 1.00f, 1.00f, 0.98f);
    colors[ImGuiCol_MenuBarBg] = ImVec4(0.94f, 0.95f, 0.97f, 1.00f);
    colors[ImGuiCol_Border] = ImVec4(0.81f, 0.85f, 0.90f, 1.00f);
    colors[ImGuiCol_FrameBg] = ImVec4(1.00f, 1.00f, 1.00f, 1.00f);
    colors[ImGuiCol_FrameBgHovered] = ImVec4(0.92f, 0.95f, 0.99f, 1.00f);
    colors[ImGuiCol_FrameBgActive] = ImVec4(0.85f, 0.91f, 0.98f, 1.00f);
    colors[ImGuiCol_TitleBg] = ImVec4(0.92f, 0.94f, 0.97f, 1.00f);
    colors[ImGuiCol_TitleBgActive] = ImVec4(0.89f, 0.92f, 0.96f, 1.00f);
    colors[ImGuiCol_Button] = ImVec4(0.94f, 0.96f, 0.98f, 1.00f);
    colors[ImGuiCol_ButtonHovered] = ImVec4(0.84f, 0.90f, 0.98f, 1.00f);
    colors[ImGuiCol_ButtonActive] = ImVec4(0.75f, 0.84f, 0.96f, 1.00f);
    colors[ImGuiCol_Header] = ImVec4(0.90f, 0.93f, 0.97f, 1.00f);
    colors[ImGuiCol_HeaderHovered] = ImVec4(0.82f, 0.89f, 0.98f, 1.00f);
    colors[ImGuiCol_SliderGrab] = ImVec4(0.15f, 0.39f, 0.92f, 1.00f);
    colors[ImGuiCol_SliderGrabActive] = ImVec4(0.10f, 0.31f, 0.80f, 1.00f);
    colors[ImGuiCol_CheckMark] = ImVec4(0.15f, 0.39f, 0.92f, 1.00f);
    colors[ImGuiCol_Text] = ImVec4(0.11f, 0.14f, 0.18f, 1.00f);
}

void AppWorkbench::new_part_sketch(SketchShapeKind kind) {
    // A new sketch is one undoable edit. The profile picker, by contrast,
    // deliberately changes an existing part without resetting its dimensions.
    push_undo_snapshot();
    auto &part = params.active_part;
    part = CustomPartParams{};
    part.sketch_kind = kind;
    freeform_ui = FreeformSketchUiState{};
    if (kind == SketchShapeKind::CustomPropeller) {
        part.part_name = "Custom Propeller";
        part.circular_pattern_count = 2;
        params.prop_pitch_deg = 18.0f;
    } else if (kind == SketchShapeKind::CustomBodyShell) {
        part.part_name = "Custom Body Shell";
        part.thickness_m = 0.005f;
    } else if (kind == SketchShapeKind::FreeformBrep) {
        init_default_freeform_sketch(part);
        freeform_ui.open_window = true;
    }
    apply_family(VehicleFamily::CustomPart);
    if (part.freeform_mode) trigger_freeform_occt_build();
}

void AppWorkbench::install_part_on_multirotor() {
    push_undo_snapshot();
    const float root_angle = params.prop_pitch_deg;
    static_cast<AircraftPreset &>(params) = AircraftPreset{};
    params.attach_custom_part = true;
    if (params.active_part.sketch_kind == SketchShapeKind::CustomPropeller) {
        params.prop_pitch_deg = root_angle;
    }
    camera.target_m = {};
    apply_family(VehicleFamily::Multirotor);
}

void AppWorkbench::switch_family(VehicleFamily family) {
    push_undo_snapshot();
    if (family != VehicleFamily::CustomPart && family != VehicleFamily::Benchmark200 &&
        family != VehicleFamily::Benchmark2000) {
        static_cast<AircraftPreset &>(params) = AircraftPreset{};
    }
    camera.target_m = {};
    apply_family(family);
}

void AppWorkbench::apply_powertrain_preset(int index) {
    // A template may override these nominal values after choosing its hardware.
    struct Preset {
        const char *propulsion;
        const char *energy_store;
        int cells;
        float capacity_ah;
        float resistance_ohm;
        float mass_kg;
    };
    static constexpr std::array<Preset, 6> presets{{
        {"motor_mn3508_kv380", "bat_6s_10000_hv", 6, 10.0f, 0.025f, 1.55f},
        {"motor_ecoii_2807_1300kv", "bat_4s_4500_lipo", 4, 4.5f, 0.018f, 0.55f},
        {"edf_70mm_12b_6s", "bat_6s_5000_60c", 6, 5.0f, 0.015f, 0.78f},
        {"motor_coreless_7x20_1s", "bat_1s_500mah", 1, 0.5f, 0.065f, 0.012f},
        {"turbine_kingtech_k45g4", "tank_jeta1_2500ml", 2, 2.2f, 0.020f, 0.90f},
        {"turbine_jetcat_p100rx", "tank_jeta1_2500ml", 3, 3.0f, 0.020f, 1.45f},
    }};
    const auto &preset = presets.at(index);
    params.hardware_catalog_idx = index;
    params.active_propulsion_part_id = preset.propulsion;
    params.active_battery_part_id = preset.energy_store;
    if (params.family == VehicleFamily::Jet) {
        if (const auto *engine = lab::find_standard_part_by_id(preset.propulsion))
            params.motor_mass_kg = static_cast<float>(engine->mass_kg);
        if (index != 4 && index != 5) {
            params.jet_afterburner = false;
            params.jet_ramjet = false;
        }
    }
    params.battery_cells_s = preset.cells;
    params.battery_capacity_ah = preset.capacity_ah;
    params.battery_r0_ohm = preset.resistance_ohm;
    params.battery_mass_kg = preset.mass_kg;
}

void AppWorkbench::apply_family(VehicleFamily family) {
    reset_transient_results_and_replay(true);
    params.family = family;
    if (family == VehicleFamily::Multirotor) {
        params.project_name = "Quad MN3508 Baseline";
        apply_powertrain_preset(0);
        params.frame_mass_kg = 1.20f;
        params.payload_mass_kg = 0.35f;
        params.motor_mass_kg = 0.103f;
        params.rotor_rpm = 4800.0f;
        params.airspeed_m_s = 18.0f;
        camera.distance_m = 1.65f;
    } else if (family == VehicleFamily::FixedWing) {
        params.project_name = "Fixed-Wing Trainer";
        apply_powertrain_preset(1);
        params.frame_mass_kg = 1.20f;
        params.payload_mass_kg = 0.35f;
        params.wingspan_m = 1.65f;
        params.sweep_deg = 12.0f;
        params.airspeed_m_s = 18.0f;
        params.rotor_rpm = 6200.0f;
        camera.distance_m = 2.40f;
    } else if (family == VehicleFamily::Helicopter) {
        params.project_name = "Helicopter Rotorcraft";
        params.rotor_count = 1;
        apply_powertrain_preset(0);
        params.frame_mass_kg = 1.20f;
        params.payload_mass_kg = 0.35f;
        params.rotor_rpm = 1450.0f;
        params.airspeed_m_s = 18.0f;
        camera.distance_m = 2.25f;
    } else if (family == VehicleFamily::VTOL) {
        params.project_name = "VTOL Tiltrotor";
        apply_powertrain_preset(0);
        params.frame_mass_kg = 1.20f;
        params.payload_mass_kg = 0.35f;
        params.wingspan_m = 1.65f;
        params.rotor_rpm = 4200.0f;
        params.airspeed_m_s = 20.0f;
        camera.distance_m = 2.45f;
    } else if (family == VehicleFamily::Seaplane) {
        params.project_name = "Twin-Float Seaplane";
        apply_powertrain_preset(1);
        params.frame_mass_kg = 1.45f;
        params.payload_mass_kg = 0.35f;
        params.wingspan_m = 1.75f;
        params.root_chord_m = 0.28f;
        params.tip_chord_m = 0.18f;
        params.sweep_deg = 4.0f;
        params.alpha_deg = 4.5f;
        params.airspeed_m_s = 22.0f;
        params.rotor_rpm = 7200.0f;
        params.float_beam_m = 0.14f;
        params.float_deadrise_deg = 18.0f;
        params.water_chop_m = 0.04f;
        camera.distance_m = 2.55f;
    } else if (family == VehicleFamily::Jet) {
        params.project_name = "Swept Micro-Turbojet UAV";
        apply_powertrain_preset(4);
        params.frame_mass_kg = 2.80f;
        params.payload_mass_kg = 0.60f;
        params.wingspan_m = 1.35f;
        params.root_chord_m = 0.38f;
        params.tip_chord_m = 0.14f;
        params.sweep_deg = 26.0f;
        params.dihedral_deg = 2.0f;
        params.airfoil_code = "0012";
        params.alpha_deg = 0.8f;
        params.airspeed_m_s = 78.0f;
        params.jet_throttle_pct = 88.0f;
        params.wing_tc_ratio = 0.09f;
        params.intake_area_m2 = 0.0032f;
        params.nozzle_area_ratio = 1.15f;
        params.fuel_mass_kg = 0.85f;
        camera.distance_m = 2.25f;
    } else if (family == VehicleFamily::InsectFlapper) {
        params.project_name = "Insect Micro-Flapper MAV";
        apply_powertrain_preset(3);
        params.frame_mass_kg = 0.014f;
        params.battery_mass_kg = 0.010f;
        params.payload_mass_kg = 0.004f;
        params.motor_mass_kg = 0.004f;
        params.wingspan_m = 0.16f;
        params.root_chord_m = 0.028f;
        params.tip_chord_m = 0.016f;
        params.flap_freq_hz = 40.0f;
        params.stroke_amp_deg = 78.0f;
        params.morph_tuck_pct = 0.0f;
        params.airspeed_m_s = 2.2f;
        params.alpha_deg = 8.0f;
        params.animate_flapping = false;
        camera.distance_m = 0.55f;
    } else if (family == VehicleFamily::MorphingWing) {
        params.project_name = "Morphing-Wing Glider (PigeonBot)";
        apply_powertrain_preset(1);
        params.frame_mass_kg = 0.65f;
        params.battery_mass_kg = 0.35f;
        params.payload_mass_kg = 0.12f;
        params.motor_mass_kg = 0.055f;
        params.wingspan_m = 1.15f;
        params.root_chord_m = 0.22f;
        params.tip_chord_m = 0.14f;
        params.sweep_deg = 16.0f;
        params.dihedral_deg = 4.0f;
        params.morph_tuck_pct = 25.0f;
        params.wing_asymmetry_diff = 0.10f;
        params.tail_spread_pct = 75.0f;
        params.tail_tilt_deg = 8.0f;
        params.rotor_rpm = 6500.0f;
        params.airspeed_m_s = 16.0f;
        params.alpha_deg = 5.5f;
        camera.distance_m = 1.75f;
    } else if (family == VehicleFamily::CargoUAV) {
        params.project_name = "Cargo Hex Slung-Load Carrier";
        apply_powertrain_preset(0);
        params.battery_r0_ohm = 0.020f;
        params.rotor_count = 6;
        params.arm_length_m = 0.48f;
        params.prop_diameter_m = 0.38f;
        params.prop_pitch_deg = 15.0f;
        params.frame_mass_kg = 1.85f;
        params.payload_mass_kg = 0.25f;
        params.cargo_mass_kg = 1.80f;
        params.cable_length_m = 1.20f;
        params.payload_released = false;
        params.motor_mass_kg = 0.103f;
        params.rotor_rpm = 5400.0f;
        params.airspeed_m_s = 12.0f;
        params.screw_size_idx = 3; // M4 ISO 4762
        params.wire_awg = 12;
        camera.distance_m = 2.45f;
    } else if (family == VehicleFamily::Tailsitter) {
        params.project_name = "VTOL Tailsitter (dRehmFlight)";
        params.rotor_count = 2;
        apply_powertrain_preset(1);
        params.frame_mass_kg = 0.92f;
        params.battery_mass_kg = 0.48f;
        params.payload_mass_kg = 0.16f;
        params.motor_mass_kg = 0.068f;
        params.wingspan_m = 1.05f;
        params.root_chord_m = 0.28f;
        params.tip_chord_m = 0.18f;
        params.sweep_deg = 12.0f;
        params.dihedral_deg = 2.0f;
        params.transition_pitch_deg = 70.0f;
        params.duct_area_ratio = 1.08f;
        params.prop_diameter_m = 0.28f;
        params.rotor_rpm = 7200.0f;
        params.airspeed_m_s = 14.0f;
        params.screw_size_idx = 2; // M3 ISO 4762
        params.wire_awg = 14;
        camera.distance_m = 1.85f;
    } else if (family == VehicleFamily::FlyingWing) {
        params.project_name = "Swept Reflex Flying Wing";
        apply_powertrain_preset(1);
        params.frame_mass_kg = 0.72f;
        params.battery_mass_kg = 0.46f;
        params.payload_mass_kg = 0.14f;
        params.motor_mass_kg = 0.065f;
        params.wingspan_m = 1.25f;
        params.root_chord_m = 0.30f;
        params.tip_chord_m = 0.14f;
        params.sweep_deg = 26.0f;
        params.dihedral_deg = 1.5f;
        params.twist_tip_deg = -3.5f;
        params.airfoil_code = "23012";
        params.rotor_rpm = 7600.0f;
        params.airspeed_m_s = 22.0f;
        params.alpha_deg = 4.0f;
        params.screw_size_idx = 2;
        params.wire_awg = 14;
        camera.distance_m = 1.85f;
    } else if (family == VehicleFamily::RocketSpacecraft) {
        params.project_name = "2-Stage Orbital & Hypersonic Vehicle";
        params.frame_mass_kg = 2680.0f;
        params.payload_mass_kg = 250.0f;
        params.rocket_stage1_prop_kg = 18500.0f;
        params.rocket_stage2_prop_kg = 4200.0f;
        params.rocket_isp1_s = 295.0f;
        params.rocket_thrust_kn = 340.0f;
        params.rocket_nose_radius_m = 0.85f;
        params.reentry_speed_km_s = 7.65f;
        params.reentry_alt_km = 68.0f;
        params.rocket_saturn_v_preset = false;
        params.fuselage_length_m = 2.40f;
        params.fuselage_radius_m = 0.14f;
        params.screw_size_idx = 5;
        params.wire_awg = 10;
        camera.distance_m = 3.20f;
    } else if (family == VehicleFamily::Airliner) {
        params.project_name = "NASA CRM Transonic Airliner";
        apply_powertrain_preset(5);
        params.frame_mass_kg = 4.20f;
        params.battery_mass_kg = 1.80f;
        params.payload_mass_kg = 1.20f;
        params.wingspan_m = 2.85f;
        params.root_chord_m = 0.56f;
        params.tip_chord_m = 0.15f;
        params.sweep_deg = 35.0f;
        params.dihedral_deg = 4.5f;
        params.twist_tip_deg = -3.0f;
        params.fuselage_length_m = 2.75f;
        params.fuselage_radius_m = 0.21f;
        params.wing_tc_ratio = 0.095f;
        params.jet_throttle_pct = 86.0f;
        params.jet_afterburner = false;
        params.jet_ramjet = false;
        params.airspeed_m_s = 250.8f;
        params.alpha_deg = 2.5f;
        params.airfoil_code = "2412";
        params.screw_size_idx = 5;
        params.wire_awg = 10;
    } else if (family == VehicleFamily::HumanScale) {
        params.project_name = "Human-Scale Flight Study";
        // The estimated HV system has no equivalent in the small UAV catalog.
        params.active_propulsion_part_id.clear();
        params.active_battery_part_id.clear();
        params.human_scale_mode = 0;
        params.pilot_mass_kg = 60.0f;
        params.frame_mass_kg = 82.0f;
        params.battery_mass_kg = 48.0f;
        params.payload_mass_kg = 12.0f;
        params.motor_mass_kg = 1.80f;
        params.rotor_count = 8;
        params.arm_length_m = 1.45f;
        params.prop_diameter_m = 1.05f;
        params.rotor_rpm = 3050.0f;
        params.battery_cells_s = 14;
        params.battery_capacity_ah = 45.0f;
        params.battery_r0_ohm = 0.012f;
        params.brs_canopy_area_m2 = 105.0f;
        params.brs_deploy_alt_m = 80.0f;
        params.seat_stroke_m = 0.28f;
        params.wingspan_m = 28.0f;
        params.airspeed_m_s = 12.0f;
        params.screw_size_idx = 5;
        params.wire_awg = 10;
        camera.distance_m = 6.50f;
    } else if (family == VehicleFamily::Benchmark2000) {
        params.project_name = "2,000-Part Instanced Wingbox Benchmark";
        camera.distance_m = 2.40f;
    } else {
        params.project_name = "Part Designer Studio";
        camera.distance_m = 0.75f;
    }
    init_default_mates_for_params(params);
    rebuild_geometry();
    if (family == VehicleFamily::Airliner) fit_camera_to_selection_or_scene();
}

void AppWorkbench::push_undo_snapshot() {
    undo_stack_.push_back(params);
    if (undo_stack_.size() > 32) undo_stack_.erase(undo_stack_.begin());
    redo_stack_.clear();
}

void AppWorkbench::undo() {
    if (undo_stack_.empty()) return;
    redo_stack_.push_back(params);
    params = undo_stack_.back();
    undo_stack_.pop_back();
    rebuild_geometry();
    if (params.active_part.freeform_mode) trigger_freeform_occt_build();
}

void AppWorkbench::redo() {
    if (redo_stack_.empty()) return;
    undo_stack_.push_back(params);
    params = redo_stack_.back();
    redo_stack_.pop_back();
    rebuild_geometry();
    if (params.active_part.freeform_mode) trigger_freeform_occt_build();
}

void AppWorkbench::sync_feature_tree() {
    feature_tree.clear();
    if (params.has_custom_rotors() || (params.family == VehicleFamily::CustomPart &&
                                      params.active_part.sketch_kind == SketchShapeKind::CustomPropeller)) {
        feature_tree.push_back({"sketch_1", "Propeller section", "Sketch"});
        feature_tree.push_back({"solid_1", "Hub and blade loft preview", "Loft"});
        feature_tree.push_back({"pat_1", "Blades x" + std::to_string(params.active_part.propeller_blades()), "Pattern"});
    } else if (params.family == VehicleFamily::CustomPart || params.attach_custom_part) {
        feature_tree.push_back({"sketch_1", "2D Profile Sketch", "Sketch"});
        feature_tree.push_back({"solid_1", params.active_part.revolve_360 ? "Revolve Boss" : "Extrude Boss",
                                params.active_part.revolve_360 ? "Revolve" : "Extrude"});
        if (params.active_part.circular_pattern_count > 1) {
            feature_tree.push_back({"pat_1", "Circular Pattern x" + std::to_string(params.active_part.circular_pattern_count), "Pattern"});
        }
    }
    if (params.family == VehicleFamily::Multirotor) {
        feature_tree.push_back({"frame_1", "Center Plate & Avionics", "Solid"});
        const char *profile = params.has_custom_rotors() ? "x constant pitch)" : "x Twisted)";
        feature_tree.push_back({"rotors_1", "Rotor Array (" + std::to_string(params.rotor_count) + profile, "RotorArray"});
    } else if (params.family == VehicleFamily::FixedWing || params.family == VehicleFamily::VTOL) {
        feature_tree.push_back({"fuse_1", "Fuselage Nose-Tail Loft", "Fuselage"});
        feature_tree.push_back({"wing_1", "NACA " + params.airfoil_code + " Wing Loft", "WingLoft"});
        feature_tree.push_back({"tail_1", "Empennage Stabilizers", "WingLoft"});
    } else if (params.family == VehicleFamily::Helicopter) {
        feature_tree.push_back({"heli_fuse", "Pod & Tail Boom", "Fuselage"});
        feature_tree.push_back({"main_rotor", "Main + Tail Rotors", "RotorArray"});
    } else if (params.family == VehicleFamily::Seaplane) {
        feature_tree.push_back({"sea_fuse", "Hull Pod & Twin Floats", "Fuselage"});
        feature_tree.push_back({"sea_wing", "High Wing + Empennage", "WingLoft"});
    } else if (params.family == VehicleFamily::Jet) {
        feature_tree.push_back({"jet_fuse", "Area-Ruled Fuse + Nozzle", "Fuselage"});
        feature_tree.push_back({"jet_wing", "Swept Transonic Wing", "WingLoft"});
    } else if (params.family == VehicleFamily::InsectFlapper) {
        feature_tree.push_back({"bio_thorax", "Micro Thorax & Frame", "Fuselage"});
        feature_tree.push_back({"bio_wings", "Flapping Membrane Wing", "WingLoft"});
    } else if (params.family == VehicleFamily::MorphingWing) {
        feature_tree.push_back({"morph_body", "Morph Body & Wrist Servo", "Fuselage"});
        feature_tree.push_back({"morph_wing", "Shoulder-Wrist Feathers", "WingLoft"});
        feature_tree.push_back({"morph_tail", "Fan Tail Spread / Tilt", "WingLoft"});
    } else if (params.family == VehicleFamily::CargoUAV) {
        feature_tree.push_back({"cargo_hex", "Heavy Hex Frame & Gimbal Hook", "RotorArray"});
        feature_tree.push_back({"cargo_sling", params.payload_released ? "Slung Parcel (Released)" : "Slung Parcel + Tether", "Solid"});
    } else if (params.family == VehicleFamily::Tailsitter) {
        feature_tree.push_back({"tail_wing", "Pitchable Transition Wing", "WingLoft"});
        feature_tree.push_back({"tail_props", "Twin Propwash Nacelles", "RotorArray"});
    } else if (params.family == VehicleFamily::FlyingWing) {
        feature_tree.push_back({"fwing_body", "Reflex Swept Plank + Pod", "WingLoft"});
        feature_tree.push_back({"fwing_elevons", "Coupled Elevons + Pusher", "RotorArray"});
    } else if (params.family == VehicleFamily::RocketSpacecraft) {
        feature_tree.push_back({"rkt_s1", "Stage 1 Booster + Grid/Stabilizer Fins", "Fuselage"});
        if (params.rocket_saturn_v_preset) {
            feature_tree.push_back({"rkt_s2", "Stage 2 (schematic)", "Fuselage"});
            feature_tree.push_back({"rkt_s3", "Stage 3 + Payload (schematic)", "Fuselage"});
        } else {
            feature_tree.push_back({"rkt_s2", "Stage 2 Upper + Payload Heatshield", "Fuselage"});
        }
    } else if (params.family == VehicleFamily::Airliner) {
        feature_tree.push_back({"air_fuse", "Pressurized Tube + Cockpit Loft", "Fuselage"});
        feature_tree.push_back({"air_wing", "NASA CRM Supercritical Swept Wing", "WingLoft"});
        feature_tree.push_back({"air_tfan", "Twin Underwing High-Bypass Turbofans", "RotorArray"});
    } else if (params.family == VehicleFamily::HumanScale) {
        feature_tree.push_back({"hs_cage", "Roll Cage + Energy-Absorbing Seat", "Fuselage"});
        feature_tree.push_back({"hs_pilot", "Pilot + 4-Pt Harness + BRS Pack", "Solid"});
        if (params.human_scale_mode == 0)
            feature_tree.push_back({"hs_rotors", "Redundant Propulsion Array", "RotorArray"});
        else
            feature_tree.push_back({"hs_wing", params.human_scale_mode == 1 ? "Cruise Wing" : "Flapping Wing", "WingLoft"});
    } else if (params.family == VehicleFamily::Benchmark2000) {
        feature_tree.push_back({"b2k_struct", "180 Wing Ribs, Spars, Stringers & Frames", "WingLoft"});
        feature_tree.push_back({"b2k_inst", "1,820 GPU-Instanced ISO Fasteners + SpatialBVH", "Standards"});
    }
    const char *m_names[] = {"M2", "M2.5", "M3", "M4", "M5", "M6"};
    const int sidx = (params.screw_size_idx < 0) ? 0 : (params.screw_size_idx > 5 ? 5 : params.screw_size_idx);
    feature_tree.push_back({"bom_std",
                            std::string("ISO 4762 ") + m_names[sidx] + (params.titanium_screws ? " Ti" : " 12.9") +
                                " / " + std::to_string(params.wire_awg) + "AWG",
                            "Standards"});
}

void AppWorkbench::update_selection_presentation() {
    const auto t0 = std::chrono::steady_clock::now();
    ++selection_update_count;
    if (viewport_) {
        if (selected_part_idx >= 0 && selected_part_idx < static_cast<int>(scene.assembly_parts.size())) {
            const auto &part = scene.assembly_parts[static_cast<std::size_t>(selected_part_idx)];
            const std::array<float, 3> center{
                static_cast<float>(part.position_m[0]),
                static_cast<float>(part.position_m[1]),
                static_cast<float>(part.position_m[2]),
            };
            viewport_->set_selection_highlight(true, center, part.half_extents_m);
        } else {
            viewport_->set_selection_highlight(false, {0.0f, 0.0f, 0.0f}, {0.03f, 0.03f, 0.03f});
        }
    }
    last_selection_update_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

void AppWorkbench::rebuild_geometry() {
    rebuild_geometry(false);
}

void AppWorkbench::set_explode_factor(float factor) {
    if (!std::isfinite(factor)) return;
    factor = std::clamp(factor, 0.0f, 1.5f);
    if (factor == params.explode_factor) return;
    params.explode_factor = factor;
    rebuild_presentation();
}

void AppWorkbench::set_measure_active(bool active) {
    if (export_banner == measure_ui.banner) export_banner.clear();
    measure_ui = MeasurementToolState{};
    measure_ui.active = active;
}

void AppWorkbench::rebuild_display_mesh() {
    auto next = build_cad_scene(params, selected_part_idx, &brep_cache, &cfd_fea_cache, shading_mode,
                                SceneBuildPurpose::Presentation, &graphics, &params.custom_part_appearance);
    if ((!hidden_solid_ids.empty() || isolated_solid_idx >= 0) &&
        (scene.tri_solid_ids != next.tri_solid_ids || scene.assembly_parts.size() != next.assembly_parts.size())) {
        hidden_solid_ids.clear();
        isolated_solid_idx = -1;
    }
    // Picks are world coordinates on the displayed triangles. Camera and
    // shading changes preserve them, but an exploded or moving mesh may not.
    if (measure_ui.has_p0) {
        const auto same_position = [](const MeshVertex &a, const MeshVertex &b) {
            return a.px == b.px && a.py == b.py && a.pz == b.pz;
        };
        if (scene.indices != next.indices || scene.tri_face_ids != next.tri_face_ids ||
            !std::equal(scene.vertices.begin(), scene.vertices.end(),
                        next.vertices.begin(), next.vertices.end(), same_position)) {
            set_measure_active(measure_ui.active);
        }
    }
    scene = std::move(next);
}

void AppWorkbench::rebuild_presentation() {
    rebuild_display_mesh();
    const auto t_up0 = std::chrono::steady_clock::now();
    if (viewport_) {
        viewport_->upload_scene(scene);
        viewport_->set_hidden_solids(hidden_solid_ids);
        // Upload empty buffers too, so invalidating a study clears its overlays.
        rebuild_isosurface_and_vectors(scene, params, cfd_fea_cache, viewport_.get());
    }
    last_gpu_upload_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_up0).count();
    update_selection_presentation();
}

void AppWorkbench::rebuild_geometry(bool reopening_saved_project) {
    const auto t_reb0 = std::chrono::steady_clock::now();
    auto &part = params.active_part;
    lab::StructuralMaterialSpec material{};
    if (lab::lookup_structural_material(params.structural_material_id, material)) {
        // Saved v2 material scalars mirror the selection. Use the catalog before
        // computing the new input identity so mismatched legacy studies go stale.
        params.structural_youngs_modulus_pa = material.youngs_modulus_pa;
        params.structural_yield_mpa = material.yield_strength_pa * 1e-6;
        if ((params.family == VehicleFamily::CustomPart || params.attach_custom_part) &&
            !part.custom_density_override && part.density_provenance.starts_with("material_catalog:")) {
            part.density_kg_m3 = static_cast<float>(material.density_kg_m3);
            part.density_provenance = "material_catalog:" + material.id;
            part.material_name = material.name;
        }
    }
    ++geometry_rebuild_count;
    const std::uint64_t cur_rev = compute_design_revision_hash(params);
    // The fast design hash is used for display caches. Some engineering inputs
    // change the physical model without changing any mesh coordinates.
    const auto previous_input = doc_meta.engineering_input_sha256;
    if (const auto v2_parsed = lab::json::parse(
            WorkerIPC::build_document_v2_json(params, doc_meta, &camera, &section_cut, shading_mode, viewport_layout))) {
        doc_meta.engineering_input_sha256 = lab::compute_v2_engineering_input_sha256(*v2_parsed);
    } else {
        doc_meta.engineering_input_sha256.clear();
    }
    const bool engineering_changed = !previous_input.empty() && previous_input != doc_meta.engineering_input_sha256;
    const bool design_changed = last_engineering_rev_hash_ != 0 &&
        (cur_rev != last_engineering_rev_hash_ || engineering_changed);
    if (design_changed) {
        if (!doc_meta.revision_id.empty()) {
            doc_meta.parent_revision_id = doc_meta.revision_id;
        }
        doc_meta.revision_id = lab::generate_uuid_v4();
        doc_meta.document_revision += 1;
        evidence.clear_trajectory();
        if (viewport_) viewport_->upload_trajectory_path({});
        for (auto &ev : doc_meta.evidence_records) {
            if (ev.status == "CURRENT") {
                ev.status = "STALE";
            }
        }
    }
    last_engineering_rev_hash_ = cur_rev;
    if (ipc_) ipc_->set_active_project_context(doc_meta.project_id, doc_meta.revision_id, doc_meta.document_revision);
    if (brep_cache.has_occt_mesh && brep_cache.design_rev_hash != 0 && brep_cache.design_rev_hash != cur_rev) {
        brep_cache.has_occt_mesh = false;
        brep_cache.occt_exact_brep = false;
        brep_cache.validity_status = GeometryValidityStatus::Pending;
        brep_cache.status_summary = "OCCT B-Rep stale after design edit";
    }
    analysis_scene = build_cad_analysis_scene(params, &brep_cache);
    const bool cache_has_any = (cfd_fea_cache.has_field || cfd_fea_cache.has_viscous_3d || cfd_fea_cache.has_nonlinear_fea);
    const bool cache_stale =
        (cfd_fea_cache.design_rev_hash != cur_rev) ||
        (!cfd_fea_cache.project_id.empty() && cfd_fea_cache.project_id != doc_meta.project_id) ||
        (!cfd_fea_cache.engineering_input_sha256.empty() &&
         cfd_fea_cache.engineering_input_sha256 != doc_meta.engineering_input_sha256) ||
        (!cfd_fea_cache.analysis_mesh_sha256.empty() &&
         cfd_fea_cache.analysis_mesh_sha256 != analysis_scene.analysis_mesh_sha256);
    const bool discard_live_fields = cache_has_any && cache_stale;
    const bool discard_refusal = cache_stale && !cfd_fea_cache.cfd_mesh_refusal_reason.empty();
    if (discard_live_fields || discard_refusal) {
        if (export_banner == cfd_fea_cache.status_summary) export_banner.clear();
        const bool running = cfd_fea_cache.cfd_running;
        cfd_fea_cache = EmbeddedCfdFeaCache{};
        cfd_fea_cache.cfd_running = running;
    }
    if (shading_mode != ShadingMode::SurfaceCp && cfd_fea_cache.viewed_pressure_frame >= 0) {
        cfd_fea_cache.viewed_pressure_frame = -1;
        cfd_fea_cache.viewed_pressure_cp.clear();
    }
    if (cache_has_any && !discard_live_fields) {
        cfd_fea_cache.surface_to_analysis_triangle = analysis_scene.surface_to_analysis_triangle;
    }
    // Exact CAD can replace a procedural mesh without changing the document inputs.
    // Check saved studies even when there are no live fields, such as after Open.
    const bool can_rebuild_exact_part = params.family == VehicleFamily::CustomPart || params.attach_custom_part;
    const bool exact_part_valid = brep_cache.has_occt_mesh && brep_cache.occt_exact_brep &&
        brep_cache.validity_status == GeometryValidityStatus::ValidAuthoritative &&
        analysis_scene.has_authoritative_custom_mass;
    for (auto &ev : doc_meta.evidence_records) {
        const bool pending = mesh_recheck_pending(ev);
        if (ev.status != "CURRENT" && !pending) continue;
        const auto *digest = ev.metrics.find("analysis_mesh_sha256");
        const auto recorded_mesh = digest ? digest->get_string() : std::string{};
        const bool same_input = !ev.engineering_input_sha256.empty() &&
            ev.engineering_input_sha256 == doc_meta.engineering_input_sha256;
        // A legacy order can recheck saved history. Live arrays and new
        // requests are always bound to analysis_mesh_sha256 above.
        const bool mesh_changed = !recorded_mesh.empty() && recorded_mesh != analysis_scene.analysis_mesh_sha256 &&
            recorded_mesh != analysis_scene.legacy_analysis_mesh_sha256;
        if (pending) {
            const bool rechecked = same_input && !recorded_mesh.empty() && !mesh_changed && exact_part_valid;
            if (design_changed || !same_input || !can_rebuild_exact_part || rechecked) {
                auto &metrics = std::get<lab::json::Object>(ev.metrics.data);
                std::erase_if(metrics, [](const auto &field) { return field.first == kMeshRecheckPending; });
                if (rechecked && !design_changed && can_rebuild_exact_part) ev.status = "CURRENT";
            }
        } else if (mesh_changed || (discard_live_fields && !same_input)) {
            ev.status = "STALE";
            // Opening a project restores the recipe before its exact CAD mesh.
            if (reopening_saved_project && mesh_changed && same_input && can_rebuild_exact_part) {
                ev.metrics.set(kMeshRecheckPending, true);
            }
        }
    }
    rebuild_presentation();
    evaluate_live_physics_and_curves(params, analysis_scene, evidence, &cfd_fea_cache);
    {
        lab::LiveVlmWingSpec ws;
        ws.wingspan_m = std::max(0.25, static_cast<double>(params.wingspan_m));
        ws.root_chord_m = std::max(0.06, static_cast<double>(params.root_chord_m));
        ws.tip_chord_m = std::max(0.04, static_cast<double>(params.tip_chord_m));
        ws.sweep_deg = static_cast<double>(params.sweep_deg);
        ws.alpha_deg = static_cast<double>(params.alpha_deg);
        ws.airspeed_m_s = std::max(0.0, static_cast<double>(params.airspeed_m_s));
        ws.temperature_k = std::max(180.0, 273.15 + static_cast<double>(params.oat_c));
        cfd_fea_cache.live_vlm_polar = lab::solve_vlm_live_polar(ws);
    }
    boundary_dirty = true;
    sync_feature_tree();
    last_geometry_rebuild_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_reb0).count();
}

void AppWorkbench::set_no_python_mode(bool enabled) {
    if (ipc_) {
        ipc_->set_no_python_mode(enabled);
    }
    export_banner = enabled
        ? "Native-only mode (--no-python). Python worker actions are unavailable."
        : "Native-only mode off. Python actions require a working local runtime.";
}

void AppWorkbench::on_files_dropped(const std::vector<std::string> &paths) {
    for (const auto &p : paths) {
        auto ext = std::filesystem::path(p).extension().string();
        for (auto &c : ext) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        if (ext == ".aerobundle" || ext == ".zip") {
            request_peer_fork(p);
            return;
        }
        if (import_external_file_cpp(p, params, scene, cfd_fea_cache, viewport_.get(), export_banner,
                                     [this]() { rebuild_geometry(); })) {
            push_undo_snapshot();
        }
    }
}

void AppWorkbench::trigger_freeform_occt_build() {
    if (!ipc_) return;
    queued_occt_.reset();
    cfd_fea_cache = EmbeddedCfdFeaCache{};
    brep_cache.validity_status = GeometryValidityStatus::Pending;
    // An explicit rebuild can use the same design revision. Refresh the analysis
    // scene and revoke authority from the previous B-Rep before dispatching.
    rebuild_geometry();
    const std::uint64_t rev_hash = last_engineering_rev_hash_;
    brep_cache.last_attempted_rev_hash = rev_hash;
    brep_cache.status_summary = "OCCT B-Rep rebuild pending...";
    WorkerJobContext ctx{doc_meta.project_id, doc_meta.revision_id, doc_meta.document_revision, doc_meta.engineering_input_sha256, -1};
    if (ipc_->is_busy()) {
        // Do not remove the in-flight worker's mesh. Coalesce newer requests
        // for this project and dispatch only if the revision is still current.
        queued_occt_ = ctx;
        export_banner = brep_cache.status_summary = "OCCT rebuild queued behind the active worker";
        return;
    }
    std::error_code ec;
    lab::create_directories_long_safe(ipc_->exports_dir(), ec);
    const auto occt_out_p = ipc_->tmp_dir() / "occt_mesh.json";
    std::filesystem::remove(occt_out_p, ec);
    const std::string payload = build_part_occt_cad_payload_json(
        params.active_part, occt_out_p, ipc_->exports_dir(), rev_hash);
    std::string failure;
    if (payload.empty()) {
        if (const auto error = params.active_part.parametric_input_error()) failure = error;
        else if (const auto unavailable = params.active_part.unavailable_exact_preset()) failure = unavailable;
        else if (params.active_part.sketch_kind == SketchShapeKind::AirfoilSection)
            failure = "Airfoil rib bore must fit completely inside the profile";
        else failure = "Overlapping plate patterns require explicit placement before exact build";
    } else if (ipc_->launch_python_command("freeform-cad", payload, "", &ctx)) {
        return;
    } else {
        failure = ipc_->snapshot_status().summary_line;
    }
    load_occt_mesh_json({}, brep_cache, failure);
    brep_cache.last_attempted_rev_hash = rev_hash;
    last_failed_feature_id.clear();
    last_failed_feature_msg.clear();
    export_banner = brep_cache.status_summary;
    rebuild_geometry();
}

void AppWorkbench::report_solver_refusal(std::string message, EmbeddedCfdFeaCache *diagnostics) {
    cfd_fea_cache = EmbeddedCfdFeaCache{};
    if (diagnostics) {
        cfd_fea_cache.last_cfd_mesh = std::move(diagnostics->last_cfd_mesh);
        cfd_fea_cache.viscous_mesh_failure_detail = std::move(diagnostics->viscous_mesh_failure_detail);
    }
    cfd_fea_cache.design_rev_hash = compute_design_revision_hash(params);
    cfd_fea_cache.project_id = doc_meta.project_id;
    cfd_fea_cache.engineering_input_sha256 = doc_meta.engineering_input_sha256;
    cfd_fea_cache.analysis_mesh_sha256 = analysis_scene.analysis_mesh_sha256;
    cfd_fea_cache.cfd_mesh_refusal_reason = message;
    cfd_fea_cache.status_summary = message;
    export_banner = std::move(message);
    rebuild_geometry();
}

bool AppWorkbench::reject_preview_custom_geometry_for_solver(const char *solver_name) {
    if (analysis_scene.has_approximate_preview_geometry &&
        (params.family == VehicleFamily::CustomPart || params.attach_custom_part)) {
        report_solver_refusal(std::string("Refused ") + solver_name + ": geometry is a non-authoritative preview (" +
                            analysis_scene.custom_part_validity_reason + ")");
        return true;
    }
    return false;
}

bool AppWorkbench::reject_unresolved_custom_structure(const char *solver_name) {
    if (params.family != VehicleFamily::CustomPart || analysis_scene.all_solid_materials_resolved) {
        return false;
    }
    const auto &regions = analysis_scene.solid_regions;
    const auto unresolved = std::find_if(regions.begin(), regions.end(), [](const auto &region) {
        return region.participate_structural && !region.material_resolved;
    });
    if (unresolved == regions.end()) return false;

    const char *reason = unresolved->material_provenance == "UNRESOLVED_UNKNOWN_MATERIAL_ID"
                             ? "unknown structural material for solid "
                             : "unassigned structural material for solid ";
    export_banner = std::string("Refused ") + solver_name + " (" + reason +
                    std::to_string(unresolved->solid_id) + ", " + unresolved->material_provenance + ")";
    return true;
}

bool AppWorkbench::reject_saved_cad_flow_port_picks() {
    if (!params.has_cad_flow_port_picks()) return false;
    export_banner = "CFD refused. CAD inlet/outlet picks are unsupported. Clear saved CFD face picks in Simulation Setup.";
    return true;
}

void AppWorkbench::trigger_embedded_cfd_fea_solve() {
    if (!ipc_) return;
    if (reject_saved_cad_flow_port_picks()) return;
    if (reject_preview_custom_geometry_for_solver("3D CFD/FEA Launch")) return;
    const auto triangles = analysis_scene.indices.size() / 3;
    if (analysis_scene.vertices.empty() || triangles < 4 || triangles > 12000 ||
        analysis_scene.indices.size() % 3 != 0) {
        export_banner = "Screening refused. Supply an analysis surface with 4 to 12000 triangles.";
        return;
    }
    if (reject_unresolved_custom_structure("3D CFD/FEA Launch")) return;
    // The Python lattice uses the nominal span, chords and sweep even when
    // the structural mesh is supplied. Only matching planforms are eligible.
    switch (params.family) {
    case VehicleFamily::FixedWing:
    case VehicleFamily::Seaplane:
    case VehicleFamily::Jet:
    case VehicleFamily::Airliner:
    case VehicleFamily::FlyingWing:
    case VehicleFamily::Tailsitter:
        break;
    case VehicleFamily::MorphingWing:
        if (params.morph_tuck_pct == 0 && params.wingspan_m >= 0.45f) break;
        [[fallthrough]];
    default:
        export_banner = "Python VLM requires a wing matching the nominal planform. Use a CAD mesh study for this geometry.";
        return;
    }
    if (const auto v2_parsed = lab::json::parse(
            WorkerIPC::build_document_v2_json(params, doc_meta, &camera, &section_cut, shading_mode, viewport_layout))) {
        doc_meta.engineering_input_sha256 = lab::compute_v2_engineering_input_sha256(*v2_parsed);
    }
    std::error_code ec;
    const auto emb_dir = ipc_->exports_dir() / "embedded_3d_run";
    const std::string payload = build_embedded_cfd_fea_payload_json(
        params, analysis_scene, evidence, ipc_->tmp_dir() / "cfd_fea_field.json", emb_dir);
    if (payload.empty()) {
        export_banner = "Screening refused (unknown structural material): " + params.structural_material_id;
        return;
    }
    lab::create_directories_long_safe(emb_dir, ec);
    WorkerJobContext ctx{doc_meta.project_id, doc_meta.revision_id, doc_meta.document_revision, doc_meta.engineering_input_sha256, -1};
    if (ipc_->launch_python_command("embedded-cfd-fea", payload, "Running Python VLM + Wingbox Screening...", &ctx)) {
        export_banner = "Running Python VLM + Wingbox Screening...";
    }
}

void AppWorkbench::start_native_solver(std::function<void()> job) {
    {
        std::lock_guard lock(native_solver_mutex_);
        if (!native_solver_thread_.joinable()) {
            // Keep the OpenMP worker pool associated with one host thread across studies.
            native_solver_thread_ = std::jthread([this](std::stop_token stop) {
                std::unique_lock lock(native_solver_mutex_);
                while (native_solver_cv_.wait(lock, stop, [this] { return static_cast<bool>(native_solver_job_); })) {
                    auto work = std::exchange(native_solver_job_, {});
                    lock.unlock();
                    work();
                    work = {};
                    lock.lock();
                    native_solver_busy_.store(false);
                    native_solver_cv_.notify_all();
                }
            });
        }
        native_solver_job_ = std::move(job);
        native_solver_busy_.store(true);
    }
    native_solver_cv_.notify_all();
}

void AppWorkbench::wait_for_native_solver_idle() {
    std::unique_lock lock(native_solver_mutex_);
    native_solver_cv_.wait(lock, [this] { return !native_solver_busy_.load(); });
}

void AppWorkbench::stop_native_solver() {
    cfd_cancel_flag.store(true);
    if (native_solver_thread_.joinable()) {
        wait_for_native_solver_idle();
        native_solver_thread_.request_stop();
        native_solver_thread_.join();
    }
}

void AppWorkbench::wait_for_native_solver() {
    wait_for_native_solver_idle();
    std::optional<PendingNativeSolve> ready;
    {
        std::lock_guard<std::mutex> lk(native_solver_mutex_);
        if (pending_native_solve_.has_value()) {
            ready = std::move(pending_native_solve_);
            pending_native_solve_.reset();
        }
    }
    if (ready.has_value()) {
        apply_pending_native_solve(std::move(*ready));
    }
}

void AppWorkbench::apply_pending_native_solve(PendingNativeSolve &&done) {
    cfd_fea_cache.cfd_running = false;
    cfd_fea_cache.cfd_progress_frac = 1.0f;
    const std::uint64_t cur_rev = compute_design_revision_hash(params);
    if (done.canceled) {
        export_banner = "3D solve canceled by user (partial/unconverged field discarded).";
        cfd_fea_cache.status_summary = export_banner;
        return;
    }
    if (!done.project_id.empty() && done.project_id != doc_meta.project_id) {
        export_banner = "Discarded 3D solve from another project (" + done.project_id.substr(0, 8) + ").";
        cfd_fea_cache.status_summary = export_banner;
        return;
    }
    const auto document = lab::json::parse(WorkerIPC::build_document_v2_json(
        params, doc_meta, &camera, &section_cut, shading_mode, viewport_layout));
    if (done.design_rev_hash != cur_rev || !document ||
        done.engineering_input_sha256 != lab::compute_v2_engineering_input_sha256(*document) ||
        study_source(analysis_scene) != done.content.source ||
        (!done.engineering_input_sha256.empty() && !doc_meta.engineering_input_sha256.empty() &&
         done.engineering_input_sha256 != doc_meta.engineering_input_sha256) ||
        (!done.analysis_mesh_sha256.empty() && !analysis_scene.analysis_mesh_sha256.empty() &&
         done.analysis_mesh_sha256 != analysis_scene.analysis_mesh_sha256)) {
        export_banner = "Discarded stale 3D solve (design edited before solve finished).";
        cfd_fea_cache.status_summary = export_banner;
        return;
    }
    if (!done.replay_study_id.empty()) {
        const auto *source = current_transient_record(done.replay_study_id);
        auto &cache = done.updated_cache;
        if (!source || done.failed || !cache.has_field) {
            export_banner = "Timed flow replay could not reproduce the saved study.";
            return;
        }
        done.content.publish(cache, source->solver_id, done.engineering_input_sha256,
                             done.fluid_participant_ok, done.struct_participant_ok);
        const auto matches = [&](const char *key, const std::string &actual) {
            const auto *value = source->metrics.find(key);
            return !actual.empty() && value && value->get_string() == actual;
        };
        const auto &rans = cache.last_unstruct_rans;
        const auto *count = source->metrics.find("transient_sample_count");
        const auto *end = source->metrics.find("transient_end_time_s");
        double stored_count = 0.0, stored_end = 0.0;
        if (!matches("request_sha256", cache.request_sha256) || !matches("result_sha256", cache.result_sha256) ||
            !matches("computational_mesh_sha256", done.content.mesh) || !matches("configuration_sha256", done.content.config) ||
            !matches("boundary_conditions_sha256", done.content.boundary) || !matches("source_sha256", done.content.source) ||
            !matches("output_sha256", done.content.output) ||
            !matches("transient_field_sha256", lab::conformal_transient_field_sha256(cache.last_cfd_mesh, rans)) ||
            !matches("fluid_termination", rans.termination_reason) ||
            !count || !count->try_double(stored_count) || stored_count != static_cast<double>(rans.transient_samples.size()) ||
            !end || !end->try_double(stored_end) || stored_end != rans.sim_time_s) {
            export_banner = "Timed flow replay differs from the saved study. Export was withheld.";
            return;
        }
        cache.active_study_id = source->evidence_id;
        cache.cfd_result_sha256 = cache.result_sha256;
        cfd_fea_cache = std::move(cache);
        shading_mode = done.suggested_shading;
        export_banner = "Timed flow replay matched the saved study. Export is available in Results.";
        rebuild_geometry();
        return;
    }
    if (done.failed) {
        report_solver_refusal(std::move(done.export_banner), &done.updated_cache);
        return;
    }
    cfd_fea_cache = std::move(done.updated_cache);
    export_banner = done.export_banner;
    shading_mode = done.suggested_shading;
    {
        lab::DocumentEvidenceRecord ev;
        ev.evidence_id = lab::generate_uuid_v4();
        ev.status = "CURRENT";
        ev.qualification_state = "DEVELOPMENT";
        const bool transient = done.kind == PendingNativeSolve::Kind::ConformalTransient;
        ev.solver_id = (done.kind == PendingNativeSolve::Kind::ViscousCfd)
                           ? "lab_core_viscous_cfd"
                           : ((done.kind == PendingNativeSolve::Kind::NonlinearFea)
                                  ? "lab_core_nonlinear_fea"
                                  : (transient ? "lab_core_conformal_transient" : "lab_core_conformal_3d"));
        ev.document_revision = doc_meta.document_revision;
        ev.revision_id = doc_meta.revision_id;
        ev.engineering_input_sha256 = done.engineering_input_sha256;
        ev.summary = done.export_banner;
        lab::json::Value m{lab::json::Object{}};
        const bool is_fluid_study = (transient || done.kind == PendingNativeSolve::Kind::ViscousCfd ||
                                     done.kind == PendingNativeSolve::Kind::Conformal3D);
        const bool is_struct_study = (done.kind == PendingNativeSolve::Kind::NonlinearFea ||
                                      done.kind == PendingNativeSolve::Kind::Conformal3D);
        if (is_fluid_study && cfd_fea_cache.n_fluid_cells > 0) {
            if (std::isfinite(cfd_fea_cache.integrated_cl)) m.set("cl", cfd_fea_cache.integrated_cl);
            if (std::isfinite(cfd_fea_cache.integrated_cd)) m.set("cd", cfd_fea_cache.integrated_cd);
            if (cfd_fea_cache.n_fluid_cells > 0) m.set("n_fluid_cells", cfd_fea_cache.n_fluid_cells);
        }
        const bool conformal = done.kind == PendingNativeSolve::Kind::Conformal3D;
        if (transient) {
            const auto &rans = cfd_fea_cache.last_unstruct_rans;
            m.set("transient_field_sha256", lab::conformal_transient_field_sha256(cfd_fea_cache.last_cfd_mesh, rans));
            m.set("transient_sample_count", static_cast<int>(rans.transient_samples.size()));
            m.set("transient_end_time_s", rans.sim_time_s);
            m.set("fluid_termination", rans.termination_reason);
        }
        if (conformal) {
            const bool fluid_field = !cfd_fea_cache.panel_cp.empty();
            const bool structure_requested = params.family != VehicleFamily::Multirotor;
            m.set("fluid_field_available", fluid_field);
            m.set("fluid_iterative_convergence_status", !fluid_field ? "UNAVAILABLE" :
                  done.fluid_participant_ok ? "CONVERGED" : "NOT_CONVERGED");
            const auto &rans = cfd_fea_cache.last_unstruct_rans;
            if (done.rans_attempted) {
                m.set("fluid_termination", rans.valid ? rans.termination_reason :
                      "RANS_FAILED: " + rans.termination_reason);
            }
            if (const auto &potential = cfd_fea_cache.last_conformal_potential; potential.valid) {
                m.set("potential_field_sha256", lab::conformal_potential_field_sha256(cfd_fea_cache.last_cfd_mesh, potential));
                if (!done.rans_attempted)
                    m.set("fluid_termination", potential.converged ? "POTENTIAL_CONVERGED" : "NOT_CONVERGED");
            }
            m.set("structural_field_available", cfd_fea_cache.has_conformal_fea);
            m.set("structural_iterative_convergence_status", !structure_requested ? "NOT_APPLICABLE" :
                  !cfd_fea_cache.has_conformal_fea ? "UNAVAILABLE" :
                  done.struct_participant_ok ? "CONVERGED" : "NOT_CONVERGED");
            m.set("structural_termination", cfd_fea_cache.last_conformal_fea_res.termination_reason);
        }
        if (is_struct_study && (!conformal || cfd_fea_cache.has_conformal_fea)) {
            if (std::isfinite(cfd_fea_cache.peak_vm_mpa)) m.set("peak_vm_mpa", cfd_fea_cache.peak_vm_mpa);
            if (std::isfinite(cfd_fea_cache.max_disp_mm)) m.set("max_disp_mm", cfd_fea_cache.max_disp_mm);
            const auto record_structure = [&](const auto &result) {
                if (!result.load_source_label.empty()) m.set("load_source", result.load_source_label);
                if (!result.equilibrium.mass_consistency_status.empty())
                    m.set("mass_consistency_status", result.equilibrium.mass_consistency_status);
            };
            if (conformal) {
                record_structure(cfd_fea_cache.last_conformal_fea_res);
            } else {
                const auto &result = cfd_fea_cache.nonlinear_res;
                record_structure(result);
                m.set("structural_element_type", result.element_type_label);
            }
        }
        if (!done.cfd_source_study_id.empty()) {
            m.set("cfd_source_study_id", done.cfd_source_study_id);
        }
        const double surface_cp_scale = cfd_fea_cache.cfd_ref_dynamic_pressure_pa;
        if (!cfd_fea_cache.panel_cp.empty() && std::isfinite(surface_cp_scale) && surface_cp_scale > 0.0) {
            m.set("surface_cp_pressure_scale_pa", surface_cp_scale);
        }
        // Hash the dispatched source and completed solver objects only.
        // Study occurrence and project identifiers belong to lineage.
        done.content.publish(cfd_fea_cache, ev.solver_id, done.engineering_input_sha256,
                             done.fluid_participant_ok, done.struct_participant_ok);
        cfd_fea_cache.cfd_result_sha256 = is_fluid_study ? cfd_fea_cache.result_sha256 : done.content.upstream;
        m.set("result_digest_version", 5);
        m.set("result_sha256", cfd_fea_cache.result_sha256);
        m.set("request_sha256", cfd_fea_cache.request_sha256);
        m.set("computational_mesh_sha256", done.content.mesh);
        m.set("boundary_conditions_sha256", done.content.boundary);
        m.set("configuration_sha256", done.content.config);
        m.set("source_sha256", done.content.source);
        m.set("output_sha256", done.content.output);
        m.set("field_units", done.content.units);
        m.set("field_support", done.content.support);
        if (!done.content.upstream.empty()) m.set("upstream_result_sha256", done.content.upstream);
        {
            StudyLineageRecord rec;
            rec.study_id = ev.evidence_id;
            rec.kind = transient ? "Conformal Transient Flow" : (done.kind == PendingNativeSolve::Kind::ViscousCfd)
                           ? "Viscous 3D CFD"
                           : ((done.kind == PendingNativeSolve::Kind::NonlinearFea)
                                  ? (params.family == VehicleFamily::Multirotor
                                         ? "Multirotor frame screening" : "Nonlinear C3D8 FEA")
                                  : (params.family == VehicleFamily::Multirotor
                                         ? "Conformal 3D Flow" : "Conformal 3D Coupled"));
            rec.solver_label = (done.kind == PendingNativeSolve::Kind::NonlinearFea)
                                   ? cfd_fea_cache.structural_solver_label
                                   : cfd_fea_cache.aero_solver_label;
            rec.engineering_input_sha256 = ev.engineering_input_sha256;
            rec.analysis_mesh_sha256 = done.analysis_mesh_sha256;
            rec.request_sha256 = cfd_fea_cache.request_sha256;
            rec.computational_mesh_sha256 = done.content.mesh;
            rec.boundary_conditions_sha256 = done.content.boundary;
            rec.result_sha256 = cfd_fea_cache.result_sha256;
            rec.upstream_result_sha256 = done.content.upstream;
            rec.result_digest_version = 5;
            rec.document_revision = doc_meta.document_revision;
            if (done.kind == PendingNativeSolve::Kind::NonlinearFea) {
                rec.converged = done.struct_participant_ok && cfd_fea_cache.nonlinear_res.valid && cfd_fea_cache.nonlinear_res.converged;
                rec.cfd_source_study_id = done.cfd_source_study_id;
            } else if (done.kind == PendingNativeSolve::Kind::ViscousCfd) {
                rec.converged = done.fluid_participant_ok && cfd_fea_cache.viscous_res.valid && cfd_fea_cache.viscous_res.converged;
                rec.cfd_source_study_id.clear();
            } else if (conformal) {
                // Coupled Conformal 3D requires EVERY active participant to converge (§30).
                rec.converged = done.fluid_participant_ok &&
                    (params.family == VehicleFamily::Multirotor || done.struct_participant_ok);
                rec.cfd_source_study_id = done.cfd_source_study_id;
                const auto &mesh = cfd_fea_cache.last_cfd_mesh;
                if (mesh.split_bricks_partitioned > 0) {
                    m.set("partitioned_background_bricks", mesh.split_bricks_partitioned);
                    m.set("mesh_volume_error_rel", mesh.volume_error_rel);
                    m.set("mesh_wall_area_error_rel", mesh.area_error_rel);
                    m.set("mesh_geometry_status", mesh.geometry_accuracy_status);
                }
            }
            m.set("converged", rec.converged);
            rec.iterative_status = transient ? "NOT_APPLICABLE" : rec.converged ? "CONVERGED" : "NOT_CONVERGED";
            rec.field_available = cfd_fea_cache.has_field;
            rec.execution_status = (transient || rec.converged) ? "COMPLETED" : "PARTIAL";
            m.set("execution_status", rec.execution_status);
            m.set("field_available", rec.field_available);
            m.set("iterative_convergence_status", rec.iterative_status);
            m.set("physical_validation_status", "UNVALIDATED");
            m.set("kind_label", rec.kind);
            m.set("solver_label", rec.solver_label);
            m.set("analysis_mesh_sha256", rec.analysis_mesh_sha256);
            ev.metrics = std::move(m);
            if (conformal) {
                const auto participants = conformal_participant_states(ev);
                rec.fluid_iterative_status = participants.fluid;
                rec.structural_iterative_status = participants.structure;
                rec.structural_termination = cfd_fea_cache.last_conformal_fea_res.termination_reason;
            }
            cfd_fea_cache.active_study_id = rec.study_id;
            cfd_fea_cache.cfd_source_study_id = rec.cfd_source_study_id;
            if (!conformal) cfd_fea_cache.structural_loaded_from_cfd = !rec.cfd_source_study_id.empty();
            rec.accepted = false;
            rec.summary = done.export_banner;
            study_history.push_back(std::move(rec));
        }
        doc_meta.evidence_records.push_back(std::move(ev));
    }
    if (done.macro_input) {
        record_cfd_macro(done.macro_input->airspeed_m_s, done.macro_input->alpha_deg);
    }
    rebuild_geometry();
}

void AppWorkbench::run_viscous_3d_cfd_cpp() {
    if (native_solver_busy_.load()) {
        export_banner = "Native 3D solver is already running...";
        return;
    }
    if (reject_saved_cad_flow_port_picks()) return;
    if (reject_preview_custom_geometry_for_solver("Viscous 3D CFD")) return;
    if (analysis_scene.vertices.empty() || analysis_scene.indices.size() < 6) {
        analysis_scene = build_cad_analysis_scene(params, &brep_cache);
    }
    std::vector<std::array<float, 3>> v_pos;
    v_pos.reserve(analysis_scene.vertices.size());
    for (const auto &v : analysis_scene.vertices) v_pos.push_back({v.px, v.py, v.pz});
    if (v_pos.empty() || analysis_scene.indices.size() < 6) {
        export_banner = "No surface mesh loaded for 3D Viscous CFD.";
        return;
    }

    auto idx_copy = analysis_scene.indices;
    const auto surf_chk = lab::validate_cad_surface_integrity(v_pos, idx_copy, analysis_scene.tri_face_ids, false);
    if (!surf_chk.valid || surf_chk.has_degenerate_tris || !surf_chk.closed) {
        report_solver_refusal("REFUSED 3D Viscous CFD (INVALID_MESH: " + surf_chk.detail + ")");
        return;
    }

    lab::ViscousCfdConfig cfg;
    cfg.closure = static_cast<lab::ViscousClosureMode>(std::clamp(params.viscous_cfd_closure, 0, 3));
    if (params.viscous_cfd_res == 0) { cfg.nx = 24; cfg.ny = 14; cfg.nz = 12; }
    else if (params.viscous_cfd_res == 2) { cfg.nx = 44; cfg.ny = 24; cfg.nz = 18; }
    else { cfg.nx = 32; cfg.ny = 18; cfg.nz = 14; }
    cfg.max_outer_iters = params.viscous_cfd_max_iters > 0
        ? std::clamp(params.viscous_cfd_max_iters, 16, 4000)
        : params.viscous_grid_iterations(params.viscous_cfd_res);
    cfg.convergence_cont_tol = std::clamp(static_cast<double>(params.viscous_cfd_cont_tol), 1e-7, 1e-1);
    cfg.convergence_mom_tol = std::clamp(static_cast<double>(params.viscous_cfd_mom_tol), 1e-7, 1e-1);
    const bool adaptive_fine_grid = (params.viscous_cfd_res >= 1);
    cfg.stretch_farfield_grid = adaptive_fine_grid;
    cfg.align_axes_to_thin_features = adaptive_fine_grid;
    cfg.use_consistent_volume_preconditioning = true;
    cfg.enable_cut_cell_redistribution = false; // steady solver uses consistent fluid-volume balance + implicit preconditioner only
    cfg.enable_transient_cut_cell_redistribution = true;
    cfg.allow_overlapping_multi_part = surf_chk.valid && surf_chk.closed && !surf_chk.has_degenerate_tris;
    cfg.tri_solid_ids.reserve(analysis_scene.tri_solid_ids.size());
    for (const auto sid : analysis_scene.tri_solid_ids) {
        cfg.tri_solid_ids.push_back(static_cast<int>(sid));
    }
    cfg.airspeed_m_s = std::max(0.0, static_cast<double>(params.airspeed_m_s));
    cfg.alpha_deg = static_cast<double>(params.alpha_deg);
    cfg.air_density_kg_m3 = std::max(0.05, evidence.air_density_kg_m3);
    cfg.temperature_k = std::max(180.0, 273.15 + static_cast<double>(params.oat_c));
    cfg.wall_heat_flux_w_m2 = static_cast<double>(params.wall_heat_flux_w_m2);
    cfg.turbulence_intensity = std::clamp(static_cast<double>(params.cfd_turbulence_intensity_pct) * 0.01, 0.001, 0.25);
    cfg.wall_roughness_m = std::max(0.0, static_cast<double>(params.cfd_wall_roughness_mm) * 0.001);
    cfg.outlet_gauge_pressure_pa = static_cast<double>(params.cfd_outlet_gauge_pa);
    cfg.chord_ref_m = std::max(0.05, static_cast<double>(params.root_chord_m));
    cfg.ref_area_m2 = (analysis_scene.reference_area_m2 > 1e-6) ? analysis_scene.reference_area_m2 : 0.0;
    cfg.moment_ref_m = evidence.center_of_mass_m;
    // Decouple physical solver slice diagnostics from viewport section-cut presentation state.
    cfg.slice_axis = 1;
    cfg.slice_norm = 0.5;
    // Object-based actuator-disk coupling: use explicit authored rotor specifications or powered rotor geometry with positive thrust;
    // never invent artificial actuator thrust from vehicle category alone or when powered thrust is zero.
    if (params.cfd_include_rotors && doc_meta.legacy_rotors.is_array() && !doc_meta.legacy_rotors.as_array()->empty()) {
        for (const auto &r_item : *doc_meta.legacy_rotors.as_array()) {
            const auto *ro = r_item.as_object();
            if (!ro) continue;
            double thr = 0.0;
            if (const auto *tv = r_item.find("thrust_n")) tv->try_double(thr);
            if (thr <= 0.0 || !std::isfinite(thr)) continue;
            lab::RotorActuatorDisk rd;
            if (const auto *cv = r_item.find("center_m"); cv && cv->as_array() && cv->as_array()->size() == 3) {
                for (int k = 0; k < 3; ++k) (*cv->as_array())[k].try_double(rd.center_m[k]);
            }
            if (const auto *av = r_item.find("axis"); av && av->as_array() && av->as_array()->size() == 3) {
                for (int k = 0; k < 3; ++k) (*av->as_array())[k].try_double(rd.axis[k]);
            }
            double diam = 0.38;
            if (const auto *dv = r_item.find("diameter_m"); dv && dv->try_double(diam)) {
                // use authored diameter
            } else if (const auto *rv = r_item.find("radius_m")) {
                double rad_v = 0.19;
                if (rv->try_double(rad_v)) diam = 2.0 * rad_v;
            }
            rd.radius_m = std::max(0.02, 0.5 * diam);
            rd.thrust_n = thr;
            cfg.rotor_disks.push_back(rd);
        }
    } else if (params.cfd_include_rotors && !analysis_scene.installed_rotors.empty() &&
               params.rotor_rpm > 0.0f && evidence.thrust_to_weight > 0.0 && evidence.total_mass_kg > 0.0) {
        // Consume the single authoritative installed rotor list directly from analysis_scene (§13)
        const double total_thrust_n = evidence.total_mass_kg * 9.81 * evidence.thrust_to_weight;
        const int nr = static_cast<int>(analysis_scene.installed_rotors.size());
        for (const auto &ir : analysis_scene.installed_rotors) {
            lab::RotorActuatorDisk rd;
            rd.center_m = ir.center_m;
            rd.axis = ir.thrust_axis;
            rd.radius_m = std::max(0.02, 0.5 * ir.diameter_m);
            rd.thrust_n = total_thrust_n / static_cast<double>(nr);
            cfg.rotor_disks.push_back(rd);
        }
    }

    const std::uint64_t rev_hash = compute_design_revision_hash(params);
    const std::string project_id_snap = doc_meta.project_id;
    const auto live_parsed = lab::json::parse(
        WorkerIPC::build_document_v2_json(params, doc_meta, &camera, &section_cut, shading_mode, viewport_layout));
    if (!live_parsed.has_value()) {
        export_banner = "CFD dispatch refused: could not serialize authoritative document snapshot.";
        return;
    }
    const std::string eng_sha_snap = lab::compute_v2_engineering_input_sha256(*live_parsed);
    doc_meta.engineering_input_sha256 = eng_sha_snap;
    const std::string mesh_sha_snap = compute_scene_mesh_sha256(analysis_scene);
    const std::string source_snap = study_source(analysis_scene);
    const std::uint64_t doc_rev_snap = doc_meta.document_revision;
    const double air_density_snap = std::max(0.01, evidence.air_density_kg_m3);

    cfd_cancel_flag.store(false);
    cfd_fea_cache.cfd_running = true;
    cfd_fea_cache.cfd_progress_frac = 0.0f;
    cfd_fea_cache.live_residuals.clear();
    {
        std::lock_guard<std::mutex> lk(native_solver_mutex_);
        pending_live_residuals_.clear();
        pending_progress_frac_ = 0.0f;
    }
    export_banner = "Running 3D Viscous CFD asynchronously...";
    start_native_solver([this, v_pos = std::move(v_pos), idx_copy = std::move(idx_copy),
                                          cfg, rev_hash, project_id_snap, eng_sha_snap,
                                          mesh_sha_snap, source_snap, doc_rev_snap]() mutable {
        std::vector<lab::LiveRansProgress> streamed_hist;
        cfg.progress_cb = [this, &cfg, &streamed_hist](const lab::ViscousIterDiag &d) -> bool {
            lab::LiveRansProgress lp;
            lp.iter = d.iter;
            lp.log10_mass_res = std::log10(std::max(1e-14, d.continuity_residual));
            lp.log10_mom_res = std::log10(std::max(1e-14, d.momentum_residual));
            lp.log10_energy_res = lp.log10_mom_res;
            lp.cl = d.cl_est;
            lp.cd = d.cd_est;
            streamed_hist.push_back(lp);
            {
                std::lock_guard<std::mutex> lk(native_solver_mutex_);
                pending_live_residuals_.push_back(lp);
                pending_progress_frac_ = static_cast<float>(d.iter) / static_cast<float>(std::max(1, cfg.max_outer_iters));
            }
            return !cfd_cancel_flag.load();
        };
        const auto r = lab::solve_viscous_3d_cfd(v_pos, idx_copy, cfg);
        PendingNativeSolve done;
        done.kind = PendingNativeSolve::Kind::ViscousCfd;
        done.content.config = lab::solver_digest("viscous.config", cfg);
        done.content.boundary = fluid_boundary(cfg);
        done.content.mesh = r.computational_mesh_sha256;
        done.content.output = lab::solver_digest("viscous.result", r);
        done.content.units = "Cp,Cf,y+,Mach,Cl,Cd:1; p:Pa; velocity:m/s; temperature:K; force:N; moment:N*m";
        done.content.support = "surface triangles; Cartesian cells; cut faces; residual iteration";
        done.project_id = project_id_snap;
        done.engineering_input_sha256 = eng_sha_snap;
        done.analysis_mesh_sha256 = mesh_sha_snap;
        done.content.source = source_snap;
        done.design_rev_hash = rev_hash;
        done.document_revision = doc_rev_snap;
        done.canceled = cfd_cancel_flag.load() || r.canceled_by_user;
        if (!done.canceled) {
            if (!r.valid || r.nonfinite_detected || r.mesh_status != lab::MeshStatus::OK) {
                done.failed = true;
                done.export_banner = "REFUSED 3D Viscous CFD (" +
                                     std::string(lab::mesh_status_name(r.mesh_status)) + ": " + r.termination_reason + ")";
                if (r.mesh_status != lab::MeshStatus::OK && r.total_component_count > 0) {
                    done.updated_cache.viscous_mesh_failure_detail = viscous_mesh_failure_detail(r);
                }
            } else {
                done.fluid_participant_ok = r.valid && r.converged;
                done.struct_participant_ok = true;
                done.updated_cache.cfd_running = false;
                done.updated_cache.cfd_progress_frac = 1.0f;
                done.updated_cache.cfd_mesh_refusal_reason.clear();
                done.updated_cache.live_residuals = std::move(streamed_hist);
                done.updated_cache.has_field = true;
                done.updated_cache.has_viscous_3d = true;
                done.updated_cache.design_rev_hash = rev_hash;
                done.updated_cache.document_revision = doc_rev_snap;
                done.updated_cache.project_id = project_id_snap;
                done.updated_cache.engineering_input_sha256 = eng_sha_snap;
                done.updated_cache.analysis_mesh_sha256 = mesh_sha_snap;
                done.updated_cache.aero_solver_label = "Native 3D Cut-Cell FVM (" + r.closure_name + ")";
                done.updated_cache.n_fluid_cells = r.fluid_cells;
                done.updated_cache.n_boundary_cut_cells = r.cut_cells;
                done.updated_cache.n_actual_prism_cells = r.actual_bl_prism_cells;
                const double kNaN = std::numeric_limits<double>::quiet_NaN();
                done.updated_cache.integrated_cl = r.coeffs_available ? r.cl : kNaN;
                done.updated_cache.integrated_cd = r.coeffs_available ? r.cd_total : kNaN;
                done.updated_cache.cfd_ref_dynamic_pressure_pa = 0.5 * cfg.air_density_kg_m3 * cfg.airspeed_m_s * cfg.airspeed_m_s;
                done.updated_cache.cfd_ref_pressure_pa = cfg.outlet_gauge_pressure_pa;
                done.updated_cache.panel_cp = r.tri_cp;
                done.updated_cache.panel_cf = r.tri_cf;
                done.updated_cache.panel_y_plus = r.tri_y_plus;
                done.updated_cache.streamlines_3d = r.streamlines_3d;
                done.updated_cache.viscous_res = r;
                if (!r.tri_cp.empty()) {
                    done.updated_cache.peak_suction_cp = *std::min_element(r.tri_cp.begin(), r.tri_cp.end());
                }
                char cl_buf[32] = "N/A", cd_buf[32] = "N/A";
                if (r.coeffs_available && std::isfinite(r.cl) && std::isfinite(r.cd_total)) {
                    std::snprintf(cl_buf, sizeof(cl_buf), "%.3f", r.cl);
                    std::snprintf(cd_buf, sizeof(cd_buf), "%.4f", r.cd_total);
                }
                char msg[320];
                const char *conv_tag = r.converged ? "CONVERGED" : "NOT CONVERGED";
                const char *regime_tag = (r.mach_inf > 0.30) ? " [Incomp-Screening M>0.3]" : "";
                std::snprintf(msg, sizeof(msg),
                              "3D Viscous %s [%s | %s]%s: CL=%s CD=%s | physMom=%.2e cont=%.2e clamps=%d | %d cells",
                              r.closure_name.c_str(), conv_tag, r.termination_reason.c_str(), regime_tag,
                              cl_buf, cd_buf, r.phys_mom_norm_l2, r.recomputed_final_cont_residual,
                              r.clamp_activations, r.total_cells);
                done.updated_cache.status_summary = msg;
                done.export_banner = msg;
                done.suggested_shading = ShadingMode::SurfaceCp;
                done.macro_input = CfdMacroInput{cfg.airspeed_m_s, cfg.alpha_deg};
            }
        }
        {
            std::lock_guard<std::mutex> lk(native_solver_mutex_);
            pending_native_solve_ = std::move(done);
        }
    });
}

void AppWorkbench::run_nonlinear_fea_cpp() {
    if (native_solver_busy_.load()) {
        export_banner = "Native 3D solver is already running...";
        return;
    }
    if (reject_preview_custom_geometry_for_solver("Nonlinear FEA")) return;
    if (analysis_scene.vertices.empty() || analysis_scene.indices.size() < 6) {
        analysis_scene = build_cad_analysis_scene(params, &brep_cache);
    }
    if (reject_unresolved_custom_structure("Nonlinear FEA")) return;
    std::vector<std::array<float, 3>> v_pos;
    v_pos.reserve(analysis_scene.vertices.size());
    for (const auto &v : analysis_scene.vertices) v_pos.push_back({v.px, v.py, v.pz});
    if (v_pos.empty() || analysis_scene.indices.size() < 6) {
        export_banner = "No mesh loaded for Nonlinear FEA.";
        return;
    }

    lab::NonlinearFeaConfig cfg;
    cfg.mode = static_cast<lab::NonlinearFeaMode>(std::clamp(params.nonlinear_fea_mode, 0, 3));
    const bool multirotor_frame = params.family == VehicleFamily::Multirotor;
    if (multirotor_frame && cfg.mode != lab::NonlinearFeaMode::TotalLagrangianElastic) {
        export_banner = "Refused multirotor frame screening. Select Total Lagrangian (Isotropic) for the mixed-material frame.";
        return;
    }
    if (multirotor_frame && !analysis_scene.all_solid_materials_resolved) {
        export_banner = "Refused multirotor frame screening. A participating solid has no structural material assignment.";
        return;
    }
    cfg.load_factor_g = static_cast<double>(params.fea_load_factor_g);
    cfg.aero_lift_n = 0.0; // Never combine gravity (total_mass * g) into upward aerodynamic lift; populated explicitly below
    cfg.impact_velocity_m_s = static_cast<double>(params.bird_velocity_m_s);
    cfg.impactor_mass_kg = static_cast<double>(params.bird_mass_kg);
    cfg.reference_temp_c = 25.0;
    cfg.thermal_delta_c = static_cast<double>(params.oat_c - 25.0f);
    cfg.enforce_material_temp_limits = false; // Interactive runs continue while marking model_within_applicability=false on exceedance
    cfg.tri_solid_ids.reserve(analysis_scene.tri_solid_ids.size());
    for (const auto sid : analysis_scene.tri_solid_ids) {
        cfg.tri_solid_ids.push_back(static_cast<int>(sid));
    }
    {
        const std::string &mat_key = params.structural_material_id;
        lab::StructuralMaterialSpec mat_spec{};
        if (lab::lookup_structural_material(mat_key, mat_spec)) {
            cfg.material_id = mat_spec.id;
            cfg.youngs_modulus_pa = mat_spec.youngs_modulus_pa;
            cfg.poisson_ratio = mat_spec.poisson_ratio;
            cfg.density_kg_m3 = mat_spec.density_kg_m3;
            cfg.yield_strength_mpa = mat_spec.yield_strength_pa * 1e-6;
            cfg.thermal_expansion_per_k = mat_spec.thermal_expansion_per_k;
            if (!analysis_scene.solid_regions.empty()) {
                for (const auto &sr : analysis_scene.solid_regions) {
                    if (sr.participate_structural && !sr.material_resolved) continue;
                    lab::SolidRegionMaterialSpec reg;
                    reg.solid_id = static_cast<int>(sr.solid_id);
                    reg.material_id = sr.material_id;
                    reg.density_kg_m3 = sr.density_kg_m3;
                    reg.youngs_modulus_pa = sr.youngs_modulus_pa;
                    reg.thermal_expansion_per_k = sr.thermal_expansion_per_k;
                    reg.thermal_delta_c = cfg.thermal_delta_c;
                    reg.participate_structural = sr.participate_structural;
                    cfg.region_materials.push_back(std::move(reg));
                }
            } else if (analysis_scene.active_solid_id > 0) {
                lab::SolidRegionMaterialSpec reg;
                reg.solid_id = static_cast<int>(analysis_scene.active_solid_id);
                reg.material_id = mat_spec.id;
                reg.density_kg_m3 = mat_spec.density_kg_m3;
                reg.youngs_modulus_pa = mat_spec.youngs_modulus_pa;
                reg.thermal_expansion_per_k = mat_spec.thermal_expansion_per_k;
                reg.thermal_delta_c = cfg.thermal_delta_c;
                reg.participate_structural = true;
                cfg.region_materials.push_back(std::move(reg));
            }
        } else {
            // Unresolved structural material lookup fails closed without substituting CFRP constants (§12)
            cfg.material_id = mat_key;
            cfg.youngs_modulus_pa = 0.0;
            cfg.density_kg_m3 = 0.0;
        }
    }
    cfg.plies = params.composite_plies;
    const std::uint64_t rev_hash = compute_design_revision_hash(params);
    const std::string mesh_sha_snap = compute_scene_mesh_sha256(analysis_scene);
    const std::string source_snap = study_source(analysis_scene);
    const std::uint64_t doc_rev_snap = doc_meta.document_revision;
    const auto live_parsed_fea = lab::json::parse(
        WorkerIPC::build_document_v2_json(params, doc_meta, &camera, &section_cut, shading_mode, viewport_layout));
    if (!live_parsed_fea.has_value()) {
        export_banner = "FEA dispatch refused: could not serialize authoritative document snapshot.";
        return;
    }
    const std::string eng_sha_snap = lab::compute_v2_engineering_input_sha256(*live_parsed_fea);
    doc_meta.engineering_input_sha256 = eng_sha_snap;
    std::string cfd_source_snap;
    cfg.complete_assembly_mass_kg = evidence.total_mass_kg;
    cfg.participating_structural_mass_kg =
        (params.family == VehicleFamily::CustomPart && analysis_scene.has_authoritative_custom_mass &&
         analysis_scene.custom_part_mass_kg > 0.0)
            ? analysis_scene.custom_part_mass_kg
            : 0.0; // Non-custom assemblies compare structural mesh mass against participating CAD solid volume * density (not battery/payload total mass)
    cfg.expected_assembly_mass_kg = cfg.participating_structural_mass_kg;
    cfg.nonstructural_lumped_mass_kg = evidence.nonstructural_lumped_mass_kg;
    const bool cfd_cache_matches_snapshot =
        cfd_fea_cache.has_field && cfd_fea_cache.last_unstruct_rans.transient_samples.empty() &&
        cfd_fea_cache.design_rev_hash == rev_hash &&
        !cfd_fea_cache.engineering_input_sha256.empty() &&
        cfd_fea_cache.engineering_input_sha256 == eng_sha_snap &&
        !cfd_fea_cache.analysis_mesh_sha256.empty() &&
        cfd_fea_cache.analysis_mesh_sha256 == mesh_sha_snap &&
        cfd_fea_cache.panel_cp.size() == analysis_scene.indices.size() / 3 &&
        cfd_fea_cache.cfd_ref_dynamic_pressure_pa > 0.0;
    if (multirotor_frame) {
        // The template supplies frame materials, but no rotor, payload, or joint load transfer.
        cfg.load_source = lab::StructuralLoadSource::ExplicitNodalAndBodyLoads;
    } else if (cfd_cache_matches_snapshot) {
        cfg.load_source = lab::StructuralLoadSource::CfdSurfacePressure;
        cfg.tri_cp = cfd_fea_cache.panel_cp;
        cfg.cfd_provenance.source_design_rev_hash = cfd_fea_cache.design_rev_hash;
        cfg.cfd_provenance.expected_design_rev_hash = rev_hash;
        cfg.cfd_provenance.dynamic_pressure_pa = cfd_fea_cache.cfd_ref_dynamic_pressure_pa;
        cfg.cfd_provenance.reference_pressure_pa = cfd_fea_cache.cfd_ref_pressure_pa;
        cfg.cfd_provenance.solver_name = cfd_fea_cache.aero_solver_label.empty() ? "Native_CFD_Field" : cfd_fea_cache.aero_solver_label;
        cfg.cfd_provenance.cfd_qualified =
            cfd_fea_cache.has_viscous_3d && cfd_fea_cache.viscous_res.valid &&
            cfd_fea_cache.viscous_res.spatial_convergence_qualified &&
            cfd_fea_cache.viscous_res.physical_validation_ok;
        // A conformal run produces its own pressure. A separate FEA may inherit an upstream study.
        cfd_source_snap = !cfd_fea_cache.cfd_source_study_id.empty()
            ? cfd_fea_cache.cfd_source_study_id : cfd_fea_cache.active_study_id;
    } else if (params.family != VehicleFamily::CustomPart &&
               std::isfinite(evidence.lift_n) && std::abs(evidence.lift_n) > 1e-12) {
        cfg.load_source = lab::StructuralLoadSource::IntegratedForceElliptical;
        cfg.aero_lift_n = static_cast<double>(evidence.lift_n);
    } else {
        cfg.load_source = lab::StructuralLoadSource::ExplicitNodalAndBodyLoads;
        cfg.aero_lift_n = 0.0;
    }
    cfg.integrate_single_solid_mass = cfg.participating_structural_mass_kg > 0.0 &&
        brep_cache.occt_exact_brep && cfg.mode == lab::NonlinearFeaMode::TotalLagrangianElastic;
    auto idx_copy = analysis_scene.indices;
    const std::string project_id_snap = doc_meta.project_id;
    const double air_density_snap = std::max(0.01, evidence.air_density_kg_m3);
    // Only an explicitly coupled solve may inherit fluid fields or the CFD digest.
    EmbeddedCfdFeaCache base_cache;
    if (cfg.load_source == lab::StructuralLoadSource::CfdSurfacePressure) {
        base_cache = cfd_fea_cache;
    }

    cfd_cancel_flag.store(false);
    cfd_fea_cache.cfd_running = true;
    cfd_fea_cache.cfd_progress_frac = 0.0f;
    export_banner = "Running Nonlinear FEA asynchronously...";
    start_native_solver([this, v_pos = std::move(v_pos), idx_copy = std::move(idx_copy),
                                          cfg, rev_hash, project_id_snap, eng_sha_snap,
                                          mesh_sha_snap, source_snap, doc_rev_snap, cfd_source_snap, multirotor_frame,
                                          base_cache = std::move(base_cache)]() mutable {
        const auto r = lab::solve_nonlinear_fea_and_composites(v_pos, idx_copy, cfg);
        PendingNativeSolve done;
        done.kind = PendingNativeSolve::Kind::NonlinearFea;
        done.content.config = lab::solver_digest("nonlinear.config", cfg);
        done.content.boundary = structural_boundary(cfg);
        done.content.mesh = r.computational_mesh_sha256;
        done.content.output = lab::solver_digest("nonlinear.result", r);
        done.content.units = "u:m; stress:Pa; von Mises:MPa; strain:1; mass:kg; energy:J; force:N";
        done.content.support = "H8 nodes; H8 elements; surface triangles; plies";
        if (cfg.load_source == lab::StructuralLoadSource::CfdSurfacePressure)
            done.content.upstream = base_cache.cfd_result_sha256;
        done.project_id = project_id_snap;
        done.engineering_input_sha256 = eng_sha_snap;
        done.analysis_mesh_sha256 = mesh_sha_snap;
        done.content.source = source_snap;
        done.design_rev_hash = rev_hash;
        done.document_revision = doc_rev_snap;
        done.cfd_source_study_id = cfd_source_snap;
        done.canceled = cfd_cancel_flag.load();
        if (!done.canceled) {
            if (!r.valid || r.nonfinite_detected) {
                done.failed = true;
                done.export_banner = "Nonlinear FEA failed (" + r.termination_reason + ")";
            } else {
                done.updated_cache = std::move(base_cache);
                done.fluid_participant_ok = true;
                done.struct_participant_ok = r.valid && r.converged;
                done.updated_cache.has_conformal_fea = false;
                done.updated_cache.last_conformal_fea_res = {};
                done.updated_cache.cfd_running = false;
                done.updated_cache.cfd_progress_frac = 1.0f;
                done.updated_cache.has_field = true;
                done.updated_cache.has_nonlinear_fea = true;
                done.updated_cache.design_rev_hash = rev_hash;
                done.updated_cache.document_revision = doc_rev_snap;
                done.updated_cache.project_id = project_id_snap;
                done.updated_cache.engineering_input_sha256 = eng_sha_snap;
                done.updated_cache.analysis_mesh_sha256 = mesh_sha_snap;
                done.updated_cache.structural_material_id = cfg.material_id;
                done.updated_cache.structural_youngs_modulus_pa = cfg.youngs_modulus_pa;
                done.updated_cache.structural_solver_label = r.solver_name;
                done.updated_cache.n_solid_elems = r.n_elements;
                done.updated_cache.peak_vm_mpa = r.peak_von_mises_mpa;
                done.updated_cache.max_disp_mm = r.max_disp_mm;
                done.updated_cache.structural_fos = r.structural_fos;
                done.updated_cache.panel_vm_mpa = r.tri_vm_mpa;
                done.updated_cache.panel_plastic_strain = r.tri_plastic_strain;
                done.updated_cache.panel_damage_fi = r.tri_damage_fi;
                double max_dfi = r.global_worst_ply_hashin_fi;
                for (float dfi : r.tri_damage_fi) {
                    if (std::isfinite(dfi)) max_dfi = std::max(max_dfi, static_cast<double>(dfi));
                }
                for (const auto &pr : r.ply_report) {
                    if (std::isfinite(pr.hashin_fi)) max_dfi = std::max(max_dfi, pr.hashin_fi);
                }
                done.updated_cache.global_damage_fi = max_dfi;
                done.updated_cache.nonlinear_res = r;

                char fpf_buf[32], lpf_buf[32], fos_buf[32];
                if (r.fpf_observed && std::isfinite(r.fpf_load_factor)) std::snprintf(fpf_buf, sizeof(fpf_buf), "%.2fx", r.fpf_load_factor);
                else std::snprintf(fpf_buf, sizeof(fpf_buf), "NotObs");
                if (r.lpf_observed && std::isfinite(r.lpf_ultimate_factor)) std::snprintf(lpf_buf, sizeof(lpf_buf), "%.2fx", r.lpf_ultimate_factor);
                else std::snprintf(lpf_buf, sizeof(lpf_buf), "NotObs");
                if (r.structural_fos_available && std::isfinite(r.structural_fos)) std::snprintf(fos_buf, sizeof(fos_buf), "%.2fx", r.structural_fos);
                else std::snprintf(fos_buf, sizeof(fos_buf), "Unavail");
                char msg[280];
                std::snprintf(msg, sizeof(msg), "%s [%s%s]: VM(gp)=%.3g MPa, Disp=%.3g mm, FoS=%s, FPF=%s/LPF=%s, Imp=%.0f N",
                              r.solver_name.c_str(), r.termination_reason.c_str(),
                              !r.equilibrium.mass_consistency_verified ? "|MASS_MISMATCH" :
                                  (r.authoritative_result_accepted ? "" : "|UNQUALIFIED"),
                              r.peak_von_mises_mpa, r.max_disp_mm,
                              fos_buf, fpf_buf, lpf_buf, r.peak_contact_force_n);
                done.export_banner = multirotor_frame ? std::string("Frame screening: ") + msg : msg;
                if (r.equilibrium.mass_consistency_status == "COMPONENT_MASS_INTEGRATED") {
                    done.export_banner += " | Gravity: summed component mass";
                } else if (r.equilibrium.mass_consistency_status == "CLIPPED_SOLID_MASS_INTEGRATED") {
                    done.export_banner += " | Gravity: integrated solid mass";
                }
                done.updated_cache.status_summary = done.export_banner;
                done.suggested_shading = (cfg.mode == lab::NonlinearFeaMode::ProgressiveCompositeCDM ||
                                          cfg.mode == lab::NonlinearFeaMode::J2ElastoPlastic)
                                             ? ShadingMode::PlasticCompositeDamage
                                             : ShadingMode::StressVonMises;
            }
        }
        {
            std::lock_guard<std::mutex> lk(native_solver_mutex_);
            pending_native_solve_ = std::move(done);
        }
    });
}

void AppWorkbench::run_conformal_3d_arbitrary_solve_cpp() {
    run_conformal_flow(false);
}

void AppWorkbench::run_conformal_transient_flow() {
    run_conformal_flow(true);
}

void AppWorkbench::replay_conformal_transient_flow(const std::string &study_id) {
    if (study_id.empty()) {
        export_banner = "Select a saved timed flow study to replay.";
        return;
    }
    run_conformal_flow(true, study_id);
}

void AppWorkbench::run_conformal_flow(bool transient, std::string replay_study_id) {
    if (native_solver_busy_.load() || (!replay_study_id.empty() && cfd_fea_cache.cfd_running)) {
        export_banner = "Native 3D solver is already running...";
        return;
    }
    if (reject_saved_cad_flow_port_picks()) return;
    if (reject_preview_custom_geometry_for_solver("Arbitrary-3D Conformal Solve")) return;
    if (analysis_scene.vertices.empty() || analysis_scene.indices.size() < 6) {
        analysis_scene = build_cad_analysis_scene(params, &brep_cache);
    }
    if (!transient && reject_unresolved_custom_structure("Arbitrary-3D Conformal Solve")) return;
    std::vector<std::array<float, 3>> v_pos;
    v_pos.reserve(analysis_scene.vertices.size());
    for (const auto &v : analysis_scene.vertices) v_pos.push_back({v.px, v.py, v.pz});
    if (v_pos.empty() || analysis_scene.indices.size() < 6) {
        export_banner = "No surface mesh loaded for Arbitrary-3D Conformal Solve.";
        return;
    }

    int cfd_nx = 20, cfd_ny = 12, cfd_nz = 10;
    int fea_nx = 10, fea_ny = 6, fea_nz = 5;
    const bool refined_frame_flow = params.family == VehicleFamily::Multirotor && params.conformal_mesh_tier == 2;
    if (params.conformal_mesh_tier == 0) { cfd_nx = 14; cfd_ny = 9; cfd_nz = 8; fea_nx = 7; fea_ny = 4; fea_nz = 4; }
    else if (params.conformal_mesh_tier == 2) { cfd_nx = 28; cfd_ny = 16; cfd_nz = 14; fea_nx = 14; fea_ny = 8; fea_nz = 6; }
    if (refined_frame_flow) { cfd_nx = 96; cfd_ny = 64; cfd_nz = 64; }

    const std::uint64_t rev_hash = compute_design_revision_hash(params);
    const std::string project_id_snap = doc_meta.project_id;
    const auto live_parsed = lab::json::parse(
        WorkerIPC::build_document_v2_json(params, doc_meta, &camera, &section_cut, shading_mode, viewport_layout));
    if (!live_parsed.has_value()) {
        export_banner = "CFD dispatch refused: could not serialize authoritative document snapshot.";
        return;
    }
    const std::string eng_sha_snap = lab::compute_v2_engineering_input_sha256(*live_parsed);
    if (!replay_study_id.empty() && (!transient || !live_parsed || eng_sha_snap != doc_meta.engineering_input_sha256 ||
        !current_transient_record(replay_study_id))) {
        export_banner = "Timed flow replay requires a current saved study and its matching analysis mesh.";
        return;
    }
    doc_meta.engineering_input_sha256 = eng_sha_snap;
    const std::string mesh_sha_snap = compute_scene_mesh_sha256(analysis_scene);
    const std::string source_snap = study_source(analysis_scene);
    const std::uint64_t doc_rev_snap = doc_meta.document_revision;
    const double thermal_delta_snap = static_cast<double>(params.oat_c) - 25.0;
    lab::StructuralMaterialSpec mat_spec{};
    if (!transient && !lab::lookup_structural_material(params.structural_material_id, mat_spec)) {
        export_banner = "REFUSED Conformal 3D solve (unknown structural material)";
        return;
    }
    if (params.family == VehicleFamily::CustomPart) {
        mat_spec.density_kg_m3 = params.active_part.density_kg_m3;
    }
    auto idx_copy = analysis_scene.indices;
    auto fids_copy = analysis_scene.tri_face_ids;
    auto fea_fix = params.fea_fixed_face_ids;
    auto fea_load = params.fea_loaded_face_ids;
    const bool structure_supported = !transient && params.family != VehicleFamily::Multirotor;
    std::vector<int> cfd_solid_ids;
    if (refined_frame_flow) cfd_solid_ids.assign(analysis_scene.tri_solid_ids.begin(), analysis_scene.tri_solid_ids.end());
    const double airspeed = std::max(0.0, static_cast<double>(params.airspeed_m_s));
    const double ambient_temp_k = std::max(180.0, 273.15 + static_cast<double>(params.oat_c));
    const double alpha_deg = static_cast<double>(params.alpha_deg);
    const double ref_area_snap = (analysis_scene.reference_area_m2 > 1e-6) ? analysis_scene.reference_area_m2 : 0.0;
    const double chord_ref_snap = std::max(0.05, static_cast<double>(params.root_chord_m));
    const std::array<double, 3> moment_ref_snap = evidence.center_of_mass_m;
    const double lift_n = (params.family != VehicleFamily::CustomPart && std::isfinite(evidence.lift_n))
        ? evidence.lift_n : 0.0;

    cfd_cancel_flag.store(false);
    cfd_fea_cache.cfd_running = true;
    cfd_fea_cache.cfd_progress_frac = 0.0f;
    cfd_fea_cache.live_residuals.clear();
    {
        std::lock_guard<std::mutex> lk(native_solver_mutex_);
        pending_live_residuals_.clear();
        pending_progress_frac_ = 0.0f;
    }
    export_banner = !replay_study_id.empty() ? "Replaying saved timed flow..." :
        transient ? "Running Conformal Transient Flow..." : "Running Conformal 3D CFD/FEA asynchronously...";
    start_native_solver([this, v_pos = std::move(v_pos), idx_copy = std::move(idx_copy),
                                          fids_copy = std::move(fids_copy), fea_fix = std::move(fea_fix),
                                          fea_load = std::move(fea_load), cfd_nx, cfd_ny, cfd_nz,
                                          fea_nx, fea_ny, fea_nz, airspeed, ambient_temp_k, alpha_deg,
                                          ref_area_snap, chord_ref_snap, moment_ref_snap, lift_n,
                                          rev_hash, project_id_snap, eng_sha_snap,
                                          mesh_sha_snap, source_snap, doc_rev_snap, mat_spec, thermal_delta_snap,
                                          structure_supported, refined_frame_flow, transient,
                                          replay_study_id = std::move(replay_study_id),
                                          cfd_solid_ids = std::move(cfd_solid_ids)]() mutable {
        const auto cfd_mesh = [&] {
            if (!refined_frame_flow) {
                return lab::generate_conformal_cfd_volume_mesh(
                    v_pos, idx_copy, fids_copy, airspeed, 0.004, cfd_nx, cfd_ny, cfd_nz);
            }
            lab::CutCellMeshConfig cfg;
            cfg.nx = cfd_nx;
            cfg.ny = cfd_ny;
            cfg.nz = cfd_nz;
            cfg.focus_cells_near_body = true;
            cfg.allow_overlapping_multi_part = true;
            cfg.reject_split_cell_fragments = false;
            cfg.tri_solid_ids = std::move(cfd_solid_ids);
            return lab::build_cutcell_cfd_mesh(v_pos, idx_copy, fids_copy, cfg);
        }();

        PendingNativeSolve done;
        done.kind = transient ? PendingNativeSolve::Kind::ConformalTransient : PendingNativeSolve::Kind::Conformal3D;
        done.replay_study_id = std::move(replay_study_id);
        done.project_id = project_id_snap;
        done.engineering_input_sha256 = eng_sha_snap;
        done.analysis_mesh_sha256 = mesh_sha_snap;
        done.content.source = source_snap;
        done.design_rev_hash = rev_hash;
        done.document_revision = doc_rev_snap;
        done.updated_cache.cfd_running = false;
        done.updated_cache.cfd_progress_frac = 1.0f;
        done.updated_cache.design_rev_hash = rev_hash;
        done.updated_cache.document_revision = doc_rev_snap;
        done.updated_cache.project_id = project_id_snap;
        done.updated_cache.engineering_input_sha256 = eng_sha_snap;
        done.updated_cache.analysis_mesh_sha256 = mesh_sha_snap;
        done.updated_cache.last_cfd_mesh = cfd_mesh;

        if (!cfd_mesh.valid || cfd_mesh.mesh_status != lab::MeshStatus::OK ||
            (refined_frame_flow && cfd_mesh.geometry_accuracy_status != "DOMAIN_RESOLVED")) {
            done.failed = true;
            done.export_banner = cfd_mesh.valid && refined_frame_flow
                ? "Refused Conformal 3D flow: " + cfd_mesh.geometry_accuracy_status
                : "REFUSED CFD Solve (" + std::string(lab::mesh_status_name(cfd_mesh.mesh_status)) +
                    ": " + cfd_mesh.status_detail + ")";
            {
                std::lock_guard<std::mutex> lk(native_solver_mutex_);
                pending_native_solve_ = std::move(done);
            }
            return;
        }

        auto cfd_res = (transient || refined_frame_flow) ? lab::ConformalCfdSolveResult{} :
            lab::solve_cfd_on_conformal_mesh(cfd_mesh, v_pos, idx_copy, {}, {}, airspeed, alpha_deg);

        std::string rans_config;
        bool canceled = cfd_cancel_flag.load();
        if (!canceled && (transient || refined_frame_flow || cfd_res.valid)) {
            lab::UnstructuredCompRansConfig rcfg;
            rcfg.linear_solver = lab::RansLinearSolver::BlockLusgs;
            rcfg.max_iters = 24;
            if (transient) {
                rcfg.linear_solver = lab::RansLinearSolver::PointImplicit;
                rcfg.implicit_block_jacobi = false;
                rcfg.unsteady_global_dt = true;
                rcfg.max_iters = 12;
                rcfg.transient_sample_stride = 4;
            }
            rcfg.static_temp_k = ambient_temp_k;
            const double a_inf = std::sqrt(1.4 * 287.052874 * ambient_temp_k);
            rcfg.mach_freestream = std::max(0.0, airspeed / a_inf);
            rcfg.alpha_deg = alpha_deg;
            rcfg.ref_area_m2 = ref_area_snap;
            rcfg.chord_ref_m = chord_ref_snap;
            rcfg.moment_ref_m = moment_ref_snap;
            rcfg.progress_cb = [this, &done, &rcfg](const lab::LiveRansProgress &prog) -> bool {
                done.updated_cache.live_residuals.push_back(prog);
                {
                    std::lock_guard<std::mutex> lk(native_solver_mutex_);
                    pending_live_residuals_.push_back(prog);
                    pending_progress_frac_ = static_cast<float>(prog.iter) / static_cast<float>(std::max(1, rcfg.max_iters));
                }
                return !cfd_cancel_flag.load();
            };
            rans_config = lab::solver_digest("conformal.rans.config", rcfg);
            done.updated_cache.last_unstruct_rans =
                lab::solve_unstructured_compressible_rans(cfd_mesh, v_pos, idx_copy, rcfg);
            canceled = canceled || done.updated_cache.last_unstruct_rans.canceled_by_user;
        }
        canceled = canceled || cfd_cancel_flag.load();
        if (canceled) {
            done.canceled = true;
            done.export_banner = "Conformal 3D CFD/FEA solve canceled by user.";
            {
                std::lock_guard<std::mutex> lk(native_solver_mutex_);
                pending_native_solve_ = std::move(done);
            }
            return;
        }
        const auto fea_mesh = structure_supported
            ? lab::generate_conformal_solid_fea_mesh(v_pos, idx_copy, fids_copy, fea_nx, fea_ny, fea_nz)
            : lab::ConformalFeaMesh{};
        if (cfd_cancel_flag.load()) {
            done.canceled = true;
            done.export_banner = "Conformal 3D CFD/FEA solve canceled by user.";
            {
                std::lock_guard<std::mutex> lk(native_solver_mutex_);
                pending_native_solve_ = std::move(done);
            }
            return;
        }
        lab::ConformalFeaLoadConfig fea_cfg;
        fea_cfg.fixed_face_ids = fea_fix;
        fea_cfg.loaded_face_ids = fea_load;
        fea_cfg.allow_default_cantilever_bc = fea_fix.empty();
        fea_cfg.reference_temp_c = 25.0;
        fea_cfg.thermal_delta_c = thermal_delta_snap;
        fea_cfg.enforce_material_temp_limits = false;
        fea_cfg.material_id = mat_spec.id;
        fea_cfg.youngs_modulus_pa = mat_spec.youngs_modulus_pa;
        fea_cfg.poisson_ratio = mat_spec.poisson_ratio;
        fea_cfg.density_kg_m3 = mat_spec.density_kg_m3;
        fea_cfg.yield_strength_mpa = mat_spec.yield_strength_pa * 1e-6;
        fea_cfg.thermal_expansion_per_k = mat_spec.thermal_expansion_per_k;
        const bool have_rans_cp = done.updated_cache.last_unstruct_rans.valid &&
                                  done.updated_cache.last_unstruct_rans.tri_cp.size() == idx_copy.size() / 3;
        const bool have_pot_cp = cfd_res.valid && cfd_res.tri_cp.size() == idx_copy.size() / 3;
        const double cp_scale_pa = done.updated_cache.last_unstruct_rans.valid
            ? done.updated_cache.last_unstruct_rans.surface_cp_pressure_scale_pa : cfd_res.surface_cp_pressure_scale_pa;
        const bool pressure_scale_available = airspeed > 0.0 && std::isfinite(cp_scale_pa) && cp_scale_pa > 0.0;
        if (structure_supported &&
            (done.updated_cache.last_unstruct_rans.valid ? have_rans_cp : have_pot_cp) && pressure_scale_available) {
            fea_cfg.load_source = lab::StructuralLoadSource::CfdSurfacePressure;
            fea_cfg.tri_verts = v_pos;
            fea_cfg.tri_indices = idx_copy;
            fea_cfg.tri_cp = have_rans_cp ? done.updated_cache.last_unstruct_rans.tri_cp : cfd_res.tri_cp;
            fea_cfg.cfd_provenance.source_design_rev_hash = rev_hash;
            fea_cfg.cfd_provenance.expected_design_rev_hash = rev_hash;
            fea_cfg.cfd_provenance.dynamic_pressure_pa = cp_scale_pa;
            fea_cfg.cfd_provenance.reference_pressure_pa = 0.0;
            fea_cfg.cfd_provenance.solver_name = have_rans_cp ? "Unstructured_Comp_RANS" : "Conformal_Potential";
            // Converged exploratory CFD is never automatically upgraded to independent physical qualification.
            fea_cfg.cfd_provenance.cfd_qualified = false;
        } else if (structure_supported) {
            fea_cfg.load_source = lab::StructuralLoadSource::ExplicitNodalAndBodyLoads;
            fea_cfg.total_force_n = {0.0, 0.0, lift_n};
            fea_cfg.body_accel_m_s2 = {0.0, 0.0, -9.80665};
        }
        lab::ArbitraryMeshFeaResult fea_res;
        if (structure_supported) {
            fea_res = lab::solve_fea_on_conformal_mesh_ext(fea_mesh, fea_cfg);
        } else {
            fea_res.termination_reason = "multirotor assembly joint and load transfer unavailable";
        }
        {
            lab::ScientificDigest mesh("conformal.mesh");
            mesh.field("fluid", cfd_mesh);
            if (structure_supported) mesh.field("solid", fea_mesh);
            done.content.mesh = mesh.finish();
            lab::ScientificDigest bc("conformal.boundary");
            // Preserve the boundary identity of runs using the generated farfield.
            bc.field("inlet", std::vector<int>{});
            bc.field("outlet", std::vector<int>{});
            bc.field("airspeed_m_s", airspeed);
            bc.field("alpha_deg", alpha_deg);
            bc.field("temperature_k", ambient_temp_k);
            bc.field("surface_cp_pressure_scale_pa", pressure_scale_available ? cp_scale_pa : 0.0);
            if (structure_supported) {
                bc.field("fixed", fea_fix);
                bc.field("loaded", fea_load);
                bc.field("source", fea_cfg.load_source);
                bc.field("surface_cp", fea_cfg.tri_cp);
                bc.field("body_acceleration", fea_cfg.body_accel_m_s2);
                bc.field("force", fea_cfg.total_force_n);
                bc.field("thermal_delta_c", thermal_delta_snap);
            }
            done.content.boundary = bc.finish();
            lab::ScientificDigest config("conformal.config");
            if (structure_supported) {
                config.field("grid", std::array{cfd_nx, cfd_ny, cfd_nz, fea_nx, fea_ny, fea_nz});
            } else {
                config.field("grid", std::array{cfd_nx, cfd_ny, cfd_nz});
            }
            config.field("rans_config", rans_config);
            if (refined_frame_flow) config.field("body_focused_fragments", true);
            if (structure_supported) config.field("structural_config", fea_cfg);
            if (!refined_frame_flow) config.field("fluid_spacing", 0.004);
            done.content.config = config.finish();
            lab::ScientificDigest output("conformal.result");
            output.field("potential", cfd_res);
            if (!rans_config.empty()) output.field("rans", done.updated_cache.last_unstruct_rans);
            output.field("structure", fea_res);
            done.content.output = output.finish();
            done.content.units = transient ? "time:s; p:Pa; velocity:m/s; density:kg/m3; temperature:K; Mach:1" : structure_supported
                ? "Cp,Cf,Cl,Cd:1; p:Pa; velocity:m/s; temperature:K; u:m; von Mises:MPa; mass:kg; energy:J"
                : "Cp,Cf,Cl,Cd:1; p:Pa; velocity:m/s; temperature:K";
            done.content.support = transient ? "timed volume fields on a stationary fluid mesh" : structure_supported
                ? "fluid cells and faces; H8 nodes and elements; boundary quads; surface triangles"
                : "fluid cells and faces; surface triangles";
        }
        done.canceled = canceled;

        if (!canceled) {
            done.rans_attempted = !rans_config.empty();
            const bool rans_ok = done.updated_cache.last_unstruct_rans.valid;
            const bool fluid_conv = done.rans_attempted
                ? (rans_ok && done.updated_cache.last_unstruct_rans.converged)
                : (cfd_res.valid && cfd_res.converged);
            const bool stress_available = fea_res.valid && !fea_res.nonfinite_detected &&
                !fea_mesh.quad_faces.empty() && fea_res.quad_vm_mpa.size() == fea_mesh.quad_faces.size() &&
                std::isfinite(fea_res.peak_von_mises_mpa) && std::isfinite(fea_res.max_disp_mm);
            const bool struct_conv = stress_available && fea_res.converged;
            done.fluid_participant_ok = fluid_conv;
            done.struct_participant_ok = struct_conv;
            done.updated_cache.has_field = cfd_res.valid || rans_ok || stress_available;
            done.updated_cache.cfd_mesh_refusal_reason.clear();
            if (!done.updated_cache.has_field) {
                done.failed = true;
                done.export_banner = "Arbitrary 3D Conformal Solve failed (" +
                    ((transient || refined_frame_flow) ? done.updated_cache.last_unstruct_rans.termination_reason
                                                       : fea_res.termination_reason) + ")";
            } else {
                if (rans_ok) {
                    const auto &rr = done.updated_cache.last_unstruct_rans;
                    done.updated_cache.n_fluid_cells = rr.n_cells;
                    done.updated_cache.n_boundary_cut_cells = rr.boundary_cut_cells;
                    done.updated_cache.n_actual_prism_cells = cfd_mesh.prism_bl_cells;
                    const bool show_coefficients = !transient && rr.coeffs_available && (!refined_frame_flow ||
                        (rr.converged && rr.mass_conservation_available && rr.global_mass_imbalance_pct < 2.0 &&
                         rr.momentum_conservation_available && rr.energy_conservation_available));
                    done.updated_cache.integrated_cl = show_coefficients ? rr.cl : std::numeric_limits<double>::quiet_NaN();
                    done.updated_cache.integrated_cd = show_coefficients ? rr.cd : std::numeric_limits<double>::quiet_NaN();
                    done.updated_cache.cfd_ref_dynamic_pressure_pa = pressure_scale_available ? cp_scale_pa : 0.0;
                    done.updated_cache.cfd_ref_pressure_pa = 0.0;
                    done.updated_cache.panel_cp = rr.tri_cp;
                    if (transient) {
                        done.updated_cache.final_pressure_cp = project_transient_cp(done.updated_cache, rr.cell_p_pa);
                    }
                    done.updated_cache.panel_cf = rr.tri_cf;
                    if (!rr.tri_cp.empty()) {
                        done.updated_cache.peak_suction_cp = *std::min_element(rr.tri_cp.begin(), rr.tri_cp.end());
                    }
                } else if (cfd_res.valid) {
                    done.updated_cache.n_fluid_cells = cfd_res.n_cells;
                    done.updated_cache.n_boundary_cut_cells = cfd_mesh.cut_cells;
                    done.updated_cache.n_actual_prism_cells = cfd_mesh.prism_bl_cells;
                    done.updated_cache.integrated_cl = cfd_res.cl;
                    done.updated_cache.integrated_cd = cfd_res.cd;
                    done.updated_cache.cfd_ref_dynamic_pressure_pa = pressure_scale_available ? cp_scale_pa : 0.0;
                    done.updated_cache.cfd_ref_pressure_pa = 0.0;
                    done.updated_cache.peak_suction_cp = cfd_res.peak_suction_cp;
                    done.updated_cache.panel_cp = cfd_res.tri_cp;
                }
                if (rans_ok || cfd_res.valid) {
                    const auto &velocity = rans_ok ? done.updated_cache.last_unstruct_rans.cell_vel_m_s
                                                   : cfd_res.cell_vel_m_s;
                    done.updated_cache.streamlines_3d.clear();
                    if (velocity.size() == cfd_mesh.cells.size() && !velocity.empty()) {
                        std::array<double, 3> bmin{1e9, 1e9, 1e9}, bmax{-1e9, -1e9, -1e9};
                        for (const auto &vp_pt : v_pos) {
                            for (int d = 0; d < 3; ++d) { bmin[d] = std::min<double>(bmin[d], vp_pt[d]); bmax[d] = std::max<double>(bmax[d], vp_pt[d]); }
                        }
                        const double char_l = std::max(0.1, bmax[0] - bmin[0]);
                        for (int sy_i = -1; sy_i <= 1; ++sy_i) {
                            for (int sz_i = 0; sz_i <= 1; ++sz_i) {
                                std::vector<std::array<float, 3>> line;
                                std::array<double, 3> p{bmin[0] - 0.15 * char_l, 0.5 * (bmin[1] + bmax[1]) + sy_i * 0.28 * (bmax[1] - bmin[1]), 0.5 * (bmin[2] + bmax[2]) + (sz_i - 0.5) * 0.12};
                                for (int step = 0; step < 18; ++step) {
                                    line.push_back({static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2])});
                                    int best_c = 0;
                                    double bd2 = 1e18;
                                    for (int ci = 0; ci < static_cast<int>(cfd_mesh.cells.size()); ++ci) {
                                        const auto &cc = cfd_mesh.cells[ci].centroid_m;
                                        const double d2 = (cc[0] - p[0]) * (cc[0] - p[0]) + (cc[1] - p[1]) * (cc[1] - p[1]) + (cc[2] - p[2]) * (cc[2] - p[2]);
                                        if (d2 < bd2) { bd2 = d2; best_c = ci; }
                                    }
                                    const auto &uv = velocity[best_c];
                                    const double um = std::max(0.5, std::sqrt(uv[0] * uv[0] + uv[1] * uv[1] + uv[2] * uv[2]));
                                    const double ds = (0.09 * char_l) / um;
                                    p[0] += uv[0] * ds; p[1] += uv[1] * ds; p[2] += uv[2] * ds;
                                }
                                done.updated_cache.streamlines_3d.push_back(std::move(line));
                            }
                        }
                    }
                }
                done.updated_cache.last_conformal_fea_res.termination_reason = fea_res.termination_reason;
                if (stress_available) {
                    done.updated_cache.structural_loaded_from_cfd =
                        fea_cfg.load_source == lab::StructuralLoadSource::CfdSurfacePressure;
                    done.updated_cache.structural_solver_label = "Native Conformal C3D8I FEM";
                    done.updated_cache.has_conformal_fea = true;
                    done.updated_cache.last_conformal_fea_res = fea_res;
                    done.updated_cache.n_solid_elems = fea_res.n_elements;
                    done.updated_cache.peak_vm_mpa = fea_res.peak_von_mises_mpa;
                    done.updated_cache.max_disp_mm = fea_res.max_disp_mm;
                    done.updated_cache.structural_fos = fea_res.structural_fos;
                    const std::size_t n_tris = idx_copy.size() / 3;
                    done.updated_cache.panel_vm_mpa.assign(n_tris, 0.0f);
                    std::vector<std::array<double, 3>> qctr(fea_mesh.quad_faces.size());
                    for (std::size_t q = 0; q < fea_mesh.quad_faces.size(); ++q) {
                        const auto &qf = fea_mesh.quad_faces[q];
                        for (int d = 0; d < 3; ++d) {
                            qctr[q][d] = 0.25 * (fea_mesh.nodes_m[qf[0]][d] + fea_mesh.nodes_m[qf[1]][d] +
                                                 fea_mesh.nodes_m[qf[2]][d] + fea_mesh.nodes_m[qf[3]][d]);
                        }
                    }
                    for (std::size_t t = 0; t < n_tris; ++t) {
                        const auto &a = v_pos[idx_copy[3 * t]];
                        const auto &b = v_pos[idx_copy[3 * t + 1]];
                        const auto &c = v_pos[idx_copy[3 * t + 2]];
                        const double cx = (a[0] + b[0] + c[0]) / 3.0, cy = (a[1] + b[1] + c[1]) / 3.0, cz = (a[2] + b[2] + c[2]) / 3.0;
                        double best_d2 = 1e18;
                        std::size_t best_q = 0;
                        for (std::size_t q = 0; q < qctr.size(); ++q) {
                            const double d2 = (qctr[q][0] - cx) * (qctr[q][0] - cx) +
                                              (qctr[q][1] - cy) * (qctr[q][1] - cy) +
                                              (qctr[q][2] - cz) * (qctr[q][2] - cz);
                            if (d2 < best_d2) { best_d2 = d2; best_q = q; }
                        }
                        done.updated_cache.panel_vm_mpa[t] = fea_res.quad_vm_mpa[best_q];
                    }
                }
                // Report only the fields actually produced by each participant.
                const auto &rr = done.updated_cache.last_unstruct_rans;
                auto &cache = done.updated_cache;
                char fluid[240], structure[160];
                if (transient) {
                    cache.aero_solver_label = "Native Conformal Transient RANS";
                    std::snprintf(fluid, sizeof(fluid), "Transient RANS: %zu volume samples to %.6g s (DEVELOPMENT)",
                                  rr.transient_samples.size(), rr.sim_time_s);
                } else if (rr.valid) {
                    cache.aero_solver_label = "Native Conformal Unstruct Comp-RANS";
                    std::snprintf(fluid, sizeof(fluid), "Comp-RANS Conformal [%s] m_imb=%.2f%% clamps=%d",
                                  rr.termination_reason.c_str(), rr.global_mass_imbalance_pct, rr.clamp_activations);
                } else if (cfd_res.valid) {
                    cache.aero_solver_label = "Native Conformal Potential Screening";
                    std::snprintf(fluid, sizeof(fluid), "Potential Screening Conformal: CFD=%d cells", cfd_res.n_cells);
                } else {
                    std::snprintf(fluid, sizeof(fluid), "CFD unavailable");
                }
                std::string summary = fluid;
                if (done.rans_attempted && !rr.valid) {
                    summary += " | RANS failed: " + rr.termination_reason;
                }
                if (std::isfinite(cache.integrated_cl) && std::isfinite(cache.integrated_cd)) {
                    std::snprintf(fluid, sizeof(fluid), " CL=%.3f CD=%.4f", cache.integrated_cl, cache.integrated_cd);
                    summary += fluid;
                } else if (refined_frame_flow && rr.valid) {
                    summary += " | Pressure screening field available";
                }
                if (stress_available) {
                    cache.structural_material_id = fea_cfg.material_id;
                    cache.structural_youngs_modulus_pa = fea_cfg.youngs_modulus_pa;
                    std::snprintf(structure, sizeof(structure), "FEA VM=%.5g MPa [%s]",
                                  cache.peak_vm_mpa, fea_res.termination_reason.c_str());
                } else {
                    std::snprintf(structure, sizeof(structure), "FEA unavailable [%s]", fea_res.termination_reason.c_str());
                }
                cache.status_summary = transient ? summary : summary + " | " + structure;
                done.export_banner = cache.status_summary;
                done.suggested_shading = stress_available ? ShadingMode::StressVonMises :
                    (cache.panel_cp.empty() ? ShadingMode::ShadedEdges : ShadingMode::SurfaceCp);
                if (cfd_res.valid) cache.last_conformal_potential = std::move(cfd_res);
            }
        }
        {
            std::lock_guard<std::mutex> lk(native_solver_mutex_);
            pending_native_solve_ = std::move(done);
        }
    });
}

void AppWorkbench::consume_screening_result() {
    if (ipc_ && ipc_->consume_pending_cfd_fea(cfd_fea_cache)) {
        const std::uint64_t cur_rev = compute_design_revision_hash(params);
        const bool stale_or_other_proj =
            cfd_fea_cache.project_id != doc_meta.project_id ||
            cfd_fea_cache.panel_cp.size() != analysis_scene.indices.size() / 3 ||
            cfd_fea_cache.analysis_mesh_sha256.empty() ||
            cfd_fea_cache.engineering_input_sha256.empty() ||
            (cfd_fea_cache.design_rev_hash != cur_rev) ||
            (!cfd_fea_cache.engineering_input_sha256.empty() && !doc_meta.engineering_input_sha256.empty() &&
             cfd_fea_cache.engineering_input_sha256 != doc_meta.engineering_input_sha256) ||
            (!cfd_fea_cache.analysis_mesh_sha256.empty() && !analysis_scene.analysis_mesh_sha256.empty() &&
             cfd_fea_cache.analysis_mesh_sha256 != analysis_scene.analysis_mesh_sha256);
        if (stale_or_other_proj) {
            cfd_fea_cache = EmbeddedCfdFeaCache{};
            export_banner = "Discarded stale or cross-project 3D CFD/FEA job";
        } else {
            export_banner = cfd_fea_cache.status_summary;
            if (shading_mode == ShadingMode::ShadedEdges || shading_mode == ShadingMode::ShadedOnly) {
                shading_mode = ShadingMode::SurfaceCp;
            }
            StudyLineageRecord rec;
            rec.study_id = lab::generate_uuid_v4();
            rec.kind = "Python VLM+FEA Screening";
            rec.solver_label = cfd_fea_cache.aero_solver_label;
            rec.engineering_input_sha256 = cfd_fea_cache.engineering_input_sha256;
            rec.analysis_mesh_sha256 = cfd_fea_cache.analysis_mesh_sha256;
            rec.request_sha256 = cfd_fea_cache.request_sha256;
            rec.computational_mesh_sha256 = cfd_fea_cache.computational_mesh_sha256;
            rec.boundary_conditions_sha256 = cfd_fea_cache.boundary_conditions_sha256;
            rec.result_sha256 = cfd_fea_cache.result_sha256;
            cfd_fea_cache.cfd_result_sha256 = rec.result_sha256;
            rec.document_revision = doc_meta.document_revision;
            rec.execution_status = "COMPLETED";
            rec.field_available = cfd_fea_cache.has_field;
            rec.iterative_status = "NOT_APPLICABLE";
            rec.accepted = false;
            cfd_fea_cache.active_study_id = rec.study_id;
            rec.summary = cfd_fea_cache.status_summary;
            lab::DocumentEvidenceRecord ev;
            ev.evidence_id = cfd_fea_cache.active_study_id;
            ev.status = "CURRENT";
            ev.qualification_state = "DEVELOPMENT";
            ev.solver_id = "python_vlm_fea_screening";
            ev.document_revision = doc_meta.document_revision;
            ev.revision_id = doc_meta.revision_id;
            ev.engineering_input_sha256 = cfd_fea_cache.engineering_input_sha256;
            ev.summary = cfd_fea_cache.status_summary;
            {
                lab::json::Value m{lab::json::Object{}};
                m.set("execution_status", rec.execution_status);
                m.set("field_available", rec.field_available);
                m.set("iterative_convergence_status", rec.iterative_status);
                m.set("discretization_verified", false);
                m.set("physical_validation_status", "UNVALIDATED_CUSTOM");
                m.set("request_sha256", cfd_fea_cache.request_sha256);
                m.set("computational_mesh_sha256", cfd_fea_cache.computational_mesh_sha256);
                m.set("boundary_conditions_sha256", cfd_fea_cache.boundary_conditions_sha256);
                m.set("kind_label", "Python VLM+FEA Screening");
                m.set("solver_label", cfd_fea_cache.aero_solver_label);
                m.set("analysis_mesh_sha256", cfd_fea_cache.analysis_mesh_sha256);
                if (!cfd_fea_cache.result_sha256.empty()) m.set("result_sha256", cfd_fea_cache.result_sha256);
                if (std::isfinite(cfd_fea_cache.integrated_cl)) m.set("cl", cfd_fea_cache.integrated_cl);
                if (std::isfinite(cfd_fea_cache.integrated_cd)) m.set("cd", cfd_fea_cache.integrated_cd);
                if (std::isfinite(cfd_fea_cache.peak_vm_mpa)) m.set("peak_vm_mpa", cfd_fea_cache.peak_vm_mpa);
                if (std::isfinite(cfd_fea_cache.max_disp_mm)) m.set("max_disp_mm", cfd_fea_cache.max_disp_mm);
                ev.metrics = std::move(m);
            }
            doc_meta.evidence_records.push_back(std::move(ev));
            study_history.push_back(std::move(rec));
        }
        rebuild_geometry();
    }
}

void AppWorkbench::render_ui_and_scene(float dt_s, int fb_w, int fb_h) {
    (void)fb_w;
    (void)fb_h;
    autosave_accum_s_ += dt_s;
    // Saving while the user considers recovery would replace the snapshot being offered.
    if (autosave_accum_s_ >= 15.0f && pending_lifecycle_action != PendingLifecycleAction::RestoreRecovery) {
        autosave_accum_s_ = 0.0f;
        autosave_session();
    }
    if (ipc_ && ipc_->consume_pending_occt_mesh(brep_cache)) {
        const std::uint64_t cur_rev = compute_design_revision_hash(params);
        if (brep_cache.design_rev_hash != 0 && brep_cache.design_rev_hash != cur_rev) {
            brep_cache.has_occt_mesh = false;
            brep_cache.occt_exact_brep = false;
            brep_cache.validity_status = GeometryValidityStatus::Pending;
            brep_cache.status_summary = "Discarded stale OCCT build (design edited before build finished)";
            export_banner = brep_cache.status_summary;
        } else {
            if (!brep_cache.failed_feature_id.empty()) {
                last_failed_feature_id = brep_cache.failed_feature_id;
                last_failed_feature_msg = brep_cache.status_summary;
            } else if (brep_cache.occt_exact_brep) {
                last_failed_feature_id.clear();
                last_failed_feature_msg.clear();
            }
            export_banner = brep_cache.status_summary;
        }
        rebuild_geometry();
    }
    if (queued_occt_ && ipc_ && !ipc_->is_busy()) {
        const auto request = std::move(*queued_occt_);
        queued_occt_.reset();
        if (request.project_id == doc_meta.project_id && request.revision_id == doc_meta.revision_id &&
            request.document_revision == doc_meta.document_revision &&
            request.input_sha256 == doc_meta.engineering_input_sha256) {
            trigger_freeform_occt_build();
        } else {
            export_banner = brep_cache.status_summary = "Skipped superseded OCCT request. Rebuild the current revision.";
        }
    }
    consume_screening_result();
    {
        std::optional<PendingNativeSolve> ready;
        {
            std::lock_guard<std::mutex> lk(native_solver_mutex_);
            if (!pending_live_residuals_.empty()) {
                cfd_fea_cache.live_residuals.insert(cfd_fea_cache.live_residuals.end(),
                                                    pending_live_residuals_.begin(), pending_live_residuals_.end());
                pending_live_residuals_.clear();
                cfd_fea_cache.cfd_progress_frac = pending_progress_frac_;
            }
            if (pending_native_solve_.has_value()) {
                ready = std::move(pending_native_solve_);
                pending_native_solve_.reset();
            }
        }
        if (ready.has_value()) {
            apply_pending_native_solve(std::move(*ready));
        }
    }
    if (ipc_ && ipc_->poll_completed_results(evidence) && viewport_) {
        viewport_->upload_trajectory_path(evidence.traj_pos_m);
    }
    const bool live_spin = evidence.playing || params.animate_flapping || params.show_rc_hud ||
                           params.motion_study_active || params.animate_mates;
    if (live_spin) {
        if (params.animate_mates || params.motion_study_active) {
            params.mate_anim_time_s += dt_s;
        }
        params.flap_anim_phase_rad += dt_s * 11.5f; // Slow-motion visual wingbeat cycle
        if (params.flap_anim_phase_rad > 62.8318f) params.flap_anim_phase_rad = 0.0f;
        const float spin_rate = 18.0f * (0.4f + 0.9f * (params.rotor_rpm / 6000.0f));
        params.spin_phase_rad += dt_s * spin_rate;
        if (params.spin_phase_rad > 62.8318f) params.spin_phase_rad -= 62.8318f;
        if (params.motion_study_active) {
            params.motion_study_time_s += dt_s;
            const float s_wave = 0.5f - 0.5f * std::cos(params.motion_study_time_s * 1.8f);
            if (params.family == VehicleFamily::VTOL) params.vtol_tilt_deg = 90.0f * s_wave;
            else if (params.family == VehicleFamily::Tailsitter) params.transition_pitch_deg = 85.0f * s_wave;
            else if (params.family == VehicleFamily::MorphingWing) params.morph_tuck_pct = 65.0f * s_wave;
            else {
                params.rc_roll = std::sin(params.motion_study_time_s * 2.6f);
                params.rc_pitch = std::cos(params.motion_study_time_s * 1.9f) * 0.6f;
            }
        }
        rebuild_display_mesh();
        if (viewport_) {
            viewport_->upload_scene(scene);
        }
    }
    const ImGuiViewport *vp = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(vp->WorkPos);
    ImGui::SetNextWindowSize(vp->WorkSize);
    ImGui::SetNextWindowViewport(vp->ID);

    ImGuiWindowFlags host_flags = ImGuiWindowFlags_MenuBar | ImGuiWindowFlags_NoDocking |
                                  ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoCollapse |
                                  ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                                  ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoNavFocus;

    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(6.0f, 4.0f));
    ImGui::Begin("AerodynamicsLabHost", nullptr, host_flags);
    ImGui::PopStyleVar(3);

    draw_menu_bar();
    draw_quick_toolstrip();

    const ImGuiID dockspace_id = ImGui::GetID("AerolabMainDockspace");
    static bool layout_initialized = false;
    if (!layout_initialized || reset_dock_layout_requested) {
        layout_initialized = true;
        reset_dock_layout_requested = false;
        ImGui::DockBuilderRemoveNode(dockspace_id);
        ImGui::DockBuilderAddNode(dockspace_id, ImGuiDockNodeFlags_DockSpace);
        ImGui::DockBuilderSetNodeSize(dockspace_id, vp->WorkSize);

        ImGuiID dock_main = dockspace_id;
        ImGuiID dock_left = ImGui::DockBuilderSplitNode(dock_main, ImGuiDir_Left, 0.22f, nullptr, &dock_main);
        ImGuiID dock_right = ImGui::DockBuilderSplitNode(dock_main, ImGuiDir_Right, 0.28f, nullptr, &dock_main);

        ImGui::DockBuilderDockWindow("Model & Feature Tree", dock_left);
        ImGui::DockBuilderDockWindow("3D CAD Viewport", dock_main);
        ImGui::DockBuilderDockWindow("Parameters & Evidence", dock_right);
        ImGui::DockBuilderDockWindow("Simulation Setup", dock_right);
        ImGui::DockBuilderDockWindow("Results & Lineage", dock_right);
        ImGui::DockBuilderFinish(dockspace_id);
    }
    ImGui::DockSpace(dockspace_id, ImVec2(0.0f, 0.0f), ImGuiDockNodeFlags_NoCloseButton);
    ImGui::End();

    draw_left_feature_tree();
    draw_center_viewport(dt_s);
    draw_right_inspector();
    draw_simulation_panel();
    draw_results_panel();
    {
        static bool first_focus = true;
        static UiContextMode prev_ctx = UiContextMode::Design;
        static int settle_focus = 0;
        if (first_focus || ui_context != prev_ctx) {
            first_focus = false;
            prev_ctx = ui_context;
            settle_focus = 2;
        }
        if (settle_focus > 0) {
            --settle_focus;
            const char *tgt = (ui_context == UiContextMode::Simulation)
                                  ? "Simulation Setup"
                                  : ((ui_context == UiContextMode::Results || ui_context == UiContextMode::Experiments)
                                         ? "Results & Lineage"
                                         : "Parameters & Evidence");
            ImGui::SetWindowFocus(tgt);
        }
    }
    if (params.show_rc_hud) {
        draw_rc_hud();
    }
    draw_freeform_sketcher_window(
        freeform_ui, params, brep_cache,
        [this]() { push_undo_snapshot(); },
        [this]() { rebuild_geometry(); },
        [this]() { trigger_freeform_occt_build(); });
    if (freeform_ui.open_window && compute_design_revision_hash(params) != last_engineering_rev_hash_) {
        rebuild_geometry();
    }
    draw_standard_library_window(
        lib_mates_ui, params, evidence, export_banner,
        [this]() { push_undo_snapshot(); },
        [this]() { rebuild_geometry(); });
    draw_mechanical_mates_window(
        lib_mates_ui, params, scene,
        [this]() { push_undo_snapshot(); },
        [this]() { rebuild_geometry(); });
    draw_engineering_suites_window(
        engineering_suite, params, evidence, cfd_fea_cache, analysis_scene, shading_mode, ipc_.get(), export_banner,
        [this]() { push_undo_snapshot(); },
        [this]() { rebuild_geometry(); },
        [this]() { run_viscous_3d_cfd_cpp(); },
        [this]() { run_nonlinear_fea_cpp(); },
        [this]() { run_conformal_3d_arbitrary_solve_cpp(); },
        [this]() { export_viscous_field(false); },
        &doc_meta);
    draw_unified_workflow_panel(
        params, scene, freeform_ui, cfd_fea_cache, shading_mode, viewport_.get(), ipc_.get(), export_banner,
        [this]() { rebuild_geometry(); },
        [this]() { trigger_embedded_cfd_fea_solve(); },
        [this]() { run_conformal_3d_arbitrary_solve_cpp(); },
        [this]() { export_viscous_field(true); },
        [this]() { draw_transient_pressure_control(); });
    if (params.open_node_editor) {
        auto edited = params;
        draw_control_node_editor_window(edited, ipc_.get(), export_banner);
        params.open_node_editor = edited.open_node_editor;
        if (params.ctrl_output_node_id != edited.ctrl_output_node_id || params.ctrl_nodes != edited.ctrl_nodes) {
            const auto id = ImGui::GetActiveID();
            const bool finishing_drag = !id && control_edit_id_ && ImGui::IsMouseReleased(ImGuiMouseButton_Left);
            if (!finishing_drag && (!id || id != control_edit_id_)) push_undo_snapshot();
            control_edit_id_ = id;
            params.ctrl_nodes = std::move(edited.ctrl_nodes);
            params.ctrl_output_node_id = edited.ctrl_output_node_id;
            rebuild_geometry();
        } else if (!ImGui::IsAnyItemActive()) {
            control_edit_id_ = 0;
        }
    }
    draw_y145_drawing_sheet_window(drawing_sheet_, doc_meta.project_id, params, analysis_scene, ipc_.get(), export_banner);
    draw_parametric_variables_window(
        params,
        [this]() { push_undo_snapshot(); },
        [this]() { rebuild_geometry(); });
    draw_python_console_window(params, ipc_.get(), export_banner);
    draw_live_polar_and_convergence_window(params, cfd_fea_cache, cfd_cancel_flag, export_banner);
    draw_peer_sharing_and_hub_window();
    draw_tutorial_gallery_window(
        params, scene, evidence, cfd_fea_cache, viewport_.get(), ipc_.get(), export_banner,
        [this]() { push_undo_snapshot(); },
        [this]() { rebuild_geometry(); },
        [this]() { run_conformal_3d_arbitrary_solve_cpp(); });
    draw_boundary_search_window(
        show_boundary_search_window, boundary_include_mode5,
        params, scene, &cfd_fea_cache, boundary_report, boundary_dirty, export_banner,
        [this]() { push_undo_snapshot(); },
        [this]() { rebuild_geometry(); });
    draw_modals();
}

void AppWorkbench::record_cfd_macro(double airspeed_m_s, double alpha_deg) {
    if (macro_journal_.size() >= 256) {
        macro_overflow_ = true;
        return;
    }
    macro_journal_.push_back({airspeed_m_s, alpha_deg});
}

bool AppWorkbench::save_macro_script(const std::filesystem::path &path, std::string &error) const {
    error.clear();
    if (macro_journal_.empty()) {
        error = "No viscous CFD inputs recorded this session. No macro saved.";
        return false;
    }
    if (macro_overflow_) {
        error = "Session exceeds the 256 CFD input limit. No partial macro saved.";
        return false;
    }
    std::ostringstream script;
    script.imbue(std::locale::classic());
    script << std::setprecision(std::numeric_limits<double>::max_digits10)
           << "# DEVELOPMENT screening only. Recorded session airspeeds and angles of attack.\n"
           << "# SDK defaults supply the remaining inputs. Native geometry, mesh, solver settings,\n"
           << "# convergence, results and other actions are excluded. This cannot replay a native study.\n"
           << "from aerolab import AerolabSession\n\n"
           << "session = AerolabSession()\n";
    for (const auto &input : macro_journal_) {
        if (!std::isfinite(input.airspeed_m_s) || input.airspeed_m_s <= 0 || !std::isfinite(input.alpha_deg)) {
            error = "Recorded CFD inputs are outside SDK support. No macro saved.";
            return false;
        }
        script << "session.solve_viscous_cfd(airspeed_m_s=" << input.airspeed_m_s
               << ", alpha_deg=" << input.alpha_deg << ")\n";
    }
    if (!script || !lab::atomic_write_file(path, script.str()).ok) {
        error = "Failed to save session macro.";
        return false;
    }
    return true;
}

bool FunctionKeys::matches(const std::string &binding, const std::string &pressed, int modifiers) {
    return modifiers == 0 && binding == pressed &&
           std::find(allowed.begin(), allowed.end(), pressed) != allowed.end();
}

bool FunctionKeys::valid() const {
    std::set<std::string> unique;
    for (const auto *key : {&cut, &zebra, &flow, &structural}) {
        if (!matches(*key, *key, 0) || !unique.insert(*key).second) return false;
    }
    return true;
}

void FunctionKeys::rebind(std::string &binding, const std::string &choice) {
    if (!matches(choice, choice, 0)) return;
    for (auto *key : {&cut, &zebra, &flow, &structural}) {
        if (*key == choice) {
            binding.swap(*key);
            return;
        }
    }
    binding = choice;
}

bool AppWorkbench::save_keymap() const {
    if (!keys.valid()) return false;
    const auto cfg_dir = lab::resolve_writable_state_dir(repo_root_, "config");
    std::error_code ec;
    lab::create_directories_long_safe(cfg_dir, ec);
    if (ec) return false;
    const lab::json::Object obj{
        {"command_palette", "Ctrl+K"}, {"cut_view", keys.cut}, {"zebra", keys.zebra},
        {"viscous_cfd", keys.flow}, {"nonlinear_fea", keys.structural}};
    return lab::atomic_write_file(cfg_dir / "keymap.json", lab::json::serialize_pretty(obj)).ok;
}

void AppWorkbench::load_or_init_keymap() {
    const auto src = lab::resolve_writable_state_dir(repo_root_, "config") / "keymap.json";
    std::ifstream ifs(lab::to_fs_path(src));
    if (!ifs.is_open()) {
        std::error_code ec;
        if (std::filesystem::exists(lab::to_fs_path(src), ec) || ec || !save_keymap())
            export_banner = "Keymap unavailable. Current shortcuts retained.";
        return;
    }
    const std::string txt((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    const auto obj = lab::json::parse(txt);
    const auto read = [&](const char *name) {
        const auto *field = obj ? obj->find(name) : nullptr;
        return field ? field->get_string() : std::string{};
    };
    FunctionKeys candidate{read("cut_view"), read("zebra"), read("viscous_cfd"), read("nonlinear_fea")};
    if (candidate.valid()) keys = candidate;
    else export_banner = "Invalid or conflicting keymap. Current shortcuts retained.";
}

bool AppWorkbench::export_viewport_png(const std::string &path) {
    std::vector<std::uint8_t> rgba;
    if (!viewport_ || !viewport_->read_fbo_rgba(last_vp_w_, last_vp_h_, rgba)) return false;
    return write_png_rgba(path, last_vp_w_, last_vp_h_, rgba);
}

bool AppWorkbench::has_unsaved_changes() const {
    if (restored_without_saved_baseline_) return true;
    if (!last_saved_doc_sha_.empty()) {
        const std::string cur_txt = WorkerIPC::build_document_v2_json(
            params, doc_meta, &camera, &section_cut, shading_mode, viewport_layout);
        if (const auto parsed = lab::json::parse(cur_txt); parsed.has_value()) {
            return lab::json::jcs_sha256_hex(*parsed) != last_saved_doc_sha_;
        }
    }
    return !undo_stack_.empty();
}

void AppWorkbench::request_lifecycle_action(PendingLifecycleAction action) {
    pending_lifecycle_action = action;
    if (has_unsaved_changes()) show_unsaved_guard_modal = true;
    else finish_pending_action();
}

void AppWorkbench::request_new_project(VehicleFamily family) {
    pending_new_family = family;
    request_lifecycle_action(PendingLifecycleAction::NewProject);
}

void AppWorkbench::request_open_project_dialog() {
    request_lifecycle_action(PendingLifecycleAction::OpenProject);
}

void AppWorkbench::request_app_exit_guarded() {
    request_lifecycle_action(PendingLifecycleAction::ExitApp);
}

void AppWorkbench::request_version_restore(const lab::DocumentVersionEntry &entry) {
    pending_version_ = entry;
    request_lifecycle_action(PendingLifecycleAction::RestoreVersion);
}

void AppWorkbench::request_recovery_restore() {
    request_lifecycle_action(PendingLifecycleAction::RestoreRecovery);
}

void AppWorkbench::cancel_pending_action() {
    pending_peer_.reset();
    pending_lifecycle_action = PendingLifecycleAction::None;
    pending_version_ = {};
    show_unsaved_guard_modal = false;
}

void AppWorkbench::finish_pending_action() {
    switch (pending_lifecycle_action) {
    case PendingLifecycleAction::ForkBundle:
        finish_peer_fork();
        break;
    case PendingLifecycleAction::NewProject:
        new_project(pending_new_family);
        break;
    case PendingLifecycleAction::OpenProject: {
        const auto path = native_open_file_dialog("Aerodynamics Lab Project", "json");
        if (!path.empty()) open_project_file(std::filesystem::path(path));
        break;
    }
    case PendingLifecycleAction::ExitApp:
        request_app_exit = true;
        break;
    case PendingLifecycleAction::RestoreVersion:
        restore_version_snapshot(pending_version_);
        break;
    case PendingLifecycleAction::RestoreRecovery:
        restore_last_session();
        break;
    case PendingLifecycleAction::None:
        break;
    }
    cancel_pending_action();
}

void AppWorkbench::apply_graphics_preset(GraphicsQualityPreset preset) {
    graphics.preset = preset;
    if (preset == GraphicsQualityPreset::Low) {
        graphics.msaa_samples = 0;
        graphics.enable_shadows = false;
        graphics.enable_ssao = false;
        graphics.enable_reflections = false;
        graphics.enable_transparency = true;
        graphics.enable_section_caps = false;
        graphics.visual_tessellation_scale = 0.70f;
    } else if (preset == GraphicsQualityPreset::Medium) {
        graphics.msaa_samples = 2;
        graphics.enable_shadows = true;
        graphics.enable_ssao = false;
        graphics.enable_reflections = true;
        graphics.enable_transparency = true;
        graphics.enable_section_caps = true;
        graphics.visual_tessellation_scale = 1.0f;
    } else if (preset == GraphicsQualityPreset::High) {
        graphics.msaa_samples = 4;
        graphics.enable_shadows = true;
        graphics.enable_ssao = true;
        graphics.ssao_radius_m = 0.06f;
        graphics.ssao_strength = 0.48f;
        graphics.enable_reflections = true;
        graphics.enable_transparency = true;
        graphics.enable_section_caps = true;
        graphics.visual_tessellation_scale = 1.25f;
    }
    rebuild_geometry();
    const char *plbl = (preset == GraphicsQualityPreset::Low) ? "Low" : ((preset == GraphicsQualityPreset::Medium) ? "Medium" : ((preset == GraphicsQualityPreset::High) ? "High" : "Custom"));
    export_banner = std::string("Graphics Quality: ") + plbl + " (Presentation-only; engineering inputs unchanged)";
}

void AppWorkbench::fit_camera_to_selection_or_scene(bool selected_only) {
    if (selected_only && selected_part_idx >= 0 && selected_part_idx < static_cast<int>(scene.assembly_parts.size())) {
        const auto &part = scene.assembly_parts[selected_part_idx];
        camera.target_m = {
            static_cast<float>(part.position_m[0]),
            static_cast<float>(part.position_m[1]),
            static_cast<float>(part.position_m[2]),
        };
        const float diag = 2.0f * std::sqrt(part.half_extents_m[0] * part.half_extents_m[0] +
                                            part.half_extents_m[1] * part.half_extents_m[1] +
                                            part.half_extents_m[2] * part.half_extents_m[2]);
        camera.distance_m = std::clamp(std::max(0.25f, diag * 2.1f), 0.18f, 14.0f);
        export_banner = "Fitted camera to selected body: " + part.name;
        return;
    }
    std::array<float, 3> bmin{0.0f, 0.0f, 0.0f}, bmax{0.0f, 0.0f, 0.0f};
    if (!scene.vertices.empty()) {
        bmin = {scene.vertices[0].px, scene.vertices[0].py, scene.vertices[0].pz};
        bmax = bmin;
        for (const auto &v : scene.vertices) {
            bmin[0] = std::min(bmin[0], v.px); bmin[1] = std::min(bmin[1], v.py); bmin[2] = std::min(bmin[2], v.pz);
            bmax[0] = std::max(bmax[0], v.px); bmax[1] = std::max(bmax[1], v.py); bmax[2] = std::max(bmax[2], v.pz);
        }
    } else if (viewport_) {
        viewport_->scene_bounds(bmin, bmax);
    }
    camera.target_m = {0.5f * (bmin[0] + bmax[0]), 0.5f * (bmin[1] + bmax[1]), 0.5f * (bmin[2] + bmax[2])};
    const float dx = bmax[0] - bmin[0], dy = bmax[1] - bmin[1], dz = bmax[2] - bmin[2];
    const float diag = std::sqrt(dx * dx + dy * dy + dz * dz);
    camera.distance_m = std::clamp(std::max(0.35f, diag * 1.45f), 0.25f, 14.0f);
    export_banner = "Fitted camera to scene bounds (F)";
}

void AppWorkbench::execute_viewport_pick(float u_norm, float v_norm, bool is_measure_click) {
    if (scene.vertices.empty() || scene.indices.size() < 3) return;
    const int w = std::max(64, last_vp_w_);
    const int h = std::max(64, last_vp_h_);
    const Mat4 proj = build_camera_proj(w, h, camera, graphics.perspective_projection);
    const Mat4 view = build_camera_view(camera);
    const Mat4 inv_vp = mat4_inverse(mat4_mul(proj, view));

    const float ndc_x = 2.0f * u_norm - 1.0f;
    const float ndc_y = 1.0f - 2.0f * v_norm;
    auto unproj = [&](float ndc_z) -> std::array<float, 3> {
        const float cx = inv_vp.m[0]*ndc_x + inv_vp.m[4]*ndc_y + inv_vp.m[8]*ndc_z + inv_vp.m[12];
        const float cy = inv_vp.m[1]*ndc_x + inv_vp.m[5]*ndc_y + inv_vp.m[9]*ndc_z + inv_vp.m[13];
        const float cz = inv_vp.m[2]*ndc_x + inv_vp.m[6]*ndc_y + inv_vp.m[10]*ndc_z + inv_vp.m[14];
        const float cw = inv_vp.m[3]*ndc_x + inv_vp.m[7]*ndc_y + inv_vp.m[11]*ndc_z + inv_vp.m[15];
        const float iw = (std::abs(cw) > 1e-6f) ? (1.0f / cw) : 1.0f;
        return {cx * iw, cy * iw, cz * iw};
    };
    const auto p_near = unproj(-1.0f);
    const auto p_far = unproj(1.0f);
    const float ddx = p_far[0] - p_near[0], ddy = p_far[1] - p_near[1], ddz = p_far[2] - p_near[2];
    const float dlen = std::max(1e-6f, std::sqrt(ddx*ddx + ddy*ddy + ddz*ddz));
    const std::array<float, 3> ro = p_near;
    const std::array<float, 3> rd = {ddx / dlen, ddy / dlen, ddz / dlen};

    const std::size_t n_tris = scene.indices.size() / 3;
    const auto cut_plane = section_cut.plane_equation();
    float best_t = 1e30f;
    int best_tri = -1;
    std::array<float, 3> best_pos{0.0f, 0.0f, 0.0f};
    std::array<float, 3> best_n{0.0f, 0.0f, 1.0f};

    for (std::size_t ti = 0; ti < n_tris; ++ti) {
        if (!hidden_solid_ids.empty() && ti < scene.tri_solid_ids.size() &&
            hidden_solid_ids.count(scene.tri_solid_ids[ti]) != 0) {
            continue;
        }
        const auto &a = scene.vertices[scene.indices[3 * ti + 0]];
        const auto &b = scene.vertices[scene.indices[3 * ti + 1]];
        const auto &c = scene.vertices[scene.indices[3 * ti + 2]];
        const float e1x = b.px - a.px, e1y = b.py - a.py, e1z = b.pz - a.pz;
        const float e2x = c.px - a.px, e2y = c.py - a.py, e2z = c.pz - a.pz;
        const float px = rd[1]*e2z - rd[2]*e2y;
        const float py = rd[2]*e2x - rd[0]*e2z;
        const float pz = rd[0]*e2y - rd[1]*e2x;
        const float det = e1x*px + e1y*py + e1z*pz;
        if (std::abs(det) < 1e-8f) continue;
        const float inv_det = 1.0f / det;
        const float tx = ro[0] - a.px, ty = ro[1] - a.py, tz = ro[2] - a.pz;
        const float u = (tx*px + ty*py + tz*pz) * inv_det;
        if (u < 0.0f || u > 1.0f) continue;
        const float qx = ty*e1z - tz*e1y;
        const float qy = tz*e1x - tx*e1z;
        const float qz = tx*e1y - ty*e1x;
        const float v = (rd[0]*qx + rd[1]*qy + rd[2]*qz) * inv_det;
        if (v < 0.0f || u + v > 1.0f) continue;
        const float t = (e2x*qx + e2y*qy + e2z*qz) * inv_det;
        if (t <= 0.0f || t >= best_t) continue;
        const std::array<float, 3> hp{ro[0] + t*rd[0], ro[1] + t*rd[1], ro[2] + t*rd[2]};
        if (section_cut.enabled &&
            (hp[0]*cut_plane[0] + hp[1]*cut_plane[1] + hp[2]*cut_plane[2] + cut_plane[3]) < 0.0f) {
            continue;
        }
        best_t = t;
        best_tri = static_cast<int>(ti);
        best_pos = hp;
        const float nx = e1y*e2z - e1z*e2y, ny = e1z*e2x - e1x*e2z, nz = e1x*e2y - e1y*e2x;
        const float nl = std::max(1e-6f, std::sqrt(nx*nx + ny*ny + nz*nz));
        best_n = {nx / nl, ny / nl, nz / nl};
    }

    if (best_tri < 0) return;
    const int fid = (static_cast<std::size_t>(best_tri) < scene.tri_face_ids.size()) ? scene.tri_face_ids[best_tri] : -1;
    const std::uint32_t sid = (static_cast<std::size_t>(best_tri) < scene.tri_solid_ids.size()) ? scene.tri_solid_ids[best_tri] : 0u;

    if (is_measure_click) {
        if (!measure_ui.has_p0 || (measure_ui.has_p0 && measure_ui.has_p1)) {
            measure_ui.p0 = best_pos;
            measure_ui.n0 = best_n;
            measure_ui.face0 = fid;
            measure_ui.has_p0 = true;
            measure_ui.has_p1 = false;
            measure_ui.banner = fid < 0 ? "Preview point selected. Click a second point."
                                        : "Face #" + std::to_string(fid) + " selected. Click a second point.";
        } else {
            measure_ui.p1 = best_pos;
            measure_ui.n1 = best_n;
            measure_ui.face1 = fid;
            measure_ui.has_p1 = true;
            const float dx = measure_ui.p1[0] - measure_ui.p0[0];
            const float dy = measure_ui.p1[1] - measure_ui.p0[1];
            const float dz = measure_ui.p1[2] - measure_ui.p0[2];
            measure_ui.last_distance_m = std::sqrt(dx*dx + dy*dy + dz*dz);
            const float dprod = std::clamp(
                std::abs(measure_ui.n0[0]*measure_ui.n1[0] + measure_ui.n0[1]*measure_ui.n1[1] + measure_ui.n0[2]*measure_ui.n1[2]),
                0.0f, 1.0f);
            measure_ui.last_angle_deg = std::acos(dprod) * 180.0f / 3.14159265f;
            char mbuf[128];
            std::snprintf(mbuf, sizeof(mbuf), "Measured: %.2f mm (Angle: %.1f deg)",
                          measure_ui.last_distance_m * 1000.0f, measure_ui.last_angle_deg);
            measure_ui.banner = mbuf;
        }
        export_banner = measure_ui.banner;
        return;
    }

    picked_tri_idx = best_tri;
    picked_face_id_view = fid;
    picked_solid_id_view = sid;
    if (sid != 0u) {
        for (int i = 0; i < static_cast<int>(scene.assembly_parts.size()); ++i) {
            if (scene.assembly_parts[i].owns_solid(sid)) {
                selected_part_idx = i;
                break;
            }
        }
    } else if (!scene.assembly_parts.empty()) {
        int best_part = -1;
        float best_d2 = 1e30f;
        for (int i = 0; i < static_cast<int>(scene.assembly_parts.size()); ++i) {
            const auto &pm = scene.assembly_parts[i].position_m;
            const float d2 = (static_cast<float>(pm[0]) - best_pos[0]) * (static_cast<float>(pm[0]) - best_pos[0]) +
                             (static_cast<float>(pm[1]) - best_pos[1]) * (static_cast<float>(pm[1]) - best_pos[1]) +
                             (static_cast<float>(pm[2]) - best_pos[2]) * (static_cast<float>(pm[2]) - best_pos[2]);
            if (d2 < best_d2) { best_d2 = d2; best_part = i; }
        }
        if (best_part >= 0) selected_part_idx = best_part;
    }
    update_selection_presentation();
    if (selected_part_idx >= 0 && selected_part_idx < static_cast<int>(scene.assembly_parts.size())) {
        export_banner = "Selected " + scene.assembly_parts[selected_part_idx].name + " (Face #" + std::to_string(fid) + ")";
    }
}

} // namespace aerolab
