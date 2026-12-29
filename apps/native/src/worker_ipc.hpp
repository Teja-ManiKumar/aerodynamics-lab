#pragma once

#include "cad_types.hpp"
#include "lab/flight_rk4.hpp"

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace aerolab {

enum class WorkerLifecycleState {
    Idle = 0,
    Queued = 1,
    Starting = 2,
    Running = 3,
    CancellationRequested = 4,
    Cancelled = 5,
    ResourceAdmissionRefused = 6,
    TimedOut = 7,
    Failed = 8,
    Completed = 9,
    ResultSuperseded = 10,
};

inline const char *worker_lifecycle_state_name(WorkerLifecycleState s) {
    switch (s) {
    case WorkerLifecycleState::Idle: return "Idle";
    case WorkerLifecycleState::Queued: return "Queued";
    case WorkerLifecycleState::Starting: return "Starting";
    case WorkerLifecycleState::Running: return "Running";
    case WorkerLifecycleState::CancellationRequested: return "CancellationRequested";
    case WorkerLifecycleState::Cancelled: return "Cancelled";
    case WorkerLifecycleState::ResourceAdmissionRefused: return "ResourceAdmissionRefused";
    case WorkerLifecycleState::TimedOut: return "TimedOut";
    case WorkerLifecycleState::Failed: return "Failed";
    case WorkerLifecycleState::Completed: return "Completed";
    case WorkerLifecycleState::ResultSuperseded: return "ResultSuperseded";
    }
    return "Unknown";
}

struct WorkerJobContext {
    std::string project_id;
    std::string revision_id;
    int document_revision = 1;
    std::string input_sha256;
    int timeout_ms = -1; // < 0 selects per-command budget automatically
};

struct WorkerJobStatus {
    bool running = false;
    bool last_ok = true;
    bool skipped_no_python = false;
    bool result_superseded = false;
    WorkerLifecycleState lifecycle_state = WorkerLifecycleState::Idle;
    std::string session_id;
    std::string job_id;
    std::string project_id;
    std::string revision_id;
    int document_revision = 0;
    std::string input_sha256;
    double elapsed_ms = 0.0;
    int timeout_ms = 120000;
    std::string active_command;
    std::string python_runtime_source;
    bool process_tree_contained = false;
    std::string failure_reason;
    std::string summary_line = "Ready (local C++20 lab_core + Python worker)";
    std::vector<std::string> log_lines;
};

class WorkerIPC {
public:
    explicit WorkerIPC(std::filesystem::path repo_root);
    ~WorkerIPC();

    bool is_busy() const { return busy_.load(); }
    void set_no_python_mode(bool enabled) { no_python_mode_.store(enabled); }
    bool no_python_mode() const { return no_python_mode_.load(); }
    void set_active_project_context(const std::string &project_id, const std::string &revision_id = "", int doc_rev = 1);
    const std::string &session_id() const { return session_id_; }
    WorkerJobStatus snapshot_status() const;
    void shutdown_worker();

    // Direct zero-latency pure C++20 lab_core 6-DoF RK4 run (dispatches fixed-wing/jet vs multirotor)
    void run_cpp_rk4_flight(const AircraftDesignParams &params, LiveEvidenceSummary &summary,
                            const GeneratedCADScene *scene = nullptr);
    void run_cpp_rk4_multirotor(const AircraftDesignParams &params, LiveEvidenceSummary &summary,
                                const GeneratedCADScene *scene = nullptr);
    void run_passive_rigid_body_rk4(
        const AircraftDesignParams &params,
        const lab::RigidBodyDynamicsConfig &cfg,
        LiveEvidenceSummary &summary);

    // Poll async Python solver output into trajectory/metrics when finished
    bool poll_completed_results(LiveEvidenceSummary &summary);
    static std::string compute_trajectory_result_digest_v4(const LiveEvidenceSummary &summary);
    static std::string compute_trajectory_result_digest_v5(const LiveEvidenceSummary &summary);
    // True means an event was delivered, including a failed rebuild.
    // Geometry authority is determined by the resulting cache.
    bool consume_pending_occt_mesh(FreeformBrepCache &cache);
    bool consume_pending_cfd_fea(EmbeddedCfdFeaCache &cache);
    const std::filesystem::path &repo_root() const { return repo_root_; }
    const std::filesystem::path &tmp_dir() const { return tmp_dir_; }
    const std::filesystem::path &exports_dir() const { return exports_dir_; }
    const std::filesystem::path &log_dir() const { return log_dir_; }
    std::filesystem::path last_output_path() const {
        std::lock_guard<std::mutex> lock(mu_);
        return last_out_file_;
    }

    // Background subprocess invocation of scripts/lab_project.py
    bool launch_python_command(
        const std::string &cmd,
        const std::string &input_json,
        const std::string &note = "",
        const WorkerJobContext *ctx = nullptr);
    bool cancel_active_job();

    std::string build_project_payload_json(const AircraftDesignParams &params) const;
    std::string build_rotorcraft_flight_json(const AircraftDesignParams &params,
                                             const LiveEvidenceSummary &summary, double wing_area_m2) const;
    std::string build_fixed_wing_flight_json(const AircraftDesignParams &params,
                                            const LiveEvidenceSummary &summary) const;
    std::string build_part_payload_json(const AircraftDesignParams &params, const std::filesystem::path &export_dir) const;
    std::string build_drawing_payload_json(const AircraftDesignParams &params, const std::filesystem::path &export_dir) const;
    std::string build_assembly_step_payload_json(const AircraftDesignParams &params, const std::filesystem::path &export_dir) const;
    std::string build_ewis_payload_json(const AircraftDesignParams &params, const LiveEvidenceSummary &summary, const std::filesystem::path &export_dir) const;
    std::string build_ecad_payload_json(const AircraftDesignParams &params, const std::filesystem::path &export_dir) const;
    std::string build_drawing_mbd_payload_json(const AircraftDesignParams &params, const GeneratedCADScene &scene, const std::filesystem::path &export_dir) const;
    static std::string build_compare_payload_json(const LiveEvidenceSummary &flight,
                                                  const std::string &engineering_input_sha256,
                                                  const std::string &measurement_json);
    enum class InventionExperimentMode {
        AuthoritativeProject = 0,
        SyntheticConceptScreening = 1,
    };

    std::string build_custom_invention_payload_json(
        const AircraftDesignParams &params,
        const DocumentIdentityMeta *meta = nullptr,
        double duration_s = 1.5,
        InventionExperimentMode mode = InventionExperimentMode::AuthoritativeProject) const;

    // Structured EngineeringDocumentV2 (document_version = "2.0") persistent serializer & strict validator
    static lab::json::Value capture_owned_runtime_snapshot(
        const AircraftDesignParams &params,
        const DocumentIdentityMeta &meta,
        const CameraOrbitState *camera = nullptr,
        const SectionCutState *section_cut = nullptr,
        ShadingMode shading_mode = ShadingMode::ShadedEdges,
        ViewportLayout viewport_layout = ViewportLayout::Single3D);

    static std::string build_document_v2_json(
        const AircraftDesignParams &params,
        const DocumentIdentityMeta &meta,
        const CameraOrbitState *camera = nullptr,
        const SectionCutState *section_cut = nullptr,
        ShadingMode shading_mode = ShadingMode::ShadedEdges,
        ViewportLayout viewport_layout = ViewportLayout::Single3D);

    static bool load_document_v2_json(
        const std::string &json_text,
        AircraftDesignParams &params,
        DocumentIdentityMeta &meta,
        CameraOrbitState *camera = nullptr,
        SectionCutState *section_cut = nullptr,
        ShadingMode *shading_mode = nullptr,
        ViewportLayout *viewport_layout = nullptr,
        std::string *error_out = nullptr,
        const std::filesystem::path &asset_root = {});

    static bool load_project_payload_json(const std::string &json_text, AircraftDesignParams &params);

private:
    void publish_native_flight(const LiveEvidenceSummary &summary, bool ok, std::string message);
    void append_log(const std::string &line);

    std::filesystem::path repo_root_;
    std::string session_id_;
    std::filesystem::path log_dir_;
    std::filesystem::path exports_dir_;
    std::filesystem::path tmp_dir_;
    std::filesystem::path last_out_file_;
    std::string active_project_id_;
    std::string active_revision_id_;
    int active_doc_revision_ = 1;
    WorkerJobContext last_result_ctx_;
    WorkerJobContext occt_result_ctx_;
    WorkerJobContext cfd_result_ctx_;
    std::string occt_failure_;
    std::string occt_failed_feature_;
    std::string last_result_cmd_;
    std::string last_result_job_id_;
    std::atomic<std::uint64_t> job_seq_{0};
    std::atomic<bool> busy_{false};
    std::atomic<bool> shutting_down_{false};
    std::atomic<bool> cancel_requested_{false};
    std::atomic<bool> no_python_mode_{false};
    std::atomic<bool> pending_result_{false};
    std::atomic<bool> pending_occt_mesh_{false};
    std::atomic<bool> pending_cfd_fea_{false};
    mutable std::mutex mu_;
    WorkerJobStatus status_;
    std::thread worker_thread_;
};

std::filesystem::path detect_repo_root();
std::string native_open_file_dialog(const char *filter_desc, const char *ext);
std::string native_save_file_dialog(const char *default_name, const char *filter_desc, const char *ext);

} // namespace aerolab
