#pragma once

#include "cad_types.hpp"

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace aerolab {

struct WorkerJobStatus {
    bool running = false;
    bool last_ok = true;
    std::string active_command;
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
    WorkerJobStatus snapshot_status() const;

    // Direct zero-latency pure C++20 lab_core 6-DoF RK4 run (dispatches fixed-wing/jet vs multirotor)
    void run_cpp_rk4_flight(const AircraftDesignParams &params, LiveEvidenceSummary &summary);
    void run_cpp_rk4_multirotor(const AircraftDesignParams &params, LiveEvidenceSummary &summary);

    // Poll async Python solver output into trajectory/metrics when finished
    bool poll_completed_results(LiveEvidenceSummary &summary);
    bool consume_pending_occt_mesh(FreeformBrepCache &cache);
    bool consume_pending_cfd_fea(EmbeddedCfdFeaCache &cache);
    const std::filesystem::path &tmp_dir() const { return tmp_dir_; }
    std::filesystem::path last_output_path() const {
        std::lock_guard<std::mutex> lock(mu_);
        return last_out_file_;
    }

    // Background subprocess invocation of scripts/lab_project.py
    bool launch_python_command(const std::string &cmd, const std::string &input_json, const std::string &note = "");
    bool cancel_active_job();

    std::string build_project_payload_json(const AircraftDesignParams &params) const;
    std::string build_part_payload_json(const AircraftDesignParams &params, const std::filesystem::path &export_dir) const;
    std::string build_drawing_payload_json(const AircraftDesignParams &params, const std::filesystem::path &export_dir) const;
    std::string build_assembly_step_payload_json(const AircraftDesignParams &params, const std::filesystem::path &export_dir) const;
    std::string build_ewis_payload_json(const AircraftDesignParams &params, const LiveEvidenceSummary &summary, const std::filesystem::path &export_dir) const;
    std::string build_ecad_payload_json(const AircraftDesignParams &params, const std::filesystem::path &export_dir) const;
    std::string build_drawing_mbd_payload_json(const AircraftDesignParams &params, const GeneratedCADScene &scene, const std::filesystem::path &export_dir) const;
    std::string build_compare_payload_json(const AircraftDesignParams &params, const LiveEvidenceSummary &summary) const;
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
    void append_log(const std::string &line);

    std::filesystem::path repo_root_;
    std::filesystem::path tmp_dir_;
    std::filesystem::path last_out_file_;
    std::atomic<std::uint64_t> job_seq_{0};
    std::atomic<bool> busy_{false};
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
