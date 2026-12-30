#pragma once

#include "cad_types.hpp"
#include "lab/verification_vv.hpp"

#include <filesystem>
#include <functional>
#include <future>
#include <memory>
#include <optional>
#include <string>

namespace aerolab {

class WorkerIPC;

class VerificationJob {
public:
    ~VerificationJob() { cancel_and_wait(); }
    bool running() const { return task_.valid(); }
    void start();
    void poll();
    void cancel() { stop_.request_stop(); }
    void cancel_and_wait();
    std::optional<std::filesystem::path> export_report(const WorkerIPC &ipc) const;
    std::optional<lab::CanonicalVvDossier> report;
    std::string message;

private:
    std::stop_source stop_;
    std::future<lab::CanonicalVvDossier> task_;
};

struct EngineeringExamples;
class EngineeringSuiteState {
public:
    EngineeringSuiteState();
    ~EngineeringSuiteState();
    VerificationJob verification;
    unsigned int active_edit_id = 0;
    EngineeringExamples &examples_for(const DocumentIdentityMeta &doc, const std::string &mesh);
    bool matches(const DocumentIdentityMeta &doc, const std::string &mesh) const;

private:
    std::unique_ptr<EngineeringExamples> cache_;
};

void draw_engineering_suites_window(
    EngineeringSuiteState &suite,
    AircraftDesignParams &params,
    const LiveEvidenceSummary &evidence,
    const EmbeddedCfdFeaCache &cfd_fea,
    const GeneratedCADScene &scene,
    ShadingMode &shading_mode,
    WorkerIPC *ipc,
    std::string &export_banner,
    const std::function<void()> &push_undo,
    const std::function<void()> &rebuild_geometry,
    const std::function<void()> &run_viscous_3d_cfd,
    const std::function<void()> &run_nonlinear_fea,
    const std::function<void()> &run_conformal_3d_solve,
    const std::function<void()> &export_viscous_vtk,
    const DocumentIdentityMeta *doc_meta);

void draw_pfd_hud_overlay(
    const AircraftDesignParams &params,
    const LiveEvidenceSummary &evidence,
    float vp_x,
    float vp_y,
    float vp_w,
    float vp_h);

} // namespace aerolab
