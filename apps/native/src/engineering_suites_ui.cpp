#include "engineering_suites_ui.hpp"
#include "cad_mesh_builder.hpp"
#include "worker_ipc.hpp"
#include "lab/advanced_fea_adjoint.hpp"
#include "lab/cad_robustness_hil.hpp"
#include "lab/controls_and_systems.hpp"
#include "lab/hypersonic_multiphase.hpp"
#include "lab/mesh_amr_prism.hpp"
#include "lab/multiphysics_coupled.hpp"
#include "lab/solver_upgrades_g04_g30.hpp"
#include "lab/unstructured_poly_fvm.hpp"
#include "lab/cad_enterprise_nx.hpp"
#include "lab/cfd_multiphysics_pro.hpp"
#include "lab/fea_enterprise_pro.hpp"
#include "lab/hpc_compute_backend.hpp"
#include "lab/unstructured_compressible_rans.hpp"
#include "lab/multiphysics_domain_pro.hpp"
#include "lab/cad_drafting_plm_pro.hpp"
#include "lab/verification_vv.hpp"
#include "lab/engineering_document.hpp"

#include "imgui.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <system_error>

namespace aerolab {
namespace {

void draw_bode_and_carpet_chart(const char *title, const std::vector<double> &xs,
                                const std::vector<double> &y1, const std::vector<double> &y2,
                                const char *legend, double marker_x, double marker_y,
                                bool show_marker) {
    ImGui::TextDisabled("%s (%s)", title, legend);
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const ImVec2 sz(std::max(220.0f, avail.x), 125.0f);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    const ImVec2 p1(p0.x + sz.x, p0.y + sz.y);
    ImDrawList *dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(p0, p1, IM_COL32(248, 250, 253, 255), 4.0f);
    dl->AddRect(p0, p1, IM_COL32(198, 208, 222, 255), 4.0f);

    if (xs.size() >= 2 && y1.size() == xs.size()) {
        double xmin = xs.front(), xmax = xs.back();
        double ymin = 1e9, ymax = -1e9;
        for (double v : y1) { ymin = std::min(ymin, v); ymax = std::max(ymax, v); }
        for (double v : y2) { ymin = std::min(ymin, v); ymax = std::max(ymax, v); }
        if (show_marker) { ymin = std::min(ymin, marker_y); ymax = std::max(ymax, marker_y); }
        if (ymax - ymin < 1e-4) ymax = ymin + 1.0;
        if (xmax - xmin < 1e-4) xmax = xmin + 1.0;

        const float pad = 12.0f;
        const float gx0 = p0.x + pad, gx1 = p1.x - pad;
        const float gy0 = p0.y + pad, gy1 = p1.y - pad;
        auto map_pt = [&](double x, double y) -> ImVec2 {
            const float u = static_cast<float>((x - xmin) / (xmax - xmin));
            const float v = static_cast<float>((y - ymin) / (ymax - ymin));
            return ImVec2(gx0 + u * (gx1 - gx0), gy1 - v * (gy1 - gy0));
        };
        for (std::size_t i = 0; i + 1 < xs.size(); ++i) {
            dl->AddLine(map_pt(xs[i], y1[i]), map_pt(xs[i + 1], y1[i + 1]), IM_COL32(37, 99, 235, 255), 2.0f);
            if (y2.size() == xs.size()) {
                dl->AddLine(map_pt(xs[i], y2[i]), map_pt(xs[i + 1], y2[i + 1]), IM_COL32(220, 38, 38, 255), 1.8f);
            }
        }
        if (show_marker) {
            const ImVec2 mp = map_pt(marker_x, marker_y);
            dl->AddCircleFilled(mp, 4.5f, IM_COL32(16, 185, 129, 255));
            dl->AddCircle(mp, 7.0f, IM_COL32(6, 95, 70, 255), 12, 1.5f);
        }
    }
    ImGui::Dummy(sz);
}

} // namespace

// Auxiliary calculations are transient. No example or export may cross
// a project, engineering revision or replacement mesh boundary.
struct EngineeringExamples {
    std::string project, revision, input_digest, mesh_digest;
    float hs_mach = 12.0f, hs_alt_km = 48.0f, hs_nose_r = 0.18f;
    float vof_speed = 14.5f, vof_trim = 5.5f, vof_dead = 18.0f;
    float hyg_temp = 135.0f, hyg_moist = 1.1f, hyg_hrs = 2000.0f;
    lab::UnstructuredFvmResult poly_res{};
    lab::HypersonicRealGasResult hs_res{};
    lab::VofPlaningResult vof_res{};
    lab::HygrothermalCreepResult hyg_res{};
    lab::Coupled4WayResult c4_res{};
    lab::DynamicMechanismResult dm_res{};
    lab::EsEkf15Result ekf_res{};
    lab::Swarm3dResult sw_res{};
    lab::Tier2EnduranceResult t2_res{};
    bool mav_crc_ok = false;
    lab::CoupledEnvSuiteReport env_rep;
    lab::TransitionTransportResult g04_res{};
    lab::Naca0012PolarResult g05_res{};
    lab::ShockCapturingResult g06_res{};
    lab::MortarLoadResult g26_res{};
    lab::EigenBucklingResult g29_res{};
    lab::RainflowFatigueResult g30_res{};
    lab::CoupledFsiThermalResult live_fsi_res{};
    lab::ConvergentEditResult nx_conv_res{};
    lab::ClassAMicronSculptResult nx_sculpt_res{};
    lab::PmiFaiResult nx_pmi_res{};
    lab::AeroSheetMetalResult nx_sm_res{};
    lab::RoutingDrcResult nx_route_res{};
    lab::KnowledgewareAuditResult nx_kw_res{};
    lab::WrappedMosaicMeshResult pro_wrap_res{};
    lab::TfmCombustionResult pro_tfm_res{};
    lab::NewmanAbuseResult pro_p2d_res{};
    lab::FwhAcousticsResult pro_fwh_res{};
    lab::CzmDcbResult pro_czm_res{};
    lab::CraigBamptonCmsResult pro_cms_res{};
    std::string suite_refusal_note;
    bool pro_ran = false;
    bool hpc_ran = false;
    std::string rans_refusal;
    lab::OpenClGpuSolveResult ocl_res{};
    lab::SchwarzDecompResult schw_res{};
    lab::UnstructuredCompRansResult uc_rans_res{};
    lab::ChemkinSpeciesResult chem_res{};
    lab::MotorEmLossResult em_res{};
    lab::OctreeLodBenchmarkResult lod50_res{};
    bool amr_ready = false, fea_adj_ready = false, rob_ready = false;
    lab::AmrPrismReport amr_rep{};
    lab::AdvancedFeaReport adv_fea{};
    lab::DiscreteAdjointReport adj_rep{};
    lab::TopologyFuzzReport fuzz_rep{};
    lab::HilJitterFaultReport hil_rep{};
    lab::SobolUqReport uq_rep{};
    bool opt_ready = false, psd_ready = false, ext_ready = false, auto_ran = false;
    lab::TopologyOptReport topo_rep{};
    lab::RandomPsdReport psd_rep{};
    lab::OversetSlidingReport ovs_rep{};
    lab::MechanismReactionReport mech_rep{};
    lab::IcingAccretionReport ice_rep{};
    lab::DomainDecompReport rcb_rep{};
    float target_vf = 0.40f, psd_g2 = 0.04f, oat_ice = -8.0f, lwc_ice = 0.65f, crank_deg = 45.0f;
};

EngineeringSuiteState::EngineeringSuiteState() = default;
EngineeringSuiteState::~EngineeringSuiteState() = default;

bool EngineeringSuiteState::matches(const DocumentIdentityMeta &doc, const std::string &mesh) const {
    return cache_ && cache_->project == doc.project_id && cache_->revision == doc.revision_id &&
           cache_->input_digest == doc.engineering_input_sha256 && cache_->mesh_digest == mesh;
}

EngineeringExamples &EngineeringSuiteState::examples_for(const DocumentIdentityMeta &doc, const std::string &mesh) {
    if (!matches(doc, mesh)) {
        cache_ = std::make_unique<EngineeringExamples>();
        cache_->project = doc.project_id;
        cache_->revision = doc.revision_id;
        cache_->input_digest = doc.engineering_input_sha256;
        cache_->mesh_digest = mesh;
    }
    return *cache_;
}

std::optional<std::filesystem::path> VerificationJob::export_report(const WorkerIPC &ipc) const {
    if (!report || report->markdown_summary.empty() || report->json_summary.empty()) return std::nullopt;
    const auto dir = ipc.exports_dir() / "vv_dossiers" / lab::generate_uuid_v4();
    std::error_code ec;
    if (!std::filesystem::create_directories(lab::to_fs_path(dir), ec)) return std::nullopt;
    if (lab::atomic_write_file(dir / "vv_dossier.md", report->markdown_summary).ok &&
        lab::atomic_write_file(dir / "vv_dossier.json", report->json_summary).ok) return dir;
    std::filesystem::remove_all(lab::to_fs_path(dir), ec);
    return std::nullopt;
}

void VerificationJob::start() {
    if (running()) return;
    report.reset();
    stop_ = std::stop_source{};
    try {
        task_ = std::async(std::launch::async, [token = stop_.get_token()] {
            return lab::run_canonical_vv_dossiers(token);
        });
        message = "Running numerical verification on reference fixtures.";
    } catch (const std::exception &err) {
        message = std::string("Verification could not start. ") + err.what();
    }
}

void VerificationJob::poll() {
    if (!running() || task_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
    try {
        auto result = task_.get();
        if (!stop_.stop_requested()) {
            report = std::move(result);
            message = report->core_math_and_conservation_passed
                          ? "Core MMS and conservation checks passed. Review individual GCI results."
                          : "Verification completed with failures.";
            return;
        }
    } catch (const std::exception &err) {
        if (!stop_.stop_requested()) {
            message = std::string("Verification failed. ") + err.what();
            return;
        }
    }
    message = "Verification cancelled.";
}

void VerificationJob::cancel_and_wait() {
    cancel();
    if (running()) {
        task_.wait();
        task_ = {};
    }
}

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
    const DocumentIdentityMeta *doc_meta) {
    auto &verification = suite.verification;
    verification.poll();
    if (!ImGui::IsAnyItemActive()) suite.active_edit_id = 0;
    if (!params.show_engineering_suites || !doc_meta) {
        return;
    }
    ImGui::SetNextWindowSize(ImVec2(760.0f, 560.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Full-Spectrum Engineering Suites (Viscous 3D CFD, NL-FEA, Class-A, PDM)", &params.show_engineering_suites)) {
        ImGui::End();
        return;
    }
    auto &examples = suite.examples_for(*doc_meta, scene.analysis_mesh_sha256);
    ImGui::TextWrapped("Development calculations. Example results provide no physical signoff.");
    ImGui::PushTextWrapPos(0.0f);
    const auto fmt_na = [](double x, const char *fmt) -> std::string {
        if (!std::isfinite(x)) return "N/A";
        char buf[64];
        std::snprintf(buf, sizeof(buf), fmt, x);
        return std::string(buf);
    };
    bool changed = false;
    const auto edit = [&](auto &field, auto draw) {
        auto value = field;
        if (!draw(&value) || value == field) return false;
        const auto id = ImGui::IsItemActive() ? ImGui::GetItemID() : 0;
        if (!id || id != suite.active_edit_id) push_undo();
        suite.active_edit_id = id;
        field = value;
        changed = true;
        return true;
    };
    const auto slider = [&](const char *label, float &field, float low, float high, const char *format) {
        edit(field, [&](float *value) {
            return ImGui::SliderFloat(label, value, low, high, format, ImGuiSliderFlags_AlwaysClamp);
        });
    };
    const auto tolerance = [&](const char *label, float &field) {
        edit(field, [&](float *value) {
            if (!ImGui::InputFloat(label, value, 0.0f, 0.0f, "%.1e") || !std::isfinite(*value)) return false;
            *value = std::clamp(*value, 1e-7f, 1e-1f);
            return true;
        });
    };
    if (ImGui::BeginTabBar("EngSuitesTabs")) {
        const int target_tab = params.suites_active_tab;

        if (ImGui::BeginTabItem("Viscous 3D CFD", nullptr, (target_tab == 0) ? ImGuiTabItemFlags_SetSelected : 0)) {
            if (target_tab == 0) params.suites_active_tab = -1;
            const char *closures[] = {"Laminar Navier-Stokes", "RANS k-omega SST (Menter)", "DDES Hybrid RANS-LES", "Smagorinsky LES"};
            const char *grids[] = {"Coarse (24x14x12)", "Medium (32x18x14)", "Fine (44x24x18)"};
            edit(params.viscous_cfd_closure, [&](int *v) { return ImGui::Combo("Turbulence Closure", v, closures, 4); });
            int grid = params.viscous_cfd_res;
            if (edit(grid, [&](int *v) { return ImGui::Combo("FVM Grid Resolution", v, grids, 3); })) {
                params.set_viscous_grid(grid);
            }
            edit(params.viscous_cfd_max_iters, [](int *v) {
                return ImGui::SliderInt("Max Outer Iterations", v, 40, 2000, "%d", ImGuiSliderFlags_AlwaysClamp);
            });
            tolerance("Momentum Tol", params.viscous_cfd_mom_tol);
            tolerance("Continuity Tol", params.viscous_cfd_cont_tol);
            slider("CHT Wall Heat Flux (W/m2)", params.wall_heat_flux_w_m2, 0.0f, 4500.0f, "%.0f");
            slider("Inlet Turbulence Tu (%)", params.cfd_turbulence_intensity_pct, 0.1f, 20.0f, "%.2f %%");
            slider("Wall Roughness ks (mm)", params.cfd_wall_roughness_mm, 0.0f, 2.5f, "%.3f mm");
            slider("Outlet Gauge Pressure (Pa)", params.cfd_outlet_gauge_pa, -250.0f, 250.0f, "%.1f Pa");
            edit(params.cfd_include_rotors, [](bool *v) { return ImGui::Checkbox("Couple Rotor Actuator Disks in 3D FVM", v); });
            if (ImGui::Button("Solve 3D Viscous Navier-Stokes (C++20)") && run_viscous_3d_cfd) {
                run_viscous_3d_cfd();
            }
            ImGui::SameLine();
            if (ImGui::Button("View y+ / Cf Map")) {
                shading_mode = ShadingMode::ViscousYPlusThermal;
                rebuild_geometry();
            }
            ImGui::SameLine();
            if (ImGui::Button("View Cp Contour")) {
                shading_mode = ShadingMode::SurfaceCp;
                rebuild_geometry();
            }
            if (cfd_fea.has_viscous_3d && ImGui::Button("Export Volumetric .vtk (ParaView)") && export_viscous_vtk) {
                export_viscous_vtk();
            }
            ImGui::Separator();
            if (!cfd_fea.cfd_mesh_refusal_reason.empty()) {
                ImGui::TextColored(ImVec4(0.88f, 0.18f, 0.14f, 1.0f), "%s", cfd_fea.cfd_mesh_refusal_reason.c_str());
            }
            if (cfd_fea.has_viscous_3d) {
                const auto &v = cfd_fea.viscous_res;
                const std::string status_str = v.converged ? "CONVERGED" : ("NOT CONVERGED (" + v.termination_reason + ")");
                if (!v.converged) {
                    ImGui::TextColored(ImVec4(0.95f, 0.25f, 0.20f, 1.0f),
                                       "NOT CONVERGED (%s): Do not treat iterative residual or forces as stationary solution.",
                                       v.termination_reason.c_str());
                }
                if (v.mach_inf > 0.30) {
                    ImGui::TextColored(ImVec4(0.95f, 0.45f, 0.15f, 1.0f),
                                       "WARNING: M=%.2f > 0.30 — Viscous 3D SIMPLE is incompressible screening only (use Coupled Comp-RANS).",
                                       v.mach_inf);
                }
                if (v.actual_bl_prism_cells == 0) {
                    ImGui::TextColored(ImVec4(0.92f, 0.62f, 0.18f, 1.0f),
                                       "Note: Cut-cell / wall-modeled hexcore mesh (0 body-fitted prism BL layers; no BL y+=1 guarantee).");
                }
                ImGui::Text("Mesh: %s | Grid: %dx%dx%d | Fluid=%d Solid=%d Cut=%d Prism=%d WallFaces=%d | Stab=%s | Redist=%s (%s, maxErr=%.1e)",
                            v.mesh_type_label.c_str(), v.nx, v.ny, v.nz,
                            v.fluid_cells, v.solid_cells, v.cut_cells, v.actual_bl_prism_cells, v.wall_face_count,
                            v.stabilization_policy_label.c_str(),
                            v.redistribution_method_label.c_str(),
                            v.redistribution_conservation_ok ? "ConsOK" : "ConsFAIL",
                            v.redistribution_max_abs_err);
                ImGui::Text("Spacing dx=[%.2e..%.2e] avg=%.2e | Bounds/Map=%s | VolPartErr=%s",
                            v.min_dx_m, v.max_dx_m, v.avg_dx_m,
                            (v.axis_bounds_valid && v.mesh_mapping_verified) ? "VERIFIED" : v.mesh_mapping_error.c_str(),
                            fmt_na(v.volume_partition_residual_rel, "%.2e").c_str());
                ImGui::Text("Geom: VolErr=%s AreaErr=%s MaxClosure=%.2e | Closure=%s (%s) | Visc=%s Eddy=%s",
                            fmt_na(v.volume_error_rel, "%.4f").c_str(),
                            fmt_na(v.area_error_rel, "%.4f").c_str(),
                            v.max_closure_error,
                            v.executed_closure.c_str(),
                            v.turbulence_equation_status.c_str(),
                            v.effective_viscosity_model.c_str(),
                            v.eddy_viscosity_enabled ? "ON" : "OFF");
                ImGui::Text("Wall=%s (WF=%s y+_app=%s) | Comp=%s | BC=%s | Fallback=%s%s",
                            v.wall_treatment_label.c_str(),
                            v.wall_function_active ? "YES" : "NO",
                            v.y_plus_applicable ? "YES" : "NO",
                            v.compressibility_treatment_label.c_str(),
                            v.boundary_condition_label.c_str(),
                            v.fallback_occurred ? "YES:" : "NO",
                            v.fallback_occurred ? v.fallback_reason.c_str() : "");
                ImGui::Text("Statuses: Admiss=%s IterConv=%s Cons=%s SpatialQual=%s ModelApp=%s PhysVal=%s",
                            v.numerical_admissibility_ok ? "OK" : "FAIL",
                            v.converged ? "YES" : "NO",
                            v.conservation_ok ? "OK" : "FAIL",
                            v.spatial_convergence_qualified ? "QUAL" : "NO",
                            v.model_applicability_ok ? "OK" : "OOD",
                            v.physical_validation_ok ? "VAL" : "UNVAL");
                ImGui::Text("Run: %s (%d iters) | Re=%.2e M_inf=%.3f",
                            status_str.c_str(), v.iterations_run, v.reynolds, v.mach_inf);
                ImGui::Text("Cont %s->%s (recomp=%s, projFlux=%s) | Mom %s->%s (recomp=%s)",
                            fmt_na(v.continuity_residual_initial, "%.2e").c_str(),
                            fmt_na(v.continuity_residual, "%.2e").c_str(),
                            fmt_na(v.recomputed_final_cont_residual, "%.2e").c_str(),
                            fmt_na(v.cont_flux_projected.l2_norm, "%.2e").c_str(),
                            fmt_na(v.momentum_residual_initial, "%.2e").c_str(),
                            fmt_na(v.momentum_residual, "%.2e").c_str(),
                            fmt_na(v.recomputed_final_momentum_residual, "%.2e").c_str());
                ImGui::Text("PhysMom: extL2=%s N accelL2=%s m/s2 normL2=%s (nearWall=%s cut=%s reg=%s) | dCL=%s dCD=%s",
                            fmt_na(v.phys_mom_ext_l2_n, "%.2e").c_str(),
                            fmt_na(v.phys_mom_accel_l2_m_s2, "%.2e").c_str(),
                            fmt_na(v.phys_mom_norm_l2, "%.2e").c_str(),
                            fmt_na(v.phys_mom_near_wall_l2, "%.2e").c_str(),
                            fmt_na(v.phys_mom_cut_cell_l2, "%.2e").c_str(),
                            fmt_na(v.phys_mom_regular_cell_l2, "%.2e").c_str(),
                            fmt_na(v.cl_tail_delta, "%.2e").c_str(),
                            fmt_na(v.cd_tail_delta, "%.2e").c_str());
                ImGui::Text("ContStages L2: prePP=%.2e postPP=%.2e postRed=%.2e afterBC=%.2e final=%.2e",
                            v.cont_before_pp.l2_norm, v.cont_after_pp_pre_redist.l2_norm,
                            v.cont_after_redist.l2_norm, v.cont_after_bc.l2_norm, v.cont_final.l2_norm);
                if (v.coeffs_available) {
                    const float min_cp = v.tri_cp.empty() ? 0.0f : *std::min_element(v.tri_cp.begin(), v.tri_cp.end());
                    ImGui::Text("CL=%.4f CD=%.5f (Pres=%.5f Fric=%.5f Wave=%.5f) | Cp_min=%.3f Cf_mean=%.5f",
                                v.cl, v.cd_total, v.cd_pressure, v.cd_friction, v.cd_wave, min_cp, v.mean_cf);
                    ImGui::Text("Force=(L=%.2f, Y=%.2f, D=%.2f) N | Moment=(%.2f, %.2f, %.2f) N-m | Cm=(%.4f, %.4f, %.4f)",
                                v.lift_n, v.side_force_n, v.drag_n,
                                v.moment_nm[0], v.moment_nm[1], v.moment_nm[2],
                                v.cm[0], v.cm[1], v.cm[2]);
                } else {
                    ImGui::TextDisabled("Coefficients: N/A (zero dynamic pressure or invalid reference area)");
                }
                if (v.wall_y_plus_available && v.y_plus_applicable) {
                    ImGui::Text("Wall d_w,min=%.2e m | y+: min=%.1f mean=%.1f p95=%.1f max=%.1f | Sep=%.1f%% Tw=%.1f K",
                                v.min_wall_distance_m, v.min_y_plus, v.mean_y_plus, v.p95_y_plus, v.max_y_plus,
                                v.separation_frac * 100.0, v.max_wall_temp_k);
                } else if (std::isfinite(v.min_wall_distance_m)) {
                    ImGui::TextDisabled("Wall d_w,min=%.2e m | y+: N/A (%s) | Sep=%.1f%% Tw=%.1f K",
                                        v.min_wall_distance_m, v.y_plus_applicable ? "not sampled" : "laminar/no-WF",
                                        v.separation_frac * 100.0, v.max_wall_temp_k);
                } else {
                    ImGui::TextDisabled("Wall d_w / y+: N/A | Sep=%.1f%% Tw=%.1f K",
                                        v.separation_frac * 100.0, v.max_wall_temp_k);
                }
                ImGui::Text("Conservation: RawMass=%.3f%% CorrMass=%.3f%% (m_scale=%.4f) | Mom3D=%.2f%% (%.2f,%.2f,%.2f%%) | Clamps=%d",
                            v.raw_mass_imbalance_pct, v.mass_imbalance_pct, v.last_outlet_m_scale,
                            v.momentum_imbalance_vec_pct,
                            v.momentum_imbalance_xyz_pct[0], v.momentum_imbalance_xyz_pct[1], v.momentum_imbalance_xyz_pct[2],
                            v.clamp_activations);
                ImGui::Text("Force Balance CV [%s]: PhysCD=%s DiscCD=%s | epsF*=(%s,%s) | TightCD=%s",
                            lab::diagnostic_state_str(v.outer_cv_report.status),
                            fmt_na(v.outer_cv_report.phys_cv_cd, "%.5f").c_str(),
                            fmt_na(v.outer_cv_report.disc_cv_cd, "%.5f").c_str(),
                            fmt_na(v.outer_cv_report.eps_f_star_phys, "%.4f").c_str(),
                            fmt_na(v.outer_cv_report.eps_f_star_disc, "%.4f").c_str(),
                            fmt_na(v.tight_cv_report.phys_cv_cd, "%.5f").c_str());
                ImGui::Text("DDES Strouhal=%.3f | Q-Criterion Vortex Cores=%zu | Slice Cells=%zu",
                            v.strouhal_estimate, v.q_vortex_cores.size(), v.slice_cells.size());
            } else {
                ImGui::TextDisabled("Click 'Solve 3D Viscous Navier-Stokes' to solve 3D RANS SST / DDES / LES directly on the loaded mesh.");
            }
            if (ImGui::Button("Compare NACA 0012 lift (NASA TM-4074, Python)") && ipc != nullptr) {
                std::ostringstream js;
                js << "{\n  \"airspeed_m_s\": " << params.airspeed_m_s << ",\n"
                   << "  \"alpha_deg\": " << params.alpha_deg << ",\n"
                   << "  \"wingspan_m\": " << params.wingspan_m << ",\n"
                   << "  \"root_chord_m\": " << params.root_chord_m << ",\n"
                   << "  \"closure\": \"RANS_KW_SST\"\n}";
                export_banner = ipc->launch_python_command("viscous-3d-cfd", js.str())
                                    ? "Independent 2D section screening at the nearest measured angle. The model omits grit effects."
                                    : ipc->snapshot_status().summary_line;
            }
            ImGui::EndTabItem();
        }

        if (ImGui::BeginTabItem("NL FEA & Plies", nullptr, (target_tab == 1) ? ImGuiTabItemFlags_SetSelected : 0)) {
            if (target_tab == 1) params.suites_active_tab = -1;
            const char *nl_modes[] = {
                "Total Lagrangian Nonlinear C3D8",
                "J2 Elasto-Plastic Radial Return",
                "Progressive Composite CDM (Hashin/Tsai-Wu)",
                "Explicit Bird-Strike & Penalty Contact",
            };
            edit(params.nonlinear_fea_mode, [&](int *v) { return ImGui::Combo("Solver Formulation", v, nl_modes, 4); });
            slider("Maneuver Load Factor (g)", params.fea_load_factor_g, 1.0f, 14.0f, "%.1f g");
            if (params.nonlinear_fea_mode == 3) {
                slider("Bird/Hail Speed (m/s)", params.bird_velocity_m_s, 10.0f, 180.0f, "%.0f m/s");
                slider("Impactor Mass (kg)", params.bird_mass_kg, 0.05f, 3.60f, "%.2f kg");
            }
            ImGui::Separator();
            ImGui::Text("Composite Layup Stack (%zu plies):", params.composite_plies.size());
            const auto add_ply = [&](const char *label, const lab::CompositePlySpec &ply) {
                if (ImGui::SmallButton(label)) {
                    push_undo();
                    params.composite_plies.push_back(ply);
                    changed = true;
                }
                ImGui::SameLine();
            };
            add_ply("+0 deg", {"T700_EPOXY_UD", 0.0, 0.15});
            add_ply("+45 deg", {"T700_EPOXY_UD", 45.0, 0.15});
            add_ply("-45 deg", {"T700_EPOXY_UD", -45.0, 0.15});
            add_ply("+90 deg", {"T700_EPOXY_UD", 90.0, 0.15});
            add_ply("+Nomex Core", {"NOMEX_HRH10_CORE", 0.0, 3.0});
            if (ImGui::SmallButton("Pop Ply") && params.composite_plies.size() > 2) {
                push_undo();
                params.composite_plies.pop_back();
                changed = true;
            }

            if (ImGui::Button("Run Nonlinear / Composite FEA (C++20)") && run_nonlinear_fea) {
                run_nonlinear_fea();
            }
            ImGui::SameLine();
            if (ImGui::Button("View Damage / Plasticity")) {
                shading_mode = ShadingMode::PlasticCompositeDamage;
                rebuild_geometry();
            }
            ImGui::Separator();
            ImGui::PushTextWrapPos(0.0f);
            if (cfd_fea.has_nonlinear_fea) {
                const auto &nf = cfd_fea.nonlinear_res;
                ImGui::Text("Element: %s | Model: %s | Load: %s",
                            nf.element_type_label.c_str(), nf.material_model_label.c_str(), nf.load_source_label.c_str());
                ImGui::Text("BC: %s | Term=%s | EqVerified=%s | Accepted=%s",
                            nf.boundary_condition_label.c_str(), nf.termination_reason.c_str(),
                            nf.equilibrium.equilibrium_verified ? "YES" : "NO",
                            nf.authoritative_result_accepted ? "YES" : "NO");
                ImGui::Text("Mesh: %d C3D8 hex (%d nodes) | Steps=%d | Clamps=%d | PostNR=%s",
                            nf.n_elements, nf.n_nodes, nf.load_steps_completed, nf.clamp_activations, fmt_na(nf.final_post_update_res_ratio, "%.2e").c_str());
                ImGui::Text("Mass=%.3f kg | Reaction=(%.1f, %.1f, %.1f) N | EnergyDisc=%s",
                            nf.equilibrium.structural_mass_kg,
                            nf.equilibrium.reaction_force_total_n[0],
                            nf.equilibrium.reaction_force_total_n[1],
                            nf.equilibrium.reaction_force_total_n[2],
                            fmt_na(nf.equilibrium.energy_equilibrium_discrepancy_j, "%.2e J").c_str());
                ImGui::Text("Disp=%.4g mm (NL/Lin=%.3fx) | VM Gauss=%.4g / ElemAvg=%.4g / Nodal=%.4g MPa | EqP=%.4g",
                            nf.max_disp_mm, nf.geometric_nonlinear_ratio,
                            nf.equilibrium.peak_vm_gauss_mpa, nf.equilibrium.peak_vm_elem_avg_mpa,
                            nf.equilibrium.peak_vm_nodal_extrap_mpa, nf.peak_eq_plastic_strain);
                char fos_s[48], fpf_s[48], lpf_s[48], ilss_s[48];
                if (nf.structural_fos_available && std::isfinite(nf.structural_fos)) std::snprintf(fos_s, sizeof(fos_s), "%.2fx", nf.structural_fos);
                else std::snprintf(fos_s, sizeof(fos_s), "%s", nf.structural_fos_status.c_str());
                if (nf.fpf_observed && std::isfinite(nf.fpf_load_factor)) std::snprintf(fpf_s, sizeof(fpf_s), "%.2fx", nf.fpf_load_factor);
                else std::snprintf(fpf_s, sizeof(fpf_s), "%s", nf.fpf_status.c_str());
                if (nf.lpf_observed && std::isfinite(nf.lpf_ultimate_factor)) std::snprintf(lpf_s, sizeof(lpf_s), "%.2fx", nf.lpf_ultimate_factor);
                else std::snprintf(lpf_s, sizeof(lpf_s), "%s", nf.lpf_status.c_str());
                if (nf.interlaminar_shear_available && std::isfinite(nf.peak_interlaminar_tau_mpa)) std::snprintf(ilss_s, sizeof(ilss_s), "%.1f MPa", nf.peak_interlaminar_tau_mpa);
                else std::snprintf(ilss_s, sizeof(ilss_s), "%s", nf.interlaminar_shear_status.c_str());
                ImGui::Text("CLT Ex=%.1f Ey=%.1f GPa | FoS=%s | FPF=%s | LPF=%s | ILSS=%s",
                            nf.eff_ex_gpa, nf.eff_ey_gpa, fos_s, fpf_s, lpf_s, ilss_s);
                if (!nf.authoritative_result_accepted) {
                    ImGui::TextColored(ImVec4(1.0f, 0.72f, 0.25f, 1.0f),
                                       "Advisory Only: applicability=%s%s%s",
                                       nf.constitutive_applicability_status.c_str(),
                                       nf.exploratory_unqualified_cfd_load ? " [UNQUALIFIED_CFD_LOAD]" : "",
                                       nf.used_synthetic_teaching_load ? " [SYNTHETIC_DEMO_LOAD]" : "");
                }
                if (nf.peak_contact_force_n > 0.0) {
                    ImGui::Text("Impact Contact: Force=%.0f N | Peak Decel=%.1f g | Residual Dent=%s",
                                nf.peak_contact_force_n, nf.peak_impact_accel_g, fmt_na(nf.residual_dent_mm, "%.4g mm").c_str());
                }
                if (ImGui::BeginChild("##ply_tbl", ImVec2(0.0f, 125.0f), true)) {
                    for (const auto &pr : nf.ply_report) {
                        ImGui::TextWrapped("#%d %s (%+.0f deg): s1=%.4g s2=%.4g MPa | TW=%.4g Hash=%.4g [%s]",
                                    pr.ply_index, pr.material.c_str(), pr.angle_deg,
                                    pr.sigma1_mpa, pr.sigma2_mpa, pr.tsai_wu_fi, pr.hashin_fi, pr.controlling_mode.c_str());
                    }
                }
                ImGui::EndChild();
            } else if (cfd_fea.has_conformal_fea) {
                const auto &cf = cfd_fea.last_conformal_fea_res;
                ImGui::Text("Conformal 3D FEA: %s | %s | %s | BC=%s",
                            cf.element_type_label.c_str(), cf.material_model_label.c_str(),
                            cf.load_source_label.c_str(), cf.boundary_condition_label.c_str());
                ImGui::Text("Term=%s | Mass=%.3f kg | FreeRes=%.2e | ForceBalErr=%.2e N | Eq=%s",
                            cf.termination_reason.c_str(), cf.equilibrium.structural_mass_kg,
                            cf.equilibrium.free_dof_rel_residual, cf.equilibrium.force_balance_discrepancy_n,
                            cf.equilibrium.equilibrium_verified ? "OK" : "FAIL");
                ImGui::Text("Disp=%.4g mm | VM Gauss=%.4g / ElemAvg=%.4g / Nodal=%.4g MPa | Accepted=%s",
                            cf.max_disp_mm, cf.equilibrium.peak_vm_gauss_mpa,
                            cf.equilibrium.peak_vm_elem_avg_mpa, cf.equilibrium.peak_vm_nodal_extrap_mpa,
                            cf.authoritative_result_accepted ? "YES" : "NO");
            } else {
                ImGui::TextDisabled("Click 'Run Nonlinear / Composite FEA' to solve Total Lagrangian, J2 plasticity, Hashin CDM, or Bird-Strike.");
            }
            ImGui::PopTextWrapPos();
            ImGui::EndTabItem();
        }

        if (ImGui::BeginTabItem("Class-A & PDM Vault")) {
            edit(params.show_class_a_gordon, [&](auto *value) {
                return ImGui::Checkbox("Attach Class-A Gordon NURBS Fairing", value);
            });
            if (ImGui::Button("Zebra Stripes (G2/G3)")) {
                shading_mode = ShadingMode::ZebraStripes;
                rebuild_geometry();
            }
            ImGui::SameLine();
            if (ImGui::Button("Mean Curvature H")) {
                shading_mode = ShadingMode::SurfaceCurvature;
                rebuild_geometry();
            }
            ImGui::SameLine();
            if (ImGui::Button("OCCT Class-A Audit & STEP") && ipc != nullptr) {
                const auto ca_dir = ipc->exports_dir() / "class_a_surface" / lab::generate_uuid_v4();
                std::ostringstream js;
                js << "{\n  \"length_m\": " << std::max(0.4f, params.fuselage_length_m) << ",\n"
                   << "  \"width_m\": " << std::max(0.14f, params.fuselage_radius_m * 2.2f) << ",\n"
                   << "  \"export_dir\": \"" << ca_dir.generic_string() << "\"\n}";
                export_banner = ipc->launch_python_command("class-a-surface", js.str())
                                    ? ("OCCT Class-A Gordon NURBS + G0/G1/G2 audit queued -> " + ca_dir.string())
                                    : ipc->snapshot_status().summary_line;
            }
            const auto ga = lab::build_class_a_gordon_patch(
                std::max(0.45, static_cast<double>(params.fuselage_length_m) * 0.72),
                std::max(0.14, static_cast<double>(params.fuselage_radius_m) * 2.2),
                std::max(0.05, static_cast<double>(params.fuselage_radius_m) * 0.95),
                0.22, 16, 12);
            ImGui::Text("Gordon Spine Continuity: G0 Gap=%.4f mm | G1 Kink=%.4f deg | dKappa=%.4f (%s)",
                        ga.max_g0_gap_mm, ga.max_g1_kink_deg, ga.max_g2_curv_jump, ga.g2_class_a_ok ? "CLASS-A OK" : "CHECK");

            ImGui::Separator();
            ImGui::Text("Offline PDM/PLM Vault (Immutable Revisions, Checkout Locks & ECOs):");
            char user_buf[64]{};
            std::snprintf(user_buf, sizeof(user_buf), "%s", params.pdm_user.c_str());
            if (ImGui::InputText("Author / Reviewer", user_buf, sizeof(user_buf))) {
                params.pdm_user = user_buf;
            }
            auto run_pdm = [&](const char *act) {
                if (!ipc) return;
                if (!doc_meta || !lab::is_valid_uuid(doc_meta->project_id)) {
                    export_banner = "Open or create a project before using its PDM vault.";
                    return;
                }
                const auto project_vault = lab::resolve_writable_state_dir(ipc->repo_root(), "pdm") /
                                           doc_meta->project_id;
                const auto vault_dir = project_vault.generic_u8string();
                const lab::json::Value request{lab::json::Object{
                    {"action", act},
                    {"item_id", "AIRFRAME-TOP"},
                    {"user", params.pdm_user},
                    {"name", params.project_name},
                    {"wingspan_m", static_cast<double>(params.wingspan_m)},
                    {"mass_kg", std::max(0.2, evidence.total_mass_kg)},
                    {"vault_dir", std::string(vault_dir.begin(), vault_dir.end())},
                }};
                export_banner = ipc->launch_python_command("plm-vault-action", lab::json::serialize_pretty(request))
                                    ? (std::string("PDM Vault: ") + act + " queued")
                                    : ipc->snapshot_status().summary_line;
            };
            if (ImGui::Button("Init / Inspect")) run_pdm("inspect");
            ImGui::SameLine();
            if (ImGui::Button("Check Out Lock")) run_pdm("checkout");
            ImGui::SameLine();
            if (ImGui::Button("Check In New Rev")) run_pdm("checkin");
            if (ImGui::Button("Emit ECO Diff")) run_pdm("eco");
            ImGui::SameLine();
            if (ImGui::Button("Promote Lifecycle")) run_pdm("promote");
            ImGui::SameLine();
            if (ImGui::Button("Sync Pack (.aeropdm)")) run_pdm("export_delta_pack");
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Poly-FVM, Hypersonic & Planing")) {

            ImGui::Text("1. Reference box mesh with project airspeed (minimum 4 m/s)");
            if (ImGui::Button("Solve Unstructured Poly-FVM (C++20)")) {
                lab::UnstructuredFvmConfig ucfg;
                ucfg.nx_div = 10; ucfg.ny_div = 5; ucfg.nz_div = 5;
                ucfg.airspeed_m_s = std::max(4.0f, params.airspeed_m_s);
                examples.poly_res = lab::solve_unstructured_poly_fvm(ucfg);
                export_banner = examples.poly_res.valid ? "Solved reference tet/polyhedral FVM box" : "Unstructured FVM check failed";
            }
            if (examples.poly_res.valid) {
                ImGui::SameLine();
                if (ImGui::Button("Export .vtu (ParaView XML)")) {
                    const auto exp_dir = ipc ? ipc->exports_dir() : lab::resolve_writable_state_dir({}, "exports");
                    std::error_code ec;
                    lab::create_directories_long_safe(exp_dir, ec);
                    const auto vtu_p = exp_dir / "unstructured_poly_fvm.vtu";
                    export_banner = lab::export_unstructured_vtu(examples.poly_res, vtu_p.string())
                                        ? (std::string("Exported ParaView XML UnstructuredGrid -> ") + vtu_p.string())
                                        : "Failed to write .vtu";
                }
                ImGui::Text("Cells: %d Tets + %d Hex/Poly | Faces=%d | GG Grad Err=%.2e | Mass Imb=%.2f%% | dP=%.1f Pa",
                            examples.poly_res.n_tet_cells, examples.poly_res.n_poly_cells, examples.poly_res.n_faces,
                            examples.poly_res.green_gauss_linear_error, examples.poly_res.mass_flux_imbalance_pct, examples.poly_res.pressure_drop_pa);
            }

            ImGui::Separator();
            ImGui::Text("2. 5-Species Equilibrium Hypersonic Real-Gas & Fay-Riddell TPS Heating:");
            if (ImGui::SliderFloat("Hypersonic Mach", &examples.hs_mach, 3.0f, 25.0f, "M %.1f")) examples.hs_res = {};
            if (ImGui::SliderFloat("Altitude (km)", &examples.hs_alt_km, 15.0f, 85.0f, "%.1f km")) examples.hs_res = {};
            if (ImGui::SliderFloat("Nose Radius (m)", &examples.hs_nose_r, 0.02f, 0.60f, "%.2f m")) examples.hs_res = {};
            if (ImGui::Button("Evaluate Real-Gas Aerothermodynamics")) {
                lab::HypersonicRealGasParams hp;
                hp.mach = examples.hs_mach; hp.altitude_km = examples.hs_alt_km; hp.nose_radius_m = examples.hs_nose_r;
                examples.hs_res = lab::evaluate_hypersonic_real_gas(hp);
            }
            if (examples.hs_res.valid) {
                ImGui::Text("gamma_eff=%.3f | T0_ideal=%.0f K -> T0_real=%.0f K | rho2/rho1=%.2f | P0=%.1f kPa",
                            examples.hs_res.gamma_eff, examples.hs_res.ideal_gas_stagnation_t_k, examples.hs_res.real_gas_stagnation_t_k,
                            examples.hs_res.normal_shock_density_ratio, examples.hs_res.stagnation_pressure_kpa);
                ImGui::Text("Species Y: N2=%.3f O2=%.3f NO=%.3f O=%.3f N=%.3f | q_tot=%.1f W/cm2 | Tw=%.0f K",
                            examples.hs_res.y_n2, examples.hs_res.y_o2, examples.hs_res.y_no, examples.hs_res.y_o_atom, examples.hs_res.y_n_atom,
                            examples.hs_res.total_stagnation_heat_w_cm2, examples.hs_res.radiation_eq_wall_temp_k);
            }

            ImGui::Separator();
            ImGui::Text("3. Seaplane planing screen (Development)");
            ImGui::TextWrapped("Prescribed free surface and local load correlations.");
            if (ImGui::SliderFloat("Hull Speed (m/s)", &examples.vof_speed, 4.0f, 32.0f, "%.1f m/s")) examples.vof_res = {};
            if (ImGui::SliderFloat("Hull Trim (deg)", &examples.vof_trim, 1.5f, 14.0f, "%.1f deg")) examples.vof_res = {};
            if (ImGui::SliderFloat("Deadrise (deg)", &examples.vof_dead, 0.0f, 35.0f, "%.1f deg")) examples.vof_res = {};
            if (ImGui::Button("Evaluate seaplane planing screen")) {
                lab::VofPlaningParams vp;
                vp.speed_m_s = examples.vof_speed; vp.trim_deg = examples.vof_trim; vp.deadrise_deg = examples.vof_dead;
                examples.vof_res = lab::solve_vof_seaplane_planing(vp);
            }
            if (examples.vof_res.valid) {
                ImGui::Text("Cv=%.2f | Lift estimate %.1f N", examples.vof_res.froude_beam, examples.vof_res.vof_hydro_lift_n);
                ImGui::Text("Savitsky-form estimate %.1f N", examples.vof_res.savitsky_lift_n);
                ImGui::Text("Difference %.1f%% of reference", examples.vof_res.lift_difference_pct_of_reference);
                ImGui::Text("Drag estimate %.1f N | Prescribed crest %.3f mm",
                            examples.vof_res.vof_hydro_drag_n, examples.vof_res.wave_crest_m * 1000.0);
            }

            ImGui::Separator();
            ImGui::Text("4. Composite Hygrothermal Swelling & Norton-Bailey Creep:");
            if (ImGui::SliderFloat("Service Temp (C)", &examples.hyg_temp, 20.0f, 200.0f, "%.0f C")) examples.hyg_res = {};
            if (ImGui::SliderFloat("Moisture Uptake (%)", &examples.hyg_moist, 0.0f, 2.5f, "%.2f %%")) examples.hyg_res = {};
            if (ImGui::SliderFloat("Service Exposure (h)", &examples.hyg_hrs, 100.0f, 10000.0f, "%.0f hr")) examples.hyg_res = {};
            if (ImGui::Button("Evaluate Hygrothermal + Creep")) {
                lab::HygrothermalCreepParams hcp;
                hcp.temp_c = examples.hyg_temp; hcp.moisture_pct = examples.hyg_moist; hcp.exposure_hours = examples.hyg_hrs;
                examples.hyg_res = lab::evaluate_hygrothermal_creep(hcp);
            }
            if (examples.hyg_res.valid) {
                ImGui::Text("Swelling=%.0f ue | Mismatch=%.1f MPa | Wet Tg Margin=%.1f C | Creep=%.1f ue | FoS=%.2f [%s]",
                            examples.hyg_res.hygro_swelling_strain_ue, examples.hyg_res.thermal_mismatch_stress_mpa,
                            examples.hyg_res.wet_tg_margin_c, examples.hyg_res.norton_creep_strain_ue,
                            examples.hyg_res.net_safety_factor, examples.hyg_res.durability_ok ? "OK" : "DERATE");
            }
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("4-Way FSI, ES-EKF & Swarm")) {

            ImGui::TextWrapped("Reduced wing example using span, root chord, incidence, heat flux and airspeed "
                               "(minimum 8 m/s). Mechanism, environment, sensor, swarm and endurance runs use fixtures.");
            if (ImGui::Button("Run 4-Way Coupled Aero-FEA-Thermal-Power")) {
                lab::Coupled4WayParams cp;
                cp.airspeed_m_s = std::max(8.0f, params.airspeed_m_s);
                cp.alpha_deg = params.alpha_deg;
                cp.wingspan_m = params.wingspan_m;
                cp.root_chord_m = params.root_chord_m;
                cp.wall_heat_flux_w_m2 = params.wall_heat_flux_w_m2;
                examples.c4_res = lab::solve_coupled_4way_multiphysics(cp);
            }
            ImGui::SameLine();
            if (ImGui::Button("Run Dynamic Closed-Loop Mates Sweep")) {
                examples.dm_res = lab::solve_dynamic_mechanism_trajectory(220.0, 420.0, 36);
            }
            ImGui::SameLine();
            if (ImGui::Button("Run Coupled Environmental Suite (4 Cases)")) {
                examples.env_rep = lab::run_coupled_aircraft_environment_suite();
            }
            if (examples.c4_res.valid) {
                ImGui::Text("4-Way FSI (%d it, rho=%.3f): RigidL=%.1f N -> ElasticL=%.1f N | TipW=%.2f mm Twist=%.2f deg | Vbus=%.2f V",
                            examples.c4_res.fsi_iterations, examples.c4_res.air_density_used_kg_m3, examples.c4_res.rigid_lift_n, examples.c4_res.elastic_lift_n,
                            examples.c4_res.tip_deflection_mm, examples.c4_res.tip_twist_deg, examples.c4_res.battery_bus_voltage_v);
            } else if (examples.c4_res.battery_voltage_collapse || examples.c4_res.twist_diverged) {
                ImGui::Text("4-Way FSI REFUSED: %s", examples.c4_res.termination_reason.c_str());
            }
            if (examples.dm_res.valid) {
                ImGui::Text("Dynamic Mechanism (%d stations): PeakPin=%.1f N | CrankTau=%.2f Nm | Lewis=%.1f MPa",
                            examples.dm_res.stations, examples.dm_res.peak_pin_force_n, examples.dm_res.peak_crank_torque_nm, examples.dm_res.peak_gear_lewis_mpa);
            }
            if (examples.env_rep.valid) {
                for (const auto &ec : examples.env_rep.cases) {
                    ImGui::Text("Env[%s]: rho=%.3f AltErr=%.3fm Vmin=%.2fV Ice=%.4fkg",
                                ec.case_name.c_str(), ec.air_density_kg_m3, ec.rms_altitude_error_m,
                                ec.min_bus_voltage_v, ec.accreted_ice_mass_kg);
                }
            }

            ImGui::Separator();
            if (ImGui::Button("Run 15-State ES-EKF (GPS Outage) + MAVLink v2 CRC")) {
                examples.ekf_res = lab::run_es_ekf15_sensor_fusion(6.0, 0.005, 2.5, 4.0);
                auto frm = lab::encode_mavlink_v2_frame(17, 1, 1, 30, {0x10, 0x20, 0x30, 0x40});
                examples.mav_crc_ok = lab::verify_mavlink_v2_crc(frm);
            }
            ImGui::SameLine();
            if (ImGui::Button("Run 8-UAV 3D Swarm")) {
                examples.sw_res = lab::simulate_multi_uav_swarm_3d(8, 22.0, 1.6);
            }
            ImGui::SameLine();
            if (ImGui::Button("Tier-2 10k Endurance")) {
                examples.t2_res = lab::run_long_session_tier2_endurance(10000);
            }
            if (examples.ekf_res.valid) {
                ImGui::Text("ES-EKF15: GPS RMSE=%.3f m -> EKF RMSE=%.3f m | Post-Outage=%.3f m | MAVLink CRC=%s",
                            examples.ekf_res.raw_gps_rmse_m, examples.ekf_res.esekf_pos_rmse_m, examples.ekf_res.post_outage_err_m,
                            examples.mav_crc_ok ? "OK" : "FAIL");
            }
            if (examples.sw_res.valid) {
                ImGui::Text("3D Swarm (%d UAVs): MinSep=%.2f m | MaxGoalErr=%.2f m [%s]",
                            examples.sw_res.num_agents, examples.sw_res.min_interagent_sep_m, examples.sw_res.max_goal_error_m,
                            examples.sw_res.collision_free ? "COLLISION_FREE" : "CONFLICT");
            }
            if (examples.t2_res.valid) {
                ImGui::Text("Tier-2 Endurance: %d cycles | OpenMP=%d threads | Scratch=%.2f KiB | Drift=%s",
                            examples.t2_res.cycles_completed, examples.t2_res.omp_threads, examples.t2_res.peak_scratch_kib,
                            examples.t2_res.zero_drift_ok ? "ZERO" : "ERR");
            }
            ImGui::Separator();
            if (params.family != VehicleFamily::CustomPart &&
                ImGui::Button("Run Live Transition, Shock, Buckling, Fatigue & 2-Way FSI")) {
                const double t_amb_k = std::max(180.0, 273.15 + static_cast<double>(params.oat_c));
                const double a_amb = std::sqrt(1.4 * 287.052874 * t_amb_k);
                const double re_live = std::clamp(1.225 * std::max(2.0, static_cast<double>(params.airspeed_m_s)) * std::max(0.05, static_cast<double>(params.root_chord_m)) / 1.81e-5, 5.0e4, 2.5e7);
                const double mach_live = static_cast<double>(params.airspeed_m_s) / a_amb;
                const double wedge_deg = std::clamp(std::abs(static_cast<double>(params.alpha_deg)) + 8.0, 2.0, 25.0);
                examples.g04_res = lab::solve_gamma_retheta_transition(re_live, std::max(0.1f, params.cfd_turbulence_intensity_pct), 80);
                examples.g05_res = lab::validate_naca0012_stall_polar();
                examples.g06_res = lab::solve_muscl_hllc_shock_and_wedge(180, mach_live, wedge_deg);
                examples.g26_res = lab::verify_mortar_load_conservation(48, 30);
                const double spar_t_mm = std::max(2.0, static_cast<double>(params.wing_tc_ratio * params.root_chord_m * 100.0));
                const double spar_h_m = std::max(0.008, static_cast<double>(params.wing_tc_ratio * params.root_chord_m * 0.85));
                const double spar_w_m = std::max(0.02, static_cast<double>(params.root_chord_m * 0.35));
                const double spar_wall_m = spar_t_mm * 1e-3;
                const double spar_i_m4 = (spar_w_m * std::pow(spar_wall_m, 3.0)) / 6.0 +
                                         2.0 * (spar_w_m * spar_wall_m) * std::pow(0.5 * spar_h_m, 2.0);
                const double spar_ei_nm2 = std::max(25.0, 68.9e9 * spar_i_m4);
                const double load_peak_n = std::max(80.0, std::abs(evidence.lift_n) * params.fea_load_factor_g);
                examples.g29_res = lab::solve_fe_eigenvalue_buckling(std::max(0.3, static_cast<double>(params.wingspan_m) * 0.5), spar_ei_nm2, 16);
                const double sigma_1g_mpa = std::clamp(load_peak_n / (spar_t_mm * 0.8), 15.0, 380.0);
                examples.g30_res = lab::evaluate_rainflow_fatigue_spectrum(
                    {0.15 * sigma_1g_mpa, sigma_1g_mpa, 0.30 * sigma_1g_mpa, 0.85 * sigma_1g_mpa,
                     0.40 * sigma_1g_mpa, 1.25 * sigma_1g_mpa, 0.10 * sigma_1g_mpa, 0.90 * sigma_1g_mpa, 0.15 * sigma_1g_mpa}, 520.0);
                lab::CoupledFsiThermalConfig fcfg;
                fcfg.aero.wingspan_m = std::max(0.25, static_cast<double>(params.wingspan_m));
                fcfg.aero.root_chord_m = std::max(0.05, static_cast<double>(params.root_chord_m));
                fcfg.aero.tip_chord_m = std::max(0.03, static_cast<double>(params.tip_chord_m));
                fcfg.aero.sweep_deg = static_cast<double>(params.sweep_deg);
                fcfg.aero.dihedral_deg = static_cast<double>(params.dihedral_deg);
                fcfg.aero.twist_tip_deg = static_cast<double>(params.twist_tip_deg);
                fcfg.aero.airspeed_m_s = std::max(5.0, static_cast<double>(params.airspeed_m_s));
                fcfg.aero.alpha_deg = static_cast<double>(params.alpha_deg);
                fcfg.ambient_temp_k = 273.15 + static_cast<double>(params.oat_c);
                fcfg.battery_r0_ohm = std::max(0.005, static_cast<double>(params.battery_r0_ohm));
                examples.live_fsi_res = lab::solve_coupled_fsi_thermal_mission(fcfg);
            }
            if (examples.g04_res.valid) {
                const auto &shock = examples.g06_res;
                ImGui::Text("G04 1D BL gamma-Re_theta (not 3D-coupled): x_tr=%.3fc | G05 NACA0012 RMSE=%.4f | G06 HLLC Sod L1=%.4f",
                            examples.g04_res.transition_x_c, examples.g05_res.linear_rmse, shock.sod_rho_l1_error);
                ImGui::Text("Analytic example wedge at M=%.4f, theta=%.2f deg", shock.oblique_mach_inf, shock.oblique_theta_deg);
                ImGui::SameLine();
                if (std::isfinite(shock.oblique_beta_analytic_deg)) {
                    ImGui::Text("weak shock beta=%.2f deg", shock.oblique_beta_analytic_deg);
                } else {
                    ImGui::TextDisabled("beta=N/A (no attached shock solution)");
                }
                ImGui::Text("G26 Mortar dF=%.2e N | G29 EigenBuckle err=%.3f%% | G30 Rainflow=%d cyc (Life=%.0f flts)",
                            examples.g26_res.force_conservation_err_n, examples.g29_res.buckling_rel_error_pct,
                            examples.g30_res.total_cycles, examples.g30_res.spectrum_life_flights);
            }
            if (examples.live_fsi_res.valid) {
                ImGui::Text("2-Way FSI (%d it%s): CL %.3f->%.3f | TipW=%.2fmm Twist=%.2fdeg | Tbatt=%.1fC Tmot=%.1fC Derate=%.1f%%",
                            examples.live_fsi_res.fsi_iterations, examples.live_fsi_res.fsi_converged ? ",conv" : "",
                            examples.live_fsi_res.rigid_cl, examples.live_fsi_res.aeroelastic_cl,
                            examples.live_fsi_res.wingtip_deflection_mm, examples.live_fsi_res.elastic_tip_twist_deg,
                            examples.live_fsi_res.peak_battery_temp_c, examples.live_fsi_res.peak_motor_temp_c, examples.live_fsi_res.thrust_derate_pct);
            }
            ImGui::Separator();
            const bool frame_flow = params.family == VehicleFamily::Multirotor;
            const char *conf_tiers[] = {"Coarse (14x9x8)", "Medium (20x12x10)",
                                      frame_flow ? "Fine (96x64x64)" : "Fine (28x16x14)"};
            edit(params.conformal_mesh_tier, [&](int *v) { return ImGui::Combo("Conformal Mesh Budget", v, conf_tiers, 3); });
            ImGui::Text("Picked FEA Faces: %zu fixed, %zu loaded",
                        params.fea_fixed_face_ids.size(), params.fea_loaded_face_ids.size());
            if (params.has_cad_flow_port_picks()) {
                ImGui::TextWrapped("Clear saved CFD face picks in Simulation Setup before running CFD.");
            }
            if (ImGui::Button(frame_flow ? "Run Conformal 3D Flow" : "Solve Arbitrary 3D CAD (Conformal Mesh -> CFD & FEA)") &&
                run_conformal_3d_solve) {
                run_conformal_3d_solve();
            }
            ImGui::SameLine();
            if (ImGui::Button("Clear FEA Face Picks") &&
                (!params.fea_fixed_face_ids.empty() || !params.fea_loaded_face_ids.empty())) {
                push_undo();
                changed = true;
                params.fea_fixed_face_ids.clear();
                params.fea_loaded_face_ids.clear();
            }
            if (!cfd_fea.cfd_mesh_refusal_reason.empty()) {
                ImGui::TextColored(ImVec4(0.88f, 0.18f, 0.14f, 1.0f), "%s", cfd_fea.cfd_mesh_refusal_reason.c_str());
            }
            if (cfd_fea.last_cfd_mesh.valid || !cfd_fea.last_cfd_mesh.status_detail.empty()) {
                const auto &cm = cfd_fea.last_cfd_mesh;
                ImGui::Text("Conformal CFD Mesh: %s [%s] | Cells=%zu Hex=%d Cut=%d Prism=%d WallFaces=%d | VolErr=%.4f Closure=%.2e",
                            cm.mesh_type_label.c_str(), lab::mesh_status_name(cm.mesh_status),
                            cm.cells.size(), cm.hexcore_cells, cm.cut_cells, cm.prism_bl_cells, cm.wall_faces,
                            std::isfinite(cm.volume_error_rel) ? cm.volume_error_rel : -1.0, cm.max_closure_error);
            }
            if (cfd_fea.last_unstruct_rans.valid) {
                const auto &rr = cfd_fea.last_unstruct_rans;
                const bool rr_qual = rr.converged && rr.mass_conservation_available && (rr.global_mass_imbalance_pct < 2.0) &&
                                     rr.momentum_conservation_available && rr.energy_conservation_available;
                const bool has_coeffs = std::isfinite(cfd_fea.integrated_cl) && std::isfinite(cfd_fea.integrated_cd);
                ImGui::Text("Conformal Comp-RANS [%s] (%s): CL=%s CD=%s | Cf=%.5f | Model=%s Wall=%s",
                            rr.termination_reason.c_str(), rr_qual ? "Residual and mass checks only" : "Unqualified",
                            has_coeffs ? std::to_string(cfd_fea.integrated_cl).c_str() : "N/A",
                            has_coeffs ? std::to_string(cfd_fea.integrated_cd).c_str() : "N/A",
                            rr.mean_cf, rr.turbulence_model_label.c_str(), rr.wall_treatment_label.c_str());
                if (rr.wall_y_plus_available) {
                    ImGui::Text("  y+ (min/mean/p95/max)=%.1f/%.1f/%.1f/%.1f (dw=%.2e m) | M=(%.2f,%.2f,%.2f) N-m | Imb(m=%.2f%%,mom=%.2f%%,E=%.2f%%)",
                                rr.wall_y_plus_min, rr.wall_y_plus_mean, rr.wall_y_plus_p95, rr.wall_y_plus_max,
                                rr.min_wall_distance_m, rr.moment_nm[0], rr.moment_nm[1], rr.moment_nm[2],
                                rr.global_mass_imbalance_pct, rr.momentum_imbalance_vec_pct, rr.energy_imbalance_pct);
                } else {
                    ImGui::TextDisabled("  Wall d_w / y+: N/A | Moment=(%.2f,%.2f,%.2f) N-m",
                                        rr.moment_nm[0], rr.moment_nm[1], rr.moment_nm[2]);
                }
            }
            ImGui::Separator();
            if (ImGui::Button("Run NX/CATIA CAD, PMI & Knowledgeware Suite (Active Scene)")) {
                if (scene.vertices.empty() || scene.indices.size() < 12) {
                    examples.suite_refusal_note = "REFUSED: Active scene has no watertight mesh triangles loaded.";
                } else {
                    examples.suite_refusal_note.clear();
                    std::vector<std::array<float, 3>> vp;
                    vp.reserve(scene.vertices.size());
                    std::array<double, 3> bmin{1e9, 1e9, 1e9}, bmax{-1e9, -1e9, -1e9};
                    for (const auto &v : scene.vertices) {
                        vp.push_back({v.px, v.py, v.pz});
                        bmin[0] = std::min<double>(bmin[0], v.px); bmax[0] = std::max<double>(bmax[0], v.px);
                        bmin[1] = std::min<double>(bmin[1], v.py); bmax[1] = std::max<double>(bmax[1], v.py);
                        bmin[2] = std::min<double>(bmin[2], v.pz); bmax[2] = std::max<double>(bmax[2], v.pz);
                    }
                    const int pf = std::max(0, params.active_part.picked_face_id);
                    examples.nx_conv_res = lab::solve_convergent_synchronous_edit_on_mesh(vp, scene.indices, scene.tri_face_ids, pf, 4.0);
                    examples.nx_sculpt_res = lab::sculpt_class_a_bezier_surface_on_mesh(vp, scene.indices, scene.tri_face_ids, pf, 4.5);
                    examples.nx_pmi_res = lab::convert_2d_drawing_to_3d_pmi_and_fai_from_bounds(bmin, bmax);
                    const double thick_mm = std::max(0.8, static_cast<double>(params.active_part.thickness_m * 1000.0f));
                    examples.nx_sm_res = lab::solve_aerospace_sheet_metal_features(thick_mm, 1.5 * thick_mm, 24.0);
                    examples.nx_route_res = lab::solve_schematic_to_3d_routing_drc(std::max(4.0, params.arm_length_m * 12.0), std::max(3.0, evidence.hover_or_cruise_current_a * 0.25), 3.0);
                    const double c_rate = std::max(0.5, evidence.hover_or_cruise_current_a / std::max(0.2, static_cast<double>(params.battery_capacity_ah)));
                    const double flutter_ratio = examples.live_fsi_res.valid ? examples.live_fsi_res.flutter_q_ratio : 1.45;
                    examples.nx_kw_res = lab::evaluate_knowledgeware_rules(2.0, flutter_ratio, c_rate, 2.5);
                }
            }
            ImGui::TextDisabled("Development examples. Only mesh and acoustic inputs use the analysis surface.");
            if (ImGui::Button("Run Pro CFD (TFM/P2D/FWH) & FEA (CZM/CMS) on Model")) {
                examples.pro_ran = false;
                if (scene.vertices.empty() || scene.indices.size() < 12) {
                    examples.suite_refusal_note = "REFUSED: Build or load a valid 3D mesh before running Pro CFD/FEA.";
                } else {
                    examples.suite_refusal_note.clear();
                    std::vector<std::array<float, 3>> vp;
                    vp.reserve(scene.vertices.size());
                    for (const auto &v : scene.vertices) vp.push_back({v.px, v.py, v.pz});
                    examples.pro_wrap_res = lab::generate_wrapped_mosaic_mesh_from_surface(vp, scene.indices, scene.tri_face_ids, std::max(2.0, static_cast<double>(params.airspeed_m_s)), 0);
                    examples.pro_fwh_res = lab::solve_fwh_acoustic_propagation_3d(vp, scene.indices, std::max(1000.0, static_cast<double>(params.rotor_rpm)), params.installed_prop_blades(), std::max(5.0, evidence.total_mass_kg * 9.81), {0.0, 0.0, 15.0});
                    const double c_rate = std::max(1.0, evidence.hover_or_cruise_current_a / std::max(0.2, static_cast<double>(params.battery_capacity_ah)));
                    examples.pro_tfm_res = lab::solve_tfm_combustion_flame(std::clamp(static_cast<double>(params.jet_throttle_pct) * 0.01, 0.3, 1.2), 273.15 + params.oat_c + 250.0);
                    examples.pro_p2d_res = lab::solve_newman_p2d_thermal_abuse(c_rate, 273.15 + params.oat_c - 150.0);
                    examples.pro_czm_res = lab::solve_czm_dcb_delamination(280.0, std::max(10.0, static_cast<double>(params.initial_crack_mm) * 15.0));
                    examples.pro_cms_res = lab::solve_craig_bampton_and_vibroacoustic(12);
                    examples.pro_ran = true;
                }
            }
            if (!examples.suite_refusal_note.empty()) {
                ImGui::TextColored(ImVec4(0.85f, 0.20f, 0.15f, 1.0f), "%s", examples.suite_refusal_note.c_str());
            }
            if (examples.nx_conv_res.merged_facets > 0) {
                ImGui::Text("NX Hybrid Vol +%.1f%% (watertight=%s, b_edges=%d) | Class-A RMS=%.2f um | PMI Plan %d chars (%s) | Sheet Blank=%.1f mm | Route %d DRC=%s | KW %d/%d",
                            examples.nx_conv_res.volume_delta_pct,
                            examples.nx_conv_res.watertight ? "YES" : "NO",
                            examples.nx_conv_res.boundary_edges,
                            examples.nx_sculpt_res.rms_fit_error_um,
                            examples.nx_pmi_res.total_characteristics,
                            examples.nx_pmi_res.status.c_str(),
                            examples.nx_sm_res.developed_blank_mm, examples.nx_route_res.nodes_routed,
                            examples.nx_route_res.drc_passed ? "PASS" : "FAIL",
                            examples.nx_kw_res.passed_rules, examples.nx_kw_res.total_rules);
            }
            const auto metric = [&](bool valid, double value, const char *format) {
                return valid ? fmt_na(value, format) : std::string("unqualified");
            };
            if (examples.pro_ran) {
                const auto &mesh = examples.pro_wrap_res;
                if (mesh.valid) {
                    ImGui::Text("Wrap+Mosaic=%d tris/%d hex (wall y+ %s)", mesh.wrapped_surface_tris,
                                mesh.hexcore_cells, fmt_na(mesh.prism_y_plus, "%.2f").c_str());
                } else {
                    ImGui::TextUnformatted("REFUSED: Could not generate a valid wrapped volume mesh.");
                }
                ImGui::Text("TFM=%s | P2D abuse example=%s | FW-H=%s",
                            metric(examples.pro_tfm_res.valid, examples.pro_tfm_res.peak_flame_temp_k, "%.0f K").c_str(),
                            fmt_na(examples.pro_p2d_res.peak_temp_abuse_c, "%.1f C").c_str(),
                            metric(examples.pro_fwh_res.valid, examples.pro_fwh_res.oaspl_dba, "%.1f dBA").c_str());
                ImGui::Text("CZM error=%s | CMS error=%s",
                            metric(examples.pro_czm_res.valid, examples.pro_czm_res.analytical_g_ic_err_pct, "%.2f%%").c_str(),
                            metric(examples.pro_cms_res.valid, examples.pro_cms_res.cms_rel_error_pct, "%.3f%%").c_str());
            }
            if (ImGui::Button("Run HPC OpenCL GPU, Unstruct. Comp-RANS, CHEMKIN, EM & 50k LoD")) {
                examples.hpc_ran = false;
                examples.rans_refusal.clear();
                examples.uc_rans_res = {};
                if (scene.vertices.empty() || scene.indices.size() < 12) {
                    examples.suite_refusal_note = "REFUSED: Active 3D CAD mesh missing for HPC Comp-RANS.";
                } else {
                    examples.suite_refusal_note.clear();
                    const int tier = std::clamp(params.conformal_mesh_tier, 0, 2);
                    const int g_n = (tier == 0) ? 28 : ((tier == 2) ? 48 : 36);
                    examples.ocl_res = lab::solve_3d_poisson_opencl_gpu(g_n, g_n, g_n, 40);
                    examples.schw_res = lab::solve_distributed_schwarz_domain_decomp(g_n, g_n / 2, g_n / 2, 4);
                    std::vector<std::array<float, 3>> vp;
                    vp.reserve(scene.vertices.size());
                    for (const auto &v : scene.vertices) vp.push_back({v.px, v.py, v.pz});
                    int ridges = 0;
                    const int r_nx = (tier == 0) ? 20 : ((tier == 2) ? 36 : 26);
                    const int r_ny = (tier == 0) ? 14 : ((tier == 2) ? 22 : 16);
                    const int r_nz = (tier == 0) ? 12 : ((tier == 2) ? 18 : 14);
                    const auto fmesh = lab::generate_anisotropic_feature_cfd_mesh(
                        vp, scene.indices, scene.tri_face_ids,
                        std::max(5.0, static_cast<double>(params.airspeed_m_s)), 1.20, r_nx, r_ny, r_nz, &ridges);
                    const double t_ambient_k = std::max(180.0, 273.15 + static_cast<double>(params.oat_c));
                    if (!fmesh.valid || fmesh.mesh_status != lab::MeshStatus::OK) {
                        examples.rans_refusal = "REFUSED Comp-RANS (" + std::string(lab::mesh_status_name(fmesh.mesh_status)) +
                                             ": " + fmesh.status_detail + ")";
                    } else {
                        lab::UnstructuredCompRansConfig urcfg;
                        const double a_amb = std::sqrt(1.4 * 287.052874 * t_ambient_k);
                        urcfg.mach_freestream = std::max(0.0, static_cast<double>(params.airspeed_m_s) / a_amb);
                        urcfg.alpha_deg = static_cast<double>(params.alpha_deg);
                        urcfg.static_temp_k = t_ambient_k;
                        urcfg.ref_area_m2 = (scene.reference_area_m2 > 1e-6) ? scene.reference_area_m2 : 0.0;
                        urcfg.chord_ref_m = std::max(0.05, static_cast<double>(params.root_chord_m));
                        urcfg.moment_ref_m = evidence.center_of_mass_m;
                        examples.uc_rans_res = lab::solve_unstructured_compressible_rans(fmesh, vp, scene.indices, urcfg);
                        examples.uc_rans_res.sharp_ridges_captured = ridges;
                    }
                    examples.chem_res = lab::solve_multispecies_chemkin_flame(std::clamp(static_cast<double>(params.jet_throttle_pct) * 0.01, 0.3, 1.2), t_ambient_k + 320.0);
                    examples.em_res = lab::solve_3d_motor_em_losses(std::max(5.0, evidence.hover_or_cruise_current_a), std::max(4.0, params.battery_cells_s * 3.8), std::max(50.0, params.rotor_rpm * 7.0 / 60.0));
                    examples.lod50_res = lab::benchmark_50k_assembly_octree_lod(50000);
                    examples.hpc_ran = true;
                }
            }
            if (examples.hpc_ran) {
                const auto &ocl = examples.ocl_res;
                const auto &lod = examples.lod50_res;
                ImGui::Text("%s (%s) %d cells %.1f ms%s", ocl.gpu_executed ? "OpenCL GPU" : "CPU fallback",
                            ocl.device_name.c_str(), ocl.total_cells, ocl.elapsed_ms, ocl.valid ? "" : " (unqualified)");
                ImGui::Text("Schwarz=%d subs (%s) | CHEMKIN=%s | EM=%s", examples.schw_res.n_subdomains,
                            metric(examples.schw_res.valid, examples.schw_res.halo_continuity_err, "%.2e halo").c_str(),
                            metric(examples.chem_res.valid, examples.chem_res.flame_temp_k, "%.0f K").c_str(),
                            metric(examples.em_res.valid, examples.em_res.total_em_loss_w, "%.1f W").c_str());
                ImGui::Text("Synthetic LoD cull: %d/%d visible, %.2f ms, %.1f MiB%s",
                            lod.visible_parts, lod.total_parts, lod.frustum_cull_ms, lod.lru_resident_mib,
                            lod.valid ? "" : " (benchmark criteria unmet)");
                if (!examples.rans_refusal.empty()) ImGui::TextUnformatted(examples.rans_refusal.c_str());
                else if (examples.uc_rans_res.n_cells == 0) ImGui::TextUnformatted("Comp-RANS returned no cells.");
            }
            if (examples.uc_rans_res.n_cells > 0) {
                const bool uc_qual = examples.uc_rans_res.converged && examples.uc_rans_res.mass_conservation_available &&
                                     (examples.uc_rans_res.global_mass_imbalance_pct < 2.0) &&
                                     examples.uc_rans_res.momentum_conservation_available && examples.uc_rans_res.energy_conservation_available;
                ImGui::Text("CompRANS [%s] (%s) it=%d: Mesh=%s Cells=%d Cut=%d WallF=%d",
                            examples.uc_rans_res.termination_reason.c_str(), uc_qual ? "Residual and mass checks only" : "Unqualified",
                            examples.uc_rans_res.iters_completed, examples.uc_rans_res.mesh_type_label.c_str(),
                            examples.uc_rans_res.n_cells, examples.uc_rans_res.boundary_cut_cells, examples.uc_rans_res.wall_faces);
                ImGui::Text("  Model=%s | Wall=%s | CL=%.3f CD=%.4f Cf=%.5f M=%.2f | Moment=(%.2f,%.2f,%.2f) N-m",
                            examples.uc_rans_res.turbulence_model_label.c_str(), examples.uc_rans_res.wall_treatment_label.c_str(),
                            examples.uc_rans_res.cl, examples.uc_rans_res.cd, examples.uc_rans_res.mean_cf, examples.uc_rans_res.max_local_mach,
                            examples.uc_rans_res.moment_nm[0], examples.uc_rans_res.moment_nm[1], examples.uc_rans_res.moment_nm[2]);
                ImGui::Text("  Res(m=%.2e,mom=%.2e,e=%.2e) | Imb(m=%.2f%%,mom=%.2f%%,E=%.2f%%) | Redist=%s (%s) FluxPair=%s | y+mean=%s",
                            examples.uc_rans_res.mass_residual, examples.uc_rans_res.momentum_residual, examples.uc_rans_res.energy_residual,
                            examples.uc_rans_res.global_mass_imbalance_pct, examples.uc_rans_res.momentum_imbalance_vec_pct,
                            examples.uc_rans_res.energy_imbalance_pct,
                            examples.uc_rans_res.redistribution_method_label.c_str(),
                            examples.uc_rans_res.redistribution_conservation_verified ? "OK" : "ERR",
                            examples.uc_rans_res.interior_face_conservation_verified ? "OK" : "ERR",
                            examples.uc_rans_res.wall_y_plus_available ? std::to_string(examples.uc_rans_res.wall_y_plus_mean).c_str() : "N/A");
                ImGui::Text("  CorrCounts=%d [rho=%d/%d rhoE=%d/%d k=%d/%d w=%d/%d lim=%d mutCap=%d]",
                            examples.uc_rans_res.clamp_activations,
                            examples.uc_rans_res.correction_breakdown.rho.count, examples.uc_rans_res.correction_breakdown.rho.affected_cells,
                            examples.uc_rans_res.correction_breakdown.rhoE.count, examples.uc_rans_res.correction_breakdown.rhoE.affected_cells,
                            examples.uc_rans_res.correction_breakdown.k.count, examples.uc_rans_res.correction_breakdown.k.affected_cells,
                            examples.uc_rans_res.correction_breakdown.omega.count, examples.uc_rans_res.correction_breakdown.omega.affected_cells,
                            examples.uc_rans_res.correction_breakdown.muscl_limiter.count, examples.uc_rans_res.correction_breakdown.mut_cap.count);
            }
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("V&V, Adjoint & AMR", nullptr, (target_tab == 3) ? ImGuiTabItemFlags_SetSelected : 0)) {
            if (target_tab == 3) params.suites_active_tab = -1;
            if (verification.running()) {
                if (ImGui::Button("Cancel verification")) verification.cancel();
            } else if (ImGui::Button("Run MMS + GCI + Conservation V&V")) {
                verification.start();
            }
            ImGui::SameLine();
            ImGui::BeginDisabled(!verification.report || !ipc);
            if (ImGui::Button("Export .md/.json Dossier") && ipc && verification.report) {
                const auto dir = verification.export_report(*ipc);
                export_banner = dir ? "Exported numerical dossier to " + dir->string() : "Numerical dossier export failed.";
            }
            ImGui::EndDisabled();
            ImGui::TextWrapped("%s", verification.message.c_str());
            if (verification.report) {
                const auto &vv_doc = *verification.report;
                ImGui::Text("Linear Scalar MMS=%.3f (BiCGSTAB only) | FEA MMS=%.3f | Direct 3D NS MMS=%.3f | Comp Sod L1=%.3f",
                            vv_doc.cfd_poisson_mms.observed_order_l2,
                            vv_doc.fea_elastic_mms.observed_order_l2,
                            vv_doc.direct_cfd_checks.viscous_3d_ns_mms.observed_order_l2,
                            vv_doc.direct_cfd_checks.rans_1d_sod_shock_tube.observed_order_l2);
                ImGui::Text("Uniform Flow=%s | Couette/Pois=%s | Restart(Visc/RANS/Neg)=%d/%d/%d",
                            (vv_doc.direct_cfd_checks.viscous_uniform_flow.passed && vv_doc.direct_cfd_checks.rans_uniform_flow.passed) ? "PASS" : "FAIL",
                            (vv_doc.direct_cfd_checks.viscous_couette_flow.passed && vv_doc.direct_cfd_checks.viscous_poiseuille_flow.passed) ? "PASS" : "FAIL",
                            vv_doc.restart_bit_exact_ok ? 1 : 0, vv_doc.rans_restart_bit_exact_ok ? 1 : 0, vv_doc.negative_ckpt_rejected_ok ? 1 : 0);
                ImGui::Text("Subsonic Wing Hist: %s (%s) [%s] m_imb=%.3f%%",
                            vv_doc.nasa_tm4074_naca0012.passed ? "PASS" : "UNQUALIFIED",
                            vv_doc.nasa_tm4074_naca0012.convergence_regime.c_str(),
                            vv_doc.nasa_tm4074_naca0012.blocker_reason.c_str(),
                            vv_doc.conservation_mass_error_pct);
                const auto gci = [](double value) -> std::string {
                    if (!std::isfinite(value)) return "N/A";
                    char buf[32];
                    std::snprintf(buf, sizeof(buf), "%.2f%%", value);
                    return buf;
                };
                ImGui::Text("Wing Controlled: CL=%s (GCI=%s) CD=%s (GCI=%s) CM=%s (%s) | PhysVal=UNVAL",
                            vv_doc.subsonic_wing_controlled_cutcell.passed ? "QUAL" : "UNQUAL",
                            gci(vv_doc.subsonic_wing_controlled_cutcell.gci_fine_pct).c_str(),
                            vv_doc.subsonic_wing_controlled_cd.passed ? "QUAL" : "UNQUAL",
                            gci(vv_doc.subsonic_wing_controlled_cd.gci_fine_pct).c_str(),
                            vv_doc.subsonic_wing_controlled_cm.passed ? "QUAL" : "UNQUAL",
                            vv_doc.subsonic_wing_controlled_cd.blocker_reason.c_str());
                ImGui::Text("Sphere Re=100 Laminar: %s (%s, CD_fine=%.4f, GCI=%s) [%s]",
                            vv_doc.sphere_re100_laminar.passed ? "PASS" : "UNQUALIFIED",
                            vv_doc.sphere_re100_laminar.convergence_regime.c_str(),
                            vv_doc.sphere_re100_laminar.qoi_fine,
                            gci(vv_doc.sphere_re100_laminar.gci_fine_pct).c_str(),
                            vv_doc.sphere_re100_laminar.blocker_reason.c_str());
                ImGui::Text("Swept Transonic M=0.84 Comp-RANS: %s (%s) [%s] | CQUAD8 Navier=%.2f%% (%s)",
                            vv_doc.onera_m6_wing.passed ? "PASS" : "UNQUALIFIED",
                            vv_doc.onera_m6_wing.convergence_regime.c_str(),
                            vv_doc.onera_m6_wing.blocker_reason.c_str(),
                            vv_doc.nafems_le1_membrane.error_vs_reference_pct,
                            vv_doc.nafems_le1_membrane.passed ? "PASS" : "FAIL");
            } else {
                ImGui::TextDisabled("Click 'Run MMS + GCI + Conservation V&V' to execute the full V&V benchmark suite.");
            }
            ImGui::Separator();
            if (ImGui::Button("Run 2:1 AMR + y+=1 Prism Gate")) {
                std::vector<std::array<float, 3>> wv;
                std::vector<std::uint32_t> wi;
                lab::build_verification_wing_mesh(params.wingspan_m, params.root_chord_m, params.tip_chord_m, params.sweep_deg, params.wing_tc_ratio, wv, wi);
                lab::AmrPrismConfig acfg;
                acfg.reynolds = std::max(5e4, 1.225 * params.airspeed_m_s * params.root_chord_m / 1.81e-5);
                acfg.ref_chord_m = params.root_chord_m;
                examples.amr_rep = lab::generate_wall_prism_octree_mesh(wv, wi, acfg);
                examples.amr_ready = true;
            }
            ImGui::SameLine();
            if (ImGui::Button("Run C3D10/MITC4/Riks/AGARD + Adjoint")) {
                examples.adv_fea = lab::run_advanced_fea_aeroelastic_suite();
                examples.adj_rep = lab::solve_discrete_adjoint_wing_cd(8);
                examples.fea_adj_ready = true;
            }
            if (ImGui::Button("Run TopoFuzz + Link Faults + Sobol UQ")) {
                examples.fuzz_rep = lab::run_persistent_topology_fuzzer(400);
                examples.hil_rep = lab::run_deterministic_hil_fault_campaign(200);
                examples.uq_rep = lab::run_sobol_variance_uq(192);
                examples.rob_ready = true;
            }
            if (examples.amr_ready) {
                ImGui::Text("AMR Octree: %d leaves (%d wall) | %d Prisms | y+=%.2f | dy1=%.2e m",
                            examples.amr_rep.octree_leaf_cells, examples.amr_rep.refined_wall_cells, examples.amr_rep.prism_cells_generated,
                            examples.amr_rep.expected_y_plus, examples.amr_rep.first_layer_height_m);
                if (!examples.amr_rep.actual_prisms_valid)
                    ImGui::TextWrapped("Prism layers unavailable. Wall spacing and y+ are estimates.");
                ImGui::Text("%s quality: %s | Min Jac=%.2f | Max Skew=%.2f | Max NonOrtho=%.1f deg",
                            examples.amr_rep.actual_prisms_valid ? "Mesh and prism" : "Surface and octree",
                            examples.amr_rep.quality_gate_passed ? "PASS" : "FAIL",
                            examples.amr_rep.min_scaled_jacobian, examples.amr_rep.max_skewness, examples.amr_rep.max_non_orthogonality_deg);
            }
            if (examples.fea_adj_ready) {
                ImGui::Text("C3D10 err=%.4f%% | MITC4 err=%.3f%% | Riks Snap=%s | AGARD 445.6 err=%.2f%%",
                            examples.adv_fea.c3d10_patch_error_pct, examples.adv_fea.mitc4_error_pct,
                            examples.adv_fea.riks_captured_snapback ? "PASS" : "FAIL", examples.adv_fea.agard_error_pct);
                ImGui::Text("Discrete Adjoint dCD/dt: max grad err=%.4f%% | Opt CD %.5f -> %.5f",
                            examples.adj_rep.max_grad_rel_error_pct, examples.adj_rep.baseline_cd, examples.adj_rep.optimized_cd);
            }
            if (examples.rob_ready) {
                ImGui::Text("TopoFuzz (%d iters) %.1f%% | Sobol mean %.1f min (S1 %.3f)",
                            examples.fuzz_rep.iterations, examples.fuzz_rep.survival_rate_pct,
                            examples.uq_rep.mean_endurance_min, examples.uq_rep.sum_first_order);
                const auto &link = examples.hil_rep;
                ImGui::TextWrapped("Software link fixture %s | Bias samples %d | Held commands %d | Cutout steps %d | Watchdog %s",
                    link.passed ? "completed" : "incomplete", link.biased_sensor_samples_verified,
                    link.dropped_command_holds_verified, link.cutout_steps_verified,
                    link.watchdog_timeout_verified ? "verified" : "unverified");
                ImGui::TextWrapped("Host compute p99 %.2f us | Budget overruns %d | Hardware acceptance unverified",
                    link.p99_host_step_us, link.host_budget_overruns);
            }
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Opt, PSD & Icing", nullptr, (target_tab == 4) ? ImGuiTabItemFlags_SetSelected : 0)) {
            if (target_tab == 4) params.suites_active_tab = -1;
            const double frequency = evidence.modal_f1_hz;
            const bool can_run_psd = std::isfinite(frequency) && frequency >= 5.0;
            if (!can_run_psd || examples.psd_rep.fundamental_hz != frequency) examples.psd_ready = false;
            auto run_psd = [&]() {
                examples.psd_rep = lab::solve_random_vibration_psd(frequency, 0.03, examples.psd_g2, 12.5);
                examples.psd_ready = true;
            };

            if (!examples.auto_ran && target_tab == 4) {
                examples.auto_ran = true;
                examples.topo_rep = lab::solve_simp_topology_opt(12, 4, 4, examples.target_vf, std::max(0.5, static_cast<double>(params.wingspan_m) * 0.5), 240.0);
                examples.opt_ready = true;
                if (can_run_psd) run_psd();
                examples.ovs_rep = lab::solve_overset_sliding_rotor_gcl(std::max(0.10, 0.5 * params.installed_prop_diameter_m()), 14.0, std::max(8.0, static_cast<double>(params.airspeed_m_s)), 37.5);
                examples.mech_rep = lab::solve_closed_loop_mechanism_reactions(examples.crank_deg, 420.0, 2.0, 18);
                examples.ice_rep = lab::solve_messinger_icing_accretion(params.airspeed_m_s, params.wingspan_m, params.root_chord_m, examples.oat_ice, examples.lwc_ice, 22.0, 12.0);
                examples.rcb_rep = lab::run_rcb_domain_decomposition_check(4);
                examples.ext_ready = true;
            }

            // Volumetric 3D CFD Iso-Surface & Point Probe
            if (ImGui::Checkbox("Render 3D CFD Iso-Surface & Probe Crosshair", &params.show_cfd_isosurface)) {
                rebuild_geometry();
            }
            const char *iso_fields[] = {"Local Mach Number", "Pressure Coefficient Cp"};
            if (ImGui::Combo("Iso-Surface Field", &params.isosurface_field_kind, iso_fields, 2) &&
                params.show_cfd_isosurface) rebuild_geometry();
            if (ImGui::SliderFloat("Iso Threshold", &params.isosurface_value, -0.45f, 0.90f, "%.3f")) {
                if (params.show_cfd_isosurface) rebuild_geometry();
            }
            if (ImGui::SliderFloat3("3D Point Probe (X,Y,Z m)", params.probe_pos_m.data(), -0.60f, 0.60f, "%.2f")) {
                if (params.show_cfd_isosurface) rebuild_geometry();
            }
            if (cfd_fea.has_viscous_3d) {
                const auto prb = lab::sample_cfd_point_probe(cfd_fea.viscous_res, params.probe_pos_m);
                const auto iso = lab::extract_cfd_isosurface_marching_tets(cfd_fea.viscous_res, params.isosurface_field_kind, params.isosurface_value);
                if (prb.valid) {
                    ImGui::Text("Probe Sample: V=%.2f m/s | M=%.3f | Cp=%.3f | T=%.1f K | IsoTris=%d",
                                prb.speed_m_s, prb.mach, prb.cp, prb.temp_k, iso.tri_count);
                } else {
                    ImGui::TextDisabled("Probe unavailable. A complete rectilinear fluid stencil is required.");
                }
            } else {
                ImGui::TextDisabled("Run Viscous 3D CFD to inspect volumetric iso-surfaces and probes.");
            }
            ImGui::Separator();

            // SIMP 3D Topology Optimization + TPMS Lattice + PSD + Overset/Mechanism/Icing
            if (ImGui::SliderFloat("SIMP Target Volume Frac", &examples.target_vf, 0.20f, 0.70f, "%.2f")) examples.opt_ready = false;
            if (ImGui::Button("Run SIMP 3D Topology Opt")) {
                examples.topo_rep = lab::solve_simp_topology_opt(12, 4, 4, examples.target_vf, std::max(0.5, static_cast<double>(params.wingspan_m) * 0.5), 240.0);
                examples.opt_ready = true;
            }
            ImGui::SameLine();
            ImGui::BeginDisabled(!can_run_psd);
            if (ImGui::Button("Run Random Vib PSD")) run_psd();
            ImGui::EndDisabled();
            ImGui::SameLine();
            if (ImGui::Button("Run Overset/Mech/Icing/RCB")) {
                examples.ovs_rep = lab::solve_overset_sliding_rotor_gcl(std::max(0.10, 0.5 * params.installed_prop_diameter_m()), 14.0, std::max(8.0, static_cast<double>(params.airspeed_m_s)), 37.5);
                examples.mech_rep = lab::solve_closed_loop_mechanism_reactions(examples.crank_deg, 420.0, 2.0, 18);
                examples.ice_rep = lab::solve_messinger_icing_accretion(params.airspeed_m_s, params.wingspan_m, params.root_chord_m, examples.oat_ice, examples.lwc_ice, 22.0, 12.0);
                examples.rcb_rep = lab::run_rcb_domain_decomposition_check(4);
                examples.ext_ready = true;
            }
            if (examples.opt_ready) {
                ImGui::Text("SIMP Opt (%d iters): Vol=%.3f | Comp %.3e->%.3e (-%.1f%%) | Gyroid rho=%.2f",
                            examples.topo_rep.iterations, examples.topo_rep.final_volume_frac, examples.topo_rep.initial_compliance_j,
                            examples.topo_rep.final_compliance_j, examples.topo_rep.compliance_reduction_pct, examples.topo_rep.lattice_rel_density);
            }
            if (!can_run_psd) ImGui::TextDisabled("Random PSD requires a first bending frequency of at least 5 Hz.");
            if (examples.psd_ready) {
                ImGui::Text("Random PSD: fn=%.1f Hz | g_rms=%.2f (Miles=%.2f, %.1f%%) | 3-sig=%.1f MPa",
                            examples.psd_rep.fundamental_hz, examples.psd_rep.g_rms, examples.psd_rep.miles_analytic_g_rms,
                            examples.psd_rep.miles_agreement_pct, examples.psd_rep.peak_stress_3sigma_mpa);
            }
            if (examples.ext_ready) {
                ImGui::Text("Overset GCL=%s (err=%.1e) | 4-Bar Pin=%.0fN (Lewis=%.1f MPa)",
                            examples.ovs_rep.gcl_passed ? "PASS" : "FAIL", examples.ovs_rep.gcl_freestream_error,
                            examples.mech_rep.pin_b_reaction_n, examples.mech_rep.gear_lewis_stress_mpa);
                ImGui::Text("Messinger Ice (%s): %.2f mm (-%.1f%% CLmax) | RCB 4-Part Diff=%.1e",
                            examples.ice_rep.ice_regime.c_str(), examples.ice_rep.ice_thickness_mm,
                            examples.ice_rep.cl_max_penalty_pct, examples.rcb_rep.max_partition_mismatch);
            }
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Dynamics & LQR/Bode")) {
            const auto &c = evidence.ext_controls;
            ImGui::Text("6-DoF Linearized Modes: %s", c.modes_stable ? "STABLE" : "MARGINAL/UNSTABLE");
            ImGui::Text("Short-Period: wn=%.2f rad/s, zeta=%.3f | Phugoid: wn=%.3f, zeta=%.3f",
                        c.short_period_wn_rad_s, c.short_period_zeta, c.phugoid_wn_rad_s, c.phugoid_zeta);
            ImGui::Text("Dutch Roll: wn=%.2f rad/s, zeta=%.3f | Roll tau=%.3fs | Spiral=%.4f",
                        c.dutch_roll_wn_rad_s, c.dutch_roll_zeta, c.roll_tau_s, c.spiral_pole_1_s);
            ImGui::Separator();
            ImGui::Text("CARE LQR Pitch Gains: K_theta = %.3f | K_q = %.3f (ARE res=%.1e)",
                        c.lqr_k_theta, c.lqr_k_q, c.lqr_riccati_residual);
            ImGui::Text("Bode Margins: GM = %s | PM = %s (%s)",
                        c.bode_gain_margin_finite ? std::to_string(c.bode_gain_margin_db).c_str() : "UNBOUNDED",
                        c.bode_phase_margin_finite ? std::to_string(c.bode_phase_margin_deg).c_str() : "UNBOUNDED",
                        c.control_margins_ok ? "OK" : "TIGHT");
            ImGui::Text("Avionics Buses: ARINC 429 = %.1f%% | MIL-STD-1553B = %.1f%%",
                        c.arinc429_bus_util_pct, c.mil1553_bus_util_pct);
            if (c.ekf15_pos_std_available) {
                ImGui::Text("Screening FQ Level %d | TECS BW=%.2f Hz | L1=%.1f m | ES-EKF15=%.2f m",
                            c.flying_qualities_level, c.tecs_crossover_hz, c.l1_lookahead_m, c.ekf15_pos_std_m);
            } else {
                ImGui::Text("Screening FQ Level %d | TECS BW=%.2f Hz | L1=%.1f m | ES-EKF15=N/A (open-loop)",
                            c.flying_qualities_level, c.tecs_crossover_hz, c.l1_lookahead_m);
            }
            if (ImGui::Button("Solve 6-DoF Trim & LQR") && ipc != nullptr) {
                std::ostringstream js;
                js << "{\n  \"wingspan_m\": " << params.wingspan_m << ",\n"
                   << "  \"airspeed_m_s\": " << std::max(8.0f, params.airspeed_m_s) << ",\n"
                   << "  \"altitude_m\": " << params.altitude_asl_m << ",\n"
                   << "  \"mass_kg\": " << std::max(0.5, evidence.total_mass_kg) << "\n}";
                export_banner = ipc->launch_python_command("gnc-trim-lqr", js.str())
                                    ? "6-DoF Nonlinear Trim + 12-State MIMO CARE LQR queued"
                                    : ipc->snapshot_status().summary_line;
            }
            ImGui::SameLine();
            if (ImGui::Button("Run TECS+L1+Dryden GNC") && ipc != nullptr) {
                std::ostringstream js;
                js << "{\n  \"wingspan_m\": " << params.wingspan_m << ",\n"
                   << "  \"target_airspeed_m_s\": " << std::max(10.0f, params.airspeed_m_s) << ",\n"
                   << "  \"target_altitude_m\": " << std::max(25.0f, params.altitude_asl_m + 20.0f) << "\n}";
                export_banner = ipc->launch_python_command("gnc-tecs-l1-sim", js.str())
                                    ? "Closed-Loop 6-DoF TECS + L1 + Dryden Turbulence GNC queued"
                                    : ipc->snapshot_status().summary_line;
            }
            if (ImGui::Button("Run 15-State EKF + MAVLink HIL") && ipc != nullptr) {
                std::ostringstream js;
                js << "{\n  \"firmware_kind\": \"px4\",\n"
                   << "  \"target_airspeed_m_s\": " << std::max(10.0f, params.airspeed_m_s) << ",\n"
                   << "  \"duration_s\": 3.0\n}";
                export_banner = ipc->launch_python_command("gnc-hil-cosim", js.str())
                                    ? "15-State ES-EKF + Closed-Loop MAVLink v2 HIL Co-Sim queued"
                                    : ipc->snapshot_status().summary_line;
            }
            draw_bode_and_carpet_chart("Open-Loop Pitch Bode (Mag dB [Blue] & Phase/10 [Red])",
                                       c.bode_freq_rad_s, c.bode_mag_db, c.bode_phase_deg, "freq 0.4..500 rad/s", 0, 0, false);
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Carpet, RANS & V-n")) {
            edit(params.vortex_generators, [&](auto *value) {
                return ImGui::Checkbox("Vortex Generators (+Stall Margin)", value);
            });
            const auto &a = evidence.ext_aero;
            ImGui::Text("Zhukovsky Conformal CL=%.3f | Area-Rule Wave Mult=%.3fx | CD_wave=%.4f",
                        a.zhukovsky_cl, a.area_rule_wave_mult, a.sears_haack_cd_wave);
            ImGui::Text("2D RANS FVM: CL=%.3f | CD=%.4f | Cf=%.5f | Sep x/c=%.2f | Res=%.2e",
                        a.rans_cl, a.rans_cd, a.rans_cf_skin, a.rans_sep_xc, a.rans_residual_l2);
            const auto &sz = evidence.ext_sizing;
            ImGui::Separator();
            ImGui::Text("Design Point: W/S=%.1f N/m2 (Max Stall %.1f) | T/W=%.2f (MinReq %.2f) -> %s",
                        sz.design_wing_loading_n_m2, sz.ws_max_stall_n_m2, sz.design_tw, sz.min_tw_at_design_ws,
                        sz.sizing_point_feasible ? "FEASIBLE" : "UNDERSIZED");
            ImGui::Text("MTOW Closure: %.2f kg (OEW %.2f, Energy %.2f) | L/D=%.1f | y+1 Cell=%.4f mm (%s)",
                        sz.converged_mtow_kg, sz.empty_weight_kg, sz.energy_or_fuel_kg,
                        sz.cruise_ld, sz.y_plus_1_cell_mm, sz.sizing_converged ? "CONVERGED" : "OPEN");
            if (ImGui::Button("Run 3D VLM + Trim/SM") && ipc != nullptr) {
                std::ostringstream js;
                js << "{\n  \"wingspan_m\": " << params.wingspan_m << ",\n"
                   << "  \"root_chord_m\": " << params.root_chord_m << ",\n"
                   << "  \"airspeed_m_s\": " << params.airspeed_m_s << ",\n"
                   << "  \"altitude_m\": " << params.altitude_asl_m << ",\n"
                   << "  \"mass_kg\": " << std::max(0.5, evidence.total_mass_kg) << "\n}";
                export_banner = ipc->launch_python_command("aero-vlm-trim", js.str())
                                    ? "Prandtl-Glauert 3D VLM + Trim/Neutral Point queued"
                                    : ipc->snapshot_status().summary_line;
            }
            ImGui::SameLine();
            if (ImGui::Button("Run Iterative MTOW Sizing") && ipc != nullptr) {
                std::ostringstream js;
                js << "{\n  \"payload_mass_kg\": " << params.payload_mass_kg << ",\n"
                   << "  \"cruise_speed_m_s\": " << params.airspeed_m_s << ",\n"
                   << "  \"altitude_m\": " << params.altitude_asl_m << "\n}";
                export_banner = ipc->launch_python_command("conceptual-sizing", js.str())
                                    ? "Iterative MTOW & Mission Sizing queued"
                                    : ipc->snapshot_status().summary_line;
            }
            if (ImGui::Button("Run 2D Riemann CFD + OpenFOAM/SU2") && ipc != nullptr) {
                const auto cfd_dir = ipc->exports_dir() / "cfd_cases" / lab::generate_uuid_v4();
                std::ostringstream js;
                js << "{\n  \"alpha_deg\": " << params.alpha_deg << ",\n"
                   << "  \"chord_m\": " << params.root_chord_m << ",\n"
                   << "  \"altitude_m\": " << params.altitude_asl_m << ",\n"
                   << "  \"airspeed_m_s\": " << params.airspeed_m_s << ",\n"
                   << "  \"export_dir\": \"" << cfd_dir.generic_string() << "\"\n}";
                export_banner = ipc->launch_python_command("high-fidelity-cfd", js.str())
                                    ? ("2D Riemann CFD + OpenFOAM/SU2 queued -> " + cfd_dir.string())
                                    : ipc->snapshot_status().summary_line;
            }
            ImGui::TextDisabled("Sizing uses default mission assumptions. The 2D study requires Mach 0.05 to 2.4.");
            draw_bode_and_carpet_chart("Constraint Carpet (T/W Cruise [Blue] & Turn [Red], Green=Design)",
                                       sz.sweep_ws_n_m2, sz.tw_cruise_curve, sz.tw_turn_curve, "W/S N/m2",
                                       sz.design_wing_loading_n_m2, sz.design_tw, true);
            const auto &m = evidence.ext_mfg;
            ImGui::Text("V-n Envelope: Va=%.1f m/s | Gust Peak=%.2fg | Autoclave DOC=%.1f%% (Void %.2f%%)",
                        m.maneuver_corner_va_m_s, m.gust_peak_load_g, m.resin_degree_of_cure * 100.0, m.void_fraction_pct);
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Flutter, Fracture & MRO")) {
            edit(params.initial_crack_mm, [&](auto *value) {
                return ImGui::SliderFloat("Initial Crack (mm)", value, 0.2f, 8.0f, "%.2f");
            });
            const auto &f = evidence.ext_flutter;
            if (f.flutter_crossing_observed) {
                ImGui::Text("2-DoF Flutter Vf = %.1f m/s | Divergence Vd = %.1f m/s | Margin=%.2fx (%s)",
                            f.flutter_speed_m_s, f.divergence_speed_m_s, f.flutter_margin, f.flutter_safe ? "SAFE" : "FLUTTER RISK");
            } else {
                ImGui::Text("2-DoF Flutter: %s | Divergence Vd = %.1f m/s",
                            f.flutter_status.c_str(), f.divergence_speed_m_s);
            }
            ImGui::Text("Paris Law Fracture: Kc Critical=%.1f mm | Cycles=%.0f | NDI Every=%.0f cyc (%s)",
                        f.critical_crack_mm, f.cycles_to_critical, f.ndi_interval_cycles, f.fracture_safe ? "OK" : "FAIL");
            ImGui::Text("Thin-Wall Bredt Shear Flow=%.0f N/m | Diag Tension k=%.2f", f.shear_flow_n_m, f.diagonal_tension_k);
            ImGui::Text("WingBox Modes: f1=%.1f Hz | f_tors=%.1f Hz | Buckling LF=%.2fx (%s)",
                        f.first_bending_hz, f.first_torsion_hz, f.buckling_load_factor,
                        f.buckling_safe ? "STABLE" : "BUCKLE RISK");
            ImGui::Text("2-Way Aeroelastic FSI: Lift Ratio=%.3fx | Aileron Eff=%.1f%%",
                        f.aeroelastic_lift_ratio, f.aileron_effectiveness * 100.0);
            if (ImGui::Button("Run Wing-Box FEM") && ipc != nullptr) {
                std::ostringstream js;
                js << "{\n  \"wingspan_m\": " << params.wingspan_m << ",\n"
                   << "  \"root_chord_m\": " << params.root_chord_m << ",\n"
                   << "  \"mass_kg\": " << std::max(0.5, evidence.total_mass_kg) << "\n}";
                export_banner = ipc->launch_python_command("wingbox-fea", js.str())
                                    ? "Timoshenko + Bredt Wing-Box FEM queued"
                                    : ipc->snapshot_status().summary_line;
            }
            ImGui::SameLine();
            if (ImGui::Button("Run Modal/Buckling/p-k Flutter") && ipc != nullptr) {
                std::ostringstream js;
                js << "{\n  \"wingspan_m\": " << params.wingspan_m << ",\n"
                   << "  \"root_chord_m\": " << params.root_chord_m << ",\n"
                   << "  \"airspeed_m_s\": " << std::max(5.0f, params.airspeed_m_s) << "\n}";
                export_banner = ipc->launch_python_command("modal-buckling-flutter", js.str())
                                    ? "SOL 103 Modal / SOL 105 Buckling / SOL 145 p-k Flutter queued"
                                    : ipc->snapshot_status().summary_line;
            }
            if (ImGui::Button("Run Two-Way FSI + NASTRAN/CalculiX") && ipc != nullptr) {
                const auto fsi_dir = ipc->exports_dir() / "wingbox_decks" / lab::generate_uuid_v4();
                std::ostringstream js;
                js << "{\n  \"wingspan_m\": " << params.wingspan_m << ",\n"
                   << "  \"root_chord_m\": " << params.root_chord_m << ",\n"
                   << "  \"airspeed_m_s\": " << params.airspeed_m_s << ",\n"
                   << "  \"alpha_deg\": " << params.alpha_deg << ",\n"
                   << "  \"export_dir\": \"" << fsi_dir.generic_string() << "\"\n}";
                export_banner = ipc->launch_python_command("two-way-fsi", js.str())
                                    ? ("Two-Way Static FSI + NASTRAN .bdf / CalculiX S4 queued -> " + fsi_dir.string())
                                    : ipc->snapshot_status().summary_line;
            }
            ImGui::Separator();
            const auto &mro = evidence.ext_mro;
            ImGui::Text("System MTBF=%.0f hr | LRU MTTR=%.0f min | Galvanic Risk=%s | Recycle=%.0f%%",
                        mro.system_mtbf_hours, mro.mttr_minutes, mro.galvanic_corrosion_risk ? "HIGH" : "LOW", mro.recyclability_pct);
            ImGui::Text("Propulsion Cycles: Surge Margin=%.1f%% (%s) | Scramjet Isp=%.0fs | PDE eta=%.1f%%",
                        evidence.ext_cycles.compressor_surge_margin_pct,
                        evidence.ext_cycles.surge_safe ? "SAFE" : "SURGE",
                        evidence.ext_cycles.scramjet_isp_s,
                        evidence.ext_cycles.pde_humphrey_eta * 100.0);
            ImGui::Separator();
            const char *alt_modes[] = {"Standard / Toroidal Prop", "Ion Wind (EHD) Thruster", "Cyclorotor Drum"};
            edit(params.alt_prop_mode, [&](auto *value) {
                return ImGui::Combo("Alternative Propulsion", value, alt_modes, 3);
            });
            if (params.alt_prop_mode == 0) {
                edit(params.toroidal_prop_enabled, [&](auto *value) {
                    return ImGui::Checkbox("Toroidal Tip-Loop Blade (Neuronautics)", value);
                });
            } else if (params.alt_prop_mode == 1) {
                edit(params.ehd_voltage_kv, [&](auto *value) {
                    return ImGui::SliderFloat("EHD Voltage (kV)", value, 10.0f, 80.0f, "%.1f");
                });
                edit(params.ehd_gap_mm, [&](auto *value) {
                    return ImGui::SliderFloat("EHD Gap (mm)", value, 8.0f, 60.0f, "%.1f");
                });
            } else {
                edit(params.cyclorotor_rpm, [&](auto *value) {
                    return ImGui::SliderFloat("Cyclorotor RPM", value, 400.0f, 3600.0f, "%.0f");
                });
            }
            const auto &ap = evidence.ext_alt_prop;
            if (changed) {
                ImGui::TextDisabled("Refreshing propulsion comparison...");
            } else if (!ap.breakdown_safe) {
                ImGui::TextWrapped("EHD result withheld. Field %.2f kV/mm exceeds the model range (<2.2 kV/mm).",
                                   ap.ehd_field_kv_mm);
            } else if (!ap.valid) {
                ImGui::TextWrapped("%s", params.alt_prop_mode == 0
                    ? "Requires an active multirotor drive and a supported thrust estimate."
                    : "Propulsion comparison unavailable. Check model inputs.");
            } else {
                ImGui::TextWrapped("%s", params.alt_prop_mode == 0
                    ? "UNVERIFIED_ESTIMATE | Installed thrust held fixed. Power and noise are comparative estimates."
                    : "UNVERIFIED_ESTIMATE | Separate still-air concept. Does not change the installed drive.");
                ImGui::TextWrapped("Thrust %.2f N | Power %.1f W | dSPL %.1f dBA | Thrust screen %s",
                                   ap.thrust_n, ap.power_w, ap.acoustic_delta_dba,
                                   ap.hover_feasible ? "meets model demand" : "below model demand");
            }
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Subsystems, Stealth & EMC")) {
            edit(params.hyd_pressure_bar, [&](auto *value) {
                return ImGui::SliderFloat("Hyd Pressure (bar)", value, 100.0f, 350.0f, "%.0f");
            });
            edit(params.use_stealth_ram, [&](auto *value) {
                return ImGui::Checkbox("Stealth RAM Coating", value);
            });
            if (params.use_stealth_ram) {
                edit(params.ram_thickness_mm, [&](auto *value) {
                    return ImGui::SliderFloat("RAM Thickness (mm)", value, 0.2f, 5.0f, "%.2f");
                });
            }
            edit(params.lightning_ka, [&](auto *value) {
                return ImGui::SliderFloat("Lightning Zone 1A (kA)", value, 30.0f, 220.0f, "%.0f");
            });
            const auto &sub = evidence.ext_subsystems;
            ImGui::Text("Hyd Actuator Margin=%.2fx | Pump=%.2f kW | ECS Cool Margin=%.1f kW",
                        sub.actuator_margin, sub.hyd_pump_power_kw, sub.ecs_cooling_margin_kw);
            ImGui::Text("Oleo Landing=%.2fg | Brake Energy=%.2f MJ | Stop Dist=%.1f m | OBIGGS=%s",
                        sub.oleo_load_factor_g, sub.brake_energy_mj, sub.landing_stop_dist_m,
                        sub.obiggs_inert_ok ? "INERT OK" : "EXPLOSIVE RISK");
            const auto &sig = evidence.ext_signatures;
            ImGui::Separator();
            ImGui::Text("RCS=%.5f m2 (%.1f dBsm) | IR=%.1f W/sr | RWR=%.1f km | BurnThrough=%.2f km",
                        sig.rcs_m2, sig.rcs_dbsm, sig.ir_intensity_w_sr, sig.rwr_detect_km, sig.burn_through_km);
            ImGui::Text("SAE ARP5412 Lightning Foil dT=%.1f C | HIRF Induced=%.2f V (%s)",
                        sig.lightning_temp_rise_c, sig.hirf_induced_v, sig.lightning_emc_ok ? "EMC/LIGHTNING OK" : "FAIL");
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Orbital, Safety & CAM")) {
            edit(params.orbit_target_alt_km, [&](auto *value) {
                return ImGui::SliderFloat("Orbit Target Alt (km)", value, 250.0f, 40000.0f, "%.0f");
            });
            edit(params.redundant_fcc_channels, [&](auto *value) {
                return ImGui::SliderInt("Redundant FCC Channels", value, 1, 4);
            });
            const auto &o = evidence.ext_orbital;
            ImGui::Text("Hohmann Total dV=%.0f m/s (%.1f hr) | Bi-Elliptic=%.0f m/s | J2 RAAN=%.2f deg/d",
                        o.hohmann_total_dv_m_s, o.hohmann_time_hr, o.bielliptic_total_dv_m_s, o.j2_raan_drift_deg_day);
            ImGui::Text("RW Saturation=%.1f hr (%s) | Rad Dose=%.2f krad (%s)",
                        o.rw_saturation_hours, o.attitude_ok ? "OK" : "SATURATES",
                        o.radiation_dose_krad, o.radiation_ok ? "OK" : "FAIL");
            ImGui::Separator();
            const auto &sz = evidence.ext_sizing;
            ImGui::Text("Illustrative FTA %.2e/hr (%s 1e-9/hr) | FMEA RPN=%d",
                        sz.fta_catastrophic_prob_hr, sz.arp4761_1e9_ok ? "<=" : ">", sz.fmea_rpn);
            ImGui::Text("TMR/QMR Fault Voter Isolation: %s (Voted=%.2f) | WCET Margin=%.1f%%",
                        evidence.ext_mro.faulted_channel_isolated ? "ISOLATED" : "NOT ISOLATED",
                        evidence.ext_mro.voted_output, evidence.ext_mro.wcet_margin_pct);
            ImGui::Text("Zero-Zero Ejection Tail Clearance: %s | CNC Scallop Ra=%.2f um",
                        evidence.ext_mro.ejection_tail_clear ? "CLEAR" : "STRIKE RISK",
                        evidence.ext_mfg.cnc_scallop_ra_um);
            ImGui::Text("CLT Quasi-Iso Ex=%.1f GPa | Tsai-Wu FI=%.4f (RF=%.2fx) | Sym=%s",
                        evidence.ext_mfg.laminate_ex_gpa, evidence.ext_mfg.laminate_tsai_wu_fi,
                        evidence.ext_mfg.laminate_fpf_rf, evidence.ext_mfg.laminate_symmetric ? "YES" : "NO");
            ImGui::Text("CAM MRR=%.2f cm3/min | Defl=%.1f um | DFM=%s",
                        evidence.ext_mfg.cnc_mrr_cm3_min, evidence.ext_mfg.cnc_tool_deflection_um,
                        evidence.ext_mfg.dfm_ok ? "PASS" : "TRAP/WARN");
            ImGui::TextWrapped("This scenario cannot verify PLM release, Win/Linux parity or physical signoff. "
                               "Separate reviewed evidence is required.");
            ImGui::TextDisabled("Certification Lock: DESIGN_ASSESSMENT_ONLY (Not FAA/DGCA/EASA Approved)");
            ImGui::TextWrapped("Simulation examples only. Rectangular stock uses span and root chord. "
                               "Geometry, tooling, fixtures and machine clearance are unverified.");
            auto queue_cam_example = [&](bool adaptive) {
                if (!ipc) return;
                const auto file = adaptive ? "example_adaptive_3axis.nc" : "example_raster_3axis.nc";
                const auto out_nc = ipc->exports_dir() / "cam_examples" / lab::generate_uuid_v4() / file;
                lab::json::Value request(lab::json::Object{});
                request.set("part_name", params.project_name);
                request.set("span_mm", static_cast<double>(params.wingspan_m) * 1000.0);
                request.set("chord_mm", static_cast<double>(params.root_chord_m) * 1000.0);
                request.set("output_path", out_nc.generic_string());
                request.set("cut_depth_mm", adaptive ? 6.0 : 4.0);
                if (adaptive) {
                    request.set("strategy", "adaptive_pocket_3axis");
                    request.set("stock_material", "AL_6061_T6");
                } else {
                    request.set("stepover_mm", 8.0);
                }
                export_banner = ipc->launch_python_command(adaptive ? "cam-toolpath" : "export-gcode",
                                                           lab::json::serialize_pretty(request))
                                    ? "CAM example queued -> " + out_nc.string()
                                    : ipc->snapshot_status().summary_line;
            };
            if (ImGui::Button("3-Axis Raster Example (.nc)")) queue_cam_example(false);
            if (ImGui::Button("Adaptive Helical + DFM Example (.nc)")) queue_cam_example(true);
            if (ImGui::Button("Evaluate CLT Layup & Export Ply DXF Kit") && ipc != nullptr) {
                const auto ply_dir = ipc->exports_dir() / "ply_flat_kit" / lab::generate_uuid_v4();
                std::ostringstream js;
                js << "{\n  \"span_m\": " << params.wingspan_m * 0.5f << ",\n"
                   << "  \"chord_m\": " << params.root_chord_m << ",\n"
                   << "  \"Nx_n_m\": 45000.0,\n"
                   << "  \"export_dir\": \"" << ply_dir.generic_string() << "\"\n}";
                export_banner = ipc->launch_python_command("composites-layup", js.str())
                                    ? ("CLT + Nested Ply DXF queued -> " + ply_dir.string())
                                    : ipc->snapshot_status().summary_line;
            }
            if (ImGui::Button("Run PDM/PLM ECO example") && ipc != nullptr) {
                const auto vault_dir = ipc->tmp_dir() / "plm_examples";
                std::ostringstream js;
                js << "{\n  \"name\": " << lab::json::serialize_jcs(params.project_name) << ",\n"
                   << "  \"wingspan_m\": " << params.wingspan_m << ",\n"
                   << "  \"mass_kg\": " << std::max(0.5, evidence.total_mass_kg) << ",\n"
                   << "  \"vault_dir\": \"" << vault_dir.generic_string() << "\"\n}";
                export_banner = ipc->launch_python_command("plm-vault-eco", js.str())
                                    ? ("Example ECO and BOM rollup queued in " + vault_dir.string())
                                    : ipc->snapshot_status().summary_line;
            }
            ImGui::SameLine();
            if (ImGui::Button("Export sample V&V dossier") && ipc != nullptr) {
                const auto vv_dir = ipc->exports_dir() / "vv_example" / lab::generate_uuid_v4();
                std::ostringstream js;
                js << "{\n  \"channel\": \"airspeed_m_s\",\n"
                   << "  \"out_dir\": \"" << vv_dir.generic_string() << "\"\n}";
                export_banner = ipc->launch_python_command("physical-vv-dossier", js.str())
                                    ? ("Example dossier queued (no physical evidence) -> " + vv_dir.string())
                                    : ipc->snapshot_status().summary_line;
            }
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Invention & X-65 AFC")) {
            edit(params.afc_enabled, [&](auto *value) {
                return ImGui::Checkbox("Enable DARPA X-65 Fluidic Active Flow Control", value);
            });
            edit(params.afc_slots, [&](auto *value) {
                return ImGui::SliderInt("AFC Bleed Slots", value, 2, 28);
            });
            edit(params.afc_bleed_pct, [&](auto *value) {
                return ImGui::SliderFloat("Compressor Bleed Flow (%)", value, 0.0f, 12.0f, "%.1f%%");
            });
            edit(params.afc_backup_flaps_locked, [&](auto *value) {
                return ImGui::Checkbox("Lock Mechanical Backup Flaps (Flapless)", value);
            });
            const char *inv_presets[] = {"X-65 Fluidic Sweeping-Jet Wing", "Hybrid Quad-Tilt + Fluidic Tail"};
            edit(params.inventor_preset_idx, [&](auto *value) {
                return ImGui::Combo("Invention Archetype", value, inv_presets, 2);
            });

            const auto &ax = evidence.ext_afc_inventor;
            ImGui::Separator();
            ImGui::Text("Slot Momentum C_mu = %.5f | dCL_AFC = %.3f | Pitch Cm = %.3f | Roll Cl = %.3f",
                        ax.c_mu, ax.delta_cl_afc, ax.pitch_authority_cm, ax.roll_authority_cl);
            ImGui::Text("Bleed Thrust Loss = %.1f%% | Flapless RCS Delta = %.1f dBsm | 6-DoF Rank = %d (%s)",
                        ax.thrust_penalty_pct, ax.flapless_rcs_delta_dbsm, ax.control_rank_6dof,
                        ax.afc_authority_ok ? "AUTHORITY OK" : "ENABLE BLEED OR FLAPS");
            ImGui::TextDisabled("Steady screening at %.1f m/s (minimum 12). Core flow %.1f kg/s is an estimate.",
                                evidence.afc_inputs.airspeed_m_s, evidence.afc_inputs.core_mass_flow_kg_s);
            ImGui::BeginDisabled(changed || !ax.valid);
            if (ImGui::Button("Run X-65 Fluidic AFC Study") && ipc != nullptr) {
                const auto &input = evidence.afc_inputs;
                lab::json::Value request{lab::json::Object{}};
                request.set("airspeed_m_s", input.airspeed_m_s);
                request.set("air_density_kg_m3", input.air_density_kg_m3);
                request.set("wing_area_m2", input.wing_area_m2);
                request.set("wingspan_m", input.wingspan_m);
                request.set("n_slots", input.n_afc_slots);
                request.set("sweep_deg", input.sweep_deg);
                request.set("backup_flaps_locked", input.backup_flaps_locked);
                request.set("engine_core_mass_flow_kg_s", input.core_mass_flow_kg_s);
                request.set("bleed_mass_flow_kg_s", input.core_mass_flow_kg_s * 0.01 * input.bleed_frac_pct);
                request.set("slot_jet_velocity_m_s", input.slot_jet_vel_m_s);
                request.set("sweeping_jet_hz", 0.0); // Match the steady desktop estimate.
                export_banner = ipc->launch_python_command("afc-x65-solve", lab::json::serialize_jcs(request))
                                    ? "DARPA X-65 Fluidic Active Flow Control study queued"
                                    : ipc->snapshot_status().summary_line;
            }
            ImGui::EndDisabled();
            if (ImGui::Button("Synthesize & Fly Preset") && ipc != nullptr) {
                const char *p_key = (params.inventor_preset_idx == 0) ? "x65_flapless_crane" : "hybrid_quad_afc_vtol";
                std::ostringstream js;
                js << "{\n  \"preset\": \"" << p_key << "\",\n"
                   << "  \"duration_s\": 2.0\n}";
                export_banner = ipc->launch_python_command("invent-vehicle-sim", js.str())
                                    ? "Preset 6-DoF Invention Control Allocator + RK4 test queued"
                                    : ipc->snapshot_status().summary_line;
            }
            if (ImGui::Button("Run Authoritative Project Experiment") && ipc != nullptr) {
                export_banner = ipc->launch_python_command(
                                    "invent-vehicle-sim",
                                    ipc->build_custom_invention_payload_json(
                                        params, doc_meta, 1.5, WorkerIPC::InventionExperimentMode::AuthoritativeProject))
                                    ? "Authoritative Project Invention experiment queued (actual project components & catalog limits)"
                                    : ipc->snapshot_status().summary_line;
            }
            ImGui::SameLine();
            if (ImGui::Button("Run Synthetic Concept Screening") && ipc != nullptr) {
                export_banner = ipc->launch_python_command(
                                    "invent-vehicle-sim",
                                    ipc->build_custom_invention_payload_json(
                                        params, doc_meta, 1.5, WorkerIPC::InventionExperimentMode::SyntheticConceptScreening))
                                    ? "Synthetic Concept Screening queued (disclosed synthetic assumptions; not installed hardware)"
                                    : ipc->snapshot_status().summary_line;
            }
            ImGui::TextDisabled("Reduced-order screening only; authoritative mode preserves 0-rotor, asymmetric layout & catalog limits.");
            if (ImGui::Button("Unfold Sheet-Metal Flat Pattern (.dxf)") && ipc != nullptr) {
                const auto dxf_p = ipc->exports_dir() / "sheet_metal" / lab::generate_uuid_v4() / "sheet_flat_blank.dxf";
                std::ostringstream js;
                js << "{\n  \"k_factor\": 0.44,\n"
                   << "  \"bend_angle_deg\": 90.0,\n"
                   << "  \"thickness_m\": 0.0015,\n"
                   << "  \"output_dxf\": \"" << dxf_p.generic_string() << "\"\n}";
                export_banner = ipc->launch_python_command("sheet-flat-pattern", js.str())
                                    ? ("K-Factor Sheet Flat Pattern DXF queued -> " + dxf_p.string())
                                    : ipc->snapshot_status().summary_line;
            }
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
    ImGui::PopTextWrapPos();
    if (changed) {
        rebuild_geometry();
    }
    ImGui::End();
}

void draw_pfd_hud_overlay(
    const AircraftDesignParams &params,
    const LiveEvidenceSummary &evidence,
    float vp_x,
    float vp_y,
    float vp_w,
    float vp_h) {
    if (!params.show_pfd_hud || vp_w < 220.0f || vp_h < 180.0f) {
        return;
    }
    ImDrawList *dl = ImGui::GetWindowDrawList();
    const ImU32 hud_green = IM_COL32(22, 163, 74, 220);
    const ImU32 hud_warn = IM_COL32(220, 38, 38, 240);
    const float cx = vp_x + 0.5f * vp_w;
    const float cy = vp_y + 0.5f * vp_h;
    const float pitch_px = params.alpha_deg * 3.0f;
    const float bank_rad = params.rc_roll * 0.45f;
    const float c = std::cos(bank_rad), s = std::sin(bank_rad);

    // Horizon & Pitch Ladder
    auto rot_pt = [&](float lx, float ly) -> ImVec2 {
        return ImVec2(cx + lx * c - ly * s, cy + pitch_px + lx * s + ly * c);
    };
    dl->AddLine(rot_pt(-90.0f, 0.0f), rot_pt(-22.0f, 0.0f), hud_green, 2.0f);
    dl->AddLine(rot_pt(22.0f, 0.0f), rot_pt(90.0f, 0.0f), hud_green, 2.0f);
    dl->AddLine(rot_pt(-45.0f, -30.0f), rot_pt(-18.0f, -30.0f), hud_green, 1.4f);
    dl->AddLine(rot_pt(18.0f, -30.0f), rot_pt(45.0f, -30.0f), hud_green, 1.4f);
    // Waterline boresight W
    dl->AddLine(ImVec2(cx - 14.0f, cy), ImVec2(cx - 5.0f, cy), hud_green, 2.0f);
    dl->AddLine(ImVec2(cx + 5.0f, cy), ImVec2(cx + 14.0f, cy), hud_green, 2.0f);
    dl->AddCircle(ImVec2(cx, cy), 4.0f, hud_green, 12, 1.6f);

    // Airspeed & Altitude HUD Tapes
    char buf[96];
    std::snprintf(buf, sizeof(buf), "IAS %.1f m/s\nM %.2f", params.airspeed_m_s, evidence.mach);
    dl->AddRect(ImVec2(vp_x + 14.0f, cy - 26.0f), ImVec2(vp_x + 112.0f, cy + 26.0f), hud_green, 3.0f);
    dl->AddText(ImVec2(vp_x + 20.0f, cy - 18.0f), hud_green, buf);

    std::snprintf(buf, sizeof(buf), "ALT %.0f m\nRCS %.1fdB", params.altitude_asl_m, evidence.ext_signatures.rcs_dbsm);
    dl->AddRect(ImVec2(vp_x + vp_w - 118.0f, cy - 26.0f), ImVec2(vp_x + vp_w - 14.0f, cy + 26.0f), hud_green, 3.0f);
    dl->AddText(ImVec2(vp_x + vp_w - 112.0f, cy - 18.0f), hud_green, buf);

    std::snprintf(buf, sizeof(buf), "Vf %.0f m/s | GM %.1fdB | LQR K=%.2f/%.2f",
                  evidence.ext_flutter.flutter_speed_m_s, evidence.ext_controls.bode_gain_margin_db,
                  evidence.ext_controls.lqr_k_theta, evidence.ext_controls.lqr_k_q);
    dl->AddText(ImVec2(vp_x + 14.0f, vp_y + vp_h - 24.0f),
                evidence.ext_flutter.flutter_safe ? hud_green : hud_warn, buf);
}

} // namespace aerolab
