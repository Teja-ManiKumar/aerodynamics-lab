#include "lab/peer_bundle.hpp"
#include "lab/test_assert.hpp"
#include "app_workbench.hpp"
#include "cad_mesh_builder.hpp"
#include "freeform_sketch_cad.hpp"
#include "library_and_mates_ui.hpp"
#include "logo_assets.hpp"
#include "startup_window.hpp"
#include "viewport_post_and_sharing.hpp"
#include "stress_boundary_search.hpp"
#include "pro_panels_ui.hpp"
#include "worker_ipc.hpp"
#include "flight_identity.hpp"
#include "lab/ecosystem_bridges.hpp"
#include "lab/nonlinear_fea.hpp"
#include "lab/thermal_physics.hpp"
#include "lab/viscous_3d_cfd.hpp"
#include "lab/conformal_volume_mesher.hpp"
#include "lab/cfd_multiphysics_pro.hpp"
#include "lab/fea_enterprise_pro.hpp"
#include "lab/unstructured_compressible_rans.hpp"
#include "lab/live_aero_vlm_cad.hpp"
#include <imgui_internal.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits>
#include <memory>
#include <set>
#include <thread>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <process.h>
#include <windows.h>
#else
#include <unistd.h>
#endif

static void run_audit_remediation_native_tests();
static void run_modernization_native_tests();
static void run_f1_foundation_native_tests();

static void run_phase11_native_tests() {
    const auto p11_suite = std::filesystem::temp_directory_path() / ("aerolab_p11_" + lab::generate_uuid_v4().substr(0, 8));
    LAB_CHECK(lab::remove_all_long_safe(p11_suite));
    std::filesystem::create_directories(p11_suite);

    // A journal may contain only recorded SDK inputs, even when a previous file exists.
    {
        auto wb = std::make_unique<aerolab::AppWorkbench>();
        const auto path = p11_suite / "session_macro.py";
        std::string error;
        LAB_CHECK(!wb->save_macro_script(path, error) && !std::filesystem::exists(path));
        std::ofstream(path) << "# prior journal\n";
        auto contents = [&]() {
            std::ifstream in(path);
            return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
        };
        LAB_CHECK(!wb->save_macro_script(path, error) && contents() == "# prior journal\n");
        wb->params.project_name = "O'Brien\nSecond line";
        wb->record_cfd_macro(18.125, -0.00000025);
        wb->record_cfd_macro(27.25, 3.75);
        LAB_CHECK(wb->save_macro_script(path, error) && error.empty());
        const auto saved = contents();
        LAB_CHECK(saved.find("screening") != std::string::npos);
        LAB_CHECK(saved.find("O'Brien") == std::string::npos);
        LAB_CHECK(saved.find("solve_nonlinear_fea") == std::string::npos);
        LAB_CHECK(saved.find("export_html_report") == std::string::npos);
        const auto first = saved.find("session.solve_viscous_cfd(airspeed_m_s=18.125, alpha_deg=");
        const auto second = saved.find("session.solve_viscous_cfd(airspeed_m_s=27.25, alpha_deg=3.75)");
        LAB_CHECK(first < second && second != std::string::npos);
        LAB_CHECK(std::stod(saved.substr(saved.find("alpha_deg=", first) + 10)) == -0.00000025);
        LAB_CHECK(wb->save_macro_script(path, error) && contents() == saved);
        wb->record_cfd_macro(0, 2);
        LAB_CHECK(!wb->save_macro_script(path, error) && contents() == saved);
        wb = std::make_unique<aerolab::AppWorkbench>();
        wb->record_cfd_macro(18, std::numeric_limits<double>::quiet_NaN());
        LAB_CHECK(!wb->save_macro_script(path, error) && contents() == saved);
        wb = std::make_unique<aerolab::AppWorkbench>();
        for (int i = 0; i < 256; ++i) wb->record_cfd_macro(18, 2);
        LAB_CHECK(wb->save_macro_script(path, error));
        const auto full = contents();
        wb->record_cfd_macro(18, 3);
        LAB_CHECK(!wb->save_macro_script(path, error) && contents() == full);
    }

    // The numeric editor must preserve loaded values and reverse decimal steps.
    for (float original : {0.1f, 0.15f, -0.1f, 0.002f, 0.012345678f, 15600.0f}) {
        const double exact = aerolab::precision_edit_value(original);
        LAB_CHECK(static_cast<float>(exact) == original);
        const double delta = aerolab::precision_edit_value(0.05f);
        const float incremented = static_cast<float>(exact + delta);
        if (original == 0.1f || original == -0.1f || original == 0.15f)
            LAB_CHECK(static_cast<float>(aerolab::precision_edit_value(incremented) - delta) == original);
    }

    // Result caches persist only for the exact active inputs of this workbench.
    {
        aerolab::EngineeringSuiteState suite, other;
        aerolab::DocumentIdentityMeta doc;
        doc.project_id = "part";
        suite.examples_for(doc, "mesh");
        LAB_CHECK(suite.matches(doc, "mesh"));
        LAB_CHECK(!other.matches(doc, "mesh"));
        doc.project_id = "trainer";
        LAB_CHECK(!suite.matches(doc, "mesh"));
        suite.examples_for(doc, "mesh");
        doc.revision_id = "edited";
        LAB_CHECK(!suite.matches(doc, "mesh"));
        suite.examples_for(doc, "mesh");
        doc.engineering_input_sha256 = "new-input";
        LAB_CHECK(!suite.matches(doc, "mesh"));
        suite.examples_for(doc, "mesh");
        LAB_CHECK(!suite.matches(doc, "rebuilt"));
    }

    {
        aerolab::VerificationJob job;
        job.start();
        LAB_CHECK(job.running() && !job.report);
        std::this_thread::sleep_for(std::chrono::milliseconds(125));
        job.cancel_and_wait();
        LAB_CHECK(!job.running() && !job.report);
        job.start();
        job.cancel();
        while (job.running()) {
            job.poll();
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        LAB_CHECK(!job.report && job.message == "Verification cancelled.");
    }

    // OS shortcuts (in particular Alt+F4) must never dispatch a study.
    {
        using aerolab::FunctionKeys;
        FunctionKeys keys;
        LAB_CHECK(keys.matches("F4", "F4", 0));
        for (int mod : {1, 2, 4, 8, 0x1000, 0x2000, 0x4000, 0x8000}) {
            LAB_CHECK(!keys.matches("F4", "F4", mod));
        }
        LAB_CHECK(!keys.matches("F4", "F6", 0));
        LAB_CHECK(!keys.matches("F5", "F5", 0));
        LAB_CHECK(!keys.matches("", "", 0));
        keys.rebind(keys.cut, "F4");
        LAB_CHECK(keys.cut == "F4" && keys.flow == "F2" && keys.valid());
        keys.rebind(keys.flow, "F5");
        LAB_CHECK(keys.flow == "F2");
        auto wb = std::make_unique<aerolab::AppWorkbench>();
        const auto state = p11_suite / "shortcuts";
        wb->init_headless_for_tests(state);
        wb->keys = keys;
        LAB_CHECK(wb->save_keymap());
        wb->keys.flow = "F4";
        LAB_CHECK(!wb->save_keymap());
        wb->load_or_init_keymap();
        LAB_CHECK(wb->keys.flow == "F2" && wb->keys.cut == "F4");
        const auto path = lab::resolve_writable_state_dir(state, "config") / "keymap.json";
        for (const auto *bad : {
                 R"({"cut_view":"F6","zebra":"F3","viscous_cfd":"F4","nonlinear_fea":"F6"})",
                 R"({"cut_view":"F6","zebra":"F3","viscous_cfd":"F5","nonlinear_fea":"F7"})",
                 R"({"cut_view":"F6"})", R"({"cut_view":"F6","cut_view":"F4"})", "{"}) {
            LAB_CHECK(lab::atomic_write_file(path, bad).ok);
            wb->load_or_init_keymap();
            LAB_CHECK(wb->keys.flow == "F2" && wb->keys.cut == "F4" && wb->keys.valid());
        }
    }

    // 25a. Packaged / installed root MUST never write '.local/' inside the install directory
    const auto pkg_dir = p11_suite / "Program Files (ReadOnlySim)" / "AerodynamicsLab";
    std::filesystem::create_directories(pkg_dir);
    {
        std::ofstream pm(pkg_dir / "package_manifest.json", std::ios::trunc);
        pm << "{\"schema_version\":\"1.0\"}\n";
    }
    const auto resolved_cache = lab::resolve_writable_state_dir(pkg_dir, "cache");
    LAB_CHECK(!resolved_cache.empty());
    LAB_CHECK(!std::filesystem::exists(pkg_dir / ".local"));
    {
        const auto subdir = "cache/check-" + lab::generate_uuid_v4();
        const auto isolated = lab::resolve_writable_state_dir(pkg_dir, subdir);
        const auto sentinel = isolated / ".write_probe.tmp";
        LAB_CHECK(lab::atomic_write_file(sentinel, "keep").ok);
        LAB_CHECK(lab::resolve_writable_state_dir(pkg_dir, subdir) == isolated);
        std::string token;
        std::ifstream(sentinel) >> token;
        LAB_CHECK(token == "keep");
        LAB_CHECK(std::filesystem::remove(sentinel));
        LAB_CHECK(std::filesystem::remove(isolated));
    }
    const std::string rc_str = resolved_cache.lexically_normal().string();
    const std::string pkg_str = pkg_dir.lexically_normal().string();
    LAB_CHECK(rc_str.rfind(pkg_str, 0) != 0);

    // 25b. Spaces & Unicode paths for workbench state and V2 project save/reopen
    const std::u8string u8_dir = u8"Aerospace Lab — Prototyp αβγ";
    const std::u8string u8_proj = u8"Propulsion δ Test.v2.json";
    const auto uni_root = p11_suite / std::filesystem::path(u8_dir);
    const auto uni_proj = uni_root / "projects" / std::filesystem::path(u8_proj);
    {
        auto wb_uni = std::make_unique<aerolab::AppWorkbench>();
        wb_uni->init_headless_for_tests(uni_root / "wb_state");
        wb_uni->set_no_python_mode(true);
        wb_uni->params.wingspan_m = 2.15f;
        wb_uni->rebuild_geometry();
        const auto sv = wb_uni->save_project_file_detailed(uni_proj);
        LAB_CHECK(sv.status == lab::SaveStatus::CompleteSuccess);
        const std::string h_before = wb_uni->doc_meta.engineering_input_sha256;
        LAB_CHECK(!h_before.empty());
        LAB_CHECK(std::filesystem::exists(lab::to_fs_path(uni_proj)));

        auto wb_uni2 = std::make_unique<aerolab::AppWorkbench>();
        wb_uni2->init_headless_for_tests(uni_root / "wb_state2");
        wb_uni2->set_no_python_mode(true);
        LAB_CHECK(wb_uni2->open_project_file(uni_proj));
        LAB_CHECK(std::abs(wb_uni2->params.wingspan_m - 2.15f) < 1e-4f);
        LAB_CHECK(wb_uni2->doc_meta.engineering_input_sha256 == h_before);
    }

    // 25c. Concurrent WorkerIPC session isolation & selective shutdown cleanup
    const auto repo_root = aerolab::detect_repo_root();
    std::filesystem::path tmp1;
    std::filesystem::path tmp2;
    std::optional<std::filesystem::path> dossier;
    {
        aerolab::WorkerIPC ipc_1(repo_root);
        {
            aerolab::WorkerIPC ipc_2(repo_root);
            LAB_CHECK(ipc_1.session_id() != ipc_2.session_id());
            tmp1 = ipc_1.tmp_dir();
            tmp2 = ipc_2.tmp_dir();
            LAB_CHECK(tmp1 != tmp2);
            LAB_CHECK(std::filesystem::exists(lab::to_fs_path(tmp1)));
            LAB_CHECK(std::filesystem::exists(lab::to_fs_path(tmp2)));
            aerolab::VerificationJob verification;
            LAB_CHECK(!verification.export_report(ipc_2));
            verification.report.emplace();
            verification.report->markdown_summary = "# Reference";
            LAB_CHECK(!verification.export_report(ipc_2));
            verification.report->json_summary = R"({"all_passed":false})";
            dossier = verification.export_report(ipc_2);
            LAB_CHECK(dossier && dossier->parent_path() == ipc_2.exports_dir() / "vv_dossiers");
        } // ipc_2 shuts down here
        LAB_CHECK(!std::filesystem::exists(lab::to_fs_path(tmp2)));
        for (const auto &[name, expected] : {std::pair{"vv_dossier.md", "# Reference"},
                                             std::pair{"vv_dossier.json", R"({"all_passed":false})"}}) {
            std::ifstream stream(lab::to_fs_path(*dossier / name));
            std::string contents;
            LAB_CHECK(std::getline(stream, contents) && contents == expected);
        }
        std::filesystem::remove_all(lab::to_fs_path(*dossier));
        LAB_CHECK(std::filesystem::exists(lab::to_fs_path(tmp1))); // sibling untouched!

        // 25d. Invalid command & invalid zero timeout refused cleanly
        LAB_CHECK(!ipc_1.launch_python_command("", "{}"));
        LAB_CHECK(ipc_1.snapshot_status().lifecycle_state == aerolab::WorkerLifecycleState::ResourceAdmissionRefused);
        aerolab::WorkerJobContext zero_ctx{"p1", "r1", 1, "abc", 0};
        LAB_CHECK(!ipc_1.launch_python_command("phase3-4-eval", "{}", "", &zero_ctx));
        LAB_CHECK(ipc_1.snapshot_status().lifecycle_state == aerolab::WorkerLifecycleState::ResourceAdmissionRefused);

        // 25e. Short timeout terminates worker cleanly with TimedOut state
        aerolab::WorkerJobContext short_ctx{"p1", "r1", 1, "abc", 80};
        LAB_CHECK(ipc_1.launch_python_command("phase3-4-eval", "{}", "", &short_ctx));
        while (ipc_1.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(15));
        {
            const auto st = ipc_1.snapshot_status();
            LAB_CHECK(!st.last_ok);
            LAB_CHECK(st.lifecycle_state == aerolab::WorkerLifecycleState::TimedOut);
        }

        // 25f. User cancellation terminates active worker cleanly with Cancelled state
        aerolab::WorkerJobContext cancel_ctx{"p1", "r1", 1, "abc", 30000};
        LAB_CHECK(ipc_1.launch_python_command("phase3-4-eval", "{}", "", &cancel_ctx));
        for (int w = 0; w < 200; ++w) {
            if (ipc_1.snapshot_status().lifecycle_state == aerolab::WorkerLifecycleState::Running) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        LAB_CHECK(ipc_1.cancel_active_job());
        while (ipc_1.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(15));
        {
            const auto st = ipc_1.snapshot_status();
            LAB_CHECK(!st.last_ok);
            LAB_CHECK(st.lifecycle_state == aerolab::WorkerLifecycleState::Cancelled);
            LAB_CHECK(st.failure_reason == "cancelled_by_user");
            LAB_CHECK(!ipc_1.cancel_active_job());
            LAB_CHECK(ipc_1.snapshot_status().lifecycle_state == aerolab::WorkerLifecycleState::Cancelled);
        }

        // 25g. Late result from project A cannot land in project B after switch
        aerolab::AircraftDesignParams sw_p;
        sw_p.rotor_count = 4;
        sw_p.active_propulsion_part_id = "motor_mn3508_kv380";
        aerolab::DocumentIdentityMeta sw_meta;
        sw_meta.project_id = "proj-phase11-a";
        sw_meta.revision_id = "rev-1";
        sw_meta.document_revision = 1;
        ipc_1.set_active_project_context(sw_meta.project_id, sw_meta.revision_id, 1);
        const std::string sw_payload = ipc_1.build_custom_invention_payload_json(sw_p, &sw_meta, 0.4);
        LAB_CHECK(ipc_1.launch_python_command("invent-vehicle-sim", sw_payload));
        ipc_1.set_active_project_context("proj-phase11-b", "rev-2", 1);
        while (ipc_1.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(15));
        aerolab::LiveEvidenceSummary dummy_ev;
        LAB_CHECK(!ipc_1.poll_completed_results(dummy_ev));
        LAB_CHECK(ipc_1.snapshot_status().lifecycle_state == aerolab::WorkerLifecycleState::ResultSuperseded);

        // 25h. Missing Python runtime fails loudly with Failed state
#ifdef _WIN32
        const wchar_t *prev_py = _wgetenv(L"LAB_PYTHON");
        const std::wstring prev_copy = prev_py ? prev_py : L"";
        _wputenv_s(L"LAB_PYTHON", L"Z:\\nonexistent_aerolab_py_999\\python.exe");
#else
        const char *prev_py = std::getenv("LAB_PYTHON");
        const std::string prev_copy = prev_py ? prev_py : "";
        setenv("LAB_PYTHON", "/nonexistent_aerolab_py_999/python3", 1);
#endif
        aerolab::WorkerJobContext miss_ctx{"proj-phase11-b", "rev-2", 1, "abc", 5000};
        LAB_CHECK(ipc_1.launch_python_command("invent-vehicle-sim", sw_payload, "", &miss_ctx));
        while (ipc_1.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(15));
        {
            const auto st = ipc_1.snapshot_status();
            LAB_CHECK(!st.last_ok);
            LAB_CHECK(st.lifecycle_state == aerolab::WorkerLifecycleState::Failed);
        }
#ifdef _WIN32
        _wputenv_s(L"LAB_PYTHON", prev_copy.c_str());
#else
        if (prev_copy.empty()) unsetenv("LAB_PYTHON");
        else setenv("LAB_PYTHON", prev_copy.c_str(), 1);
#endif
    }
    LAB_CHECK(!std::filesystem::exists(lab::to_fs_path(tmp1)));

    // 25i. Presentation-only selection & graphics independence from scientific outputs
    {
        auto wb_pres = std::make_unique<aerolab::AppWorkbench>();
        wb_pres->init_headless_for_tests(p11_suite / "wb_pres");
        wb_pres->set_no_python_mode(true);
        wb_pres->params.family = aerolab::VehicleFamily::FixedWing;
        wb_pres->rebuild_geometry();
        const std::uint64_t rb0 = wb_pres->geometry_rebuild_count;
        const std::string r0 = wb_pres->doc_meta.revision_id;
        const int dr0 = wb_pres->doc_meta.document_revision;
        const double mass0 = wb_pres->evidence.total_mass_kg;
        const double cl0 = wb_pres->cfd_fea_cache.live_vlm_polar.cl;
        const double fos0 = wb_pres->evidence.structural_fos;

        wb_pres->selected_part_idx = wb_pres->scene.assembly_parts.empty() ? -1 : 0;
        wb_pres->shading_mode = aerolab::ShadingMode::Wireframe;
        wb_pres->viewport_layout = aerolab::ViewportLayout::Ortho4View;
        wb_pres->dark_canvas = true;
        wb_pres->update_selection_presentation();

        LAB_CHECK(wb_pres->geometry_rebuild_count == rb0);
        LAB_CHECK(wb_pres->selection_update_count >= 1);
        LAB_CHECK(wb_pres->doc_meta.revision_id == r0);
        LAB_CHECK(wb_pres->doc_meta.document_revision == dr0);
        LAB_CHECK(std::abs(wb_pres->evidence.total_mass_kg - mass0) < 1e-12);
        LAB_CHECK(std::abs(wb_pres->cfd_fea_cache.live_vlm_polar.cl - cl0) < 1e-12);
        LAB_CHECK(std::abs(wb_pres->evidence.structural_fos - fos0) < 1e-12);
    }

    LAB_CHECK(lab::remove_all_long_safe(p11_suite));
}

static void run_phase12_native_tests() {
    const auto p12_suite = std::filesystem::temp_directory_path() / ("aerolab_p12_" + lab::generate_uuid_v4().substr(0, 8));
    std::filesystem::remove_all(p12_suite);
    std::filesystem::create_directories(p12_suite);

    // Clear LAB_PYTHON temporarily so runtime discovery exercises installed/bundled paths only
#ifdef _WIN32
    std::wstring prev_copy;
    if (const wchar_t *prev = _wgetenv(L"LAB_PYTHON")) prev_copy = prev;
    _wputenv_s(L"LAB_PYTHON", L"");
#else
    std::string prev_copy;
    if (const char *prev = std::getenv("LAB_PYTHON")) prev_copy = prev;
    unsetenv("LAB_PYTHON");
#endif

    // 26a. Broken bundled python_runtime MUST refuse silent system-Python fallback
    {
        const auto broken_pkg = p12_suite / "InstalledBrokenRuntime";
        std::filesystem::create_directories(broken_pkg / "python_runtime");
        std::filesystem::create_directories(broken_pkg / "scripts");
        std::filesystem::create_directories(broken_pkg / "data" / "components");
        {
            std::ofstream pm(broken_pkg / "package_manifest.json", std::ios::trunc);
            pm << "{\"schema_version\":\"1.0\",\"python_runtime_bundled\":true}\n";
            std::ofstream lp(broken_pkg / "scripts" / "lab_project.py", std::ios::trunc);
            lp << "import sys; sys.exit(0)\n";
        }
        aerolab::WorkerIPC ipc_broken(broken_pkg);
        aerolab::WorkerJobContext ctx{"p12_a", "r1", 1, "abc", 5000};
        LAB_CHECK(ipc_broken.launch_python_command("phase3-4-eval", "{}", "", &ctx));
        while (ipc_broken.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(15));
        const auto st = ipc_broken.snapshot_status();
        LAB_CHECK(!st.last_ok);
        LAB_CHECK(st.lifecycle_state == aerolab::WorkerLifecycleState::Failed);
        LAB_CHECK(st.python_runtime_source == "bundled_runtime_broken");
        LAB_CHECK(st.failure_reason.find("fallback") != std::string::npos);
        LAB_CHECK(!std::filesystem::exists(broken_pkg / ".local"));
    }

    // 26b. Unbundled installed package without bundled runtime or LAB_PYTHON refuses silent PATH fallback
    {
        const auto unbundled_pkg = p12_suite / "InstalledUnbundled";
        std::filesystem::create_directories(unbundled_pkg / "scripts");
        std::filesystem::create_directories(unbundled_pkg / "data" / "components");
        {
            std::ofstream pm(unbundled_pkg / "package_manifest.json", std::ios::trunc);
            pm << "{\"schema_version\":\"1.0\",\"python_runtime_bundled\":false}\n";
            std::ofstream lp(unbundled_pkg / "scripts" / "lab_project.py", std::ios::trunc);
            lp << "import sys; sys.exit(0)\n";
        }
        aerolab::WorkerIPC ipc_unb(unbundled_pkg);
        aerolab::WorkerJobContext ctx{"p12_b", "r1", 1, "def", 5000};
        LAB_CHECK(ipc_unb.launch_python_command("phase3-4-eval", "{}", "", &ctx));
        while (ipc_unb.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(15));
        const auto st = ipc_unb.snapshot_status();
        LAB_CHECK(!st.last_ok);
        LAB_CHECK(st.lifecycle_state == aerolab::WorkerLifecycleState::Failed);
        LAB_CHECK(st.python_runtime_source == "unbundled_installed_no_runtime");
        LAB_CHECK(!std::filesystem::exists(unbundled_pkg / ".local"));
    }

#ifdef _WIN32
    _wputenv_s(L"LAB_PYTHON", prev_copy.c_str());
#else
    if (prev_copy.empty()) unsetenv("LAB_PYTHON");
    else setenv("LAB_PYTHON", prev_copy.c_str(), 1);
#endif

    // 26c. Contained worker execution records process_tree_contained=true on supported platform spawn
    {
        const auto repo_root = aerolab::detect_repo_root();
        aerolab::WorkerIPC ipc_tree(repo_root);
        aerolab::WorkerJobContext short_ctx{"p12_c", "r1", 1, "ghi", 80};
        LAB_CHECK(ipc_tree.launch_python_command("phase3-4-eval", "{}", "", &short_ctx));
        while (ipc_tree.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(15));
        const auto st = ipc_tree.snapshot_status();
        LAB_CHECK(st.process_tree_contained);
        LAB_CHECK(st.lifecycle_state == aerolab::WorkerLifecycleState::TimedOut);
    }

    // 26d. Conformal 3D FEA cancellation guard during async solve / clean destruction
    {
        auto wb = std::make_unique<aerolab::AppWorkbench>();
        wb->init_headless_for_tests(p12_suite / "wb_cancel");
        wb->set_no_python_mode(true);
        wb->params.family = aerolab::VehicleFamily::FixedWing;
        wb->rebuild_geometry();
        wb->run_conformal_3d_arbitrary_solve_cpp();
        wb->cfd_cancel_flag.store(true);
        wb->wait_for_native_solver();
        LAB_CHECK(!wb->is_native_solver_busy());
    }

    std::filesystem::remove_all(p12_suite);
}

static bool current_process_logged_session(const aerolab::WorkerIPC &ipc, const std::string &session) {
#ifdef _WIN32
    const auto pid = _getpid();
#else
    const auto pid = getpid();
#endif
    const auto path = ipc.log_dir() / ("aerolab_" + std::to_string(pid) + ".log");
    std::ifstream log(lab::to_fs_path(path));
    for (std::string line; std::getline(log, line);) {
        if (line.ends_with(" | Session: " + session)) return true;
    }
    return false;
}

static void check_isolated_worker_log() {
    const auto state = std::filesystem::temp_directory_path() / ("aerolab_log_" + lab::generate_uuid_v4());
    LAB_CHECK(std::filesystem::create_directory(state));
#ifdef _WIN32
    LAB_CHECK(_wputenv_s(L"AEROFORGE_STATE_DIR", state.c_str()) == 0);
#else
    LAB_CHECK(setenv("AEROFORGE_STATE_DIR", state.c_str(), 1) == 0);
#endif
    {
        aerolab::WorkerIPC ipc(aerolab::detect_repo_root());
        LAB_CHECK(ipc.log_dir() == state / "logs");
        LAB_CHECK(current_process_logged_session(ipc, ipc.session_id()));
        LAB_CHECK(!current_process_logged_session(ipc, lab::generate_uuid_v4()));
    }
    // The rest of this test executable requires independent state roots for
    // each synthetic project. A global override would alias those fixtures.
#ifdef _WIN32
    LAB_CHECK(_wputenv_s(L"AEROFORGE_STATE_DIR", L"") == 0);
#else
    LAB_CHECK(unsetenv("AEROFORGE_STATE_DIR") == 0);
#endif
    lab::remove_all_long_safe(state);
}

static void check_new_part_sketch_isolation() {
    using namespace aerolab;
    auto wb = std::make_unique<AppWorkbench>();
    const auto root = std::filesystem::temp_directory_path() / ("aerolab_preset_" + lab::generate_uuid_v4());
    wb->init_headless_for_tests(root);
    wb->set_no_python_mode(true);
    LAB_CHECK(wb->new_project(VehicleFamily::CustomPart));
    auto &part = wb->params.active_part;
    part.length_m = 0.40f;
    part.width_m = 0.24f;
    part.thickness_m = 0.12f;
    part.hole_radius_m = 0.05f;
    part.circular_pattern_count = 8;
    part.part_name = "Plate to restore";
    wb->params.prop_pitch_deg = 32.0f;
    wb->freeform_ui.propeller_twist_deg = 20.0f;
    wb->rebuild_geometry();

    wb->new_part_sketch(SketchShapeKind::CustomPropeller);
    LAB_CHECK(part.sketch_kind == SketchShapeKind::CustomPropeller);
    LAB_CHECK(!pitched_propeller_input_error(part, wb->params.prop_pitch_deg, wb->freeform_ui.propeller_twist_deg));
    LAB_CHECK(part.circular_pattern_count == 2 && part.thickness_m <= 0.08f);
    auto propeller = part;
    propeller.width_m = 0.3f * propeller.length_m;
    LAB_CHECK(!author_pitched_propeller(propeller, wb->params.prop_pitch_deg));
    LAB_CHECK(propeller.freeform_features.empty());
    propeller = part;
    LAB_CHECK(author_pitched_propeller(propeller, wb->params.prop_pitch_deg));
    LAB_CHECK(propeller.freeform_features.size() == 4);
    wb->undo();
    LAB_CHECK(part.sketch_kind == SketchShapeKind::RoundedPlate && part.part_name == "Plate to restore");
    LAB_CHECK(part.width_m == 0.24f && part.length_m == 0.40f && part.thickness_m == 0.12f);
    LAB_CHECK(part.circular_pattern_count == 8 && wb->params.prop_pitch_deg == 32.0f);
    wb->redo();
    LAB_CHECK(part.sketch_kind == SketchShapeKind::CustomPropeller);
    LAB_CHECK(!pitched_propeller_input_error(part, wb->params.prop_pitch_deg));

    wb->undo();
    LAB_CHECK(part.thickness_m == 0.12f);
    wb->new_part_sketch(SketchShapeKind::CustomBodyShell);
    LAB_CHECK(!tapered_body_shell_input_error(part));
    auto shell = part;
    LAB_CHECK(author_tapered_body_shell(shell) && shell.freeform_features.size() == 1);
    part = shell;
    wb->new_part_sketch(SketchShapeKind::FreeformBrep);
    LAB_CHECK(part.freeform_mode && !part.freeform_sketch.entities.empty());
    LAB_CHECK(part.freeform_features.size() == 1);
    LAB_CHECK(part.freeform_features.front().op == FreeformOpKind::ExtrudeBoss);
    wb->undo();
    LAB_CHECK(part.freeform_mode && part.freeform_features.size() == 1);
    LAB_CHECK(part.freeform_features.front().op == FreeformOpKind::Revolve);
    wb->shutdown();
    lab::remove_all_long_safe(root);
}

static void check_project_replacement_isolation() {
    const auto root = std::filesystem::temp_directory_path() / ("aerolab_recovery_" + lab::generate_uuid_v4());
    {
        auto wb = std::make_unique<aerolab::AppWorkbench>();
        wb->init_headless_for_tests(root);
        wb->set_no_python_mode(true);
        const auto source_path = root / "source.json";
        const auto restored_path = root / "restored.json";
        const auto add_study = [&](const char *iterative_status, bool converged) {
            lab::DocumentEvidenceRecord record;
            record.evidence_id = lab::generate_uuid_v4();
            record.solver_id = "lab_core_conformal_3d";
            record.document_revision = wb->doc_meta.document_revision;
            record.revision_id = wb->doc_meta.revision_id;
            record.engineering_input_sha256 = wb->doc_meta.engineering_input_sha256;
            record.metrics.set("converged", converged);
            record.metrics.set("iterative_convergence_status", iterative_status);
            record.metrics.set("field_available", true);
            record.metrics.set("execution_status", "PARTIAL");
            wb->doc_meta.evidence_records.push_back(record);
            return record.evidence_id;
        };

        wb->new_project(aerolab::VehicleFamily::FixedWing);
        const auto restored_id = wb->doc_meta.project_id;
        const auto restored_study = add_study("NOT_CONVERGED", true);
        const std::string upstream_digest(64, 'a');
        const std::string downstream_digest(64, 'b');
        wb->doc_meta.evidence_records.back().metrics.set("result_sha256", upstream_digest);
        const auto downstream_study = add_study("CONVERGED", true);
        auto &downstream = wb->doc_meta.evidence_records.back();
        downstream.solver_id = "lab_core_nonlinear_fea";
        downstream.metrics.set("cfd_source_study_id", restored_study);
        downstream.metrics.set("upstream_result_sha256", upstream_digest);
        downstream.metrics.set("result_sha256", downstream_digest);
        LAB_CHECK(wb->save_project_file(restored_path));

        wb->new_project(aerolab::VehicleFamily::Multirotor);
        const auto source_id = wb->doc_meta.project_id;
        const auto source_study = add_study("CONVERGED", true);
        LAB_CHECK(wb->save_project_file(source_path));
        LAB_CHECK(wb->open_project_file(source_path));
        wb->set_no_python_mode(false);
        LAB_CHECK(!wb->has_unsaved_changes());
        LAB_CHECK(!wb->worker()->no_python_mode());
        LAB_CHECK(wb->open_project_file(source_path));
        LAB_CHECK(!wb->worker()->no_python_mode());
        wb->set_no_python_mode(true);
        LAB_CHECK(!wb->has_unsaved_changes());
        const auto legacy_path = root / "legacy-runtime-mode.json";
        auto legacy_doc = lab::json::parse(aerolab::WorkerIPC::build_document_v2_json(wb->params, wb->doc_meta));
        LAB_CHECK(legacy_doc.has_value());
        auto *legacy_prefs = legacy_doc->find_mut("presentation_preferences");
        LAB_CHECK(legacy_prefs != nullptr && legacy_prefs->find("no_python_mode") == nullptr);
        legacy_prefs->set("no_python_mode", false);
        LAB_CHECK(lab::atomic_write_file(legacy_path, lab::json::serialize_pretty(*legacy_doc)).ok);
        LAB_CHECK(wb->open_project_file(legacy_path));
        LAB_CHECK(wb->worker()->no_python_mode() && !wb->has_unsaved_changes());
        LAB_CHECK(wb->open_project_file(source_path));
        LAB_CHECK(wb->study_history.size() == 1 && wb->study_history.front().study_id == source_study);
        wb->push_undo_snapshot();
        wb->hidden_solid_ids.insert(42);
        wb->picked_face_id_view = 8;
        wb->cfd_fea_cache.has_field = true;
        wb->evidence.playing = true;

        LAB_CHECK(wb->restore_recovery_for_project(restored_id));
        LAB_CHECK(wb->doc_meta.project_id == restored_id);
        LAB_CHECK(wb->study_history.size() == 2 && wb->study_history.front().study_id == restored_study);
        LAB_CHECK(wb->study_history.front().iterative_status == "NOT_CONVERGED");
        LAB_CHECK(!wb->study_history.front().converged && !wb->study_history.front().accepted);
        LAB_CHECK(wb->study_history.front().field_available && !wb->cfd_fea_cache.has_field);
        const auto report_path = root / "report.html";
        const auto report = wb->build_engineering_report_request(report_path);
        const auto *rows = report.find("vv_rows")->as_array();
        LAB_CHECK(rows && rows->size() == 2);
        const auto *source_row = rows->front().as_array();
        const auto *structural_row = rows->back().as_array();
        LAB_CHECK(source_row && source_row->size() == 3 && structural_row && structural_row->size() == 3);
        LAB_CHECK((*source_row)[1].get_string() == "CURRENT");
        const auto source_observation = (*source_row)[2].get_string();
        const auto structural_observation = (*structural_row)[2].get_string();
        LAB_CHECK(source_observation.find("Iterative convergence: NOT_CONVERGED") != std::string::npos);
        LAB_CHECK(source_observation.find("Result SHA-256: " + upstream_digest) != std::string::npos);
        LAB_CHECK(structural_observation.find("Study ID: " + downstream_study) != std::string::npos);
        LAB_CHECK(structural_observation.find("Pressure lineage: Matches recorded source") != std::string::npos);
        LAB_CHECK(structural_observation.find("Source CFD study ID: " + restored_study) != std::string::npos);
        LAB_CHECK(structural_observation.find("Upstream result SHA-256: " + upstream_digest) != std::string::npos);
        LAB_CHECK(structural_observation.find("Result SHA-256: " + downstream_digest) != std::string::npos);
        LAB_CHECK(structural_observation.find(source_study) == std::string::npos);
        LAB_CHECK(!wb->evidence.playing && wb->hidden_solid_ids.empty() && wb->picked_face_id_view == -1);
        LAB_CHECK(wb->has_unsaved_changes());
        wb->undo();
        LAB_CHECK(wb->doc_meta.project_id == restored_id && wb->params.family == aerolab::VehicleFamily::FixedWing);

        LAB_CHECK(wb->open_project_file(source_path));
        wb->undo();
        LAB_CHECK(wb->doc_meta.project_id == source_id && wb->params.family == aerolab::VehicleFamily::Multirotor);
        LAB_CHECK(wb->study_history.size() == 1 && wb->study_history.front().study_id == source_study);
        LAB_CHECK(!wb->has_unsaved_changes());
        const auto target_digest = wb->doc_meta.loaded_target_jcs_sha256;
        const float saved_arm_length = wb->params.arm_length_m;
        wb->params.arm_length_m += 0.025f;
        wb->rebuild_geometry();
        const auto edited_report = wb->build_engineering_report_request(report_path);
        const auto *edited_rows = edited_report.find("vv_rows")->as_array();
        LAB_CHECK(edited_rows && edited_rows->size() == 1);
        const auto *edited_row = edited_rows->front().as_array();
        LAB_CHECK(edited_row && edited_row->size() == 3 && (*edited_row)[1].get_string() == "STALE");
        LAB_CHECK((*edited_row)[2].get_string().find(restored_study) == std::string::npos);
        LAB_CHECK(wb->autosave_session());
        LAB_CHECK(wb->open_project_file(source_path) && !wb->has_unsaved_changes());
        LAB_CHECK(wb->restore_recovery_for_project(source_id));
        LAB_CHECK(wb->params.arm_length_m > saved_arm_length);
        LAB_CHECK(!target_digest.empty() && wb->doc_meta.loaded_target_jcs_sha256 == target_digest);
        LAB_CHECK(wb->has_unsaved_changes());
        LAB_CHECK(wb->study_evidence_status(0) == "STALE");
        wb->params.arm_length_m = saved_arm_length;
        wb->rebuild_geometry();
        LAB_CHECK(wb->doc_meta.engineering_input_sha256 == wb->study_history.front().engineering_input_sha256);
        LAB_CHECK(wb->doc_meta.evidence_records.front().status == "STALE");
        LAB_CHECK(wb->study_evidence_status(0) == "STALE");
        const auto repeated_study = add_study("CONVERGED", true);
        LAB_CHECK(wb->save_project_file(source_path) && !wb->has_unsaved_changes());
        LAB_CHECK(wb->open_project_file(source_path));
        LAB_CHECK(wb->study_history.size() == 2);
        LAB_CHECK(wb->study_history.front().study_id == source_study);
        LAB_CHECK(wb->study_history.back().study_id == repeated_study);
        LAB_CHECK(wb->study_evidence_status(0) == "STALE");
        LAB_CHECK(wb->study_evidence_status(1) == "CURRENT");

        LAB_CHECK(wb->save_version_snapshot("Before second arm edit"));
        const auto versions = wb->list_versions();
        LAB_CHECK(versions.size() == 1);
        const float historical_arm_length = wb->params.arm_length_m;
        wb->params.arm_length_m += 0.04f;
        wb->rebuild_geometry();
        const float edited_arm = wb->params.arm_length_m;
        const auto edited_revision = wb->doc_meta.revision_id;
        using Action = aerolab::AppWorkbench::PendingLifecycleAction;
        wb->request_version_restore(versions.front());
        LAB_CHECK(wb->pending_lifecycle_action == Action::RestoreVersion && wb->show_unsaved_guard_modal);
        LAB_CHECK(wb->params.arm_length_m == edited_arm && wb->doc_meta.revision_id == edited_revision);
        wb->cancel_pending_action();
        LAB_CHECK(wb->pending_lifecycle_action == Action::None && !wb->show_unsaved_guard_modal);
        wb->request_recovery_restore();
        LAB_CHECK(wb->pending_lifecycle_action == Action::RestoreRecovery && wb->show_unsaved_guard_modal);
        LAB_CHECK(wb->params.arm_length_m == edited_arm && wb->has_unsaved_changes());
        wb->cancel_pending_action();
        LAB_CHECK(wb->save_project_file(source_path) && !wb->has_unsaved_changes());
        const auto current_on_disk = wb->doc_meta.loaded_target_jcs_sha256;
        const auto version_path = lab::resolve_writable_state_dir(root, "state") / std::filesystem::path(versions.front().path);
        const auto read_file = [](const std::filesystem::path &path) {
            std::ifstream stream(path, std::ios::binary);
            return std::string(std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>());
        };
        const auto version_bytes = read_file(version_path);
        const auto newer_bytes = read_file(source_path);
        LAB_CHECK(!version_bytes.empty() && version_bytes != newer_bytes);
        LAB_CHECK(lab::atomic_write_file(version_path, newer_bytes).ok);
        const auto current_arm_length = wb->params.arm_length_m;
        LAB_CHECK(!wb->restore_version_snapshot(versions.front()));
        LAB_CHECK(wb->params.arm_length_m == current_arm_length);
        LAB_CHECK(wb->doc_meta.active_file_path == source_path.string());
        LAB_CHECK(!wb->has_unsaved_changes());
        LAB_CHECK(lab::atomic_write_file(version_path, version_bytes).ok);
        auto bad_entry = versions.front();
        bad_entry.path = source_path.string();
        LAB_CHECK(!wb->restore_version_snapshot(bad_entry));
        bad_entry = versions.front();
        bad_entry.revision_id = lab::generate_uuid_v4();
        LAB_CHECK(!wb->restore_version_snapshot(bad_entry));
        LAB_CHECK(wb->params.arm_length_m == current_arm_length && !wb->has_unsaved_changes());
        wb->request_version_restore(versions.front());
        LAB_CHECK(wb->pending_lifecycle_action == Action::None);
        LAB_CHECK(wb->has_unsaved_changes());
        LAB_CHECK(wb->params.arm_length_m == historical_arm_length);
        LAB_CHECK(wb->doc_meta.active_file_path == source_path.string());
        LAB_CHECK(wb->doc_meta.loaded_target_jcs_sha256 == current_on_disk);
        wb->request_recovery_restore();
        wb->finish_pending_action();
        LAB_CHECK(wb->params.arm_length_m == edited_arm && !wb->has_unsaved_changes());
        LAB_CHECK(wb->pending_lifecycle_action == Action::None && !wb->show_unsaved_guard_modal);
        LAB_CHECK(wb->open_project_file(source_path));
        LAB_CHECK(!wb->has_unsaved_changes() && wb->params.arm_length_m > historical_arm_length);
        LAB_CHECK(wb->restore_version_snapshot(versions.front()));
        LAB_CHECK(wb->save_project_file(source_path) && !wb->has_unsaved_changes());

        wb->new_project(aerolab::VehicleFamily::FixedWing);
        LAB_CHECK(wb->restore_version_snapshot(versions.front()));
        LAB_CHECK(wb->doc_meta.project_id == source_id && wb->doc_meta.active_file_path.empty());
        LAB_CHECK(wb->has_unsaved_changes());

        LAB_CHECK(wb->new_project(aerolab::VehicleFamily::CustomPart));
        wb->set_no_python_mode(false);
        wb->worker()->run_cpp_rk4_flight(wb->params, wb->evidence);
        const auto refusal = wb->worker()->snapshot_status();
        LAB_CHECK(!refusal.last_ok && refusal.summary_line.find("6-DoF Sim Refused") != std::string::npos);
        LAB_CHECK(wb->open_project_file(source_path));
        const auto opened = wb->worker()->snapshot_status();
        LAB_CHECK(opened.lifecycle_state == aerolab::WorkerLifecycleState::Idle && opened.last_ok);
        LAB_CHECK(opened.summary_line.find("6-DoF Sim Refused") == std::string::npos);
        LAB_CHECK(opened.session_id == refusal.session_id && opened.log_lines == refusal.log_lines);

        wb->worker()->run_cpp_rk4_flight(wb->params, wb->evidence);
        const auto completed = wb->worker()->snapshot_status();
        LAB_CHECK(completed.last_ok && wb->evidence.has_trajectory);
        LAB_CHECK(wb->new_project(aerolab::VehicleFamily::FixedWing));
        const auto created = wb->worker()->snapshot_status();
        LAB_CHECK(created.lifecycle_state == aerolab::WorkerLifecycleState::Idle && created.last_ok);
        LAB_CHECK(created.summary_line != completed.summary_line && !wb->evidence.has_trajectory);

        const auto retired_mesh_study = add_study("CONVERGED", true);
        wb->doc_meta.evidence_records.back().metrics.set("analysis_mesh_sha256", std::string(64, 'a'));
        const auto active_mesh_study = add_study("CONVERGED", true);
        const auto current_mesh = wb->analysis_scene.analysis_mesh_sha256;
        LAB_CHECK(current_mesh.size() == 64 && current_mesh != std::string(64, 'a'));
        wb->doc_meta.evidence_records.back().metrics.set("analysis_mesh_sha256", current_mesh);
        const auto engineering_input = wb->doc_meta.engineering_input_sha256;
        const auto mesh_path = root / "mesh-history.json";
        LAB_CHECK(wb->save_project_file(mesh_path));
        LAB_CHECK(wb->open_project_file(mesh_path));
        LAB_CHECK(!wb->cfd_fea_cache.has_field && wb->doc_meta.engineering_input_sha256 == engineering_input);
        LAB_CHECK(wb->study_history.size() == 2 && wb->study_history[0].study_id == retired_mesh_study);
        LAB_CHECK(wb->study_history[1].study_id == active_mesh_study);
        LAB_CHECK(wb->study_evidence_status(0) == "STALE" && wb->study_evidence_status(1) == "CURRENT");
        const auto mesh_report = wb->build_engineering_report_request(report_path);
        const auto *mesh_rows = mesh_report.find("vv_rows")->as_array();
        LAB_CHECK(mesh_rows && mesh_rows->size() == 2);
        LAB_CHECK((*(*mesh_rows)[0].as_array())[1].get_string() == "STALE");
        LAB_CHECK((*(*mesh_rows)[1].as_array())[1].get_string() == "CURRENT");

        // Disagreeing pressure identities can survive an otherwise valid v2
        // round trip. Keep the historical values and expose the disagreement.
        LAB_CHECK(wb->open_project_file(restored_path));
        wb->doc_meta.evidence_records.back().metrics.set("upstream_result_sha256", std::string(64, 'c'));
        const auto conflict_path = root / "pressure-conflict.json";
        LAB_CHECK(wb->save_project_file(conflict_path));
        LAB_CHECK(wb->open_project_file(conflict_path));
        LAB_CHECK(wb->study_history.back().cfd_source_study_id == restored_study);
        LAB_CHECK(wb->study_history.back().upstream_result_sha256 == std::string(64, 'c'));
        const auto conflict_report = wb->build_engineering_report_request(report_path);
        const auto &conflict_row = *conflict_report.find("vv_rows")->as_array()->back().as_array();
        LAB_CHECK(conflict_row[2].get_string().find("Pressure lineage: Source result digest mismatch") != std::string::npos);
        LAB_CHECK(conflict_row[2].get_string().find("Upstream result SHA-256: " + std::string(64, 'c')) != std::string::npos);
        LAB_CHECK(wb->study_history.back().iterative_status == "CONVERGED" && !wb->cfd_fea_cache.has_field);
        LAB_CHECK(wb->study_pressure_lineage_status(1) == "Source result digest mismatch");

        auto &records = wb->doc_meta.evidence_records;
        records[1].metrics.set("upstream_result_sha256", upstream_digest);
        records[0].status = "STALE";
        LAB_CHECK(wb->study_pressure_lineage_status(1) == "Matches recorded source");
        records[1].metrics.set("cfd_source_study_id", "");
        LAB_CHECK(wb->study_pressure_lineage_status(1) == "Missing source study ID or result digest");
        records[1].metrics.set("cfd_source_study_id", source_study);
        LAB_CHECK(wb->study_pressure_lineage_status(1) == "Source study missing from project");
        records[1].metrics.set("cfd_source_study_id", downstream_study);
        LAB_CHECK(wb->study_pressure_lineage_status(1) == "Source points to this study");
        records[1].metrics.set("cfd_source_study_id", restored_study);
        const auto duplicate_source = records[0];
        records.push_back(duplicate_source);
        LAB_CHECK(wb->study_pressure_lineage_status(1) == "Duplicate source study ID");
        records.pop_back();
        records[0].metrics.set("fluid_field_available", false);
        LAB_CHECK(wb->study_pressure_lineage_status(1) == "Source study has no pressure field");
        records[0].metrics.set("fluid_field_available", true);
        const auto source_input = records[0].engineering_input_sha256;
        records[0].engineering_input_sha256 = std::string(64, 'd');
        LAB_CHECK(wb->study_pressure_lineage_status(1) == "Source engineering input mismatch");
        records[0].engineering_input_sha256 = source_input;
        records[0].metrics.set("analysis_mesh_sha256", std::string(64, 'e'));
        records[1].metrics.set("analysis_mesh_sha256", std::string(64, 'f'));
        LAB_CHECK(wb->study_pressure_lineage_status(1) == "Source analysis mesh mismatch");

        LAB_CHECK(wb->new_project(aerolab::VehicleFamily::CustomPart));
        auto &params = wb->params;
        params.active_part.length_m = 0.42f;
        params.active_part.width_m = 0.24f;
        params.active_part.thickness_m = 0.12f;
        params.active_part.hole_radius_m = 0.0f;
        params.structural_material_id = "alu_6061_t6";
        params.airspeed_m_s = 0.0f;
        params.conformal_mesh_tier = 0;
        params.fea_fixed_face_ids = {999999};
        wb->rebuild_geometry();
        wb->run_conformal_3d_arbitrary_solve_cpp();
        wb->wait_for_native_solver();
        LAB_CHECK(wb->study_history.size() == 1 && wb->cfd_fea_cache.last_unstruct_rans.converged);
        const auto live = wb->study_history.front();
        LAB_CHECK(live.execution_status == "PARTIAL" && live.iterative_status == "NOT_CONVERGED");
        LAB_CHECK(live.fluid_iterative_status == "CONVERGED" && live.structural_iterative_status == "UNAVAILABLE");
        auto &summary = wb->doc_meta.evidence_records.front().metrics;
        summary.set("converged", true);
        summary.set("execution_status", "COMPLETED");
        summary.set("iterative_convergence_status", "CONVERGED");
        const auto inconsistent_path = root / "participant-conflict.json";
        LAB_CHECK(wb->save_project_file(inconsistent_path) && wb->open_project_file(inconsistent_path));
        const auto &reopened = wb->study_history.front();
        LAB_CHECK(reopened.study_id == live.study_id && reopened.solver_label == live.solver_label &&
                  reopened.analysis_mesh_sha256 == live.analysis_mesh_sha256);
        LAB_CHECK(!reopened.converged && reopened.execution_status == "PARTIAL" && !wb->cfd_fea_cache.has_field);
        LAB_CHECK(wb->doc_meta.evidence_records.front().metrics.find("converged")->get_bool());
        const auto participant_report = wb->build_engineering_report_request(report_path);
        const auto &participant_row = *participant_report.find("vv_rows")->as_array()->front().as_array();
        const auto text = participant_row[2].get_string();
        LAB_CHECK(text.find("Iterative convergence: NOT_CONVERGED") != std::string::npos &&
                  text.find("Fluid convergence: CONVERGED") != std::string::npos &&
                  text.find("Structural convergence: UNAVAILABLE") != std::string::npos &&
                  text.find("Execution: PARTIAL") != std::string::npos &&
                  text.find("Structural termination: UNMATCHED_OR_UNDERCONSTRAINED_BC_FACE_IDS") != std::string::npos);

        // The converged potential fallback emits its own termination reason.
        auto &potential = wb->doc_meta.evidence_records.front().metrics;
        potential.set("fluid_termination", "POTENTIAL_CONVERGED");
        potential.set("structural_field_available", true);
        potential.set("structural_iterative_convergence_status", "CONVERGED");
        potential.set("structural_termination", "CONVERGED");
        LAB_CHECK(wb->save_project_file(inconsistent_path) && wb->open_project_file(inconsistent_path));
        LAB_CHECK(wb->study_history.front().fluid_iterative_status == "CONVERGED" &&
                  wb->study_history.front().iterative_status == "CONVERGED" &&
                  wb->study_history.front().execution_status == "COMPLETED");
        const auto potential_report = wb->build_engineering_report_request(report_path);
        const auto potential_row = potential_report.find("vv_rows")->as_array()->front().as_array();
        LAB_CHECK((*potential_row)[2].get_string().find("Fluid convergence: CONVERGED") != std::string::npos);

        // Missing participant evidence cannot be reconstructed from an aggregate flag.
        for (const bool flow_only : {false, true}) {
            auto &legacy = wb->doc_meta.evidence_records.front().metrics;
            legacy = lab::json::Value{lab::json::Object{}};
            legacy.set("converged", true);
            legacy.set("execution_status", "COMPLETED");
            if (flow_only) {
                legacy.set("kind_label", "Conformal 3D Flow");
                legacy.set("iterative_convergence_status", "CONVERGED");
            } else {
                legacy.set("fluid_iterative_convergence_status", "CONVERGED");
            }
            LAB_CHECK(wb->save_project_file(inconsistent_path) && wb->open_project_file(inconsistent_path));
            const auto &history = wb->study_history.front();
            LAB_CHECK(!history.converged && history.iterative_status == "UNKNOWN");
            LAB_CHECK(history.execution_status != "COMPLETED");
        }
    }
    LAB_CHECK(lab::remove_all_long_safe(root));
}

static void check_version_restore_preserves_recovery_conflict() {
    const auto root = std::filesystem::temp_directory_path() / ("aerolab_version_conflict_" + lab::generate_uuid_v4());
    {
        auto first = std::make_unique<aerolab::AppWorkbench>();
        auto second = std::make_unique<aerolab::AppWorkbench>();
        first->init_headless_for_tests(root);
        second->init_headless_for_tests(root);
        first->set_no_python_mode(true);
        second->set_no_python_mode(true);
        const auto path = root / "shared.json";
        LAB_CHECK(first->new_project(aerolab::VehicleFamily::FixedWing));
        LAB_CHECK(first->save_project_file(path));
        LAB_CHECK(first->save_version_snapshot("Before concurrent autosave"));
        const auto versions = first->list_versions();
        first->params.wingspan_m += 0.10f;
        first->rebuild_geometry();
        LAB_CHECK(first->save_project_file(path));
        LAB_CHECK(versions.size() == 1 && second->open_project_file(path));
        const auto base_generation = first->doc_meta.recovery_generation;
        const auto original_digest = first->doc_meta.loaded_target_jcs_sha256;
        second->params.wingspan_m += 0.25f;
        second->rebuild_geometry();
        const auto newer_sha = second->doc_meta.engineering_input_sha256;
        LAB_CHECK(second->autosave_session());
        const auto newer_generation = second->doc_meta.recovery_generation;
        LAB_CHECK(newer_generation > base_generation);

        LAB_CHECK(first->restore_version_snapshot(versions.front()));
        LAB_CHECK(first->doc_meta.loaded_target_jcs_sha256 == original_digest);
        LAB_CHECK(first->doc_meta.recovery_generation == base_generation);
        LAB_CHECK(!first->autosave_session());
        const auto refused_save = first->save_project_file_detailed(path);
        LAB_CHECK(!refused_save.main_document_saved && refused_save.conflict_detected);
        LAB_CHECK(refused_save.detail.find("Stale-session conflict") != std::string::npos);

        LAB_CHECK(first->open_project_file(path));
        LAB_CHECK(first->doc_meta.loaded_target_jcs_sha256 == original_digest);
        LAB_CHECK(first->restore_recovery_for_project(second->doc_meta.project_id));
        LAB_CHECK(first->doc_meta.recovery_generation == newer_generation);
        LAB_CHECK(first->doc_meta.engineering_input_sha256 == newer_sha);
        LAB_CHECK(first->save_project_file(path));
    }
    LAB_CHECK(lab::remove_all_long_safe(root));
}

#ifdef _WIN32
static void check_native_solve_handle_reuse() {
    const auto root = std::filesystem::temp_directory_path() / ("aerolab_solve_handles_" + lab::generate_uuid_v4());
    {
        auto wb = std::make_unique<aerolab::AppWorkbench>();
        wb->init_headless_for_tests(root);
        wb->set_no_python_mode(true);
        const auto solve = [&] {
            LAB_CHECK(wb->new_project(aerolab::VehicleFamily::CustomPart));
            wb->params.active_part.sketch_kind = aerolab::SketchShapeKind::RoundedPlate;
            wb->params.structural_material_id = "alu_6061_t6";
            wb->rebuild_geometry();
            wb->run_conformal_3d_arbitrary_solve_cpp();
            wb->wait_for_native_solver();
            LAB_CHECK(wb->study_history.size() == 1 && wb->cfd_fea_cache.has_conformal_fea);
        };

        solve();
        DWORD warmed_handles = 0;
        LAB_CHECK(GetProcessHandleCount(GetCurrentProcess(), &warmed_handles));
        for (int cycle = 0; cycle < 4; ++cycle) {
            solve();
        }
        DWORD final_handles = 0;
        LAB_CHECK(GetProcessHandleCount(GetCurrentProcess(), &final_handles));
        std::cout << "[Native solver handles] warmed=" << warmed_handles << " final=" << final_handles << '\n';
        LAB_CHECK(final_handles <= warmed_handles + 4);

        wb->run_conformal_3d_arbitrary_solve_cpp();
        LAB_CHECK(wb->new_project(aerolab::VehicleFamily::FixedWing));
        LAB_CHECK(!wb->is_native_solver_busy() && wb->study_history.empty());
        solve();
    }
    LAB_CHECK(lab::remove_all_long_safe(root));
}
#endif

static void check_flight_bus_voltage() {
    aerolab::LiveEvidenceSummary summary;
    const auto load = [&](const std::string &voltage, const std::string &minimum) {
        const auto payload = R"({"result":{"status":"completed",)" + minimum +
            R"("telemetry":{"t":[0,0.1],"x":[0,1],"y":[0,0],"z":[0,1],"vx":[0,1],"vy":[0,0],"vz":[0,0],)" +
            voltage + R"("q_wxyz":[[1,0,0,0],[1,0,0,0]]}}})";
        return aerolab::load_flight_telemetry(payload, "input", summary);
    };
    const std::string samples = R"("v_bus_v":[25.2,20.5],)";
    const std::string minimum = R"("min_bus_voltage_v":20.5,)";
    LAB_CHECK(load(samples, minimum));
    LAB_CHECK(summary.min_bus_voltage_v == 20.5);
    const auto digest = summary.result_sha256;
    LAB_CHECK(!load(samples, R"("min_bus_voltage_v":25.2,)"));
    LAB_CHECK(!load(R"("v_bus_v":[20.5],)", minimum));
    LAB_CHECK(!load(R"("v_bus_v":[null,20.5],)", minimum));
    LAB_CHECK(!load("", minimum));
    LAB_CHECK(summary.result_sha256 == digest && summary.min_bus_voltage_v == 20.5);
    LAB_CHECK(load(R"("v_bus_v":[25.1,20.5],)", minimum));
    LAB_CHECK(summary.result_sha256 != digest);
    LAB_CHECK(load("", ""));
    LAB_CHECK(!std::isfinite(summary.min_bus_voltage_v));
}

static std::string occt_test_payload(std::uint64_t revision) {
    return R"({"ok":true,"is_valid":true,"brep_check_valid":true,"design_rev_hash":)" +
        std::to_string(revision) + R"(,"shape_topology_kind":"SOLID","face_count":1,
        "volume_m3":0.000166666666666667,"mass_kg":0.45,"center_of_mass_m":[0.025,0.025,0.025],
        "tessellation":{
            "vertices":[[0,0,0,0,0,1,0],[0.1,0,0,0,0,1,0],[0,0.1,0,0,0,1,0],[0,0,0.1,0,0,1,0]],
            "indices":[0,2,1,0,1,3,0,3,2,1,2,3],"edges":[],
            "faces":[{"face_id":0,"topo_id":"face","center_m":[0,0,0],"normal":[0,0,1],
                      "u_axis":[1,0,0],"v_axis":[0,1,0]}]}})";
}

static void check_occt_mesh_rejection(const std::filesystem::path &path) {
    aerolab::FreeformBrepCache cache;
    const auto load = [&](const std::string &payload) {
        std::ofstream(path, std::ios::binary) << payload;
        return aerolab::load_occt_mesh_json(path, cache);
    };
    LAB_CHECK(load(occt_test_payload(42)));
    const auto reject = [&](const std::string &field, const std::string &replacement) {
        auto bad = occt_test_payload(43);
        const auto offset = bad.find(field);
        LAB_CHECK(offset != std::string::npos);
        bad.replace(offset, field.size(), replacement);
        LAB_CHECK(!load(bad));
        LAB_CHECK(!cache.has_occt_mesh && !cache.occt_exact_brep && cache.indices.empty());
        LAB_CHECK(cache.mass_kg == 0.0 && cache.cog_m[2] == 0.0);
        LAB_CHECK(aerolab::restore_last_valid_brep_cache(cache));
        LAB_CHECK(cache.design_rev_hash == 42 && cache.indices.size() == 12 && cache.cog_m[2] == 0.025);
    };
    reject(R"("brep_check_valid":true,)", "");
    reject(R"("ok":true)", R"("ok":false,"ok":true)");
    reject(R"("is_valid":true)", R"("is_valid":"true")");
    reject(R"("design_rev_hash":43,)", "");
    reject("1,2,3]", "1,2,4]");
    reject("1,2,3]", "1,2,1.5]");
    reject("1,2,3]", "1,2]");
    reject("0.1,0,0,0,0,1,0]", "0.1,0,0,0,0,1]");
    reject("0.1,0,0,0,0,1,0]", "1e50,0,0,0,0,1,0]");
    reject("0.45", "1e999");
    reject("[0.025,0.025,0.025]", "[0,0]");
    reject(R"("face_id":0)", R"("face_id":1)");
}

static void check_saved_exact_study_mesh_recheck() {
    const auto root = std::filesystem::temp_directory_path() / ("aerolab_mesh_" + lab::generate_uuid_v4());
    {
        auto wb = std::make_unique<aerolab::AppWorkbench>();
        wb->init_headless_for_tests(root);
        wb->set_no_python_mode(true);
        LAB_CHECK(wb->new_project(aerolab::VehicleFamily::CustomPart));
        const auto mesh_payload = root / "occt.json";
        check_occt_mesh_rejection(mesh_payload);
        LAB_CHECK(lab::atomic_write_file(mesh_payload, occt_test_payload(
            aerolab::compute_design_revision_hash(wb->params))).ok);
        const auto preview_mesh = wb->analysis_scene.analysis_mesh_sha256;
        LAB_CHECK(aerolab::load_occt_mesh_json(mesh_payload, wb->brep_cache));
        wb->rebuild_geometry();
        const auto exact_mesh = wb->analysis_scene.analysis_mesh_sha256;
        LAB_CHECK(!exact_mesh.empty() && preview_mesh != exact_mesh);

        lab::DocumentEvidenceRecord study;
        study.evidence_id = lab::generate_uuid_v4();
        study.revision_id = wb->doc_meta.revision_id;
        study.document_revision = wb->doc_meta.document_revision;
        study.engineering_input_sha256 = wb->doc_meta.engineering_input_sha256;
        study.solver_id = "lab_core_nonlinear_fea";
        study.metrics.set("analysis_mesh_sha256", exact_mesh);
        study.metrics.set("result_sha256", std::string(64, 'b'));
        study.metrics.set("iterative_convergence_status", "CONVERGED");
        wb->doc_meta.evidence_records.push_back(study);
        auto historical = study;
        historical.evidence_id = lab::generate_uuid_v4();
        historical.status = "STALE";
        wb->doc_meta.evidence_records.push_back(historical);

        const auto project = root / "exact.json";
        LAB_CHECK(wb->save_project_file(project) && wb->open_project_file(project));
        LAB_CHECK(wb->study_evidence_status(0) == "STALE" && wb->study_mesh_recheck_pending(0));
        LAB_CHECK(wb->study_evidence_status(1) == "STALE" && !wb->study_mesh_recheck_pending(1));
        LAB_CHECK(wb->analysis_scene.analysis_mesh_sha256 == preview_mesh);
        const auto pending_report = wb->build_engineering_report_request(root / "report.html");
        LAB_CHECK((*pending_report.find("vv_rows")->as_array()->front().as_array())[2].get_string().find(
            "Analysis mesh status: Rebuild exact CAD") != std::string::npos);
        const auto pending_copy = root / "pending.json";
        LAB_CHECK(wb->save_project_copy_preserving_id(pending_copy) && wb->open_project_file(pending_copy));
        LAB_CHECK(wb->study_mesh_recheck_pending(0) && !wb->cfd_fea_cache.has_field);
        LAB_CHECK(aerolab::load_occt_mesh_json(mesh_payload, wb->brep_cache));
        const auto exact_cache = wb->brep_cache;
        wb->brep_cache.vertices[1].px += 0.01f;
        wb->rebuild_geometry();
        LAB_CHECK(wb->study_evidence_status(0) == "STALE" && wb->study_mesh_recheck_pending(0));
        wb->brep_cache = exact_cache;
        wb->rebuild_geometry();
        LAB_CHECK(wb->study_evidence_status(0) == "CURRENT" && !wb->study_mesh_recheck_pending(0));
        LAB_CHECK(wb->study_evidence_status(1) == "STALE" && !wb->study_mesh_recheck_pending(1));
        LAB_CHECK(wb->study_history[0].study_id == study.evidence_id && wb->study_history[0].converged);
        LAB_CHECK(wb->study_history[0].result_sha256 == std::string(64, 'b') && !wb->cfd_fea_cache.has_field);

        LAB_CHECK(wb->save_version_snapshot("Exact mesh study"));
        const auto versions = wb->list_versions();
        LAB_CHECK(versions.size() == 1 && wb->restore_version_snapshot(versions.front()));
        LAB_CHECK(wb->study_mesh_recheck_pending(0) && !wb->study_mesh_recheck_pending(1));
        LAB_CHECK(wb->autosave_session() && wb->restore_recovery_for_project(wb->doc_meta.project_id));
        LAB_CHECK(wb->study_mesh_recheck_pending(0) && !wb->cfd_fea_cache.has_field);

        LAB_CHECK(wb->open_project_file(project) && wb->study_mesh_recheck_pending(0));
        const float original_width = wb->params.active_part.width_m;
        wb->params.active_part.width_m *= 0.9f;
        wb->rebuild_geometry();
        LAB_CHECK(!wb->study_mesh_recheck_pending(0));
        wb->params.active_part.width_m = original_width;
        wb->rebuild_geometry();
        wb->brep_cache = exact_cache;
        wb->rebuild_geometry();
        LAB_CHECK(wb->analysis_scene.analysis_mesh_sha256 == exact_mesh);
        LAB_CHECK(wb->study_evidence_status(0) == "STALE" && !wb->study_mesh_recheck_pending(0));
    }
    LAB_CHECK(lab::remove_all_long_safe(root));
}

static void check_portable_exact_part_mesh() {
    using namespace aerolab;
    AircraftDesignParams params;
    params.family = VehicleFamily::CustomPart;
    FreeformBrepCache original;
    original.has_occt_mesh = original.occt_exact_brep = true;
    original.validity_status = GeometryValidityStatus::ValidAuthoritative;
    original.volume_m3 = 0.001;
    original.mass_kg = 2.7;
    original.vertices = {{0,0,0}, {0.1f,0,0}, {0,0.1f,0}, {0,0,0.1f}, {0,0.1f,0.1f}};
    original.indices = {0,1,1, 0,1,2, 2,3,4};
    original.tri_face_ids = {1, 3, 5};
    auto permuted = original;
    std::reverse(permuted.vertices.begin(), permuted.vertices.end());
    permuted.indices = {1,0,2, 3,3,4, 2,4,3};
    permuted.tri_face_ids = {5, 1, 3};
    const auto a = build_cad_analysis_scene(params, &original);
    const auto b = build_cad_analysis_scene(params, &permuted);
    LAB_CHECK(a.analysis_mesh_sha256 == b.analysis_mesh_sha256);
    LAB_CHECK(a.analysis_mesh_sha256 == compute_scene_mesh_sha256(a));
    LAB_CHECK(a.legacy_analysis_mesh_sha256 != b.legacy_analysis_mesh_sha256);
    LAB_CHECK(a.indices == b.indices && a.tri_face_ids == b.tri_face_ids && a.tri_solid_ids == b.tri_solid_ids);
    LAB_CHECK(a.indices.size() == 6 && a.surface_to_analysis_triangle.size() == 3);
    LAB_CHECK(a.surface_to_analysis_triangle[0] == std::numeric_limits<std::uint32_t>::max());
    LAB_CHECK(a.surface_to_analysis_triangle[1] == 0 && a.surface_to_analysis_triangle[2] == 1);
    LAB_CHECK(a.surface_to_analysis_triangle == b.surface_to_analysis_triangle);

    EmbeddedCfdFeaCache cache;
    cache.has_nonlinear_fea = true;
    cache.design_rev_hash = compute_design_revision_hash(params);
    cache.surface_to_analysis_triangle = a.surface_to_analysis_triangle;
    cache.panel_vm_mpa = {12.0f, 36.0f};
    const auto display = build_cad_scene(params, -1, &permuted, &cache, ShadingMode::StressVonMises);
    LAB_CHECK(display.tri_face_ids == std::vector<int>({1, 3, 5}));
    LAB_CHECK(display.vertices[4].cp == 12.0f && display.vertices[0].cp == 36.0f);

    auto overlay_params = params;
    overlay_params.show_class_a_gordon = true;
    const auto with_overlay = build_cad_scene(overlay_params, -1, &permuted, &cache, ShadingMode::StressVonMises);
    LAB_CHECK(with_overlay.vertices.size() > display.vertices.size());
    LAB_CHECK(with_overlay.vertices[4].cp == 12.0f && with_overlay.vertices[0].cp == 36.0f);
    LAB_CHECK(std::isnan(with_overlay.vertices.back().cp));

    permuted.tri_face_ids.back() = 4;
    LAB_CHECK(build_cad_analysis_scene(params, &permuted).analysis_mesh_sha256 != a.analysis_mesh_sha256);
    permuted.tri_face_ids.back() = 3;
    permuted.vertices.back().px = 0.001f;
    LAB_CHECK(build_cad_analysis_scene(params, &permuted).analysis_mesh_sha256 != a.analysis_mesh_sha256);
}

static void check_legacy_structural_material_consistency() {
    const auto root = std::filesystem::temp_directory_path() / ("aerolab_material_" + lab::generate_uuid_v4());
    {
        auto wb = std::make_unique<aerolab::AppWorkbench>();
        wb->init_headless_for_tests(root);
        wb->set_no_python_mode(true);
        LAB_CHECK(wb->new_project(aerolab::VehicleFamily::FixedWing));
        auto document = lab::json::parse(aerolab::WorkerIPC::build_document_v2_json(wb->params, wb->doc_meta));
        LAB_CHECK(document.has_value());
        auto *discipline = document->find_mut("discipline_params");
        LAB_CHECK(discipline);
        discipline->set("structural_material_id", "cfrp_quasi_iso");
        discipline->set("structural_youngs_modulus_pa", 42e9);
        discipline->set("structural_yield_mpa", 240.0);
        const auto old_input = lab::compute_v2_engineering_input_sha256(*document);
        lab::json::Value old_evidence{lab::json::Object{}};
        old_evidence.set("evidence_id", lab::generate_uuid_v4());
        old_evidence.set("engineering_input_sha256", old_input);
        old_evidence.set("status", "CURRENT");
        old_evidence.set("solver_id", "python_vlm_fea_screening");
        old_evidence.set("document_revision", wb->doc_meta.document_revision);
        old_evidence.set("revision_id", wb->doc_meta.revision_id);
        document->set("evidence_records", lab::json::Array{old_evidence});
        const auto input = root / "legacy-material.json";
        LAB_CHECK(lab::atomic_write_file(input, lab::json::serialize_pretty(*document)).ok);
        LAB_CHECK(wb->open_project_file(input));
        LAB_CHECK(wb->params.structural_youngs_modulus_pa == 45e9);
        LAB_CHECK(wb->params.structural_yield_mpa == 500.0);
        LAB_CHECK(wb->doc_meta.engineering_input_sha256 != old_input);
        LAB_CHECK(wb->doc_meta.evidence_records.size() == 1 && wb->doc_meta.evidence_records.front().status == "STALE");
        const auto payload = lab::json::parse(aerolab::build_embedded_cfd_fea_payload_json(
            wb->params, wb->analysis_scene, wb->evidence, root / "field.json", root));
        double modulus = 0.0;
        LAB_CHECK(payload && payload->find("youngs_modulus_pa")->try_double(modulus) && modulus == 45e9);
        const auto normalized_input = wb->doc_meta.engineering_input_sha256;
        LAB_CHECK(wb->save_project_file(input) && wb->open_project_file(input));
        LAB_CHECK(wb->doc_meta.engineering_input_sha256 == normalized_input);
        LAB_CHECK(wb->doc_meta.evidence_records.front().engineering_input_sha256 == old_input);

        wb->switch_family(aerolab::VehicleFamily::CargoUAV);
        wb->trigger_embedded_cfd_fea_solve();
        LAB_CHECK(wb->export_banner.find("requires a wing") != std::string::npos);
        LAB_CHECK(!wb->worker()->is_busy());
        wb->switch_family(aerolab::VehicleFamily::FixedWing);
        wb->params.structural_material_id = "unresolved_material_for_regression";
        wb->rebuild_geometry();
        wb->trigger_embedded_cfd_fea_solve();
        LAB_CHECK(wb->export_banner.find("unknown structural material") != std::string::npos);
        LAB_CHECK(!wb->worker()->is_busy());
    }
    LAB_CHECK(lab::remove_all_long_safe(root));
}

static void check_saved_transient_replay() {
    const auto root = std::filesystem::temp_directory_path() / ("aerolab_transient_replay_" + lab::generate_uuid_v4());
    {
        auto wb = std::make_unique<aerolab::AppWorkbench>();
        wb->init_headless_for_tests(root);
        wb->set_no_python_mode(true);
        LAB_CHECK(wb->new_project(aerolab::VehicleFamily::CustomPart));
        auto &params = wb->params;
        params.active_part.length_m = 0.42f;
        params.active_part.width_m = 0.24f;
        params.active_part.thickness_m = 0.12f;
        params.active_part.hole_radius_m = 0.0f;
        params.structural_material_id = "alu_6061_t6";
        params.conformal_mesh_tier = 0;
        params.oat_c = 20.0f;
        params.airspeed_m_s = 18.0f;
        wb->rebuild_geometry();
        wb->run_conformal_transient_flow();
        wb->wait_for_native_solver();
        LAB_CHECK(wb->study_history.size() == 1);
        const auto original = wb->study_history.front();
        const auto series = wb->export_conformal_transient_flow();
        LAB_CHECK(!series.empty());
        const auto project = root / "timed.json";
        LAB_CHECK(wb->save_project_file(project) && wb->open_project_file(project));
        LAB_CHECK(wb->study_history.size() == 1 && !wb->cfd_fea_cache.has_field);
        wb->replay_conformal_transient_flow(original.study_id);
        wb->wait_for_native_solver();
        LAB_CHECK(wb->study_history.size() == 1 && wb->cfd_fea_cache.has_field);
        LAB_CHECK(wb->cfd_fea_cache.active_study_id == original.study_id &&
                  wb->cfd_fea_cache.result_sha256 == original.result_sha256);
        const auto &cache = wb->cfd_fea_cache;
        const auto final_cp = cache.panel_cp;
        const auto analysis_mesh_id = wb->analysis_scene.analysis_mesh_sha256;
        const auto engineering_id = wb->doc_meta.engineering_input_sha256;
        LAB_CHECK(cache.last_unstruct_rans.transient_samples.size() == 3);
        LAB_CHECK(!wb->select_transient_pressure_frame(3));
        LAB_CHECK(wb->select_transient_pressure_frame(0));
        const auto first_cp = cache.viewed_pressure_cp;
        const auto first_max = wb->scene.scalar_tf.data_max;
        const auto first_vertices = wb->scene.vertices;
        LAB_CHECK(wb->select_transient_pressure_frame(2));
        LAB_CHECK(!first_cp.empty() && first_cp != cache.viewed_pressure_cp);
        LAB_CHECK(cache.viewed_pressure_cp == cache.final_pressure_cp);
        LAB_CHECK(wb->scene.scalar_tf.available && wb->scene.scalar_tf.field == aerolab::ScalarFieldId::Cp);
        LAB_CHECK(first_max != wb->scene.scalar_tf.data_max);
        const float auto_max = wb->scene.scalar_tf.disp_max;
        wb->params.lock_scalar_range = true;
        wb->params.scalar_range_max = 2.0f;
        wb->rebuild_geometry();
        LAB_CHECK(wb->scene.scalar_tf.disp_max == 2.0f && wb->scene.scalar_tf.data_max == auto_max);
        wb->params.lock_scalar_range = false;
        wb->rebuild_geometry();
        LAB_CHECK(wb->scene.scalar_tf.disp_max == auto_max && cache.viewed_pressure_cp == cache.final_pressure_cp);
        LAB_CHECK(wb->doc_meta.engineering_input_sha256 == engineering_id && cache.active_study_id == original.study_id);
        LAB_CHECK(first_vertices.size() == wb->scene.vertices.size());
        LAB_CHECK(!std::equal(first_vertices.begin(), first_vertices.end(), wb->scene.vertices.begin(),
                             [](const auto &before, const auto &after) {
                                 return before.cp == after.cp || (std::isnan(before.cp) && std::isnan(after.cp));
                             }));
        const auto &cell_pressure = cache.last_unstruct_rans.transient_samples.back().pressure_pa;
        const auto &surface = wb->analysis_scene;
        const auto vertex = [&](std::size_t corner) -> const aerolab::MeshVertex & {
            return surface.vertices[surface.indices[corner]];
        };
        const auto &a = vertex(0);
        const auto &b = vertex(1);
        const auto &c = vertex(2);
        const std::array<double, 3> centroid{
            (double(a.px) + b.px + c.px) / 3.0, (double(a.py) + b.py + c.py) / 3.0,
            (double(a.pz) + b.pz + c.pz) / 3.0};
        double nearest = std::numeric_limits<double>::infinity();
        int owner = -1;
        for (const auto &face : cache.last_cfd_mesh.faces) {
            if (face.neighbor >= 0 || face.patch != lab::PolyPatchType::Wall) continue;
            const auto &center = cache.last_cfd_mesh.cells[face.owner].centroid_m;
            const double dx = center[0] - centroid[0], dy = center[1] - centroid[1], dz = center[2] - centroid[2];
            const double distance2 = dx * dx + dy * dy + dz * dz;
            if (distance2 < nearest) { nearest = distance2; owner = face.owner; }
        }
        LAB_CHECK(owner >= 0);
        const double q_pa = 0.5 * (101325.0 / (287.052874 * 293.15)) * 18.0 * 18.0;
        const double expected_cp = (cell_pressure[owner] - 101325.0) / q_pa;
        LAB_CHECK(std::abs(cache.viewed_pressure_cp.front() - expected_cp) < 1e-5);
        wb->rebuild_geometry();
        LAB_CHECK(cache.viewed_pressure_frame == 2 && cache.panel_cp == final_cp);
        LAB_CHECK(wb->analysis_scene.analysis_mesh_sha256 == analysis_mesh_id &&
                  wb->doc_meta.engineering_input_sha256 == engineering_id &&
                  cache.cfd_result_sha256 == original.result_sha256);
        const auto replayed = wb->export_conformal_transient_flow();
        LAB_CHECK(!replayed.empty());
        for (const auto *file : {"flow.pvd", "step-4.vtu", "step-8.vtu", "step-12.vtu"}) {
            std::ifstream first(series.parent_path() / file, std::ios::binary);
            std::ifstream second(replayed.parent_path() / file, std::ios::binary);
            LAB_CHECK(first && second);
            LAB_CHECK(std::string(std::istreambuf_iterator<char>(first), {}) ==
                      std::string(std::istreambuf_iterator<char>(second), {}));
        }
        LAB_CHECK(wb->select_transient_pressure_frame(-1));
        LAB_CHECK(cache.viewed_pressure_cp.empty() && cache.panel_cp == final_cp);
        LAB_CHECK(cache.display_pressure_cp() == cache.final_pressure_cp);
        LAB_CHECK(wb->scene.scalar_tf.data_max ==
                  *std::max_element(cache.final_pressure_cp.begin(), cache.final_pressure_cp.end()));
        LAB_CHECK(wb->select_transient_pressure_frame(1));
        const auto old_step = cache.viewed_pressure_cp;
        params.airspeed_m_s += 1.0f;
        LAB_CHECK(!wb->select_transient_pressure_frame(0) && cache.viewed_pressure_cp == old_step);
        wb->rebuild_geometry();
        LAB_CHECK(!cache.has_field && cache.viewed_pressure_cp.empty() && cache.final_pressure_cp.empty());
        LAB_CHECK(wb->open_project_file(project));
        LAB_CHECK(cache.viewed_pressure_cp.empty() && cache.viewed_pressure_frame == -1);
        LAB_CHECK(!wb->select_transient_pressure_frame(0));
        auto &record = wb->doc_meta.evidence_records.front();
        record.metrics.set("transient_field_sha256", std::string(64, 'f'));
        wb->replay_conformal_transient_flow(original.study_id);
        wb->wait_for_native_solver();
        LAB_CHECK(wb->study_history.size() == 1 && !wb->cfd_fea_cache.has_field);
        LAB_CHECK(wb->export_banner.find("differs from the saved study") != std::string::npos);
        LAB_CHECK(wb->export_conformal_transient_flow().empty());
        LAB_CHECK(wb->open_project_file(project));
        params.airspeed_m_s += 1.0f;
        wb->replay_conformal_transient_flow(original.study_id);
        LAB_CHECK(!wb->is_native_solver_busy() && !wb->cfd_fea_cache.has_field);
        LAB_CHECK(wb->study_history.size() == 1);
    }
    LAB_CHECK(lab::remove_all_long_safe(root));
}

static void check_exploded_view() {
    using namespace aerolab;
    auto wb = std::make_unique<AppWorkbench>();
    LAB_CHECK(wb->new_project(VehicleFamily::Multirotor));
    const auto revision = wb->doc_meta.revision_id;
    const auto mesh = wb->analysis_scene.analysis_mesh_sha256;
    const auto rebuilds = wb->geometry_rebuild_count;
    const auto pack_height = [&]() {
        const auto &parts = wb->scene.assembly_parts;
        const auto pack = std::find_if(parts.begin(), parts.end(),
            [](const auto &part) { return part.name == "flight_battery_6s"; });
        LAB_CHECK(pack != parts.end());
        return pack->position_m[2];
    };
    const double assembled = pack_height();
    wb->set_explode_factor(1.0f);
    LAB_CHECK(pack_height() > assembled);
    wb->set_explode_factor(0.0f);
    LAB_CHECK(pack_height() == assembled);
    LAB_CHECK(wb->geometry_rebuild_count == rebuilds);
    LAB_CHECK(wb->doc_meta.revision_id == revision && wb->analysis_scene.analysis_mesh_sha256 == mesh);
}

static void check_battery_series_in_assembly() {
    using namespace aerolab;
    AircraftDesignParams p;
    p.family = VehicleFamily::Multirotor;
    p.battery_cells_s = 4;
    const auto scene = build_cad_analysis_scene(p);
    const auto pack = std::find_if(scene.assembly_parts.begin(), scene.assembly_parts.end(),
        [](const auto &part) { return part.name == "flight_battery_4s"; });
    LAB_CHECK(pack != scene.assembly_parts.end() && pack->category == "Battery 4S");
    LAB_CHECK(multirotor_drive_available(p, scene));
    p.battery_cells_s = 6;
    LAB_CHECK(!multirotor_drive_available(p, scene));
}

static void check_powertrain_catalog_match() {
    using namespace aerolab;
    auto wb = std::make_unique<AppWorkbench>();
    LAB_CHECK(wb->new_project(VehicleFamily::FixedWing));
    auto p = wb->params;
    auto match = powertrain_catalog_match(p);
    LAB_CHECK(match.cells && match.capacity && match.resistance);
    LAB_CHECK(!match.motor_mass && !match.battery_mass);
    p.battery_cells_s = 5;
    match = powertrain_catalog_match(p);
    LAB_CHECK(!match.cells && match.capacity && match.resistance);
    p.battery_cells_s = 4;
    p.battery_capacity_ah = 4.7f;
    p.battery_r0_ohm = 0.020f;
    p.motor_mass_kg = 0.0485f;
    p.battery_mass_kg = 0.445f;
    match = powertrain_catalog_match(p);
    LAB_CHECK(match.cells && !match.capacity && !match.resistance);
    LAB_CHECK(match.motor_mass && match.battery_mass);
    p.active_battery_part_id.clear();
    p.active_propulsion_part_id.clear();
    match = powertrain_catalog_match(p);
    LAB_CHECK(!match.cells && !match.motor_mass && !match.battery_mass);
}

static void check_solver_edit_history() {
    using namespace aerolab;
    auto wb = std::make_unique<AppWorkbench>();
    LAB_CHECK(wb->new_project(VehicleFamily::FixedWing));
    auto &p = wb->params;
    LAB_CHECK(p.viscous_cfd_res == 1 && p.viscous_cfd_max_iters == 420);
    p.viscous_cfd_max_iters = 630;
    wb->rebuild_geometry();
    const auto custom = wb->doc_meta.engineering_input_sha256;
    wb->push_undo_snapshot();
    p.set_viscous_grid(0);
    wb->rebuild_geometry();
    LAB_CHECK(p.viscous_cfd_res == 0 && p.viscous_cfd_max_iters == 240);
    wb->undo();
    LAB_CHECK(p.viscous_cfd_res == 1 && p.viscous_cfd_max_iters == 630);
    LAB_CHECK(wb->doc_meta.engineering_input_sha256 == custom);
    wb->redo();
    LAB_CHECK(p.viscous_cfd_res == 0 && p.viscous_cfd_max_iters == 240);
    p.set_viscous_grid(2);
    LAB_CHECK(p.viscous_cfd_max_iters == 720);
    p.set_viscous_grid(1);
    LAB_CHECK(p.viscous_cfd_max_iters == 420);
    p.nonlinear_fea_mode = 3;
    p.bird_mass_kg = 0.75f;
    wb->rebuild_geometry();
    const auto initial = wb->doc_meta.engineering_input_sha256;
    const auto revision = wb->doc_meta.document_revision;
    auto &cache = wb->cfd_fea_cache;
    cache.has_field = cache.has_nonlinear_fea = true;
    cache.design_rev_hash = compute_design_revision_hash(p);
    cache.engineering_input_sha256 = initial;
    wb->export_banner = cache.status_summary = "Impact force at 0.75 kg";
    wb->rebuild_geometry();
    LAB_CHECK(wb->export_banner == "Impact force at 0.75 kg");
    wb->push_undo_snapshot();
    p.bird_mass_kg = 1.20f;
    wb->rebuild_geometry();
    LAB_CHECK(wb->doc_meta.document_revision == revision + 1);
    LAB_CHECK(wb->doc_meta.engineering_input_sha256 != initial);
    LAB_CHECK(!cache.has_field && !cache.has_nonlinear_fea);
    LAB_CHECK(wb->export_banner.empty());
    cache.design_rev_hash = compute_design_revision_hash(p);
    cache.engineering_input_sha256 = wb->doc_meta.engineering_input_sha256;
    wb->export_banner = cache.status_summary = cache.cfd_mesh_refusal_reason = "Invalid mesh";
    wb->undo();
    LAB_CHECK(p.bird_mass_kg == 0.75f && wb->doc_meta.engineering_input_sha256 == initial);
    LAB_CHECK(!cache.has_nonlinear_fea);
    LAB_CHECK(wb->export_banner.empty() && cache.cfd_mesh_refusal_reason.empty());
    cache.has_field = true;
    cache.design_rev_hash = compute_design_revision_hash(p);
    cache.engineering_input_sha256 = initial;
    cache.status_summary = "Solver result";
    wb->export_banner = "Export completed";
    wb->redo();
    LAB_CHECK(p.bird_mass_kg == 1.20f && !cache.has_nonlinear_fea);
    LAB_CHECK(!cache.has_field && wb->export_banner == "Export completed");
}

static void check_template_powertrain() {
    using namespace aerolab;
    auto wb = std::make_unique<AppWorkbench>();
    LAB_CHECK(wb->new_project(VehicleFamily::FixedWing));
    const auto &p = wb->params;
    LAB_CHECK(p.hardware_catalog_idx == 1 && p.battery_cells_s == 4);
    LAB_CHECK(p.active_battery_part_id == "bat_4s_4500_lipo");
    LAB_CHECK(p.active_propulsion_part_id == "motor_ecoii_2807_1300kv");
    const auto trainer = wb->doc_meta.engineering_input_sha256;
    wb->switch_family(VehicleFamily::Helicopter);
    LAB_CHECK(p.hardware_catalog_idx == 0 && p.battery_cells_s == 6);
    LAB_CHECK(p.active_battery_part_id == "bat_6s_10000_hv");
    LAB_CHECK(p.active_propulsion_part_id == "motor_mn3508_kv380");
    wb->undo();
    LAB_CHECK(wb->doc_meta.engineering_input_sha256 == trainer);
}

static void check_custom_propeller_installation() {
    using namespace aerolab;
    auto wb = std::make_unique<AppWorkbench>();
    LAB_CHECK(wb->new_project(VehicleFamily::CustomPart));
    auto &p = wb->params;
    p.active_part.sketch_kind = SketchShapeKind::CustomPropeller;
    p.active_part.length_m = 0.24f;
    p.active_part.circular_pattern_count = 4;
    p.active_part.hole_radius_m = 0.008f;
    p.prop_pitch_deg = 16.5f;
    wb->rebuild_geometry();
    const auto source = wb->doc_meta.engineering_input_sha256;
    const auto &preview = wb->analysis_scene;
    LAB_CHECK(!preview.has_authoritative_custom_mass && preview.has_approximate_preview_geometry);
    double inner = 1.0, outer = 0.0;
    for (const auto &v : preview.vertices) {
        const double radius = std::hypot(v.px, v.py);
        inner = std::min(inner, radius);
        outer = std::max(outer, radius);
    }
    LAB_CHECK(std::abs(inner - 0.008) < 1e-6 && std::abs(outer - 0.120) < 1e-6);
    const double unit_mass = preview.custom_part_mass_kg;
    LAB_CHECK(unit_mass > 0.0);
    wb->install_part_on_multirotor();
    LAB_CHECK(p.has_custom_rotors() && p.prop_pitch_deg == 16.5f);
    LAB_CHECK(wb->evidence.thrust_to_weight < 1.0 && wb->evidence.validation_status == "FAIL");
    LAB_CHECK(wb->evidence.est_endurance_min == 0.0);
    LAB_CHECK(std::any_of(wb->feature_tree.begin(), wb->feature_tree.end(), [](const auto &node) {
        return node.id == "rotors_1" && node.label.find("constant pitch") != std::string::npos;
    }));
    const auto installed = wb->doc_meta.engineering_input_sha256;
    LAB_CHECK(!source.empty() && installed != source);
    wb->undo();
    LAB_CHECK(p.family == VehicleFamily::CustomPart && !p.attach_custom_part);
    LAB_CHECK(wb->doc_meta.engineering_input_sha256 == source);
    wb->redo();
    LAB_CHECK(wb->doc_meta.engineering_input_sha256 == installed);
    p.arm_length_m = 0.20f; // Adjacent hubs are 283 mm apart.
    wb->rebuild_geometry();
    LAB_CHECK(wb->analysis_scene.installed_rotors.size() == 4);
    for (const auto &rotor : wb->analysis_scene.installed_rotors) {
        LAB_CHECK(rotor.diameter_m == p.active_part.length_m);
        LAB_CHECK(rotor.blade_count == 4);
    }
    LAB_CHECK(wb->evidence.clearance_ok);
    LAB_CHECK(std::abs(wb->evidence.bpf_hz - 320.0) < 1e-6);
    const double installed_mass = wb->evidence.total_mass_kg;
    for (const auto &rotor : wb->analysis_scene.installed_rotors) {
        const auto &parts = wb->analysis_scene.assembly_parts;
        LAB_CHECK(std::count_if(parts.begin(), parts.end(), [&](const auto &part) {
            return part.is_custom_part && part.position_m == rotor.center_m &&
                   part.mass_kg == unit_mass && part.provenance == "UNVERIFIED_ESTIMATE";
        }) == 1);
    }
    WorkerIPC ipc(detect_repo_root());
    const auto payload = lab::json::parse(ipc.build_project_payload_json(p));
    LAB_CHECK(payload && payload->find("prop_diameter_m") && payload->find("prop_blades"));
    float diameter = 0.0f;
    int blades = 0;
    LAB_CHECK(payload->find("prop_diameter_m")->try_float(diameter) && diameter == p.active_part.length_m);
    LAB_CHECK(payload->find("prop_blades")->try_int(blades) && blades == 4);
    double mass = 0.0;
    LAB_CHECK(payload->find("mass_kg") && payload->find("mass_kg")->try_double(mass));
    LAB_CHECK(std::abs(mass - installed_mass) < 1e-6);
    p.attach_custom_part = false;
    wb->rebuild_geometry();
    LAB_CHECK(std::abs(installed_mass - wb->evidence.total_mass_kg - 4 * unit_mass) < 1e-6);
    LAB_CHECK(!wb->evidence.clearance_ok);
    LAB_CHECK(wb->analysis_scene.installed_rotors.front().diameter_m == p.prop_diameter_m);
    LAB_CHECK(wb->analysis_scene.installed_rotors.front().blade_count == 2);
    p.arm_length_m = 0.30f;
    wb->rebuild_geometry();
    LAB_CHECK(wb->evidence.thrust_to_weight > 1.05 && wb->evidence.est_endurance_min > 0.0);
    p.motor_mass_kg = 0.0f;
    wb->rebuild_geometry();
    LAB_CHECK(wb->evidence.est_endurance_min == 0.0);
}

static void check_family_switch_isolation() {
    using namespace aerolab;
    auto wb = std::make_unique<AppWorkbench>();
    LAB_CHECK(wb->new_project(VehicleFamily::Multirotor));
    const auto quad_hash = wb->doc_meta.engineering_input_sha256;
    const auto quad_mass = wb->evidence.total_mass_kg;
    const auto quad_tw = wb->evidence.thrust_to_weight;
    auto &p = wb->params;
    wb->switch_family(VehicleFamily::CargoUAV);
    p.prop_blades = 3;
    p.arm_length_m = 0.50f;
    wb->rebuild_geometry();
    const auto cargo_hash = wb->doc_meta.engineering_input_sha256;
    wb->camera.target_m = {0, 0, 7};
    wb->switch_family(VehicleFamily::Tailsitter);
    LAB_CHECK(p.rotor_count == 2 && std::abs(wb->camera.target_m[2]) < 1);
    wb->undo();
    LAB_CHECK(wb->doc_meta.engineering_input_sha256 == cargo_hash);
    wb->redo();
    wb->switch_family(VehicleFamily::Multirotor);
    LAB_CHECK(wb->doc_meta.engineering_input_sha256 == quad_hash);
    LAB_CHECK(wb->evidence.total_mass_kg == quad_mass && wb->evidence.thrust_to_weight == quad_tw);

    wb->switch_family(VehicleFamily::FlyingWing);
    auto &cache = wb->cfd_fea_cache;
    cache.has_field = true;
    cache.design_rev_hash = compute_design_revision_hash(p);
    cache.n_aero_panels = 64;
    cache.aero_solver_label = "Wing study";
    auto &live = wb->evidence;
    evaluate_live_physics_and_curves(p, wb->analysis_scene, live, &cache);
    LAB_CHECK(live.cfd_fea_solved && live.cfd_aero_panels == 64 && live.modal_f1_hz > 0.0);
    wb->switch_family(VehicleFamily::RocketSpacecraft);
    LAB_CHECK(!live.cfd_fea_solved && live.cfd_aero_panels == 0 && live.active_cfd_solver_method == "Not Solved");
    LAB_CHECK(!std::isfinite(live.bolt_shear_fos) && !std::isfinite(live.wire_drop_v));
    LAB_CHECK(!std::isfinite(live.modal_f1_hz) && !std::isfinite(live.rotor_1p_hz));
    LAB_CHECK(!std::isfinite(live.loaded_bus_voltage_v) && !std::isfinite(live.cutoff_voltage_v));
    wb->switch_family(VehicleFamily::Multirotor);
    LAB_CHECK(live.modal_f1_hz > 0 && live.wire_ampacity_a > 0 && live.bolt_torque_nm > 0);

    p.rain_mm_h = 2.5f;
    p.active_part.width_m = 0.145f;
    wb->switch_family(VehicleFamily::Jet);
    p.jet_afterburner = true;
    wb->switch_family(VehicleFamily::InsectFlapper);
    p.animate_flapping = true;
    wb->switch_family(VehicleFamily::HumanScale);
    LAB_CHECK(!p.jet_afterburner && !p.animate_flapping);
    LAB_CHECK(p.battery_cells_s == 14 && p.active_battery_part_id.empty() && p.active_propulsion_part_id.empty());
    LAB_CHECK(p.rain_mm_h == 2.5f && p.active_part.width_m == 0.145f);
    p.pilot_mass_kg = 61;
    p.human_scale_mode = 1;
    wb->rebuild_geometry();
    bool has_wing = false;
    for (const auto &node : wb->feature_tree) {
        LAB_CHECK(node.id != "hs_rotors" && node.label.find("60kg") == std::string::npos);
        has_wing |= node.kind == "WingLoft";
    }
    LAB_CHECK(has_wing);
    LAB_CHECK(wb->evidence.est_endurance_min == 0.0 && wb->evidence.hover_throttle_pct == 0.0);
    p.human_scale_mode = 0;
    p.altitude_asl_m = 12500.0f;
    wb->rebuild_geometry();
    LAB_CHECK(wb->evidence.thrust_to_weight < 1.0 && wb->evidence.est_endurance_min == 0.0);

    p.altitude_asl_m = 900.0f;
    wb->switch_family(VehicleFamily::Airliner);
    LAB_CHECK(p.altitude_asl_m == 900.0f);
    wb->switch_family(VehicleFamily::Multirotor);
    LAB_CHECK(p.altitude_asl_m == 900.0f);
    LAB_CHECK(wb->new_project(VehicleFamily::Airliner));
    LAB_CHECK(p.altitude_asl_m == 12500.0f);
    const float initial_distance = wb->camera.distance_m;
    wb->fit_camera_to_selection_or_scene();
    LAB_CHECK(wb->camera.distance_m == initial_distance);
}

static void check_jet_fuel_loading() {
    using namespace aerolab;
    auto wb = std::make_unique<AppWorkbench>();
    LAB_CHECK(wb->new_project(VehicleFamily::Jet));
    auto &p = wb->params;
    p.fuel_mass_kg = 0.75f;
    wb->rebuild_geometry();
    const auto lighter = wb->evidence;
    p.fuel_mass_kg += 0.10f;
    wb->rebuild_geometry();
    const auto &loaded = wb->evidence;
    LAB_CHECK(std::abs(loaded.total_mass_kg - lighter.total_mass_kg - 0.10) < 1e-6);
    const auto moment = [](const auto &ev) { return ev.total_mass_kg * ev.center_of_mass_m[0]; };
    LAB_CHECK(std::abs(moment(loaded) - moment(lighter) - 0.10 * 0.10) < 1e-6);
    LAB_CHECK(loaded.est_endurance_min > lighter.est_endurance_min && loaded.thrust_to_weight < lighter.thrust_to_weight);
    LAB_CHECK(powertrain_catalog_match(p).motor_mass);
    p.jet_ramjet = true;
    wb->rebuild_geometry();
    LAB_CHECK(loaded.mach < 2.0 && loaded.validation_status == "INCONCLUSIVE");
    LAB_CHECK(loaded.loaded_bus_voltage_v == 0.0 && loaded.hover_or_cruise_current_a == 0.0);
    LAB_CHECK(loaded.motor_temp_c == 0.0 && loaded.inlet_recovery_eta == 0.0);
    LAB_CHECK(loaded.thrust_to_weight == 0 && loaded.est_endurance_min == 0);
    p.jet_ramjet = false;
    p.fuel_mass_kg = 0;
    wb->rebuild_geometry();
    LAB_CHECK(loaded.thrust_to_weight == 0 && loaded.est_endurance_min == 0);
    p.hardware_catalog_idx = 2;
    wb->rebuild_geometry();
    const auto electric_mass = loaded.total_mass_kg;
    p.fuel_mass_kg = 1;
    wb->rebuild_geometry();
    LAB_CHECK(loaded.total_mass_kg == electric_mass && loaded.thrust_to_weight > 0);
}

static void check_native_flight_status() {
    using namespace aerolab;
    WorkerIPC ipc(std::filesystem::current_path());
    ipc.set_active_project_context("project", "rev-1", 1);
    AircraftDesignParams p;
    LiveEvidenceSummary summary;
    const auto scene = build_cad_scene(p);
    evaluate_live_physics_and_curves(p, scene, summary);
    ipc.run_cpp_rk4_flight(p, summary, &scene);
    const auto success = ipc.snapshot_status();
    LAB_CHECK(success.lifecycle_state == WorkerLifecycleState::Completed);
    LAB_CHECK(success.project_id == "project" && success.revision_id == "rev-1");
    LAB_CHECK(!success.input_sha256.empty() && success.input_sha256 == summary.flight_input_sha256);
    ipc.set_active_project_context("project", "rev-2", 2);
    LAB_CHECK(ipc.snapshot_status().revision_id == "rev-1");
    p.family = VehicleFamily::CustomPart;
    ipc.run_cpp_rk4_flight(p, summary);
    const auto rejected = ipc.snapshot_status();
    LAB_CHECK(rejected.lifecycle_state == WorkerLifecycleState::Failed && rejected.revision_id == "rev-2");
    LAB_CHECK(!rejected.last_ok && rejected.job_id.empty() && rejected.document_revision == 2);
}

static void check_invention_template_drives() {
    using namespace aerolab;
    WorkerIPC ipc(detect_repo_root());
    AircraftDesignParams p;
    p.active_propulsion_part_id = "motor_ecoii_2807_1300kv";
    p.motor_mass_kg = 0.103f;
    p.rotor_count = 4;
    p.family = VehicleFamily::FixedWing;
    const auto payload = [&]() {
        const auto obj = lab::json::parse(ipc.build_custom_invention_payload_json(p, nullptr, 1.0));
        LAB_CHECK(obj && obj->find("effectors") && obj->find("effectors")->as_array());
        return *obj;
    };
    const auto trainer = payload();
    const auto &props = *trainer.find("effectors")->as_array();
    LAB_CHECK(props.size() == 1);
    const auto &prop = props.front();
    LAB_CHECK(lab::json::serialize_jcs(*prop.find("force_dir")) == "[1,0,0]");
    double x = 0, motor = 0, body = 0, wing = 0;
    LAB_CHECK(prop.find("pos_m")->as_array()->front().try_double(x));
    LAB_CHECK(std::abs(x - p.fuselage_length_m * 0.51) < 1e-6);
    LAB_CHECK(prop.find("mass_kg")->try_double(motor) && std::abs(motor - p.motor_mass_kg) < 1e-6);
    LAB_CHECK(trainer.find("fuselage_mass_kg")->try_double(body));
    LAB_CHECK(trainer.find("surfaces")->as_array()->front().find("mass_kg")->try_double(wing));
    LAB_CHECK(std::abs(body + wing - p.frame_mass_kg - p.battery_mass_kg) < 1e-6);

    p.family = VehicleFamily::Jet;
    LAB_CHECK(payload().find("effectors")->as_array()->empty());
    p.family = VehicleFamily::VTOL;
    p.vtol_tilt_deg = 45.0f;
    const auto vtol = payload();
    const auto &ducts = *vtol.find("effectors")->as_array();
    LAB_CHECK(ducts.size() == 4);
    LAB_CHECK(ducts[0].find("force_dir")->as_array()->front().try_double(x) && x > 0.7);
    LAB_CHECK(ducts[1].find("force_dir")->as_array()->front().try_double(x) && x == 0.0);
}

static void check_peer_design_fork() {
    using namespace aerolab;
    auto wb = std::make_unique<AppWorkbench>();
    LAB_CHECK(wb->new_project(VehicleFamily::CargoUAV));
    wb->params.cargo_mass_kg = 7.5f;
    wb->params.nonlinear_fea_mode = 0;
    wb->rebuild_geometry();
    const auto cargo_id = wb->doc_meta.project_id;
    const auto cargo_sha = wb->doc_meta.engineering_input_sha256;
    const auto file = (std::filesystem::temp_directory_path() / (lab::generate_uuid_v4() + ".aerobundle")).string();
    LAB_CHECK(wb->export_peer_bundle(file, "test", "Cargo"));
    const auto archive = lab::import_and_verify_aerobundle_file(file);
    LAB_CHECK(archive.valid && !archive.files.contains("results/cae_evidence.json"));
    const auto &step = archive.files.at("cad/active_scene.step");
    std::size_t faces = 0;
    for (auto pos = step.find("=ADVANCED_FACE("); pos != std::string::npos; pos = step.find("=ADVANCED_FACE(", pos + 1))
        ++faces;
    LAB_CHECK(faces > 1200 && faces == wb->analysis_scene.indices.size() / 3);
    wb->on_files_dropped({file});
    LAB_CHECK(wb->show_unsaved_guard_modal);
    wb->finish_pending_action();
    LAB_CHECK(wb->doc_meta.forked_from_project_id == cargo_id && wb->doc_meta.project_id != cargo_id);
    LAB_CHECK(wb->params.nonlinear_fea_mode == 0 && wb->doc_meta.engineering_input_sha256 == cargo_sha);
    LAB_CHECK(wb->doc_meta.document_revision == 1 && wb->doc_meta.evidence_records.empty());
    const auto imported_id = wb->doc_meta.project_id;
    const std::string wing = R"({"wingspan_m":1.8,"root_chord_m":0.30,"tip_chord_m":0.14,"sweep_deg":18})";
    LAB_CHECK(lab::export_aerobundle_file(file, {}, {{"design/params.json", wing}}));
    wb->on_files_dropped({file});
    LAB_CHECK(wb->show_unsaved_guard_modal && wb->doc_meta.engineering_input_sha256 == cargo_sha);
    wb->cancel_pending_action();
    LAB_CHECK(wb->params.family == VehicleFamily::CargoUAV);
    wb->on_files_dropped({file});
    wb->finish_pending_action();
    LAB_CHECK(wb->doc_meta.project_id != imported_id && wb->has_unsaved_changes());
    LAB_CHECK(wb->params.family == VehicleFamily::FixedWing && wb->params.wingspan_m == 1.8f);
    const auto wing_sha = wb->doc_meta.engineering_input_sha256;
    LAB_CHECK(lab::export_aerobundle_file(file, {}, {{"design/params.json", wing}, {"design/project_full.json", "{"}}));
    wb->on_files_dropped({file});
    LAB_CHECK(!wb->show_unsaved_guard_modal && wb->doc_meta.engineering_input_sha256 == wing_sha);
    std::filesystem::remove(file);
}

static void check_face_edit_history() {
    auto *ctx = ImGui::CreateContext();
    auto &io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.DisplaySize = {1200, 1100};
    io.Fonts->Build();
    aerolab::AircraftDesignParams params;
    auto &part = params.active_part;
    aerolab::init_default_freeform_sketch(part);
    part.picked_face_id = part.active_workplane.picked_face_id = 5;
    part.active_workplane.face_topo_id = "top:#5";
    part.active_workplane.origin_m[2] = 0.036f;
    part.freeform_sketch.workplane = part.active_workplane;
    aerolab::FreeformSketchUiState ui;
    ui.open_window = true;
    int snapshots = 0, builds = 0;
    auto frame = [&] {
        ImGui::NewFrame();
        ImGui::SetNextWindowSize({800, 920});
        aerolab::draw_freeform_sketcher_window(ui, params, {}, [&] { ++snapshots; }, [] {}, [&] { ++builds; });
        ImGui::EndFrame();
    };
    frame();
    auto *window = ImGui::FindWindowByName("Freeform Constraint Sketcher & OCCT CAD Studio");
    LAB_CHECK(window);
    const auto push = ImHashStr("Push/Pull", 0, window->ID);
    ImGui::ActivateItemByID(push);
    frame();
    LAB_CHECK(snapshots == 1 && builds == 1 && part.freeform_features.size() == 2);
    const auto &edit = part.freeform_features.back();
    LAB_CHECK(edit.op == aerolab::FreeformOpKind::DirectPushPull);
    LAB_CHECK(edit.target_indices == std::vector<int>{5});
    LAB_CHECK(edit.sketch.workplane.face_topo_id == "top:#5");
    LAB_CHECK(part.picked_face_id == -1);
    for (const auto *plane : {&part.active_workplane, &part.freeform_sketch.workplane}) {
        LAB_CHECK(plane->picked_face_id == -1 && plane->face_topo_id.empty());
        LAB_CHECK(plane->origin_m[2] == 0.036f);
    }
    ImGui::ActivateItemByID(push);
    frame();
    LAB_CHECK(builds == 1);
    ImGui::DestroyContext(ctx);
}

static void check_control_graph_drag() {
    auto *ctx = ImGui::CreateContext();
    auto &io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.DisplaySize = {1200, 800};
    io.Fonts->Build();
    aerolab::AircraftDesignParams params;
    params.open_node_editor = true;
    std::string banner;
    auto frame = [&] {
        ImGui::NewFrame();
        aerolab::draw_control_node_editor_window(params, nullptr, banner);
        ImGui::EndFrame();
    };
    frame();
    ImGuiWindow *canvas = nullptr;
    for (auto *window : ctx->Windows)
        if (std::string_view(window->Name).find("NodeCanvasRegion") != std::string_view::npos)
            canvas = window;
    LAB_CHECK(canvas);
    frame(); // Child scroll bounds use the previous frame's content size.
    ImGui::SetScrollX(canvas, canvas->ScrollMax.x);
    frame();
    LAB_CHECK(canvas->Scroll.x > 0);
    const auto before = params.ctrl_nodes.back();
    const float x = canvas->DC.CursorStartPos.x + before.x + 20;
    const float y = canvas->DC.CursorStartPos.y + before.y + 10;
    io.AddMousePosEvent(x, y);
    frame();
    io.AddMouseButtonEvent(ImGuiMouseButton_Left, true);
    frame();
    LAB_CHECK(ImGui::IsAnyItemActive());
    // A fast vertical drag delivers all movement on the release frame.
    io.AddMousePosEvent(x, y + 60);
    io.AddMouseButtonEvent(ImGuiMouseButton_Left, false);
    frame();
    LAB_CHECK(!io.MouseDown[ImGuiMouseButton_Left]);
    LAB_CHECK(params.ctrl_nodes.back().y == before.y + 60);
    LAB_CHECK(params.ctrl_nodes.back().x == before.x);
    ImGui::DestroyContext(ctx);
}

static void check_inserted_part_solids() {
    aerolab::AircraftDesignParams p;
    p.family = aerolab::VehicleFamily::Multirotor;
    aerolab::init_default_mates_for_params(p);
    const auto base = aerolab::build_cad_scene(p);
    const auto *bearing = lab::find_standard_part_by_id("bearing_608zz");
    const auto *motor = lab::find_standard_part_by_id("motor_mn501s_kv300");
    LAB_CHECK(bearing && motor);
    aerolab::insert_library_item_into_scene(*bearing, p, {0, 0, 0.05f}, "rotor_1");
    aerolab::insert_library_item_into_scene(*motor, p, {0, 0, 0.10f}, "rotor_1");
    const auto scene = aerolab::build_cad_scene(p);
    const auto first = base.assembly_parts.size();
    LAB_CHECK(scene.assembly_parts.size() == first + 2);
    LAB_CHECK(scene.assembly_parts[first].solid_id == base.active_solid_id + 1);
    LAB_CHECK(scene.assembly_parts[first + 1].solid_id == base.active_solid_id + 2);
    const auto &ring = scene.assembly_parts[first];
    const auto &drive = scene.assembly_parts[first + 1];
    LAB_CHECK(ring.solid_count == 1 && drive.solid_count == 2);
    LAB_CHECK(scene.solid_edge_offsets.size() == scene.active_solid_id + 1);
    LAB_CHECK(scene.solid_edge_offsets[ring.solid_id] == base.cad_edges.size());
    LAB_CHECK(scene.solid_edge_offsets[drive.solid_id] > base.cad_edges.size());
    LAB_CHECK(scene.solid_edge_offsets.back() < scene.cad_edges.size());
    for (auto sid : scene.tri_solid_ids) {
        LAB_CHECK(ring.owns_solid(sid) == (sid == base.active_solid_id + 1));
        LAB_CHECK(drive.owns_solid(sid) == (sid > base.active_solid_id + 1));
    }
}

int main() {
    check_face_edit_history();
    check_inserted_part_solids();
    check_control_graph_drag();
    check_peer_design_fork();
    check_invention_template_drives();
    check_jet_fuel_loading();
    check_native_flight_status();
    check_custom_propeller_installation();
    check_family_switch_isolation();
    check_powertrain_catalog_match();
    check_template_powertrain();
    check_solver_edit_history();
    check_battery_series_in_assembly();
    check_exploded_view();
    check_saved_transient_replay();
    check_portable_exact_part_mesh();
    check_saved_exact_study_mesh_recheck();
    check_flight_bus_voltage();
    check_legacy_structural_material_consistency();
    check_version_restore_preserves_recovery_conflict();
#ifdef _WIN32
    check_native_solve_handle_reuse();
#endif
    check_new_part_sketch_isolation();
    check_project_replacement_isolation();
    check_isolated_worker_log();
    {
        using aerolab::fit_startup_window_axis;
        constexpr auto x = fit_startup_window_axis({233, 1924}, {0, 1920}, 9, 9);
        constexpr auto y = fit_startup_window_axis({231, 1175}, {0, 1140}, 38, 9);
        static_assert(x.position == 9 && x.size == 1902);
        static_assert(y.position == 38 && y.size == 1093);
        constexpr auto left = fit_startup_window_axis({-600, 900}, {-1920, 1920}, 8, 8);
        static_assert(left.position == -908 && left.size == 900);
        constexpr auto normal = fit_startup_window_axis({50, 840}, {0, 1080}, 32, 8);
        static_assert(normal.position == 50 && normal.size == 840);
        constexpr auto unknown = fit_startup_window_axis({100, 960}, {0, 0}, 32, 8);
        static_assert(unknown.position == 100 && unknown.size == 960);
    }
    // 1. NACA 4-digit closed airfoil generator across all 5 selectable airfoils (30 unique loop points, no duplicate TE)
    for (const std::string &code : {"2412", "0012", "4412", "23012", "6412"}) {
        const auto airfoil = aerolab::sample_naca4_airfoil(code, 16);
        LAB_CHECK(airfoil.size() == 30);
        LAB_CHECK(std::abs(airfoil.front().x - 1.0f) < 1e-4f);
        LAB_CHECK(std::hypot(airfoil.front().x - airfoil.back().x, airfoil.front().z - airfoil.back().z) > 1e-5f);
    }

    // 2. Build all 15 VehicleFamily CAD scenes and verify non-empty triangles + CAD edges + realistic T/W
    for (auto fam : {aerolab::VehicleFamily::Multirotor, aerolab::VehicleFamily::FixedWing,
                     aerolab::VehicleFamily::Helicopter, aerolab::VehicleFamily::VTOL,
                     aerolab::VehicleFamily::Seaplane, aerolab::VehicleFamily::Jet,
                     aerolab::VehicleFamily::InsectFlapper, aerolab::VehicleFamily::MorphingWing,
                     aerolab::VehicleFamily::CargoUAV, aerolab::VehicleFamily::Tailsitter,
                     aerolab::VehicleFamily::FlyingWing, aerolab::VehicleFamily::RocketSpacecraft,
                     aerolab::VehicleFamily::Airliner, aerolab::VehicleFamily::HumanScale,
                     aerolab::VehicleFamily::CustomPart}) {
        aerolab::AircraftDesignParams p;
        p.family = fam;
        if (fam == aerolab::VehicleFamily::Helicopter) p.rotor_rpm = 1450.0f;
        else if (fam == aerolab::VehicleFamily::Seaplane) {
            p.hardware_catalog_idx = 1; p.airspeed_m_s = 22.0f; p.rotor_rpm = 7200.0f;
        } else if (fam == aerolab::VehicleFamily::Jet) {
            p.hardware_catalog_idx = 4; p.frame_mass_kg = 2.80f; p.battery_mass_kg = 0.90f; p.payload_mass_kg = 0.60f;
            p.airfoil_code = "0012"; p.wingspan_m = 1.35f; p.root_chord_m = 0.38f; p.tip_chord_m = 0.14f;
            p.sweep_deg = 26.0f; p.alpha_deg = 0.8f; p.airspeed_m_s = 78.0f; p.jet_throttle_pct = 88.0f;
            p.intake_area_m2 = 0.0032f; p.nozzle_area_ratio = 1.15f; p.wing_tc_ratio = 0.09f;
        } else if (fam == aerolab::VehicleFamily::CargoUAV) {
            p.rotor_count = 6; p.arm_length_m = 0.48f; p.prop_diameter_m = 0.38f;
            p.frame_mass_kg = 1.85f; p.battery_mass_kg = 1.55f; p.cargo_mass_kg = 1.80f;
            p.cable_length_m = 1.20f; p.rotor_rpm = 5400.0f; p.airspeed_m_s = 12.0f; p.screw_size_idx = 3;
        } else if (fam == aerolab::VehicleFamily::Tailsitter) {
            p.hardware_catalog_idx = 1; p.frame_mass_kg = 0.92f; p.battery_mass_kg = 0.48f;
            p.wingspan_m = 1.05f; p.root_chord_m = 0.28f; p.tip_chord_m = 0.18f;
            p.transition_pitch_deg = 70.0f; p.duct_area_ratio = 1.08f; p.rotor_rpm = 7200.0f; p.airspeed_m_s = 14.0f;
        } else if (fam == aerolab::VehicleFamily::FlyingWing) {
            p.hardware_catalog_idx = 1; p.frame_mass_kg = 0.72f; p.battery_mass_kg = 0.46f;
            p.wingspan_m = 1.25f; p.root_chord_m = 0.30f; p.tip_chord_m = 0.14f;
            p.sweep_deg = 26.0f; p.rotor_rpm = 7600.0f; p.airspeed_m_s = 22.0f; p.alpha_deg = 4.0f;
        } else if (fam == aerolab::VehicleFamily::InsectFlapper) {
            p.hardware_catalog_idx = 3; p.frame_mass_kg = 0.014f; p.battery_mass_kg = 0.010f;
            p.payload_mass_kg = 0.004f; p.motor_mass_kg = 0.004f; p.battery_cells_s = 1;
            p.battery_capacity_ah = 0.50f; p.battery_r0_ohm = 0.065f; p.wingspan_m = 0.16f;
            p.root_chord_m = 0.028f; p.tip_chord_m = 0.016f; p.flap_freq_hz = 40.0f; p.airspeed_m_s = 2.2f;
        } else if (fam == aerolab::VehicleFamily::MorphingWing) {
            p.hardware_catalog_idx = 1; p.frame_mass_kg = 0.65f; p.battery_mass_kg = 0.35f;
            p.payload_mass_kg = 0.12f; p.motor_mass_kg = 0.055f; p.battery_cells_s = 4;
            p.battery_capacity_ah = 4.5f; p.battery_r0_ohm = 0.018f; p.wingspan_m = 1.15f;
            p.root_chord_m = 0.22f; p.tip_chord_m = 0.14f; p.sweep_deg = 16.0f;
            p.morph_tuck_pct = 25.0f; p.wing_asymmetry_diff = 0.10f; p.tail_spread_pct = 75.0f;
            p.airspeed_m_s = 14.0f; p.alpha_deg = 4.5f;
        } else if (fam == aerolab::VehicleFamily::Airliner) {
            p.hardware_catalog_idx = 5; p.frame_mass_kg = 4.20f; p.battery_mass_kg = 1.80f;
            p.payload_mass_kg = 1.20f; p.wingspan_m = 2.85f; p.root_chord_m = 0.56f;
            p.tip_chord_m = 0.15f; p.sweep_deg = 35.0f; p.dihedral_deg = 4.5f;
            p.wing_tc_ratio = 0.095f; p.jet_throttle_pct = 86.0f; p.altitude_asl_m = 12500.0f;
            p.airspeed_m_s = 250.8f; p.alpha_deg = 2.5f; p.screw_size_idx = 5; p.wire_awg = 10;
        } else if (fam == aerolab::VehicleFamily::HumanScale) {
            p.human_scale_mode = 0; p.pilot_mass_kg = 60.0f; p.frame_mass_kg = 82.0f;
            p.battery_mass_kg = 48.0f; p.payload_mass_kg = 12.0f; p.motor_mass_kg = 1.80f;
            p.rotor_count = 8; p.arm_length_m = 1.45f; p.prop_diameter_m = 1.05f;
            p.rotor_rpm = 3050.0f; p.battery_cells_s = 14; p.battery_capacity_ah = 45.0f;
            p.brs_canopy_area_m2 = 105.0f; p.brs_deploy_alt_m = 80.0f; p.seat_stroke_m = 0.28f;
            p.airspeed_m_s = 12.0f;
        }
        const auto scene = aerolab::build_cad_scene(p);
        LAB_CHECK(!scene.vertices.empty());
        LAB_CHECK(!scene.indices.empty());
        LAB_CHECK(!scene.cad_edges.empty());

        aerolab::LiveEvidenceSummary ev;
        ev.benchmark_match_pct = 100.0; // A prior comparison cannot qualify a new preview.
        aerolab::evaluate_live_physics_and_curves(p, scene, ev);
        LAB_CHECK(ev.total_mass_kg > 0.01);
        LAB_CHECK(ev.benchmark_match_pct == -1.0);
        if (fam == aerolab::VehicleFamily::CustomPart) {
            LAB_CHECK(ev.curve_alpha_deg.empty() && ev.curve_cl.empty() && ev.curve_cd.empty());
            LAB_CHECK(ev.monte_carlo_trials == 0 && !std::isfinite(ev.predicted_readiness_pct));
        } else {
            LAB_CHECK(ev.curve_alpha_deg.size() == 10);
            LAB_CHECK(ev.predicted_readiness_pct > 55.0);
            LAB_CHECK(ev.validation_status == "DEVELOPMENT");
            if (fam == aerolab::VehicleFamily::Airliner || fam == aerolab::VehicleFamily::FixedWing ||
                fam == aerolab::VehicleFamily::MorphingWing || fam == aerolab::VehicleFamily::FlyingWing ||
                fam == aerolab::VehicleFamily::Jet || fam == aerolab::VehicleFamily::Seaplane) {
                LAB_CHECK(ev.thrust_to_weight > 0.2 && ev.thrust_to_weight < 8.0);
            } else {
                if (!(ev.thrust_to_weight > 0.8 && ev.thrust_to_weight < 8.0)) {
                    std::cerr << "FAIL TW fam=" << static_cast<int>(fam) << " tw=" << ev.thrust_to_weight << "\n";
                }
                LAB_CHECK(ev.thrust_to_weight > 0.8 && ev.thrust_to_weight < 8.0);
            }
        }
    }

    // 2b. Seaplane hump fail, Jet overspeed fail, and Insect MAV Mach fail
    aerolab::AircraftDesignParams rough_sea;
    rough_sea.family = aerolab::VehicleFamily::Seaplane;
    rough_sea.rotor_rpm = 1800.0f;
    rough_sea.water_chop_m = 0.16f;
    aerolab::LiveEvidenceSummary rs_ev;
    aerolab::evaluate_live_physics_and_curves(rough_sea, aerolab::build_cad_scene(rough_sea), rs_ev);
    LAB_CHECK(rs_ev.validation_status == "FAIL");

    aerolab::AircraftDesignParams fast_jet;
    fast_jet.family = aerolab::VehicleFamily::Jet;
    fast_jet.hardware_catalog_idx = 4; // max Mach 0.88
    fast_jet.airspeed_m_s = 330.0f;    // Mach ~ 0.97 -> FAIL
    aerolab::LiveEvidenceSummary fj_ev;
    aerolab::evaluate_live_physics_and_curves(fast_jet, aerolab::build_cad_scene(fast_jet), fj_ev);
    LAB_CHECK(fj_ev.validation_status == "FAIL");

    aerolab::AircraftDesignParams fast_insect;
    fast_insect.family = aerolab::VehicleFamily::InsectFlapper;
    fast_insect.wingspan_m = 0.30f;
    fast_insect.flap_freq_hz = 160.0f; // tip Mach > 0.25 -> FAIL
    aerolab::LiveEvidenceSummary fi_ev;
    aerolab::evaluate_live_physics_and_curves(fast_insect, aerolab::build_cad_scene(fast_insect), fi_ev);
    LAB_CHECK(fi_ev.rotor_tip_mach > 0.25 && fi_ev.validation_status == "FAIL");

    // 3. Rotor tip overlap must fail closed (both standard prop & oversized CustomPropeller attachment)
    aerolab::AircraftDesignParams overlap;
    overlap.family = aerolab::VehicleFamily::Multirotor;
    overlap.arm_length_m = 0.14f;
    overlap.prop_diameter_m = 0.50f;
    const auto overlap_scene = aerolab::build_cad_scene(overlap);
    aerolab::LiveEvidenceSummary overlap_ev;
    aerolab::evaluate_live_physics_and_curves(overlap, overlap_scene, overlap_ev);
    LAB_CHECK(!overlap_ev.clearance_ok);
    LAB_CHECK(overlap_ev.validation_status == "FAIL");
    LAB_CHECK(overlap_ev.predicted_readiness_pct == 0.0);

    aerolab::AircraftDesignParams giant_custom_prop;
    giant_custom_prop.family = aerolab::VehicleFamily::Multirotor;
    giant_custom_prop.attach_custom_part = true;
    giant_custom_prop.arm_length_m = 0.25f;
    giant_custom_prop.active_part.sketch_kind = aerolab::SketchShapeKind::CustomPropeller;
    giant_custom_prop.active_part.length_m = 0.42f; // 0.420 m prop diameter vs 0.353 m arm spacing
    aerolab::LiveEvidenceSummary gcp_ev;
    aerolab::evaluate_live_physics_and_curves(giant_custom_prop, aerolab::build_cad_scene(giant_custom_prop), gcp_ev);
    LAB_CHECK(!gcp_ev.clearance_ok);
    LAB_CHECK(gcp_ev.validation_status == "FAIL");

    // 4. Out-of-envelope stall alpha must report OUT_OF_ENVELOPE distinct from physical FAIL
    aerolab::AircraftDesignParams stall;
    stall.family = aerolab::VehicleFamily::FixedWing;
    stall.alpha_deg = 16.0f;
    const auto stall_scene = aerolab::build_cad_scene(stall);
    aerolab::LiveEvidenceSummary stall_ev;
    aerolab::evaluate_live_physics_and_curves(stall, stall_scene, stall_ev);
    LAB_CHECK(stall_ev.validation_status == "OUT_OF_ENVELOPE");

    // 5. Overweight payload & weak battery overload sag must fail closed + abort 6-DoF RK4
    aerolab::AircraftDesignParams overweight;
    overweight.family = aerolab::VehicleFamily::Multirotor;
    overweight.payload_mass_kg = 12.0f;
    overweight.battery_r0_ohm = 0.25f;
    const auto ov_scene = aerolab::build_cad_scene(overweight);
    aerolab::LiveEvidenceSummary ov_ev;
    aerolab::evaluate_live_physics_and_curves(overweight, ov_scene, ov_ev);
    LAB_CHECK(ov_ev.validation_status == "FAIL");
    LAB_CHECK(ov_ev.predicted_readiness_pct == 0.0);

    const auto repo = aerolab::detect_repo_root();
    aerolab::WorkerIPC ipc(repo);
    aerolab::AircraftDesignParams nominal_quad;
    nominal_quad.family = aerolab::VehicleFamily::Multirotor;
    aerolab::LiveEvidenceSummary nom_ev;
    aerolab::evaluate_live_physics_and_curves(nominal_quad, aerolab::build_cad_scene(nominal_quad), nom_ev);
    ipc.run_cpp_rk4_multirotor(nominal_quad, nom_ev);
    LAB_CHECK(ipc.snapshot_status().last_ok);
    LAB_CHECK(nom_ev.has_trajectory && nom_ev.max_altitude_m > 3.5);

    ipc.run_cpp_rk4_multirotor(overweight, ov_ev);
    LAB_CHECK(!ipc.snapshot_status().last_ok); // overload aborts cleanly inside RK4!
    LAB_CHECK(ov_ev.validation_status == "FAIL");

    // 6. Rotor overspeed pushing tip Mach > 0.70 must fail closed
    aerolab::AircraftDesignParams overspeed;
    overspeed.family = aerolab::VehicleFamily::Helicopter;
    overspeed.rotor_rpm = 3800.0f;
    const auto os_scene = aerolab::build_cad_scene(overspeed);
    aerolab::LiveEvidenceSummary os_ev;
    aerolab::evaluate_live_physics_and_curves(overspeed, os_scene, os_ev);
    LAB_CHECK(os_ev.rotor_tip_mach > 0.70);
    LAB_CHECK(os_ev.validation_status == "FAIL");

    // 7. All 6 SketchShapeKind custom parts build + project JSON save/load roundtrip + wind/alt/tolerance derating
    for (auto sk : {aerolab::SketchShapeKind::RoundedPlate, aerolab::SketchShapeKind::RingDuct,
                    aerolab::SketchShapeKind::AirfoilSection, aerolab::SketchShapeKind::HexMount,
                    aerolab::SketchShapeKind::CustomPropeller, aerolab::SketchShapeKind::CustomBodyShell}) {
        aerolab::AircraftDesignParams cust;
        cust.family = aerolab::VehicleFamily::CustomPart;
        cust.active_part.sketch_kind = sk;
        const auto cs = aerolab::build_cad_scene(cust);
        LAB_CHECK(!cs.vertices.empty() && cs.custom_part_mass_kg > 0.0);
    }

    // This saved Windows study must find the same solver mesh when reopened on Linux.
    {
        aerolab::AircraftDesignParams params;
        params.family = aerolab::VehicleFamily::CustomPart;
        auto &part = params.active_part;
        part.freeform_mode = false;
        part.sketch_kind = aerolab::SketchShapeKind::RoundedPlate;
        part.length_m = 0.42f;
        part.width_m = 0.24f;
        part.thickness_m = 0.12f;
        part.hole_radius_m = 0.008f;
        const auto analysis = aerolab::build_cad_analysis_scene(params);
        LAB_CHECK(analysis.vertices.size() == 456);
        LAB_CHECK(analysis.indices.size() == 912 * 3);
        const std::string expected_sha = "9521f1d47a57b4af5a37223f250926c00251b4522f010cd0e40baa7af2569d54";
        if (analysis.analysis_mesh_sha256 != expected_sha) {
            std::cerr << "analysis_mesh_sha256 actual=" << analysis.analysis_mesh_sha256
                      << " expected=" << expected_sha << "\n";
        }
        LAB_CHECK(analysis.analysis_mesh_sha256 == expected_sha);
    }

    // The radial CAD presets use the same circle/hex profile and through-bore
    // as the exact worker. A procedural solver mesh must represent that solid.
    for (const auto shape : {aerolab::SketchShapeKind::RingDuct, aerolab::SketchShapeKind::HexMount}) {
        aerolab::AircraftDesignParams cust;
        cust.family = aerolab::VehicleFamily::CustomPart;
        auto &part = cust.active_part;
        part.sketch_kind = shape;
        part.width_m = 0.12f;
        part.length_m = 0.24f;
        part.thickness_m = 0.03f;
        for (const float bore : {0.0f, 0.025f}) {
            part.hole_radius_m = bore;
            const auto scene = aerolab::build_cad_analysis_scene(cust);
            const bool hex = shape == aerolab::SketchShapeKind::HexMount;
            const double pi = std::acos(-1.0);
            const double radius = part.width_m * 0.5;
            const double inner = part.radial_bore_radius_m();
            const double area = (hex ? 1.5 * std::sqrt(3.0) : pi) * radius * radius - pi * inner * inner;
            const double volume = area * part.thickness_m;
            LAB_CHECK(scene.has_authoritative_custom_mass && !scene.has_approximate_preview_geometry);
            LAB_CHECK(std::abs(scene.custom_part_volume_m3 - volume) < 1e-12);
            LAB_CHECK(std::abs(scene.custom_part_mass_kg - volume * part.density_kg_m3) < 1e-9);
            std::vector<std::array<float, 3>> vertices;
            for (const auto &v : scene.vertices) vertices.push_back({v.px, v.py, v.pz});
            const auto integrity = lab::validate_cad_surface_integrity(vertices, scene.indices, scene.tri_face_ids, false);
            LAB_CHECK(integrity.valid && integrity.closed && !integrity.has_degenerate_tris);
            LAB_CHECK(std::abs(integrity.cad_solid_volume_m3 - volume) / volume < 0.01);
            LAB_CHECK(scene.all_solid_materials_resolved);
        }
        part.circular_pattern_count = 2;
        const auto pattern = aerolab::build_cad_analysis_scene(cust);
        LAB_CHECK(!pattern.has_authoritative_custom_mass && pattern.has_approximate_preview_geometry);
        LAB_CHECK(aerolab::build_part_occt_cad_payload_json(part, {}, {}, 1).empty());
        part.circular_pattern_count = 1;
        if (shape == aerolab::SketchShapeKind::HexMount) {
            part.hole_radius_m = 0.054f;
            const auto invalid = aerolab::build_cad_analysis_scene(cust);
            LAB_CHECK(!invalid.has_authoritative_custom_mass && invalid.has_approximate_preview_geometry);
            LAB_CHECK(aerolab::build_part_occt_cad_payload_json(part, {}, {}, 1).empty());
        }
    }

    for (const bool revolve : {false, true}) {
        aerolab::AircraftDesignParams part_model;
        part_model.family = aerolab::VehicleFamily::CustomPart;
        auto &part = part_model.active_part;
        part.sketch_kind = revolve ? aerolab::SketchShapeKind::RoundedPlate : aerolab::SketchShapeKind::AirfoilSection;
        part.revolve_360 = revolve;
        part.width_m = 0.12f;
        part.length_m = 0.24f;
        part.thickness_m = 0.03f;
        for (const float bore : {0.0f, 0.008f}) {
            part.hole_radius_m = bore;
            const auto scene = aerolab::build_cad_analysis_scene(part_model);
            std::vector<std::array<float, 3>> vertices;
            for (const auto &v : scene.vertices) vertices.push_back({v.px, v.py, v.pz});
            const auto surface = lab::validate_cad_surface_integrity(vertices, scene.indices, scene.tri_face_ids, false);
            LAB_CHECK(surface.valid && surface.closed && !surface.has_degenerate_tris);
            LAB_CHECK(scene.has_authoritative_custom_mass && scene.all_solid_materials_resolved);
            LAB_CHECK(std::abs(surface.cad_solid_volume_m3 / scene.custom_part_volume_m3 - 1.0) < 0.01);
            LAB_CHECK(!aerolab::build_part_occt_cad_payload_json(part, {}, {}, 1).empty());
        }
        if (!revolve) {
            part.hole_radius_m = 0.060f;
            LAB_CHECK(aerolab::build_cad_analysis_scene(part_model).has_approximate_preview_geometry);
            LAB_CHECK(aerolab::build_part_occt_cad_payload_json(part, {}, {}, 1).empty());
        }
    }
    for (const auto shape : {aerolab::SketchShapeKind::CustomPropeller, aerolab::SketchShapeKind::CustomBodyShell}) {
        aerolab::AircraftDesignParams part_model;
        part_model.family = aerolab::VehicleFamily::CustomPart;
        part_model.active_part.sketch_kind = shape;
        const auto scene = aerolab::build_cad_analysis_scene(part_model);
        LAB_CHECK(!scene.indices.empty());
        LAB_CHECK(!scene.has_authoritative_custom_mass && scene.has_approximate_preview_geometry);
        LAB_CHECK(aerolab::build_part_occt_cad_payload_json(part_model.active_part, {}, {}, 1).empty());
    }
    {
        aerolab::CustomPartParams shell;
        shell.sketch_kind = aerolab::SketchShapeKind::CustomBodyShell;
        shell.thickness_m = shell.width_m;
        LAB_CHECK(!aerolab::author_tapered_body_shell(shell));
        LAB_CHECK(shell.sketch_kind == aerolab::SketchShapeKind::CustomBodyShell && shell.freeform_features.empty());
        shell.thickness_m = 0.005f;
        LAB_CHECK(aerolab::author_tapered_body_shell(shell));
        LAB_CHECK(shell.freeform_mode && shell.sketch_kind == aerolab::SketchShapeKind::FreeformBrep);
        LAB_CHECK(shell.freeform_sketch.entities.size() == 8 && shell.freeform_features.size() == 1);
        LAB_CHECK(shell.freeform_features.front().op == aerolab::FreeformOpKind::Revolve);
        LAB_CHECK(shell.freeform_features.front().sketch.entities.empty());
        const auto payload = aerolab::build_part_occt_cad_payload_json(shell, {}, {}, 1);
        LAB_CHECK(payload.find("\"op\": \"revolve\"") != std::string::npos);
        LAB_CHECK(payload.find("shell_section_7") != std::string::npos);
    }
    {
        aerolab::CustomPartParams propeller;
        propeller.sketch_kind = aerolab::SketchShapeKind::CustomPropeller;
        propeller.hole_radius_m = propeller.width_m;
        LAB_CHECK(!aerolab::author_pitched_propeller(propeller, 18.0f));
        LAB_CHECK(propeller.sketch_kind == aerolab::SketchShapeKind::CustomPropeller);
        propeller.hole_radius_m = 0.008f;
        propeller.circular_pattern_count = 4;
        auto twisted = propeller;
        LAB_CHECK(!aerolab::author_pitched_propeller(twisted, 30.0f, 10.0f));
        LAB_CHECK(twisted.freeform_features.empty());
        LAB_CHECK(aerolab::author_pitched_propeller(twisted, 26.0f, -38.0f));
        LAB_CHECK(twisted.freeform_features.size() == 6);
        for (std::size_t i = 1; i < 5; ++i) {
            LAB_CHECK(twisted.freeform_features[i].op == aerolab::FreeformOpKind::TwistedLoft);
            LAB_CHECK(twisted.freeform_features[i].angle_deg == -38.0f);
        }
        LAB_CHECK(!std::signbit(twisted.freeform_features[1].sketch.workplane.u_axis[0]));
        aerolab::CustomPartParams restored;
        LAB_CHECK(aerolab::deserialize_freeform_part_json(aerolab::serialize_freeform_part_json(twisted), restored));
        LAB_CHECK(restored.freeform_features[1].op == aerolab::FreeformOpKind::TwistedLoft);
        LAB_CHECK(restored.freeform_features[1].angle_deg == -38.0f);
        LAB_CHECK(aerolab::author_pitched_propeller(propeller, 18.0f));
        LAB_CHECK(propeller.sketch_kind == aerolab::SketchShapeKind::FreeformBrep);
        LAB_CHECK(propeller.freeform_features.size() == 6);
        LAB_CHECK(propeller.freeform_features.front().op == aerolab::FreeformOpKind::ExtrudeBoss);
        LAB_CHECK(propeller.freeform_features.back().op == aerolab::FreeformOpKind::ExtrudeCut);
        for (std::size_t i = 1; i < 5; ++i)
            LAB_CHECK(propeller.freeform_features[i].op == aerolab::FreeformOpKind::Loft);
        LAB_CHECK(aerolab::build_part_occt_cad_payload_json(propeller, {}, {}, 1).find("shaft_bore") != std::string::npos);
    }

    aerolab::AircraftDesignParams roundtrip_in;
    roundtrip_in.family = aerolab::VehicleFamily::VTOL;
    roundtrip_in.wind_x_m_s = 11.5f;
    roundtrip_in.altitude_asl_m = 2200.0f;
    roundtrip_in.mfg_tolerance_pct = 12.0f;
    roundtrip_in.attach_custom_part = true;
    roundtrip_in.active_part.sketch_kind = aerolab::SketchShapeKind::CustomBodyShell;
    const std::string saved_json = ipc.build_project_payload_json(roundtrip_in);
    {
        aerolab::LiveEvidenceSummary flight{};
        flight.total_mass_kg = 7.125;
        flight.inertia_tensor_valid = true;
        flight.inertia_about_cog_kg_m2 = {0.25, 0.0625, 0, 0.0625, 0.375, -0.03125, 0, -0.03125, 0.5};
        const auto request = lab::json::parse(ipc.build_fixed_wing_flight_json(roundtrip_in, flight));
        LAB_CHECK(request && request->find("mass_kg") && request->find("inertia_diag_kg_m2"));
        LAB_CHECK(lab::json::serialize_jcs(*request->find("mass_kg")) == "7.125");
        LAB_CHECK(lab::json::serialize_jcs(*request->find("inertia_diag_kg_m2")) == "[0.25,0.375,0.5]");
        LAB_CHECK(request->find("inertia_tensor_kg_m2"));
        LAB_CHECK(lab::json::serialize_jcs(*request->find("inertia_tensor_kg_m2")) ==
                  "[[0.25,0.0625,0],[0.0625,0.375,-0.03125],[0,-0.03125,0.5]]");
        flight.inertia_mass_consistent = false;
        LAB_CHECK(ipc.build_fixed_wing_flight_json(roundtrip_in, flight).empty());
    }
    aerolab::AircraftDesignParams roundtrip_out;
    LAB_CHECK(aerolab::WorkerIPC::load_project_payload_json(saved_json, roundtrip_out));
    LAB_CHECK(roundtrip_out.family == aerolab::VehicleFamily::VTOL);
    LAB_CHECK(std::abs(roundtrip_out.wind_x_m_s - 11.5f) < 1e-3f);
    LAB_CHECK(std::abs(roundtrip_out.altitude_asl_m - 2200.0f) < 1e-2f);
    LAB_CHECK(std::abs(roundtrip_out.mfg_tolerance_pct - 12.0f) < 1e-3f);
    LAB_CHECK(roundtrip_out.attach_custom_part);
    LAB_CHECK(roundtrip_out.active_part.sketch_kind == aerolab::SketchShapeKind::CustomBodyShell);

    aerolab::AircraftDesignParams morph_in;
    morph_in.family = aerolab::VehicleFamily::MorphingWing;
    morph_in.morph_tuck_pct = 35.0f;
    morph_in.wing_asymmetry_diff = 0.18f;
    morph_in.tail_spread_pct = 82.0f;
    morph_in.tail_tilt_deg = 12.0f;
    const std::string morph_json = ipc.build_project_payload_json(morph_in);
    aerolab::AircraftDesignParams morph_out;
    LAB_CHECK(aerolab::WorkerIPC::load_project_payload_json(morph_json, morph_out));
    LAB_CHECK(morph_out.family == aerolab::VehicleFamily::MorphingWing);
    LAB_CHECK(std::abs(morph_out.morph_tuck_pct - 35.0f) < 1e-3f);
    LAB_CHECK(std::abs(morph_out.wing_asymmetry_diff - 0.18f) < 1e-3f);
    LAB_CHECK(std::abs(morph_out.tail_tilt_deg - 12.0f) < 1e-3f);

    // Phase 1 InsectFlapper (1S, ~32 g) and Seaplane/Jet JSON roundtrip + 6-DoF RK4 run
    aerolab::AircraftDesignParams insect_rt;
    insect_rt.family = aerolab::VehicleFamily::InsectFlapper;
    insect_rt.hardware_catalog_idx = 3;
    insect_rt.frame_mass_kg = 0.014f;
    insect_rt.battery_mass_kg = 0.010f;
    insect_rt.payload_mass_kg = 0.004f;
    insect_rt.motor_mass_kg = 0.004f;
    insect_rt.battery_cells_s = 1;
    insect_rt.battery_capacity_ah = 0.50f;
    insect_rt.battery_r0_ohm = 0.065f;
    insect_rt.wingspan_m = 0.16f;
    insect_rt.root_chord_m = 0.028f;
    insect_rt.tip_chord_m = 0.016f;
    insect_rt.flap_freq_hz = 40.0f;
    insect_rt.airspeed_m_s = 2.2f;
    aerolab::AircraftDesignParams insect_out;
    LAB_CHECK(aerolab::WorkerIPC::load_project_payload_json(ipc.build_project_payload_json(insect_rt), insect_out));
    LAB_CHECK(insect_out.family == aerolab::VehicleFamily::InsectFlapper);
    LAB_CHECK(insect_out.battery_cells_s == 1);
    aerolab::LiveEvidenceSummary insect_ev;
    aerolab::evaluate_live_physics_and_curves(insect_out, aerolab::build_cad_scene(insect_out), insect_ev);
    LAB_CHECK(insect_ev.validation_status == "DEVELOPMENT" && insect_ev.thrust_to_weight >= 1.2);
    ipc.run_cpp_rk4_multirotor(insect_out, insect_ev);
    LAB_CHECK(ipc.snapshot_status().last_ok && insect_ev.has_trajectory && insect_ev.max_altitude_m > 3.0);

    aerolab::AircraftDesignParams calm_quad;
    calm_quad.family = aerolab::VehicleFamily::Multirotor;
    aerolab::LiveEvidenceSummary calm_ev;
    aerolab::evaluate_live_physics_and_curves(calm_quad, aerolab::build_cad_scene(calm_quad), calm_ev);

    aerolab::AircraftDesignParams windy_defective = calm_quad;
    windy_defective.wind_x_m_s = 14.0f;
    windy_defective.turbulence_pct = 35.0f;
    windy_defective.mfg_tolerance_pct = 20.0f;
    windy_defective.altitude_asl_m = 3000.0f;
    windy_defective.motor_cooling_grade = 0;
    const auto wd_scene = aerolab::build_cad_scene(windy_defective);
    LAB_CHECK(!wd_scene.wake_lines.empty()); // 3D wind arrow rendered
    aerolab::LiveEvidenceSummary wd_ev;
    aerolab::evaluate_live_physics_and_curves(windy_defective, wd_scene, wd_ev);
    LAB_CHECK(wd_ev.structural_fos < calm_ev.structural_fos);
    LAB_CHECK(wd_ev.hover_throttle_pct > calm_ev.hover_throttle_pct);
    LAB_CHECK(wd_ev.air_density_kg_m3 < calm_ev.air_density_kg_m3);
    LAB_CHECK(wd_ev.motor_temp_c > calm_ev.motor_temp_c);

    // 8. Exhaustive Run 6-DoF RK4, JSON roundtrip, Catalog Power, and Worker CLI matrix across all families
    for (auto fam : {aerolab::VehicleFamily::Multirotor, aerolab::VehicleFamily::FixedWing,
                     aerolab::VehicleFamily::Helicopter, aerolab::VehicleFamily::VTOL,
                     aerolab::VehicleFamily::Seaplane, aerolab::VehicleFamily::Jet,
                     aerolab::VehicleFamily::InsectFlapper, aerolab::VehicleFamily::MorphingWing,
                     aerolab::VehicleFamily::CargoUAV, aerolab::VehicleFamily::Tailsitter,
                     aerolab::VehicleFamily::FlyingWing}) {
        aerolab::AircraftDesignParams fp;
        fp.family = fam;
        if (fam == aerolab::VehicleFamily::Helicopter) fp.rotor_rpm = 1450.0f;
        else if (fam == aerolab::VehicleFamily::FixedWing) {
            fp.hardware_catalog_idx = 1; fp.battery_cells_s = 4; fp.battery_capacity_ah = 4.5f;
            fp.battery_r0_ohm = 0.018f; fp.battery_mass_kg = 0.55f; fp.rotor_rpm = 6200.0f;
        } else if (fam == aerolab::VehicleFamily::Seaplane) {
            fp.hardware_catalog_idx = 1; fp.battery_cells_s = 4; fp.battery_capacity_ah = 4.5f;
            fp.battery_r0_ohm = 0.018f; fp.battery_mass_kg = 0.55f; fp.airspeed_m_s = 22.0f; fp.rotor_rpm = 7200.0f;
        } else if (fam == aerolab::VehicleFamily::Jet) {
            fp.hardware_catalog_idx = 4; fp.battery_cells_s = 2; fp.battery_capacity_ah = 2.2f;
            fp.battery_r0_ohm = 0.020f; fp.battery_mass_kg = 0.90f; fp.frame_mass_kg = 2.80f; fp.payload_mass_kg = 0.60f;
            fp.airfoil_code = "0012"; fp.wingspan_m = 1.35f; fp.root_chord_m = 0.38f; fp.tip_chord_m = 0.14f;
            fp.sweep_deg = 26.0f; fp.alpha_deg = 0.8f; fp.airspeed_m_s = 78.0f; fp.jet_throttle_pct = 88.0f;
            fp.intake_area_m2 = 0.0032f; fp.nozzle_area_ratio = 1.15f; fp.wing_tc_ratio = 0.09f;
        } else if (fam == aerolab::VehicleFamily::CargoUAV) {
            fp.rotor_count = 6; fp.arm_length_m = 0.48f; fp.prop_diameter_m = 0.38f;
            fp.frame_mass_kg = 1.85f; fp.battery_mass_kg = 1.55f; fp.cargo_mass_kg = 1.80f;
            fp.cable_length_m = 1.20f; fp.rotor_rpm = 5400.0f; fp.airspeed_m_s = 12.0f; fp.screw_size_idx = 3;
        } else if (fam == aerolab::VehicleFamily::Tailsitter) {
            fp.hardware_catalog_idx = 1; fp.battery_cells_s = 4; fp.battery_capacity_ah = 4.5f;
            fp.battery_r0_ohm = 0.018f; fp.frame_mass_kg = 0.92f; fp.battery_mass_kg = 0.48f;
            fp.wingspan_m = 1.05f; fp.root_chord_m = 0.28f; fp.tip_chord_m = 0.18f;
            fp.transition_pitch_deg = 70.0f; fp.duct_area_ratio = 1.08f; fp.rotor_rpm = 7200.0f; fp.airspeed_m_s = 14.0f;
        } else if (fam == aerolab::VehicleFamily::FlyingWing) {
            fp.hardware_catalog_idx = 1; fp.battery_cells_s = 4; fp.battery_capacity_ah = 4.5f;
            fp.battery_r0_ohm = 0.018f; fp.frame_mass_kg = 0.72f; fp.battery_mass_kg = 0.46f;
            fp.wingspan_m = 1.25f; fp.root_chord_m = 0.30f; fp.tip_chord_m = 0.14f;
            fp.sweep_deg = 26.0f; fp.rotor_rpm = 7600.0f; fp.airspeed_m_s = 22.0f; fp.alpha_deg = 4.0f;
        } else if (fam == aerolab::VehicleFamily::InsectFlapper) {
            fp.hardware_catalog_idx = 3; fp.frame_mass_kg = 0.014f; fp.battery_mass_kg = 0.010f;
            fp.payload_mass_kg = 0.004f; fp.motor_mass_kg = 0.004f; fp.battery_cells_s = 1;
            fp.battery_capacity_ah = 0.50f; fp.battery_r0_ohm = 0.065f; fp.wingspan_m = 0.16f;
            fp.root_chord_m = 0.028f; fp.tip_chord_m = 0.016f; fp.flap_freq_hz = 40.0f; fp.airspeed_m_s = 2.2f;
        } else if (fam == aerolab::VehicleFamily::MorphingWing) {
            fp.hardware_catalog_idx = 1; fp.frame_mass_kg = 0.65f; fp.battery_mass_kg = 0.35f;
            fp.payload_mass_kg = 0.12f; fp.motor_mass_kg = 0.055f; fp.battery_cells_s = 4;
            fp.battery_capacity_ah = 4.5f; fp.battery_r0_ohm = 0.018f; fp.wingspan_m = 1.15f;
            fp.root_chord_m = 0.22f; fp.tip_chord_m = 0.14f; fp.sweep_deg = 16.0f;
            fp.morph_tuck_pct = 25.0f; fp.airspeed_m_s = 16.0f; fp.alpha_deg = 5.5f;
        }
        aerolab::AircraftDesignParams rt;
        LAB_CHECK(aerolab::WorkerIPC::load_project_payload_json(ipc.build_project_payload_json(fp), rt));
        LAB_CHECK(rt.family == fam);
        aerolab::LiveEvidenceSummary fev;
        aerolab::evaluate_live_physics_and_curves(rt, aerolab::build_cad_scene(rt), fev);
        LAB_CHECK(fev.validation_status == "DEVELOPMENT");
        ipc.run_cpp_rk4_multirotor(rt, fev);
        LAB_CHECK(ipc.snapshot_status().last_ok && fev.has_trajectory && fev.max_altitude_m > 3.5);
    }

    // Verify undersized Micro Coreless 1S selected on Jet, M2 bolt shear, 22AWG burn, and supersonic shock cone
    aerolab::AircraftDesignParams bad_jet;
    bad_jet.family = aerolab::VehicleFamily::Jet;
    bad_jet.hardware_catalog_idx = 3;
    bad_jet.battery_cells_s = 1;
    bad_jet.airspeed_m_s = 92.0f;
    aerolab::LiveEvidenceSummary bj_ev;
    aerolab::evaluate_live_physics_and_curves(bad_jet, aerolab::build_cad_scene(bad_jet), bj_ev);
    LAB_CHECK(bj_ev.validation_status == "FAIL");

    aerolab::AircraftDesignParams sup_jet;
    sup_jet.family = aerolab::VehicleFamily::Jet;
    sup_jet.hardware_catalog_idx = 5;
    sup_jet.airspeed_m_s = 475.0f;
    sup_jet.jet_throttle_pct = 100.0f;
    const auto sup_scene = aerolab::build_cad_scene(sup_jet);
    aerolab::LiveEvidenceSummary sj_ev;
    aerolab::evaluate_live_physics_and_curves(sup_jet, sup_scene, sj_ev);
    LAB_CHECK(sj_ev.mach > 1.3 && sj_ev.mach_cone_deg < 55.0);
    LAB_CHECK(sup_scene.wake_lines.size() > 30);

    aerolab::AircraftDesignParams cargo_drop;
    cargo_drop.family = aerolab::VehicleFamily::CargoUAV;
    cargo_drop.rotor_count = 6;
    cargo_drop.arm_length_m = 0.48f;
    cargo_drop.prop_diameter_m = 0.38f;
    cargo_drop.cargo_mass_kg = 2.0f;
    cargo_drop.rotor_rpm = 5600.0f;
    cargo_drop.screw_size_idx = 3;
    cargo_drop.payload_released = false;
    aerolab::LiveEvidenceSummary cd_before, cd_after;
    aerolab::evaluate_live_physics_and_curves(cargo_drop, aerolab::build_cad_scene(cargo_drop), cd_before);
    cargo_drop.payload_released = true;
    aerolab::evaluate_live_physics_and_curves(cargo_drop, aerolab::build_cad_scene(cargo_drop), cd_after);
    LAB_CHECK(cd_after.total_mass_kg < cd_before.total_mass_kg - 1.5);
    LAB_CHECK(cd_after.thrust_to_weight > cd_before.thrust_to_weight);

    aerolab::AircraftDesignParams thin_wire;
    thin_wire.family = aerolab::VehicleFamily::Multirotor;
    thin_wire.wire_awg = 22;
    aerolab::LiveEvidenceSummary tw_ev;
    aerolab::evaluate_live_physics_and_curves(thin_wire, aerolab::build_cad_scene(thin_wire), tw_ev);
    LAB_CHECK(!tw_ev.wire_ok && tw_ev.validation_status == "FAIL");

    // Verify custom BodyShell drag penalty & RingDuct shrouded thrust gain physically update live evidence
    aerolab::AircraftDesignParams custom_shell;
    custom_shell.family = aerolab::VehicleFamily::FixedWing;
    custom_shell.hardware_catalog_idx = 1; custom_shell.battery_cells_s = 4; custom_shell.battery_capacity_ah = 4.5f;
    custom_shell.battery_r0_ohm = 0.018f; custom_shell.battery_mass_kg = 0.55f; custom_shell.rotor_rpm = 6200.0f;
    aerolab::LiveEvidenceSummary base_fw, shell_fw;
    aerolab::evaluate_live_physics_and_curves(custom_shell, aerolab::build_cad_scene(custom_shell), base_fw);
    custom_shell.attach_custom_part = true;
    custom_shell.active_part.sketch_kind = aerolab::SketchShapeKind::CustomBodyShell;
    custom_shell.active_part.length_m = 0.16f;
    custom_shell.active_part.width_m = 0.14f;
    custom_shell.active_part.thickness_m = 0.004f;
    custom_shell.active_part.circular_pattern_count = 1;
    aerolab::evaluate_live_physics_and_curves(custom_shell, aerolab::build_cad_scene(custom_shell), shell_fw);
    if (!(shell_fw.cd > base_fw.cd && shell_fw.validation_status == "UNVALIDATED_CUSTOM")) {
        std::cerr << "FAIL shell_fw cd=" << shell_fw.cd << " base_cd=" << base_fw.cd
                  << " fos=" << shell_fw.structural_fos << " mass=" << shell_fw.total_mass_kg
                  << " lift=" << shell_fw.lift_n << " status=" << shell_fw.validation_status
                  << " detail=" << shell_fw.status_detail << "\n";
    }
    LAB_CHECK(shell_fw.cd > base_fw.cd && shell_fw.validation_status == "UNVALIDATED_CUSTOM");
    LAB_CHECK(shell_fw.benchmark_match_pct < 0.0);

    aerolab::AircraftDesignParams duct_quad;
    duct_quad.family = aerolab::VehicleFamily::Multirotor;
    aerolab::LiveEvidenceSummary plain_q, duct_q;
    aerolab::evaluate_live_physics_and_curves(duct_quad, aerolab::build_cad_scene(duct_quad), plain_q);
    duct_quad.attach_custom_part = true;
    duct_quad.active_part.sketch_kind = aerolab::SketchShapeKind::RingDuct;
    aerolab::evaluate_live_physics_and_curves(duct_quad, aerolab::build_cad_scene(duct_quad), duct_q);
    LAB_CHECK(duct_q.thrust_to_weight != plain_q.thrust_to_weight && duct_q.validation_status == "UNVALIDATED_CUSTOM");

    // Verify Exploded View geometry displacement + Rocket/Hypersonic preset + Helicopter VRS fail
    aerolab::AircraftDesignParams exp_q = duct_quad;
    exp_q.attach_custom_part = false;
    exp_q.explode_factor = 1.0f;
    const auto exp_scene = aerolab::build_cad_scene(exp_q);
    LAB_CHECK(exp_scene.wake_lines.size() > 10); // Explosion guides + streamlines

    aerolab::AircraftDesignParams rkt;
    rkt.family = aerolab::VehicleFamily::RocketSpacecraft;
    aerolab::LiveEvidenceSummary rkt_ev;
    aerolab::evaluate_live_physics_and_curves(rkt, aerolab::build_cad_scene(rkt), rkt_ev);
    LAB_CHECK(rkt_ev.rocket_orbit_ok && rkt_ev.validation_status == "DEVELOPMENT" && rkt_ev.rocket_tps_c < 1850.0);
    LAB_CHECK(rkt_ev.rocket_traj_t_s.size() > 5 && rkt_ev.rocket_traj_alt_km.back() > 100.0f);

    // Phase 3/4 deep checks: Saturn V 3-Stage preset, Airliner CRM + cabin hoop stress, X-15 Mach 6.7 burn FAIL
    aerolab::AircraftDesignParams sat;
    sat.family = aerolab::VehicleFamily::RocketSpacecraft;
    sat.rocket_saturn_v_preset = true;
    aerolab::LiveEvidenceSummary sat_ev;
    const auto preset_scene = aerolab::build_cad_scene(sat);
    aerolab::evaluate_live_physics_and_curves(sat, preset_scene, sat_ev);
    LAB_CHECK(preset_scene.assembly_parts.size() == 4);
    double assembly_mass = 0.0;
    for (const auto &part : preset_scene.assembly_parts) assembly_mass += part.mass_kg;
    LAB_CHECK(assembly_mass == 2948000.0 && sat_ev.total_mass_kg == assembly_mass);
    LAB_CHECK(sat_ev.rocket_traj_t_s.back() == 375.0f);
    auto two_stage = sat;
    two_stage.rocket_saturn_v_preset = false;
    LAB_CHECK(aerolab::compute_design_revision_hash(two_stage) != aerolab::compute_design_revision_hash(sat));
    LAB_CHECK(aerolab::build_cad_scene(two_stage).assembly_parts.size() == 3);
    LAB_CHECK(sat_ev.rocket_orbit_ok && sat_ev.rocket_dv_m_s > 11100.0);

    aerolab::AircraftDesignParams air;
    air.family = aerolab::VehicleFamily::Airliner;
    air.altitude_asl_m = 12500.0f;
    air.airspeed_m_s = 250.8f;
    air.wingspan_m = 2.85f;
    air.root_chord_m = 0.56f;
    air.tip_chord_m = 0.15f;
    air.sweep_deg = 35.0f;
    air.wing_tc_ratio = 0.095f;
    air.alpha_deg = 2.5f;
    aerolab::LiveEvidenceSummary air_ev;
    aerolab::evaluate_live_physics_and_curves(air, aerolab::build_cad_scene(air), sat_ev);
    LAB_CHECK(sat_ev.rocket_traj_t_s.empty() && sat_ev.rocket_traj_alt_km.empty() && sat_ev.rocket_traj_q_kpa.empty());
    aerolab::evaluate_live_physics_and_curves(air, aerolab::build_cad_scene(air), air_ev);
    LAB_CHECK(air_ev.validation_status == "DEVELOPMENT" && air_ev.cabin_delta_p_kpa > 45.0 && air_ev.hoop_fos > 1.5);

    aerolab::AircraftDesignParams x15;
    x15.family = aerolab::VehicleFamily::Jet;
    x15.hardware_catalog_idx = 5;
    x15.jet_afterburner = true;
    x15.jet_ramjet = true;
    x15.altitude_asl_m = 31120.0f;
    x15.airspeed_m_s = 2020.0f;
    aerolab::LiveEvidenceSummary x15_ev;
    aerolab::evaluate_live_physics_and_curves(x15, aerolab::build_cad_scene(x15), x15_ev);
    LAB_CHECK(x15_ev.skin_temp_c > 1100.0 && x15_ev.validation_status == "FAIL");

    aerolab::AircraftDesignParams heli_vrs;
    heli_vrs.family = aerolab::VehicleFamily::Helicopter;
    heli_vrs.rotor_rpm = 1450.0f;
    heli_vrs.airspeed_m_s = 1.2f;
    heli_vrs.heli_descent_m_s = -2.1f;
    aerolab::LiveEvidenceSummary hv_ev;
    aerolab::evaluate_live_physics_and_curves(heli_vrs, aerolab::build_cad_scene(heli_vrs), hv_ev);
    LAB_CHECK(hv_ev.heli_vrs && hv_ev.validation_status == "FAIL");

    // Menu requests must use the evaluated assembly, not the generic project mass estimate.
    {
        heli_vrs.main_rotor_diameter_m = 1.5f;
        heli_vrs.heli_descent_m_s = -2.25f;
        hv_ev.total_mass_kg = 3.375;
        auto request = lab::json::parse(ipc.build_rotorcraft_flight_json(heli_vrs, hv_ev, 0.0));
        LAB_CHECK(request && request->find("mass_kg") && request->find("rotor_radius_m"));
        LAB_CHECK(request->find("initial_rpm") && request->find("initial_vertical_speed_m_s"));
        LAB_CHECK(lab::json::serialize_jcs(*request->find("mass_kg")) == "3.375");
        LAB_CHECK(lab::json::serialize_jcs(*request->find("rotor_radius_m")) == "0.75");
        LAB_CHECK(lab::json::serialize_jcs(*request->find("initial_rpm")) == "1450");
        LAB_CHECK(lab::json::serialize_jcs(*request->find("initial_vertical_speed_m_s")) == "-2.25");
        auto tilt = roundtrip_in;
        tilt.oat_c = -3;
        auto flight = hv_ev;
        flight.rotor_thrust_limit_n = 56.5;
        request = lab::json::parse(ipc.build_rotorcraft_flight_json(tilt, flight, 0.375));
        LAB_CHECK(request && request->find("wing_area_m2") && request->find("max_rotor_thrust_n"));
        LAB_CHECK(lab::json::serialize_jcs(*request->find("wing_area_m2")) == "0.375");
        LAB_CHECK(lab::json::serialize_jcs(*request->find("max_rotor_thrust_n")) == "56.5");
        LAB_CHECK(request->find("ambient_temp_c") && lab::json::serialize_jcs(*request->find("ambient_temp_c")) == "-3");
        LAB_CHECK(ipc.build_rotorcraft_flight_json(tilt, flight, 0.0).empty());
        LAB_CHECK(ipc.build_rotorcraft_flight_json(nominal_quad, flight, 0.375).empty());
        flight.total_mass_kg = 0;
        LAB_CHECK(ipc.build_rotorcraft_flight_json(heli_vrs, flight, 0.0).empty());
    }

    LAB_CHECK(ipc.launch_python_command("run-python-session", R"json({"code":"print(7)"})json"));
    while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(15));
    LAB_CHECK(ipc.snapshot_status().last_ok);
    LAB_CHECK(ipc.snapshot_status().summary_line.find("Python output: 7") != std::string::npos);

    // Live Python worker end-to-end check across ALL menu worker commands
    for (const std::string &cmd : {"fixed-wing-sim", "layout-bom", "6dof-fixed-wing", "vtol-transition",
                                   "autorotation-sim", "adverse-weather", "bounded-sweep", "phase1-eval", "phase3-4-eval",
                                   "multiphysics-audit", "hil-probe"}) {
        LAB_CHECK(ipc.launch_python_command(cmd, ipc.build_project_payload_json(nominal_quad)));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(15));
        LAB_CHECK(ipc.snapshot_status().last_ok);
        if (cmd == "adverse-weather") {
            LAB_CHECK(ipc.snapshot_status().summary_line.find("INCONCLUSIVE") != std::string::npos);
        } else if (cmd == "hil-probe") {
            const auto line = ipc.snapshot_status().summary_line;
            LAB_CHECK(line.find("MAVLink codec loopback passed") != std::string::npos);
            LAB_CHECK(line.find("No hardware link verified") != std::string::npos);
        } else if (cmd == "multiphysics-audit") {
            const auto line = ipc.snapshot_status().summary_line;
            LAB_CHECK(line.find("cavitation NOT_APPLICABLE") != std::string::npos);
            LAB_CHECK(line.find("helicopter_highspeed NOT_APPLICABLE") != std::string::npos);
        }
    }
    // Synthetic fixture for the input contract only. Production never supplies measurements.
    const std::string measured = R"({"source_id":"test-fixture","kind":"measured","channel":"z","unit":"m",)"
        R"("frame":"local_right_handed_z_up","time_base":"flight_elapsed_s","tolerance_abs":0.25,)"
        R"("measurement_uncertainty_abs":0.02,"t_s":[0,0.1],"values":[1.5,1.6],"engineering_input_sha256":")"
        + nom_ev.flight_input_sha256 + "\"}";
    const auto cmp = ipc.build_compare_payload_json(nom_ev, nom_ev.flight_input_sha256, measured);
    const auto request = lab::json::parse(cmp);
    LAB_CHECK(request && request->find("source_record") && request->find("frozen_run"));
    const auto *source = request->find("source_record");
    LAB_CHECK(source->find("source_sha256")->get_string() == lab::sha256_hex_str(measured));
    const auto *telemetry = request->find("frozen_run")->find("telemetry");
    LAB_CHECK(telemetry && telemetry->find("t")->as_array()->size() == nom_ev.traj_t_s.size());
    LAB_CHECK(telemetry->find("z")->as_array()->size() == nom_ev.traj_pos_m.size());
    LAB_CHECK(ipc.build_compare_payload_json(nom_ev, "other", measured).empty());
    LAB_CHECK(ipc.build_compare_payload_json(nom_ev, nom_ev.flight_input_sha256, "{}").empty());
    auto altered = nom_ev;
    altered.traj_pos_m.front()[2] += 1.0;
    LAB_CHECK(ipc.build_compare_payload_json(altered, nom_ev.flight_input_sha256, measured).empty());
    LAB_CHECK(ipc.launch_python_command("compare-source", cmp));
    while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
    LAB_CHECK(ipc.snapshot_status().last_ok);
    LAB_CHECK(ipc.snapshot_status().summary_line.find("DEVELOPMENT") != std::string::npos);

    LAB_CHECK(ipc.launch_python_command(
        "export-drawing", ipc.build_drawing_payload_json(nominal_quad, repo / ".local" / "tmp" / "native_exports")));
    while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
    LAB_CHECK(ipc.snapshot_status().last_ok);
    LAB_CHECK(std::filesystem::exists(repo / ".local" / "tmp" / "native_exports" / "wing_drawing.svg"));

    LAB_CHECK(ipc.launch_python_command(
        "build-custom-part", ipc.build_part_payload_json(roundtrip_in, repo / ".local" / "tmp" / "native_exports")));
    while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
    LAB_CHECK(ipc.snapshot_status().last_ok);

    // 8a-ext. Section 2 verification: Blueprint SVG + Assembly XCAF STEP + EWIS Bundle/Nailboard + ECAD IDF/DRC + HLR MBD PMI
    {
        const auto bp_scene = aerolab::build_cad_scene(nominal_quad);
        const auto bp_svg = repo / ".local" / "tmp" / "native_exports" / "test_sec2_blueprint.svg";
        LAB_CHECK(aerolab::export_vehicle_blueprint_svg(nominal_quad, bp_scene, nom_ev, bp_svg.string()));
        std::ifstream bp_ifs(bp_svg);
        const std::string bp_txt((std::istreambuf_iterator<char>(bp_ifs)), std::istreambuf_iterator<char>());
        LAB_CHECK(bp_txt.find("SECTION A-A") != std::string::npos);
        LAB_CHECK(bp_txt.find("REV TABLE:") != std::string::npos);

        const auto sec2_dir = repo / ".local" / "tmp" / "native_exports" / "sec2_e2e";
        std::filesystem::create_directories(sec2_dir);

        aerolab::AircraftDesignParams asm_p = nominal_quad;
        aerolab::init_default_mates_for_params(asm_p);
        const auto assembly_request = ipc.build_assembly_step_payload_json(asm_p, sec2_dir);
        LAB_CHECK(assembly_request.find("Mate bounding boxes - ") != std::string::npos);
        LAB_CHECK(ipc.launch_python_command("assembly-step", assembly_request));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        LAB_CHECK(ipc.snapshot_status().last_ok);
        LAB_CHECK(std::filesystem::exists(sec2_dir / "assembly_envelopes.step"));

        LAB_CHECK(ipc.launch_python_command("ewis-harness", ipc.build_ewis_payload_json(asm_p, nom_ev, sec2_dir / "ewis")));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        LAB_CHECK(ipc.snapshot_status().last_ok);
        LAB_CHECK(std::filesystem::exists(sec2_dir / "ewis" / "ewis_nailboard.svg"));
        LAB_CHECK(std::filesystem::exists(sec2_dir / "ewis" / "ewis_nailboard.dxf"));
        LAB_CHECK(std::filesystem::exists(sec2_dir / "ewis" / "ewis_bundle.step"));

        LAB_CHECK(ipc.launch_python_command("ecad-mcad", ipc.build_example_ecad_payload_json(sec2_dir / "ecad")));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        LAB_CHECK(ipc.snapshot_status().last_ok);

        LAB_CHECK(std::filesystem::exists(sec2_dir / "ecad" / "example_fc.step"));
        LAB_CHECK(std::filesystem::exists(sec2_dir / "ecad" / "example_fc.emn"));
        LAB_CHECK(std::filesystem::exists(sec2_dir / "ecad" / "example_fc.emp"));

        const auto example = ipc.build_example_drawing_mbd_payload_json(sec2_dir / "dwg");
        LAB_CHECK(example.find("Example drilled block") != std::string::npos);
        LAB_CHECK(example.find("bom_items") == std::string::npos);
        LAB_CHECK(ipc.launch_python_command("drawing-mbd", example));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        LAB_CHECK(ipc.snapshot_status().last_ok);
        LAB_CHECK(std::filesystem::exists(sec2_dir / "dwg" / "engineering_drawing.svg"));
        LAB_CHECK(std::filesystem::exists(sec2_dir / "dwg" / "engineering_drawing.dxf"));
        LAB_CHECK(std::filesystem::exists(sec2_dir / "dwg" / "engineering_drawing_mbd_pmi.json"));

        // Section 3 verification: Composites CLT/Draping DXF + 5-Axis CAM Toolpath
        LAB_CHECK(ipc.launch_python_command(
            "composites-layup", "{\"Nx_n_m\": 55000.0, \"export_dir\": \"" + (sec2_dir / "ply_kit").generic_string() + "\"}"));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        LAB_CHECK(ipc.snapshot_status().last_ok);
        LAB_CHECK(std::filesystem::exists(sec2_dir / "ply_kit" / "nested_ply_flat_patterns.dxf"));

        LAB_CHECK(ipc.launch_python_command(
            "cam-toolpath", "{\"strategy\": \"five_axis_swarf_ac\", \"output_path\": \"" + (sec2_dir / "cam_5ax.nc").generic_string() + "\"}"));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        LAB_CHECK(ipc.snapshot_status().last_ok);
        LAB_CHECK(std::filesystem::exists(sec2_dir / "cam_5ax.nc"));

        // Section 4 verification: 3D VLM + Trim, Iterative MTOW Sizing, 2D Riemann CFD + OpenFOAM/SU2 export
        LAB_CHECK(ipc.launch_python_command(
            "aero-vlm-trim", "{\"wingspan_m\": 2.2, \"airspeed_m_s\": 28.0, \"mass_kg\": 4.2}"));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        LAB_CHECK(ipc.snapshot_status().last_ok);

        LAB_CHECK(ipc.launch_python_command(
            "conceptual-sizing", "{\"propulsion_type\": \"electric\", \"payload_mass_kg\": 2.5, \"cruise_range_km\": 55.0}"));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        LAB_CHECK(ipc.snapshot_status().last_ok);

        LAB_CHECK(ipc.launch_python_command(
            "high-fidelity-cfd", "{\"mach\": 0.72, \"export_dir\": \"" + (sec2_dir / "cfd_cases").generic_string() + "\"}"));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        LAB_CHECK(ipc.snapshot_status().last_ok);
        LAB_CHECK(std::filesystem::exists(sec2_dir / "cfd_cases" / "openfoam" / "system" / "snappyHexMeshDict"));
        LAB_CHECK(std::filesystem::exists(sec2_dir / "cfd_cases" / "openfoam" / "constant" / "turbulenceProperties"));
        LAB_CHECK(std::filesystem::exists(sec2_dir / "cfd_cases" / "su2" / "aerolab_rans.cfg"));
        LAB_CHECK(std::filesystem::exists(sec2_dir / "cfd_cases" / "su2" / "domain.su2"));

        // Section 5 verification: Wing-Box Shell/Beam FEM, Modal/Buckling/p-k Flutter, Two-Way FSI + NASTRAN/CalculiX
        LAB_CHECK(ipc.launch_python_command(
            "wingbox-fea", "{\"wingspan_m\": 2.4, \"mass_kg\": 14.0, \"load_factor_n\": 3.8}"));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        LAB_CHECK(ipc.snapshot_status().last_ok);

        LAB_CHECK(ipc.launch_python_command(
            "modal-buckling-flutter", "{\"wingspan_m\": 2.4, \"airspeed_m_s\": 42.0}"));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        LAB_CHECK(ipc.snapshot_status().last_ok);

        LAB_CHECK(ipc.launch_python_command(
            "two-way-fsi", "{\"wingspan_m\": 2.4, \"airspeed_m_s\": 42.0, \"export_dir\": \"" + (sec2_dir / "wingbox_decks").generic_string() + "\"}"));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        LAB_CHECK(ipc.snapshot_status().last_ok);
        LAB_CHECK(std::filesystem::exists(sec2_dir / "wingbox_decks" / "wingbox_nastran.bdf"));
        LAB_CHECK(std::filesystem::exists(sec2_dir / "wingbox_decks" / "wingbox_shell_s4.inp"));

        // Section 6 verification: 6-DoF Trim+LQR, TECS+L1+Dryden Closed-Loop GNC, 15-State ES-EKF + MAVLink HIL Co-Sim
        LAB_CHECK(ipc.launch_python_command(
            "gnc-trim-lqr", "{\"wingspan_m\": 2.0, \"airspeed_m_s\": 22.0, \"mass_kg\": 3.5}"));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        LAB_CHECK(ipc.snapshot_status().last_ok);

        LAB_CHECK(ipc.launch_python_command(
            "gnc-tecs-l1-sim", "{\"target_airspeed_m_s\": 22.0, \"target_altitude_m\": 125.0, \"duration_s\": 6.0}"));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        LAB_CHECK(ipc.snapshot_status().last_ok);

        LAB_CHECK(ipc.launch_python_command(
            "gnc-hil-cosim", "{\"firmware_kind\": \"px4\", \"duration_s\": 2.0}"));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        LAB_CHECK(ipc.snapshot_status().last_ok);

        // Section 7 verification: PDM/PLM Vault ECO + BOM Rollup & Physical V&V Dossier
        LAB_CHECK(ipc.launch_python_command(
            "plm-vault-eco", "{\"wingspan_m\": 2.1, \"vault_dir\": \"" + (sec2_dir / "plm_vault").generic_string() + "\"}"));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        LAB_CHECK(ipc.snapshot_status().last_ok);
        LAB_CHECK(std::filesystem::exists(sec2_dir / "plm_vault" / "plm_vault.json"));

        LAB_CHECK(ipc.launch_python_command(
            "physical-vv-dossier", "{\"channel\": \"airspeed_m_s\", \"out_dir\": \"" + (sec2_dir / "physical_vv").generic_string() + "\"}"));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        LAB_CHECK(ipc.snapshot_status().last_ok);
        LAB_CHECK(std::filesystem::exists(sec2_dir / "physical_vv" / "physical_vv_dossier.json"));
        LAB_CHECK(std::filesystem::exists(sec2_dir / "physical_vv" / "physical_vv_dossier.md"));

        // Section 8 (X-65 Active Flow Control, Universal Inventor, Sheet-Metal Flat Unfold)
        LAB_CHECK(ipc.launch_python_command(
            "afc-x65-solve", "{\"airspeed_m_s\": 145.0, \"n_slots\": 14, \"bleed_mass_flow_kg_s\": 0.65}"));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        LAB_CHECK(ipc.snapshot_status().last_ok);

        LAB_CHECK(ipc.launch_python_command(
            "invent-vehicle-sim", "{\"preset\": \"x65_flapless_crane\", \"duration_s\": 1.5}"));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        LAB_CHECK(ipc.snapshot_status().last_ok);

        LAB_CHECK(ipc.launch_python_command(
            "sheet-flat-pattern", "{\"k_factor\": 0.44, \"output_dxf\": \"" + (sec2_dir / "sheet_flat.dxf").generic_string() + "\"}"));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        LAB_CHECK(ipc.snapshot_status().last_ok);
        LAB_CHECK(std::filesystem::exists(sec2_dir / "sheet_flat.dxf"));
    }

    // 8b. Freeform 2D C++ Constraint Solver, 3D Face Picker, and Live Open CASCADE B-Rep Feature Stack
    {
        aerolab::AircraftDesignParams ff_p;
        ff_p.family = aerolab::VehicleFamily::CustomPart;
        aerolab::init_default_freeform_sketch(ff_p.active_part);
        LAB_CHECK(ff_p.active_part.freeform_sketch.converged);
        LAB_CHECK(ff_p.active_part.freeform_sketch.dof == 0);

        aerolab::FreeformCadFeature f_cut;
        f_cut.op = aerolab::FreeformOpKind::ExtrudeCut;
        f_cut.depth_m = 0.025f;
        f_cut.sketch.workplane.preset = "FACE";
        f_cut.sketch.workplane.picked_face_id = 0;
        f_cut.sketch.entities = {{"cut0", aerolab::FreeformEntityKind::Circle, false, true, 0.0f, 0.0f, 0.0f, 0.0f, 0.012f}};
        ff_p.active_part.freeform_features.push_back(f_cut);

        aerolab::FreeformCadFeature f_fillet;
        f_fillet.op = aerolab::FreeformOpKind::Fillet;
        f_fillet.radius_m = 0.0015f;
        f_fillet.target_indices = {0, 1};
        ff_p.active_part.freeform_features.push_back(f_fillet);

        const auto preview_scene = aerolab::build_cad_scene(ff_p);
        LAB_CHECK(!preview_scene.indices.empty());

        aerolab::CameraOrbitState ff_cam;
        ff_cam.distance_m = 0.45f;
        ff_cam.target_m = {0.0f, 0.0f, 0.02f};
        const auto pick_res = aerolab::pick_face_under_cursor(
            preview_scene, aerolab::FreeformBrepCache{}, ff_cam, aerolab::ViewportLayout::Single3D, 960, 640, 480.0f, 320.0f);
        LAB_CHECK(pick_res.hit);

        const auto mesh_out = repo / ".local" / "tmp" / "native_exports" / "test_occt_mesh.json";
        const std::string ff_payload = aerolab::build_freeform_cad_payload_json(
            ff_p.active_part, mesh_out, repo / ".local" / "tmp" / "native_exports",
            aerolab::compute_design_revision_hash(ff_p));
        LAB_CHECK(ipc.launch_python_command("freeform-cad", ff_payload));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        LAB_CHECK(ipc.snapshot_status().last_ok);

        aerolab::FreeformBrepCache brep_cache;
        LAB_CHECK(aerolab::load_occt_mesh_json(mesh_out, brep_cache));
        LAB_CHECK(brep_cache.has_occt_mesh && brep_cache.occt_exact_brep);
        LAB_CHECK(brep_cache.faces.size() > 6 && brep_cache.volume_m3 > 1e-6);

        ff_p.active_part.picked_face_id = 0;
        const auto occt_scene = aerolab::build_cad_scene(ff_p, -1, &brep_cache);
        LAB_CHECK(occt_scene.indices.size() == brep_cache.indices.size());
        LAB_CHECK(occt_scene.custom_part_mass_kg > 0.01);

        // Pick an exact OCCT B-rep face on the rendered solid & verify persistent topological ID
        const auto occt_pick = aerolab::pick_face_under_cursor(
            occt_scene, brep_cache, ff_cam, aerolab::ViewportLayout::Single3D, 960, 640, 480.0f, 320.0f);
        LAB_CHECK(occt_pick.hit && occt_pick.face_id >= 0);
        LAB_CHECK(!occt_pick.workplane.face_topo_id.empty());

        // Verify analytical constraint additions + Slot/Polygon/SheetMetal/Subdiv JSON roundtrip in C++
        aerolab::CustomPartParams adv_part;
        adv_part.freeform_mode = true;
        adv_part.sketch_kind = aerolab::SketchShapeKind::FreeformBrep;
        adv_part.active_workplane = occt_pick.workplane;
        aerolab::FreeformSketchEntity slot_e;
        slot_e.id = "sl0"; slot_e.kind = aerolab::FreeformEntityKind::Slot;
        slot_e.x0 = 0.0f; slot_e.y0 = 0.0f; slot_e.x1 = 0.06f; slot_e.width_m = 0.018f;
        aerolab::FreeformSketchEntity poly_e;
        poly_e.id = "pg0"; poly_e.kind = aerolab::FreeformEntityKind::Polygon;
        poly_e.x0 = 0.02f; poly_e.y0 = 0.01f; poly_e.radius = 0.012f; poly_e.sides = 6;
        aerolab::FreeformSketchEntity ln_a{"la", aerolab::FreeformEntityKind::Line, false, true, 0.0f, 0.0f, 0.05f, 0.01f};
        aerolab::FreeformSketchEntity ln_b{"lb", aerolab::FreeformEntityKind::Line, false, true, 0.0f, 0.0f, 0.03f, 0.04f};
        adv_part.freeform_sketch.entities = {slot_e, poly_e, ln_a, ln_b};
        aerolab::FreeformSketchConstraint c_fx{aerolab::FreeformConstraintKind::Fixed, "la", "", 0, 0, 0.0f, 0.0f, 0.0f};
        aerolab::FreeformSketchConstraint c_hz{aerolab::FreeformConstraintKind::Horizontal, "la", "", 0, 0, 0.0f, 0.0f, 0.0f};
        aerolab::FreeformSketchConstraint c_ang{aerolab::FreeformConstraintKind::Angle, "la", "lb", 0, 0, 45.0f, 0.0f, 0.0f};
        aerolab::FreeformSketchConstraint c_con{aerolab::FreeformConstraintKind::Concentric, "sl0", "pg0", 0, 0, 0.0f, 0.0f, 0.0f};
        adv_part.freeform_sketch.constraints = {c_fx, c_hz, c_ang, c_con};
        LAB_CHECK(aerolab::solve_sketch_constraints_cpp(adv_part.freeform_sketch));
        LAB_CHECK(adv_part.freeform_sketch.max_residual < 1e-4);

        aerolab::FreeformCadFeature f_sm;
        f_sm.op = aerolab::FreeformOpKind::SheetMetalFlange;
        f_sm.k_factor = 0.42f;
        f_sm.flange_length_m = 0.030f;
        f_sm.sketch.workplane = occt_pick.workplane;
        aerolab::FreeformCadFeature f_mir;
        f_mir.op = aerolab::FreeformOpKind::MirrorSolid;
        f_mir.mirror_plane = "XZ";
        adv_part.freeform_features = {f_sm, f_mir};

        const std::string adv_ser = aerolab::serialize_freeform_part_json(adv_part);
        aerolab::CustomPartParams adv_rt;
        LAB_CHECK(aerolab::deserialize_freeform_part_json(adv_ser, adv_rt));
        LAB_CHECK(adv_rt.active_workplane.face_topo_id == occt_pick.workplane.face_topo_id);
        LAB_CHECK(adv_rt.freeform_sketch.entities.size() == 4);
        LAB_CHECK(adv_rt.freeform_sketch.entities[0].kind == aerolab::FreeformEntityKind::Slot);
        LAB_CHECK(adv_rt.freeform_sketch.entities[1].kind == aerolab::FreeformEntityKind::Polygon);
        LAB_CHECK(adv_rt.freeform_sketch.entities[1].sides == 6);
        LAB_CHECK(adv_rt.freeform_features.size() == 2);
        LAB_CHECK(adv_rt.freeform_features[0].op == aerolab::FreeformOpKind::SheetMetalFlange);
        LAB_CHECK(std::abs(adv_rt.freeform_features[0].k_factor - 0.42f) < 1e-4f);
        LAB_CHECK(adv_rt.freeform_features[1].op == aerolab::FreeformOpKind::MirrorSolid);
        LAB_CHECK(adv_rt.freeform_features[1].mirror_plane == "XZ");

        // Attach the OCCT freeform solid onto Multirotor & confirm physics coupling
        aerolab::AircraftDesignParams q_ff = nominal_quad;
        q_ff.attach_custom_part = true;
        q_ff.active_part = ff_p.active_part;
        aerolab::LiveEvidenceSummary q_ff_ev;
        aerolab::evaluate_live_physics_and_curves(q_ff, aerolab::build_cad_scene(q_ff, -1, &brep_cache), q_ff_ev);
        LAB_CHECK(q_ff_ev.validation_status == "UNVALIDATED_CUSTOM");
        LAB_CHECK(q_ff_ev.total_mass_kg > nom_ev.total_mass_kg);

        // Lossless Save/Load JSON roundtrip for Freeform Sketch + Features
        ff_p.active_part.freeform_sketch.constraints.push_back(
            {aerolab::FreeformConstraintKind::Distance, "r0", "r2", 0, 0, 0.044f, 0.0f, 0.0f});
        const std::string saved_json = ipc.build_project_payload_json(ff_p);
        aerolab::AircraftDesignParams loaded_p;
        LAB_CHECK(aerolab::WorkerIPC::load_project_payload_json(saved_json, loaded_p));
        LAB_CHECK(loaded_p.active_part.freeform_mode);
        LAB_CHECK(loaded_p.active_part.sketch_kind == aerolab::SketchShapeKind::FreeformBrep);
        LAB_CHECK(loaded_p.active_part.freeform_features.size() == 3);
        LAB_CHECK(loaded_p.active_part.freeform_features[1].op == aerolab::FreeformOpKind::ExtrudeCut);
        LAB_CHECK(!loaded_p.active_part.freeform_features[1].sketch.entities.empty());
        LAB_CHECK(loaded_p.active_part.freeform_sketch.constraints.back().kind == aerolab::FreeformConstraintKind::Distance);
    }

    // 8c. Embedded 3D Surface/Volume Mesher & Panel FVM + Sparse C3D8 FEM Solver Loop
    {
        aerolab::AircraftDesignParams cfd_p;
        cfd_p.family = aerolab::VehicleFamily::FixedWing;
        cfd_p.airspeed_m_s = 28.0f;
        cfd_p.alpha_deg = 6.0f;
        const auto cfd_scene0 = aerolab::build_cad_scene(cfd_p);
        aerolab::LiveEvidenceSummary cfd_ev0;
        aerolab::evaluate_live_physics_and_curves(cfd_p, cfd_scene0, cfd_ev0);

        const auto field_out = repo / ".local" / "tmp" / "native_exports" / "test_cfd_fea_field.json";
        const std::string cfd_payload = aerolab::build_embedded_cfd_fea_payload_json(
            cfd_p, cfd_scene0, cfd_ev0, field_out, repo / ".local" / "tmp" / "native_exports" / "test_cfd_fea_deck");
        LAB_CHECK(ipc.launch_python_command("embedded-cfd-fea", cfd_payload));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        LAB_CHECK(ipc.snapshot_status().last_ok);

        aerolab::EmbeddedCfdFeaCache cfd_cache;
        LAB_CHECK(aerolab::load_embedded_cfd_fea_json(field_out, cfd_cache));
        LAB_CHECK(cfd_cache.has_field);
        LAB_CHECK(cfd_cache.n_fluid_cells > 1000);
        LAB_CHECK(cfd_cache.n_solid_elems > 10);
        LAB_CHECK(cfd_cache.panel_cp.size() == cfd_scene0.indices.size() / 3);
        LAB_CHECK(cfd_cache.panel_vm_mpa.size() == cfd_scene0.indices.size() / 3);
        LAB_CHECK(cfd_cache.streamlines_3d.size() == 9);
        LAB_CHECK(cfd_cache.computational_mesh_sha256.size() == 64);
        LAB_CHECK(cfd_cache.boundary_conditions_sha256.size() == 64);
        LAB_CHECK(cfd_cache.peak_vm_mpa > 0.0);

        const auto cp_scene = aerolab::build_cad_scene(cfd_p, -1, nullptr, &cfd_cache, aerolab::ShadingMode::SurfaceCp);
        const auto vm_scene = aerolab::build_cad_scene(cfd_p, -1, nullptr, &cfd_cache, aerolab::ShadingMode::StressVonMises);
        LAB_CHECK(cp_scene.wake_lines.size() > cfd_scene0.wake_lines.size());
        bool any_field_diff = false;
        for (std::size_t vi = 0; vi < cp_scene.vertices.size() && vi < vm_scene.vertices.size(); ++vi) {
            if (std::abs(cp_scene.vertices[vi].cp - vm_scene.vertices[vi].cp) > 1e-4f) {
                any_field_diff = true;
                break;
            }
        }
        LAB_CHECK(any_field_diff);

        aerolab::LiveEvidenceSummary cfd_ev1;
        aerolab::evaluate_live_physics_and_curves(cfd_p, vm_scene, cfd_ev1, &cfd_cache);
        LAB_CHECK(cfd_ev1.cfd_fea_solved);
        LAB_CHECK(cfd_ev1.cfd_fluid_cells == cfd_cache.n_fluid_cells);
        LAB_CHECK(cfd_ev1.fem_solid_elems == cfd_cache.n_solid_elems);
        LAB_CHECK(cfd_ev1.fem_peak_vm_mpa > 0.0);
    }

    // 8d. Expanded Standard Part & Propulsion Library + Multi-Body Mechanical Mates End-to-End Integration
    {
        LAB_CHECK(lab::standard_library_catalog().size() >= 75);
        aerolab::AircraftDesignParams lm_p = nominal_quad;
        lm_p.family = aerolab::VehicleFamily::VTOL;
        aerolab::init_default_mates_for_params(lm_p);
        LAB_CHECK(lm_p.mate_bodies.size() >= 5 && lm_p.mechanical_mates.size() >= 4);

        const auto *brg = lab::find_standard_part_by_id("bearing_608zz");
        const auto *mtr = lab::find_standard_part_by_id("motor_mn501s_kv300");
        const auto *bat = lab::find_standard_part_by_id("bat_6s_16000_lipo");
        LAB_CHECK(brg && mtr && bat);

        std::string tmp_banner;
        aerolab::apply_library_item_to_params(*bat, lm_p, tmp_banner);
        LAB_CHECK(std::abs(lm_p.battery_capacity_ah - 16.0f) < 1e-4f);

        const auto base_scene = aerolab::build_cad_scene(lm_p);
        aerolab::insert_library_item_into_scene(*brg, lm_p, {0.10f, 0.25f, 0.04f}, "nacelle_l");
        aerolab::insert_library_item_into_scene(*mtr, lm_p, {0.10f, -0.25f, 0.04f}, "nacelle_r");
        lm_p.show_mate_gizmos = true;
        lm_p.mechanical_mates[0].drive_value = 45.0; // Tilt 45 deg
        const auto m_scene = aerolab::build_cad_scene(lm_p);
        LAB_CHECK(m_scene.indices.size() > base_scene.indices.size());
        LAB_CHECK(m_scene.wake_lines.size() > base_scene.wake_lines.size());
        LAB_CHECK(m_scene.latest_mates_solution.valid && !m_scene.latest_mates_solution.any_limit_violated);

        aerolab::LiveEvidenceSummary lm_ev;
        aerolab::evaluate_live_physics_and_curves(lm_p, m_scene, lm_ev);
        LAB_CHECK(lm_ev.library_parts_count == 2);
        LAB_CHECK(lm_ev.library_parts_mass_kg > 0.15);
        LAB_CHECK(lm_ev.mates_active_count >= 6);
        LAB_CHECK(lm_ev.validation_status == "UNVALIDATED_CUSTOM");

        // Verify limit violation detection when stop range [0..95] is exceeded
        lm_p.mechanical_mates[0].drive_value = 135.0;
        const auto bad_m_scene = aerolab::build_cad_scene(lm_p);
        LAB_CHECK(bad_m_scene.latest_mates_solution.any_limit_violated);

        // Lossless JSON Save/Load roundtrip of Inserted Library Parts & Mechanical Mates
        const std::string saved_lm = ipc.build_project_payload_json(lm_p);
        aerolab::AircraftDesignParams loaded_lm;
        LAB_CHECK(aerolab::WorkerIPC::load_project_payload_json(saved_lm, loaded_lm));
        LAB_CHECK(loaded_lm.inserted_parts.size() == 2);
        LAB_CHECK(loaded_lm.inserted_parts[0].catalog_id == "bearing_608zz");
        LAB_CHECK(loaded_lm.mechanical_mates.size() == lm_p.mechanical_mates.size());
        LAB_CHECK(loaded_lm.show_mate_gizmos);
    }

    // 9. PNG uncompressed stored-deflate encoder smoke check
    const auto tmp_png = std::filesystem::temp_directory_path() / "aerolab_native_test.png";
    std::vector<std::uint8_t> rgba(4 * 4 * 4, 200);
    LAB_CHECK(aerolab::write_png_rgba(tmp_png.string(), 4, 4, rgba));
    LAB_CHECK(std::filesystem::file_size(tmp_png) > 50);
    std::filesystem::remove(tmp_png);

    // 10. Experimental 1..32 rotor inventor configurations (1 coaxial/monocopter, 2 bicopter, 10 decacopter, 16 heavy eVTOL)
    for (int r_cnt : {1, 2, 10, 16}) {
        aerolab::AircraftDesignParams rp;
        rp.family = aerolab::VehicleFamily::Multirotor;
        rp.rotor_count = r_cnt;
        rp.arm_length_m = (r_cnt >= 16) ? 0.85f : (r_cnt >= 10 ? 0.65f : 0.34f);
        rp.prop_diameter_m = (r_cnt == 1) ? 0.62f : (r_cnt == 2 ? 0.48f : (r_cnt >= 16 ? 0.24f : 0.32f));
        rp.rotor_rpm = (r_cnt == 1) ? 5800.0f : (r_cnt == 2 ? 6400.0f : (r_cnt >= 16 ? 7000.0f : 5600.0f));
        rp.wire_awg = 10;
        rp.screw_size_idx = 4;
        if (r_cnt <= 2) {
            rp.frame_mass_kg = 0.45f;
            rp.battery_mass_kg = 0.35f;
            rp.payload_mass_kg = 0.15f;
        }
        const auto r_scene = aerolab::build_cad_scene(rp);
        LAB_CHECK(!r_scene.vertices.empty());
        LAB_CHECK(r_scene.assembly_parts.size() >= static_cast<std::size_t>(3 + r_cnt));
        aerolab::LiveEvidenceSummary r_ev;
        aerolab::evaluate_live_physics_and_curves(rp, r_scene, r_ev);
        if (r_ev.validation_status == "FAIL") {
            std::cerr << "ROTOR TEST FAIL r=" << r_cnt << " detail=" << r_ev.status_detail << "\n";
        }
        LAB_CHECK(r_ev.total_mass_kg > 0.5);
        LAB_CHECK(r_ev.clearance_ok);
        LAB_CHECK(r_ev.thrust_to_weight > 1.15);
        ipc.run_cpp_rk4_multirotor(rp, r_ev);
        if (!(r_ev.has_trajectory && r_ev.traj_t_s.size() >= 10)) {
            std::cerr << "ROTOR RK4 FAIL r=" << r_cnt << " msg=" << ipc.snapshot_status().summary_line << "\n";
        }
        LAB_CHECK(r_ev.has_trajectory && r_ev.traj_t_s.size() >= 10);
    }

    // 11. Tiny nano-drone (45 mm arm) vs huge 18 m scale aircraft + 200-trial Monte Carlo Success Rate monotonicity
    {
        aerolab::AircraftDesignParams tiny;
        tiny.family = aerolab::VehicleFamily::Multirotor;
        tiny.rotor_count = 4;
        tiny.arm_length_m = 0.045f;
        tiny.prop_diameter_m = 0.055f;
        tiny.rotor_rpm = 18000.0f;
        tiny.frame_mass_kg = 0.015f;
        tiny.motor_mass_kg = 0.004f;
        tiny.battery_mass_kg = 0.012f;
        tiny.payload_mass_kg = 0.003f;
        tiny.battery_cells_s = 1;
        tiny.battery_capacity_ah = 0.5f;
        const auto tiny_scene = aerolab::build_cad_scene(tiny);
        aerolab::LiveEvidenceSummary tiny_ev;
        aerolab::evaluate_live_physics_and_curves(tiny, tiny_scene, tiny_ev);
        LAB_CHECK(!tiny_scene.vertices.empty() && tiny_ev.total_mass_kg < 0.10);

        aerolab::AircraftDesignParams giant;
        giant.family = aerolab::VehicleFamily::FixedWing;
        giant.wingspan_m = 18.0f;
        giant.root_chord_m = 2.4f;
        giant.tip_chord_m = 0.9f;
        giant.fuselage_length_m = 8.5f;
        giant.frame_mass_kg = 280.0f;
        giant.payload_mass_kg = 60.0f;
        giant.airspeed_m_s = 55.0f;
        const auto giant_scene = aerolab::build_cad_scene(giant);
        aerolab::LiveEvidenceSummary giant_ev;
        aerolab::evaluate_live_physics_and_curves(giant, giant_scene, giant_ev);
        LAB_CHECK(!giant_scene.vertices.empty() && giant_ev.total_mass_kg > 200.0);

        aerolab::AircraftDesignParams mc_calm = nominal_quad;
        mc_calm.attach_custom_part = true; // Custom invented craft
        mc_calm.wind_x_m_s = 1.0f;
        mc_calm.turbulence_pct = 5.0f;
        mc_calm.mfg_tolerance_pct = 2.0f;
        const auto mc_scene = aerolab::build_cad_scene(mc_calm);
        aerolab::LiveEvidenceSummary calm_ev;
        aerolab::evaluate_live_physics_and_curves(mc_calm, mc_scene, calm_ev);
        LAB_CHECK(calm_ev.validation_status == "UNVALIDATED_CUSTOM");
        LAB_CHECK(calm_ev.monte_carlo_trials == 200);
        LAB_CHECK(calm_ev.monte_carlo_passed >= 180 && calm_ev.predicted_readiness_pct >= 85.0);

        aerolab::AircraftDesignParams mc_gusty = mc_calm;
        mc_gusty.wind_x_m_s = 16.0f;
        mc_gusty.turbulence_pct = 45.0f;
        mc_gusty.mfg_tolerance_pct = 12.0f;
        aerolab::LiveEvidenceSummary gusty_ev;
        aerolab::evaluate_live_physics_and_curves(mc_gusty, mc_scene, gusty_ev);
        LAB_CHECK(gusty_ev.monte_carlo_passed < calm_ev.monte_carlo_passed);
        LAB_CHECK(gusty_ev.predicted_readiness_pct < calm_ev.predicted_readiness_pct);

        // 12. Modal natural frequency, +/-2% sensitivity drivers, bench calibration UQ tightening & 2D GD&T SVG blueprint
        LAB_CHECK(calm_ev.modal_f1_hz > 20.0 && calm_ev.rotor_1p_hz > 10.0);
        LAB_CHECK(calm_ev.sens_mass_pct >= 2.0 && calm_ev.sens_prop_pct > 0.5 && calm_ev.sens_batt_r0_pct > 0.1);

        aerolab::AircraftDesignParams bench = nominal_quad;
        bench.mfg_tolerance_pct = 12.0f;
        bench.wind_x_m_s = 10.0f;
        bench.turbulence_pct = 25.0f;
        const auto bench_scene = aerolab::build_cad_scene(bench);
        aerolab::LiveEvidenceSummary uncal_ev, cal_ev;
        aerolab::evaluate_live_physics_and_curves(bench, bench_scene, uncal_ev);
        bench.use_bench_calibration = true;
        bench.cal_measured_mass_kg = 2.95f;
        bench.cal_measured_max_thrust_n = 74.0f;
        bench.cal_measured_r0_ohm = 0.022f;
        aerolab::evaluate_live_physics_and_curves(bench, bench_scene, cal_ev);
        LAB_CHECK(cal_ev.bench_calibrated);
        LAB_CHECK(std::abs(cal_ev.total_mass_kg - 2.95) < 1e-4);
        LAB_CHECK(cal_ev.ext_alt_prop.valid && uncal_ev.ext_alt_prop.valid);
        LAB_CHECK(std::abs(cal_ev.ext_alt_prop.thrust_n -
                           std::min(74.0, uncal_ev.ext_alt_prop.thrust_n)) < 1e-8);

        // A thrust-only declaration must not reduce the battery resistance margin.
        aerolab::AircraftDesignParams electrical = nominal_quad;
        electrical.mfg_tolerance_pct = 12.0f;
        electrical.battery_r0_ohm = 0.022f;
        electrical.wind_x_m_s = electrical.wind_y_m_s = 0.0f;
        const auto electrical_scene = aerolab::build_cad_scene(electrical);
        aerolab::LiveEvidenceSummary baseline, thrust_only, resistance_only;
        aerolab::evaluate_live_physics_and_curves(electrical, electrical_scene, baseline);
        electrical.use_bench_calibration = true;
        electrical.cal_measured_max_thrust_n = 89.0f;
        aerolab::evaluate_live_physics_and_curves(electrical, electrical_scene, thrust_only);
        LAB_CHECK(std::abs(thrust_only.hover_or_cruise_current_a - baseline.hover_or_cruise_current_a) < 1e-12);
        LAB_CHECK(std::abs(thrust_only.loaded_bus_voltage_v - baseline.loaded_bus_voltage_v) < 1e-12);
        electrical.cal_measured_max_thrust_n = 0.0f;
        electrical.cal_measured_r0_ohm = electrical.battery_r0_ohm;
        aerolab::evaluate_live_physics_and_curves(electrical, electrical_scene, resistance_only);
        LAB_CHECK(resistance_only.loaded_bus_voltage_v > baseline.loaded_bus_voltage_v);
        LAB_CHECK(resistance_only.hover_or_cruise_current_a < baseline.hover_or_cruise_current_a);

        const auto bp_svg = std::filesystem::temp_directory_path() / "aerolab_blueprint_test.svg";
        LAB_CHECK(aerolab::export_vehicle_blueprint_svg(bench, bench_scene, cal_ev, bp_svg.string()));
        LAB_CHECK(std::filesystem::file_size(bp_svg) > 800);
        std::filesystem::remove(bp_svg);

        // 13. Phase 2 HumanScale failure gates (BRS undersize & bio-human hover refusal) + JSON save/load roundtrip
        aerolab::AircraftDesignParams hs_ok;
        hs_ok.family = aerolab::VehicleFamily::HumanScale;
        hs_ok.human_scale_mode = 0; hs_ok.pilot_mass_kg = 60.0f; hs_ok.frame_mass_kg = 82.0f;
        hs_ok.battery_mass_kg = 48.0f; hs_ok.payload_mass_kg = 12.0f; hs_ok.motor_mass_kg = 1.80f;
        hs_ok.rotor_count = 8; hs_ok.arm_length_m = 1.45f; hs_ok.prop_diameter_m = 1.05f;
        hs_ok.rotor_rpm = 3050.0f; hs_ok.battery_cells_s = 14; hs_ok.battery_capacity_ah = 45.0f;
        hs_ok.brs_canopy_area_m2 = 105.0f; hs_ok.brs_deploy_alt_m = 80.0f; hs_ok.seat_stroke_m = 0.28f;
        hs_ok.airspeed_m_s = 12.0f;
        aerolab::LiveEvidenceSummary hs_ok_ev;
        const auto hs_scene = aerolab::build_cad_scene(hs_ok);
        aerolab::evaluate_live_physics_and_curves(hs_ok, hs_scene, hs_ok_ev);
        LAB_CHECK(hs_ok_ev.validation_status == "DEVELOPMENT");
        LAB_CHECK(hs_ok_ev.human_n1_ok && hs_ok_ev.human_brs_ok && hs_ok_ev.human_eiband_ok);
        LAB_CHECK(hs_ok_ev.human_n1_tw >= 1.08 && hs_ok_ev.human_brs_sink_m_s <= 6.5 && hs_ok_ev.human_seat_gz <= 15.0);

        aerolab::AircraftDesignParams hs_bad_brs = hs_ok;
        hs_bad_brs.brs_canopy_area_m2 = 22.0f;
        aerolab::LiveEvidenceSummary hs_bad_brs_ev;
        aerolab::evaluate_live_physics_and_curves(hs_bad_brs, hs_scene, hs_bad_brs_ev);
        LAB_CHECK(hs_bad_brs_ev.validation_status == "FAIL" && !hs_bad_brs_ev.human_brs_ok);

        aerolab::AircraftDesignParams hs_bio = hs_ok;
        hs_bio.human_scale_mode = 2; // Biological human flapping-hover refusal
        aerolab::LiveEvidenceSummary hs_bio_ev;
        const auto hs_bio_scene = aerolab::build_cad_scene(hs_bio);
        aerolab::evaluate_live_physics_and_curves(hs_bio, hs_bio_scene, hs_bio_ev);
        LAB_CHECK(hs_bio_ev.validation_status == "FAIL");

        const std::string hs_saved = ipc.build_project_payload_json(hs_ok);
        aerolab::AircraftDesignParams hs_loaded;
        LAB_CHECK(aerolab::WorkerIPC::load_project_payload_json(hs_saved, hs_loaded));
        LAB_CHECK(hs_loaded.family == aerolab::VehicleFamily::HumanScale);
        LAB_CHECK(std::abs(hs_loaded.pilot_mass_kg - 60.0f) < 1e-4f);
        LAB_CHECK(std::abs(hs_loaded.brs_canopy_area_m2 - 105.0f) < 1e-4f);
        LAB_CHECK(std::abs(hs_loaded.seat_stroke_m - 0.28f) < 1e-4f);

        // 14. Full-Spectrum Extended Engineering Suites live evaluation & JSON persistence
        aerolab::AircraftDesignParams ext_p = hs_ok;
        ext_p.family = aerolab::VehicleFamily::Jet;
        ext_p.stealth_shaping = true;
        ext_p.vortex_generators = true;
        ext_p.use_stealth_ram = true;
        ext_p.ram_thickness_mm = 2.5f;
        ext_p.redundant_fcc_channels = 4;
        ext_p.orbit_target_alt_km = 550.0f;
        ext_p.initial_crack_mm = 1.5f;
        ext_p.alt_prop_mode = 0;
        ext_p.toroidal_prop_enabled = true;
        aerolab::LiveEvidenceSummary ext_ev;
        const auto ext_scene = aerolab::build_cad_scene(ext_p);
        aerolab::evaluate_live_physics_and_curves(ext_p, ext_scene, ext_ev);
        LAB_CHECK(ext_ev.ext_orbital.valid && ext_ev.ext_aero.valid && ext_ev.ext_cycles.valid);
        LAB_CHECK(ext_ev.ext_flutter.valid && ext_ev.ext_controls.valid && ext_ev.ext_sizing.valid);
        LAB_CHECK(ext_ev.ext_mfg.valid && ext_ev.ext_subsystems.valid && ext_ev.ext_signatures.valid && ext_ev.ext_mro.valid);
        // A jet has no installed multirotor point. Exercise the positive comparison on an actual drive.
        LAB_CHECK(!ext_ev.ext_alt_prop.valid && !ext_ev.ext_alt_prop.hover_feasible);
        {
            aerolab::AircraftDesignParams rotor;
            rotor.family = aerolab::VehicleFamily::Multirotor;
            rotor.toroidal_prop_enabled = true;
            rotor.wind_x_m_s = rotor.wind_y_m_s = 0.0f;
            aerolab::LiveEvidenceSummary live;
            const auto refresh = [&] {
                const auto scene = aerolab::build_cad_scene(rotor);
                aerolab::evaluate_live_physics_and_curves(rotor, scene, live);
            };
            refresh();
            const auto &comparison = live.ext_alt_prop;
            LAB_CHECK(comparison.valid && comparison.acoustic_delta_dba < 0.0);
            const double nominal = comparison.thrust_n;
            LAB_CHECK(nominal > 0.0 && std::abs(nominal - live.thrust_to_weight * live.total_mass_kg * 9.80665) < 1e-8);
            rotor.rotor_rpm *= 0.5f;
            refresh();
            LAB_CHECK(comparison.valid && std::abs(comparison.thrust_n - nominal / 4.0) < 1e-8);
            LAB_CHECK(comparison.hover_feasible == (live.thrust_to_weight >= 1.0));
            rotor.use_bench_calibration = true;
            rotor.cal_measured_max_thrust_n = 5.0f;
            refresh();
            LAB_CHECK(comparison.valid && comparison.thrust_n == 5.0 && !comparison.hover_feasible);
            rotor.cal_measured_max_thrust_n = 40.0f;
            rotor.wind_x_m_s = 30.0f;
            refresh();
            LAB_CHECK(comparison.valid && std::abs(comparison.thrust_n - nominal / 4.0) < 1e-8 && !comparison.hover_feasible);
            rotor.rotor_rpm = 0.0f;
            refresh();
            LAB_CHECK(!comparison.valid && !comparison.hover_feasible);
            rotor.alt_prop_mode = 1;
            rotor.ehd_voltage_kv = 80.0f;
            rotor.ehd_gap_mm = 10.0f;
            refresh();
            LAB_CHECK(!comparison.valid && !comparison.breakdown_safe);
            rotor.alt_prop_mode = 2;
            rotor.cyclorotor_rpm = 0.0f;
            refresh();
            LAB_CHECK(!comparison.valid);
        }
        LAB_CHECK(ext_ev.ext_sizing.arp4761_1e9_ok && ext_ev.ext_signatures.lightning_emc_ok);
        LAB_CHECK(ext_ev.ext_controls.bode_freq_rad_s.size() == 20 && ext_ev.ext_sizing.sweep_ws_n_m2.size() == 16);

        const std::string ext_saved = ipc.build_project_payload_json(ext_p);
        aerolab::AircraftDesignParams ext_loaded;
        LAB_CHECK(aerolab::WorkerIPC::load_project_payload_json(ext_saved, ext_loaded));
        LAB_CHECK(ext_loaded.vortex_generators && ext_loaded.use_stealth_ram && ext_loaded.toroidal_prop_enabled);
        LAB_CHECK(std::abs(ext_loaded.ram_thickness_mm - 2.5f) < 1e-4f);
        LAB_CHECK(ext_loaded.redundant_fcc_channels == 4);

        // 15. JSON escaping, dynamic hardware IDs, and true Fixed-Wing/Jet vs Multirotor 6-DoF dispatch
        aerolab::AircraftDesignParams esc_p;
        esc_p.project_name = "Test \"Wing\" \\ C:\\Drone";
        esc_p.active_part.part_name = "Spar \"Main\" \\ v2";
        esc_p.hardware_catalog_idx = 5;
        esc_p.battery_cells_s = 12;
        esc_p.prop_diameter_m = 0.76f;
        esc_p.active_propulsion_part_id = "motor_p80iii_kv100";
        esc_p.active_battery_part_id = "bat_12s_22000_semi";
        const std::string esc_json = ipc.build_project_payload_json(esc_p);
        LAB_CHECK(esc_json.find("\\\"Wing\\\"") != std::string::npos);
        LAB_CHECK(esc_json.find("\"selected_catalog_power_id\": \"turbine_jetcat_p100rx\"") != std::string::npos);
        LAB_CHECK(esc_json.find("\"motor_id\": \"tmotor_p80iii_kv100\"") != std::string::npos);
        LAB_CHECK(esc_json.find("\"battery_id\": \"generic_12s_22000mah\"") != std::string::npos);
        aerolab::AircraftDesignParams esc_loaded;
        LAB_CHECK(aerolab::WorkerIPC::load_project_payload_json(esc_json, esc_loaded));
        LAB_CHECK(esc_loaded.project_name == esc_p.project_name);
        LAB_CHECK(esc_loaded.active_part.part_name == esc_p.active_part.part_name);

        // Zero-wind Multirotor hovers vertically while FixedWing & Jet advance forward via aerodynamic lift
        aerolab::AircraftDesignParams q_hover;
        q_hover.family = aerolab::VehicleFamily::Multirotor;
        aerolab::LiveEvidenceSummary q_ev;
        aerolab::evaluate_live_physics_and_curves(q_hover, aerolab::build_cad_scene(q_hover), q_ev);
        ipc.run_cpp_rk4_flight(q_hover, q_ev);
        LAB_CHECK(ipc.snapshot_status().last_ok && std::abs(q_ev.traj_pos_m.back()[0]) < 0.5 && q_ev.max_altitude_m > 3.5);
        LAB_CHECK(q_ev.trajectory_digest_version == 5 && q_ev.flight_input_sha256.size() == 64);
        const auto samples = q_ev.traj_t_s.size();
        LAB_CHECK(samples > 2 && samples == q_ev.traj_vel_world_m_s.size() && samples == q_ev.traj_omega_body_rad_s.size());
        LAB_CHECK(samples == q_ev.traj_soc_fraction.size() && samples == q_ev.traj_pack_temperature_c.size());
        LAB_CHECK(samples == q_ev.traj_electrical_energy_j.size() && q_ev.traj_external_work_j.empty());
        auto digest = aerolab::WorkerIPC::compute_trajectory_result_digest_v5;
        auto changed = [&](auto mutate) {
            auto copy = q_ev;
            mutate(copy);
            return digest(copy) != q_ev.result_sha256;
        };
        LAB_CHECK(!changed([](auto &t) { t.playing = !t.playing; t.playback_time_s = 0.3f; }));
        LAB_CHECK(changed([](auto &t) { t.traj_pos_m[1][2] += 1e-9; }));
        LAB_CHECK(changed([](auto &t) { t.traj_quat_wxyz[1][3] += 1e-9; }));
        LAB_CHECK(changed([](auto &t) { t.traj_vel_world_m_s[1][0] += 1e-9; }));
        LAB_CHECK(changed([](auto &t) { t.traj_omega_body_rad_s[1][1] += 1e-9; }));
        LAB_CHECK(changed([](auto &t) { t.traj_t_s[1] += 1e-9; }));
        LAB_CHECK(changed([](auto &t) { t.traj_pack_temperature_c[1] += 1e-9; }));
        LAB_CHECK(changed([](auto &t) { t.traj_soc_fraction[1] -= 1e-9; }));
        LAB_CHECK(changed([](auto &t) { t.traj_electrical_energy_j[1] += 1e-9; }));
        LAB_CHECK(changed([](auto &t) { t.flight_termination = "early stop"; }));
        lab::CoupledMultirotorConfig coupling;
        auto other = coupling;
        other.dt_s *= 0.5;
        LAB_CHECK(aerolab::flight_digest(other) != aerolab::flight_digest(coupling));
        other = coupling;
        other.initial_soc_fraction -= 0.01;
        LAB_CHECK(aerolab::flight_digest(other) != aerolab::flight_digest(coupling));
        auto unsupported = q_hover;
        unsupported.family = aerolab::VehicleFamily::CustomPart;
        unsupported.attach_custom_part = false;
        auto cleared = q_ev;
        ipc.run_cpp_rk4_flight(unsupported, cleared);
        LAB_CHECK(!cleared.has_trajectory && cleared.result_sha256.empty() && cleared.traj_soc_fraction.empty());
        const std::string telemetry = R"({"status":"completed","telemetry":{"t":[0,0.01],"x":[0,1],"y":[0,0],"z":[0,1],"vx":[0,1],"vy":[0,0],"vz":[0,0],"q_wxyz":[[1,0,0,0],[1,0,0,0]]}})";
        LAB_CHECK(aerolab::load_flight_telemetry(telemetry, "input", cleared));
        LAB_CHECK(cleared.traj_omega_body_rad_s.empty() && cleared.traj_soc_fraction.empty());
        for (const auto &change : {"q_wxyz", "t", "vz"}) {
            auto missing = telemetry;
            missing.replace(missing.find(std::string("\"") + change + "\""), 1, "\"missing_");
            LAB_CHECK(!aerolab::load_flight_telemetry(missing, "input", cleared));
        }

        aerolab::AircraftDesignParams fw_fly;
        fw_fly.family = aerolab::VehicleFamily::FixedWing;
        fw_fly.hardware_catalog_idx = 1;
        fw_fly.battery_cells_s = 4;
        fw_fly.battery_capacity_ah = 4.5f;
        fw_fly.battery_r0_ohm = 0.018f;
        fw_fly.battery_mass_kg = 0.55f;
        fw_fly.airspeed_m_s = 18.0f;
        fw_fly.rotor_rpm = 6200.0f;
        aerolab::LiveEvidenceSummary fw_ev;
        aerolab::evaluate_live_physics_and_curves(fw_fly, aerolab::build_cad_scene(fw_fly), fw_ev);
        ipc.run_cpp_rk4_flight(fw_fly, fw_ev);
        LAB_CHECK(ipc.snapshot_status().last_ok && fw_ev.traj_pos_m.back()[0] > 35.0 && fw_ev.max_altitude_m > 3.5);
        LAB_CHECK(fw_ev.traj_vel_world_m_s.size() == fw_ev.traj_t_s.size());
        LAB_CHECK(fw_ev.traj_omega_body_rad_s.size() == fw_ev.traj_t_s.size());
        LAB_CHECK(fw_ev.traj_soc_fraction.empty() && fw_ev.traj_pack_temperature_c.empty());

        auto weather_params = fw_fly;
        weather_params.wind_x_m_s = -3.0f;
        weather_params.wind_y_m_s = 4.0f;
        weather_params.turbulence_pct = 20.0f;
        weather_params.altitude_asl_m = 1800.0f;
        weather_params.oat_c = 35.0f;
        aerolab::LiveEvidenceSummary weather_ev;
        aerolab::evaluate_live_physics_and_curves(weather_params, aerolab::build_cad_scene(weather_params), weather_ev);
        LAB_CHECK(weather_ev.air_density_kg_m3 < fw_ev.air_density_kg_m3);
        ipc.run_cpp_rk4_flight(weather_params, weather_ev);
        LAB_CHECK(weather_ev.has_trajectory && !weather_ev.traj_vel_world_m_s.empty());
        LAB_CHECK(weather_ev.flight_config_sha256 != fw_ev.flight_config_sha256);
        LAB_CHECK(std::abs(weather_ev.traj_vel_world_m_s.front()[0] - (18.0 - 3.3)) < 1e-12);
        LAB_CHECK(std::abs(weather_ev.traj_vel_world_m_s.front()[1] - 4.4) < 1e-12);
        const double wing_area = static_cast<double>(weather_params.wingspan_m) *
            0.5 * (static_cast<double>(weather_params.root_chord_m) + weather_params.tip_chord_m);
        const double trim_cl = weather_ev.total_mass_kg * 9.80665 /
            (0.5 * weather_ev.air_density_kg_m3 * 18.0 * 18.0 * wing_area);
        const double trim_alpha = std::clamp((trim_cl - 0.26) / 4.9, -0.15, 0.22);
        LAB_CHECK(std::abs(weather_ev.traj_quat_wxyz.front()[2] - std::sin(-0.5 * trim_alpha)) < 1e-12);

        // Changing only products of inertia must affect the actual fixed-wing
        // response and its configuration identity. The two tensors have equal diagonals.
        auto uncoupled = fw_ev;
        uncoupled.inertia_tensor_valid = true;
        uncoupled.inertia_mass_consistent = true;
        uncoupled.inertia_about_cog_kg_m2 = {0.45, 0, 0, 0, 0.5, 0, 0, 0, 0.65};
        auto coupled = uncoupled;
        coupled.inertia_about_cog_kg_m2 = {0.45, 0.03, 0.02, 0.03, 0.5, 0.04, 0.02, 0.04, 0.65};
        ipc.run_cpp_rk4_flight(fw_fly, uncoupled);
        ipc.run_cpp_rk4_flight(fw_fly, coupled);
        LAB_CHECK(uncoupled.has_trajectory && coupled.has_trajectory);
        LAB_CHECK(uncoupled.flight_config_sha256 != coupled.flight_config_sha256);
        LAB_CHECK(std::abs(uncoupled.traj_omega_body_rad_s[1][0] - coupled.traj_omega_body_rad_s[1][0]) > 1e-5);
        coupled.inertia_mass_consistent = false;
        ipc.run_cpp_rk4_flight(fw_fly, coupled);
        LAB_CHECK(!coupled.has_trajectory && coupled.result_sha256.empty());

        auto jet = std::make_unique<aerolab::AppWorkbench>();
        LAB_CHECK(jet->new_project(aerolab::VehicleFamily::Jet));
        auto &j_ev = jet->evidence;
        ipc.run_cpp_rk4_flight(jet->params, j_ev, &jet->analysis_scene);
        LAB_CHECK(ipc.snapshot_status().last_ok && j_ev.has_trajectory);
        LAB_CHECK(j_ev.traj_pos_m.back()[0] > 150.0 && j_ev.max_altitude_m > 3.5);
        LAB_CHECK(j_ev.max_altitude_m < 5.0 && std::abs(j_ev.traj_pos_m.back()[2] - 4.5) < 0.25);

        // A nominal pack or a voltage estimate alone cannot stand in for measurements.
        LAB_CHECK(ipc.build_compare_payload_json(q_ev, q_ev.flight_input_sha256, "").empty());
        aerolab::LiveEvidenceSummary estimate;
        estimate.loaded_bus_voltage_v = 14.2;
        LAB_CHECK(ipc.build_compare_payload_json(estimate, q_ev.flight_input_sha256, measured).empty());

        // Stale CFD/FEA cache from design A must be rejected when design B is evaluated
        aerolab::EmbeddedCfdFeaCache stale_cache;
        stale_cache.has_field = true;
        stale_cache.design_rev_hash = aerolab::compute_design_revision_hash(fw_fly);
        stale_cache.structural_fos = 0.85;
        stale_cache.n_fluid_cells = 4928;
        stale_cache.n_solid_elems = 300;
        aerolab::AircraftDesignParams fw_edited = fw_fly;
        fw_edited.wingspan_m = 2.45f; // Edited geometry changes revision hash
        aerolab::LiveEvidenceSummary edited_ev;
        aerolab::evaluate_live_physics_and_curves(fw_edited, aerolab::build_cad_scene(fw_edited, -1, nullptr, &stale_cache), edited_ev, &stale_cache);
        LAB_CHECK(!edited_ev.cfd_fea_solved && edited_ev.fem_solid_elems == 0 && edited_ev.structural_fos > 1.2);

        // Corrupted or unknown JSON must return false without mutating params
        aerolab::AircraftDesignParams untouched = fw_fly;
        LAB_CHECK(!aerolab::WorkerIPC::load_project_payload_json("{\"aircraft_family\": \"warp_starship\", \"wingspan_m\": 5.0}", untouched));
        LAB_CHECK(untouched.family == aerolab::VehicleFamily::FixedWing && std::abs(untouched.wingspan_m - fw_fly.wingspan_m) < 1e-6f);
        LAB_CHECK(!aerolab::WorkerIPC::load_project_payload_json("{\"aircraft_family\": \"multirotor\", \"frame_mass_kg\": -2.0}", untouched));
        LAB_CHECK(untouched.family == aerolab::VehicleFamily::FixedWing);
    }

    // 17. Live 3D Section Cut plane equations & embedded logo assets
    {
        aerolab::SectionCutState cut;
        cut.enabled = true;
        cut.axis = aerolab::SectionCutAxis::Y;
        cut.offset_m = 0.25f;
        cut.flip = false;
        const auto py = cut.plane_equation();
        LAB_CHECK(std::abs(py[0]) < 1e-6f && std::abs(py[1] + 1.0f) < 1e-6f && std::abs(py[2]) < 1e-6f);
        LAB_CHECK(std::abs(py[3] - 0.25f) < 1e-6f);
        LAB_CHECK(py[1] * 0.10f + py[3] > 0.0f);  // y <= 0.25 kept
        LAB_CHECK(py[1] * 0.40f + py[3] < 0.0f);  // y > 0.25 clipped

        cut.flip = true;
        const auto py_flip = cut.plane_equation();
        LAB_CHECK(std::abs(py_flip[1] - 1.0f) < 1e-6f && std::abs(py_flip[3] + 0.25f) < 1e-6f);
        LAB_CHECK(py_flip[1] * 0.40f + py_flip[3] > 0.0f);
        LAB_CHECK(py_flip[1] * 0.10f + py_flip[3] < 0.0f);

        cut.axis = aerolab::SectionCutAxis::X;
        cut.offset_m = -0.15f;
        cut.flip = false;
        const auto px = cut.plane_equation();
        LAB_CHECK(std::abs(px[0] + 1.0f) < 1e-6f && std::abs(px[3] - (-0.15f)) < 1e-6f);
        LAB_CHECK(px[0] * (-0.30f) + px[3] > 0.0f);
        LAB_CHECK(px[0] * 0.05f + px[3] < 0.0f);

        LAB_CHECK(aerolab::logo_icon_32_rgba() != nullptr);
        LAB_CHECK(aerolab::logo_icon_64_rgba() != nullptr);
        LAB_CHECK(aerolab::logo_emblem_rgba() != nullptr);
        LAB_CHECK(aerolab::logo_icon_32_bytes() == static_cast<std::size_t>(aerolab::kLogoIcon32Size) * aerolab::kLogoIcon32Size * 4);
        LAB_CHECK(aerolab::logo_icon_64_bytes() == static_cast<std::size_t>(aerolab::kLogoIcon64Size) * aerolab::kLogoIcon64Size * 4);
        LAB_CHECK(aerolab::logo_emblem_bytes() == static_cast<std::size_t>(aerolab::kLogoEmblemSize) * aerolab::kLogoEmblemSize * 4);

        const auto *emblem = aerolab::logo_emblem_rgba();
        std::size_t transparent_px = 0, opaque_px = 0;
        for (std::size_t i = 0; i < aerolab::logo_emblem_bytes(); i += 4) {
            if (emblem[i + 3] == 0) ++transparent_px;
            else if (emblem[i + 3] > 200) ++opaque_px;
        }
        LAB_CHECK(transparent_px > 1000 && opaque_px > 1000);
    }

    // 18. 2,000-part GPU-instanced assembly + BVH + Class-A Gordon surface + Mean Curvature + WorkerIPC enterprise routing
    {
        const auto b2k = aerolab::build_2000part_benchmark_scene(-1);
        LAB_CHECK(b2k.assembly_parts.size() == 2000);
        LAB_CHECK(b2k.instances.size() == 1820);
        LAB_CHECK(!b2k.instance_proto_verts.empty() && !b2k.instance_proto_indices.empty());

        aerolab::AircraftDesignParams ca_p;
        ca_p.family = aerolab::VehicleFamily::Jet;
        ca_p.show_class_a_gordon = true;
        const auto s_curv = aerolab::build_cad_scene(ca_p, -1, nullptr, nullptr, aerolab::ShadingMode::SurfaceCurvature);
        LAB_CHECK(!s_curv.vertices.empty() && !s_curv.indices.empty());
        bool has_nonzero_curv = false;
        for (const auto &v : s_curv.vertices) {
            if (std::abs(v.cp + 0.30f) > 1e-4f) {
                has_nonzero_curv = true;
                break;
            }
        }
        LAB_CHECK(has_nonzero_curv);

        const auto repo = aerolab::detect_repo_root();
        aerolab::WorkerIPC ipc(repo);
        LAB_CHECK(current_process_logged_session(ipc, ipc.session_id()));
        LAB_CHECK(ipc.launch_python_command("viscous-3d-cfd", "{\"airspeed_m_s\": 45.0, \"alpha_deg\": 4.0, \"closure\": \"RANS_KW_SST\"}"));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(15));
        LAB_CHECK(ipc.snapshot_status().last_ok);

        LAB_CHECK(ipc.launch_python_command("nonlinear-fea", "{\"mode\": \"progressive_composite_cdm\", \"aero_lift_n\": 240.0}"));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(15));
        LAB_CHECK(ipc.snapshot_status().last_ok);

        LAB_CHECK(ipc.launch_python_command("class-a-surface", "{\"length_m\": 1.1, \"width_m\": 0.42}"));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(15));
        LAB_CHECK(ipc.snapshot_status().last_ok);
    }

    // 19. Transactional Crash-Recovery (corrupted autosave rejection & clean JSON roundtrip) + V&V Dossier API check
    {
        const auto repo = aerolab::detect_repo_root();
        aerolab::AircraftDesignParams orig;
        orig.family = aerolab::VehicleFamily::Jet;
        orig.wingspan_m = 2.15f;
        orig.sweep_deg = 29.0f;
        aerolab::WorkerIPC ipc(repo);
        const std::string valid_json = ipc.build_project_payload_json(orig);
        aerolab::AircraftDesignParams restored;
        LAB_CHECK(aerolab::WorkerIPC::load_project_payload_json(valid_json, restored));
        LAB_CHECK(std::abs(restored.wingspan_m - 2.15f) < 1e-4f);

        // Corrupt JSON payload must be rejected safely without partial overwrite
        aerolab::AircraftDesignParams guard = orig;
        LAB_CHECK(!aerolab::WorkerIPC::load_project_payload_json("{CORRUPT_TRUNCATED_BYTES", guard));
        LAB_CHECK(std::abs(guard.wingspan_m - 2.15f) < 1e-4f);
    }

    // 20. Deep Software Stress: All 17 VehicleFamilies x 9 ShadingModes, Extreme Boundary Fuzzing & Worker Cancel Recovery
    {
        const aerolab::VehicleFamily all_fams[] = {
            aerolab::VehicleFamily::Multirotor,      aerolab::VehicleFamily::FixedWing,
            aerolab::VehicleFamily::Helicopter,      aerolab::VehicleFamily::VTOL,
            aerolab::VehicleFamily::Benchmark200,    aerolab::VehicleFamily::Seaplane,
            aerolab::VehicleFamily::Jet,             aerolab::VehicleFamily::InsectFlapper,
            aerolab::VehicleFamily::MorphingWing,    aerolab::VehicleFamily::CargoUAV,
            aerolab::VehicleFamily::Tailsitter,      aerolab::VehicleFamily::FlyingWing,
            aerolab::VehicleFamily::RocketSpacecraft, aerolab::VehicleFamily::Airliner,
            aerolab::VehicleFamily::HumanScale,      aerolab::VehicleFamily::CustomPart,
            aerolab::VehicleFamily::Benchmark2000,
        };
        const aerolab::ShadingMode all_shades[] = {
            aerolab::ShadingMode::ShadedEdges,          aerolab::ShadingMode::ShadedOnly,
            aerolab::ShadingMode::Wireframe,            aerolab::ShadingMode::SurfaceCp,
            aerolab::ShadingMode::StressVonMises,       aerolab::ShadingMode::ZebraStripes,
            aerolab::ShadingMode::SurfaceCurvature,     aerolab::ShadingMode::PlasticCompositeDamage,
            aerolab::ShadingMode::ViscousYPlusThermal,
        };
        for (auto fam : all_fams) {
            aerolab::AircraftDesignParams fp;
            fp.family = fam;
            for (auto sh : all_shades) {
                const auto sc = aerolab::build_cad_scene(fp, -1, nullptr, nullptr, sh);
                LAB_CHECK(!sc.vertices.empty() && !sc.indices.empty());
                for (const auto &v : sc.vertices) {
                    LAB_CHECK(std::isfinite(v.px) && std::isfinite(v.py) && std::isfinite(v.pz));
                    LAB_CHECK(std::isfinite(v.cp));
                }
            }
            aerolab::LiveEvidenceSummary ev;
            const auto sc_main = aerolab::build_cad_scene(fp);
            aerolab::evaluate_live_physics_and_curves(fp, sc_main, ev);
            LAB_CHECK(std::isfinite(ev.total_mass_kg) && ev.total_mass_kg > 0.0);
            if (fam == aerolab::VehicleFamily::CustomPart) {
                LAB_CHECK(ev.monte_carlo_trials == 0 && std::isnan(ev.predicted_readiness_pct));
            } else {
                LAB_CHECK(std::isfinite(ev.predicted_readiness_pct));
            }
        }

        // Pathological solver boundaries must stay finite and crash-free
        std::vector<std::array<float, 3>> wv;
        std::vector<std::uint32_t> wi;
        lab::build_verification_wing_mesh(0.25, 0.05, 0.03, 0.0, 0.12, wv, wi);
        for (double spd : {0.0, 2500.0}) {
            lab::ViscousCfdConfig cfd_edge;
            cfd_edge.nx = 16; cfd_edge.ny = 12; cfd_edge.nz = 12;
            cfd_edge.max_outer_iters = 12;
            cfd_edge.airspeed_m_s = spd;
            cfd_edge.alpha_deg = (spd == 0.0) ? -85.0 : 85.0;
            const auto cres = lab::solve_viscous_3d_cfd(wv, wi, cfd_edge);
            LAB_CHECK(cres.valid && !cres.nonfinite_detected && std::isfinite(cres.lift_n) && std::isfinite(cres.drag_n));
            if (spd == 0.0) {
                LAB_CHECK(!cres.coeffs_available && std::isnan(cres.cl) && std::isnan(cres.cd_total));
            } else {
                LAB_CHECK(cres.coeffs_available && std::isfinite(cres.cl) && std::isfinite(cres.cd_total));
            }
        }
        lab::NonlinearFeaConfig fea_edge;
        fea_edge.nx = 4; fea_edge.ny = 6; fea_edge.nz = 2;
        fea_edge.aero_lift_n = 0.0;
        fea_edge.plies.clear(); // empty plies fallback must not crash or NaN
        const auto fres = lab::solve_nonlinear_fea_and_composites(wv, wi, fea_edge);
        LAB_CHECK(fres.valid && std::isfinite(fres.max_disp_mm) && std::isfinite(fres.peak_von_mises_mpa));

        // Active worker cancel + immediate recovery execution check
        aerolab::WorkerIPC ipc(aerolab::detect_repo_root());
        LAB_CHECK(ipc.launch_python_command("viscous-3d-cfd", "{\"airspeed_m_s\": 55.0, \"nx\": 36, \"ny\": 20, \"nz\": 16}"));
        ipc.cancel_active_job();
        for (int wait_it = 0; wait_it < 100 && ipc.is_busy(); ++wait_it) {
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
        }
        LAB_CHECK(!ipc.is_busy());
        LAB_CHECK(ipc.launch_python_command("class-a-surface", "{\"length_m\": 0.9, \"width_m\": 0.35}"));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(15));
        LAB_CHECK(ipc.snapshot_status().last_ok);

        // End-to-end Arbitrary Wing Mesh -> Conformal 3D Mesher -> 3D CFD & 3D FEA mapping check
        const auto cfd_m = lab::generate_conformal_cfd_volume_mesh(wv, wi, {}, 28.0, 0.004, 14, 9, 8);
        LAB_CHECK(cfd_m.valid && cfd_m.watertight_sealed);
        const auto cfd_s = lab::solve_cfd_on_conformal_mesh(cfd_m, wv, wi, {}, {}, 28.0, 4.0);
        LAB_CHECK(cfd_s.valid && cfd_s.tri_cp.size() == wi.size() / 3);
        const auto fea_m = lab::generate_conformal_solid_fea_mesh(wv, wi, {}, 7, 4, 4);
        LAB_CHECK(fea_m.valid && fea_m.min_jacobian > 0.0);
        const auto fea_s = lab::solve_fea_on_conformal_mesh(fea_m, {}, {}, {0.0, 0.0, 120.0}, 70.0e9, 0.33);
        LAB_CHECK(fea_s.valid && fea_s.peak_von_mises_mpa > 0.01);
        // Phase 6A conformal CFD-load provenance, equilibrium, and fail-closed stale-hash checks
        {
            lab::ConformalFeaLoadConfig p6_cfg;
            p6_cfg.allow_default_cantilever_bc = true;
            p6_cfg.yield_strength_mpa = 270.0;
            p6_cfg.load_source = lab::StructuralLoadSource::CfdSurfacePressure;
            p6_cfg.tri_verts = wv;
            p6_cfg.tri_indices = wi;
            p6_cfg.tri_cp = cfd_s.tri_cp;
            p6_cfg.cfd_provenance.source_design_rev_hash = 42ULL;
            p6_cfg.cfd_provenance.expected_design_rev_hash = 42ULL;
            p6_cfg.cfd_provenance.dynamic_pressure_pa = 0.5 * 1.225 * 28.0 * 28.0;
            p6_cfg.cfd_provenance.cfd_qualified = true;
            const auto p6_ok = lab::solve_fea_on_conformal_mesh_ext(fea_m, p6_cfg);
            LAB_CHECK(p6_ok.valid && p6_ok.converged && p6_ok.equilibrium.equilibrium_verified &&
                      p6_ok.authoritative_result_accepted &&
                      p6_ok.equilibrium.load_transfer_force_err_n < 1e-6 &&
                      p6_ok.equilibrium.load_transfer_moment_err_nm < 1e-5);

            p6_cfg.cfd_provenance.expected_design_rev_hash = 99ULL; // stale hash must refuse
            const auto p6_stale = lab::solve_fea_on_conformal_mesh_ext(fea_m, p6_cfg);
            LAB_CHECK(!p6_stale.valid && !p6_stale.converged && !p6_stale.authoritative_result_accepted);
        }

        // 9. Zero-Python --no-python WorkerIPC guard, Ray-Picked Gizmo Axis, Volume Marching-Tets & Nav Presets
        aerolab::WorkerIPC ipc_nopy(aerolab::detect_repo_root());
        const auto enabled_summary = ipc_nopy.snapshot_status().summary_line;
        ipc_nopy.set_no_python_mode(true);
        LAB_CHECK(ipc_nopy.snapshot_status().summary_line.find("Python worker disabled") != std::string::npos);
        ipc_nopy.set_no_python_mode(false);
        LAB_CHECK(ipc_nopy.snapshot_status().summary_line == enabled_summary);
        ipc_nopy.set_no_python_mode(true);
        LAB_CHECK(ipc_nopy.no_python_mode());
        LAB_CHECK(!ipc_nopy.launch_python_command("viscous-3d-cfd", "{}"));
        {
            const auto st_nopy = ipc_nopy.snapshot_status();
            LAB_CHECK(!st_nopy.last_ok && st_nopy.skipped_no_python &&
                      st_nopy.lifecycle_state == aerolab::WorkerLifecycleState::ResourceAdmissionRefused);
            ipc_nopy.set_no_python_mode(false);
            LAB_CHECK(ipc_nopy.snapshot_status().summary_line == st_nopy.summary_line);
        }
        {
            auto wb_mode = std::make_unique<aerolab::AppWorkbench>();
            wb_mode->set_no_python_mode(true);
            LAB_CHECK(wb_mode->export_banner.find("unavailable") != std::string::npos);
            wb_mode->set_no_python_mode(false);
            LAB_CHECK(wb_mode->export_banner.find("--no-python") == std::string::npos);
        }

        aerolab::AircraftDesignParams pro_p;
        pro_p.nav_preset = aerolab::CadNavPreset::Fusion360;
        pro_p.show_isosurface = true;
        pro_p.iso_threshold = -0.15f;
        const auto pro_scene = aerolab::build_cad_scene(pro_p);
        aerolab::EmbeddedCfdFeaCache pro_cache;
        pro_cache.has_field = true;
        pro_cache.last_cfd_mesh = cfd_m;
        pro_cache.last_unstruct_rans = lab::solve_unstructured_compressible_rans(cfd_m, wv, wi);
        aerolab::build_volume_marching_tets_isosurface(pro_scene, pro_p, pro_cache, nullptr);
        for (const auto &iv : pro_cache.isosurface_verts) {
            LAB_CHECK(std::isfinite(iv.px) && std::isfinite(iv.py) && std::isfinite(iv.pz));
        }
        const int gax = aerolab::pick_gizmo_axis_under_cursor(
            aerolab::CameraOrbitState{}, aerolab::ViewportLayout::Single3D, 960, 640, 480.0f, 320.0f, {0, 0, 0});
        LAB_CHECK(gax >= -1 && gax <= 2);

        const auto tmp_vsp = std::filesystem::temp_directory_path() / "aerolab_drop_test.vsp3";
        {
            std::ofstream ofs(tmp_vsp);
            ofs << lab::export_openvsp_vsp3_cpp("DropWing", 2.6, 0.30, 0.14, 15.0, 0.35);
        }
        aerolab::GeneratedCADScene drop_sc;
        std::string drop_banner;
        bool rebuilt = false;
        LAB_CHECK(aerolab::import_external_file_cpp(tmp_vsp.string(), pro_p, drop_sc, pro_cache, nullptr, drop_banner, [&]() { rebuilt = true; }));
        LAB_CHECK(rebuilt && std::abs(pro_p.wingspan_m - 2.6f) < 1e-3f);
        std::filesystem::remove(tmp_vsp);
    }

    // 21. Progressive Worst-Case Environmental Boundary Search & Modes 1-5 Verification
    {
        aerolab::AircraftDesignParams q_nom;
        q_nom.family = aerolab::VehicleFamily::Multirotor;
        const auto q_scene = aerolab::build_cad_scene(q_nom);
        const auto rep_nom = aerolab::run_progressive_environmental_boundary_search(q_nom, q_scene, nullptr, true);
        LAB_CHECK(rep_nom.valid);
        LAB_CHECK(rep_nom.modes.size() == 5);
        LAB_CHECK(rep_nom.modes[0].passed); // Mode 1 (Ideal) passes baseline
        LAB_CHECK(!rep_nom.axis_boundaries.empty() && rep_nom.axis_boundaries.size() == 5);
        LAB_CHECK(rep_nom.wind_limit_m_s > 5.0 && rep_nom.wind_limit_m_s < 50.0);
        LAB_CHECK(!rep_nom.failure_sequence.empty());
        // Failure onset sequence must be monotonically non-decreasing in severity
        for (std::size_t k = 1; k < rep_nom.failure_sequence.size(); ++k) {
            LAB_CHECK(rep_nom.failure_sequence[k].severity_ratio >= rep_nom.failure_sequence[k - 1].severity_ratio);
            LAB_CHECK(rep_nom.failure_sequence[k].sequence_order == static_cast<int>(k) + 1);
        }
        // The supported degradation terms must reduce minimum margin vs Mode 1.
        LAB_CHECK(rep_nom.modes[4].min_margin_pct < rep_nom.modes[0].min_margin_pct);

        // Physical causality: heavier payload must shrink max safe headwind boundary
        aerolab::AircraftDesignParams q_heavy = q_nom;
        q_heavy.payload_mass_kg = 2.6f;
        const auto q_heavy_scene = aerolab::build_cad_scene(q_heavy);
        const auto rep_heavy = aerolab::run_progressive_environmental_boundary_search(q_heavy, q_heavy_scene, nullptr, false);
        LAB_CHECK(rep_heavy.valid && rep_heavy.wind_limit_m_s < rep_nom.wind_limit_m_s);

        // A48/A49: no flight boundary for passive geometry, missing drives or nonfinite weather.
        LAB_CHECK(!rep_nom.modes[4].passed);
        LAB_CHECK(rep_nom.modes[4].tested_params.rotor_count == q_nom.rotor_count);
        LAB_CHECK(rep_nom.modes[4].result.validation_status == "INCONCLUSIVE" ||
                  rep_nom.modes[4].result.validation_status == "FAIL" ||
                  rep_nom.modes[4].first_breaker.find("degradation alone") != std::string::npos);
        LAB_CHECK(!rep_heavy.modes[4].passed && rep_heavy.modes[4].result.validation_status == "NOT_RUN");
        for (int i = 0; i < 4; ++i) {
            auto input = q_nom;
            if (i == 0) input.family = aerolab::VehicleFamily::FixedWing;
            if (i == 1) input.family = aerolab::VehicleFamily::CustomPart;
            if (i == 2) input.wind_x_m_s = std::numeric_limits<float>::quiet_NaN();
            if (i == 0 || i == 3) input.rotor_rpm = 0;
            auto scene = aerolab::build_cad_scene(input);
            auto report = aerolab::run_progressive_environmental_boundary_search(input, scene, nullptr);
            LAB_CHECK(!report.valid && report.axis_boundaries.empty() && report.modes.empty());
        }

        // A50: the native console must reject invalid programs before touching any CSV.
        for (auto script : {"sweep bananas 2 8 1", "sweep alpha 2 3 0", "sweep wingspan 3 2 0.1",
                            "sweep alpha -4 14 0.1", "unsupported VLM", "sweep airspeed -2 4 2",
                            "sweep alpha 1 3 -1", "sweep alpha 1 3 1\nsolve unknown",
                            "sweep alpha 1 3 1\nexport csv extra", "sweep alpha 1 3 1\nsweep alpha 1 3 1",
                            "sweep alpha nan 3 1", "sweep alpha 1 3 1\nset airspeed 350", ""}) {
            const auto refused = aerolab::parse_wing_batch(q_nom, script);
            LAB_CHECK(!refused.error.empty() && refused.samples.empty() && !refused.csv);
        }
        const auto batch = aerolab::parse_wing_batch(q_nom,
            "# default\nset alpha 4.5\nsweep wingspan 1.10 2.70 0.20\nsolve vlm\nexport csv\n");
        LAB_CHECK(batch.error.empty() && batch.csv && !batch.fsi && batch.samples.size() == 9);
        LAB_CHECK(std::abs(batch.samples.back() - 2.7) < 1e-12);
        const auto fsi_batch = aerolab::parse_wing_batch(q_nom, "sweep alpha -4 14 2\nsolve fsi\nexport csv");
        LAB_CHECK(fsi_batch.error.empty() && fsi_batch.fsi && fsi_batch.samples.size() == 10);

        // Verify CSV report generation
        const std::string csv_tmp = (std::filesystem::temp_directory_path() / "aerolab_boundary_test.csv").string();
        LAB_CHECK(aerolab::export_boundary_report_csv(rep_nom, csv_tmp));
        {
            std::ifstream ifs(csv_tmp);
            std::string csv_text((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
            LAB_CHECK(csv_text.find("Mode,Mode 1: Ideal Specified") != std::string::npos);
            LAB_CHECK(csv_text.find("FailureSequence,#1") != std::string::npos);
        }
        auto quoted = rep_heavy;
        quoted.modes[2].first_breaker = "comma, quote \"test\" and\nline";
        LAB_CHECK(aerolab::export_boundary_report_csv(quoted, csv_tmp));
        {
            std::ifstream input(csv_tmp, std::ios::binary);
            const std::string text((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
            LAB_CHECK(text.find("\"0 m/s wind, 0% gust, 0% mfg tol, 25 C sea level\"") != std::string::npos);
            LAB_CHECK(text.find("\"comma, quote \"\"test\"\" and\nline\"") != std::string::npos);
            LAB_CHECK(text.find(",,,,NOT_RUN,Optional mode disabled") != std::string::npos);
        }
        std::filesystem::remove(csv_tmp);
    }

    // 22. Native CFD Workflow Integration: Live Cancellation, Progress==Final Residual Consistency & Transonic Routing
    {
        std::vector<std::array<float, 3>> wv;
        std::vector<std::uint32_t> wi;
        lab::build_verification_wing_mesh(1.2, 0.25, 0.25, 0.0, 0.12, wv, wi);

        // (a) Mid-run cancellation must leave canceled_by_user=true, valid=false, converged=false
        lab::ViscousCfdConfig vcancel;
        vcancel.nx = 14; vcancel.ny = 10; vcancel.nz = 10;
        vcancel.max_outer_iters = 40;
        int v_hits = 0;
        vcancel.progress_cb = [&](const lab::ViscousIterDiag &) {
            return ++v_hits < 3;
        };
        const auto vcan_res = lab::solve_viscous_3d_cfd(wv, wi, vcancel);
        LAB_CHECK(v_hits == 3 && vcan_res.canceled_by_user && !vcan_res.valid && !vcan_res.converged);
        LAB_CHECK(vcan_res.termination_reason == "CANCELLED");

        // (b) Progress callback final residuals must match final ViscousCfdResult residuals identically
        lab::ViscousCfdConfig vfull;
        vfull.nx = 14; vfull.ny = 10; vfull.nz = 10;
        vfull.max_outer_iters = 16;
        lab::ViscousIterDiag last_vp{};
        vfull.progress_cb = [&](const lab::ViscousIterDiag &d) { last_vp = d; return true; };
        const auto vfull_res = lab::solve_viscous_3d_cfd(wv, wi, vfull);
        LAB_CHECK(vfull_res.valid && !vfull_res.canceled_by_user);
        LAB_CHECK(std::abs(last_vp.continuity_residual - vfull_res.continuity_residual) < 1e-12);
        LAB_CHECK(std::abs(last_vp.momentum_residual - vfull_res.momentum_residual) < 1e-12);

        // (c) Coupled compressible RANS live cancellation + residual consistency
        const auto cmesh = lab::generate_conformal_cfd_volume_mesh(wv, wi, {}, 260.0, 0.004, 14, 9, 8);
        LAB_CHECK(cmesh.valid);
        lab::UnstructuredCompRansConfig rcancel;
        rcancel.mach_freestream = 0.78;
        rcancel.max_iters = 30;
        int r_hits = 0;
        rcancel.progress_cb = [&](const lab::LiveRansProgress &) { return ++r_hits < 4; };
        const auto rcan_res = lab::solve_unstructured_compressible_rans(cmesh, wv, wi, rcancel);
        LAB_CHECK(r_hits == 4 && rcan_res.canceled_by_user && !rcan_res.valid && !rcan_res.converged);
        LAB_CHECK(rcan_res.termination_reason == "CANCELLED");

        lab::UnstructuredCompRansConfig rfull;
        rfull.mach_freestream = 0.78;
        rfull.max_iters = 12;
        lab::LiveRansProgress last_rp{};
        rfull.progress_cb = [&](const lab::LiveRansProgress &d) { last_rp = d; return true; };
        const auto rfull_res = lab::solve_unstructured_compressible_rans(cmesh, wv, wi, rfull);
        LAB_CHECK(rfull_res.valid && !rfull_res.canceled_by_user);
        LAB_CHECK(std::abs(std::pow(10.0, last_rp.log10_mass_res) - std::max(1e-14, rfull_res.mass_residual)) < 1e-9);
        LAB_CHECK(std::abs(std::pow(10.0, last_rp.log10_mom_res) - std::max(1e-14, rfull_res.momentum_residual)) < 1e-9);
    }

    // 23. Fail-Closed Mesh Gating & Geometry-Conforming Cut-Cell UI Diagnostics Integrity
    {
        std::vector<std::array<float, 3>> wv;
        std::vector<std::uint32_t> wi;
        lab::build_verification_wing_mesh(1.2, 0.25, 0.25, 0.0, 0.12, wv, wi);

        // (a) Invalid open surface must fail closed with INVALID_SURFACE
        auto wi_open = wi;
        wi_open.resize(wi_open.size() - 6);
        const auto m_bad = lab::generate_conformal_cfd_volume_mesh(wv, wi_open, {}, 25.0, 0.004, 14, 9, 8);
        LAB_CHECK(!m_bad.valid && m_bad.mesh_status == lab::MeshStatus::INVALID_SURFACE);

        // (b) Cut-cell mesh reports honest counts (cut_cells > 0, prism_bl_cells == 0), y+ & 3D moments
        const auto m_ok = lab::generate_conformal_cfd_volume_mesh(wv, wi, {}, 35.0, 0.004, 24, 14, 14);
        std::printf("Test23 m_ok: cells=%zu cut=%d prism=%d vol_err=%.5f area_err=%.5f closure=%.2e\n",
                    m_ok.cells.size(), m_ok.cut_cells, m_ok.prism_bl_cells,
                    m_ok.volume_error_rel, m_ok.area_error_rel, m_ok.max_closure_error);
        LAB_CHECK(m_ok.valid && m_ok.mesh_status == lab::MeshStatus::OK);
        LAB_CHECK(m_ok.is_cut_cell_mesh && m_ok.cut_cells > 0 && m_ok.prism_bl_cells == 0);
        LAB_CHECK(std::isfinite(m_ok.volume_error_rel) && m_ok.volume_error_rel < 0.15);
        LAB_CHECK(m_ok.max_closure_error < 1e-10);

        // Steady default policy disables cut-cell state redistribution and uses consistent volume preconditioning
        lab::ViscousCfdConfig vc;
        vc.nx = 20; vc.ny = 14; vc.nz = 14; vc.max_outer_iters = 16;
        vc.stretch_farfield_grid = true;
        vc.airspeed_m_s = 35.0; vc.alpha_deg = 4.0;
        vc.ref_area_m2 = 0.30; vc.chord_ref_m = 0.25;
        const auto vres = lab::solve_viscous_3d_cfd(wv, wi, vc);
        LAB_CHECK(vres.valid && vres.numerical_admissibility_ok && vres.cut_cells > 0 && vres.actual_bl_prism_cells == 0);
        LAB_CHECK(vres.axis_bounds_valid && vres.mesh_mapping_verified && vres.redistribution_conservation_ok);
        LAB_CHECK(vres.min_dx_m > 0.0 && vres.max_dx_m > vres.min_dx_m &&
                  vres.redistribution_method_label == "None" &&
                  vres.stabilization_policy_label == "SteadyImplicitVolumePrecond");
        LAB_CHECK(std::isfinite(vres.cont_final.l2_norm) && std::isfinite(vres.recomputed_final_momentum_residual) &&
                  std::isfinite(vres.phys_mom_norm_l2) && std::isfinite(vres.cont_flux_projected.l2_norm));
        LAB_CHECK(vres.wall_y_plus_available && std::isfinite(vres.mean_y_plus) && std::isfinite(vres.min_wall_distance_m));
        LAB_CHECK(vres.mass_conservation_available && vres.momentum_conservation_available);
        LAB_CHECK(vres.executed_closure == "RANS_KW_SST" && vres.eddy_viscosity_enabled &&
                  vres.wall_function_active && vres.y_plus_applicable && !vres.fallback_occurred);

        // Laminar metadata contract: never report RANS SST / wall-function labels
        lab::ViscousCfdConfig vc_lam = vc;
        vc_lam.closure = lab::ViscousClosureMode::Laminar;
        vc_lam.airspeed_m_s = 1.0;
        const auto vres_lam = lab::solve_viscous_3d_cfd(wv, wi, vc_lam);
        LAB_CHECK(vres_lam.valid && vres_lam.executed_closure == "Laminar" &&
                  vres_lam.turbulence_model_label == "None_Laminar" &&
                  vres_lam.wall_treatment_label == "NoSlip_Viscous_Wall_Direct" &&
                  !vres_lam.eddy_viscosity_enabled && !vres_lam.wall_function_active &&
                  !vres_lam.y_plus_applicable && std::isfinite(vres_lam.molecular_viscosity_pa_s));

        // Explicit opt-in velocity redistribution remains supported with exact conservation verification
        lab::ViscousCfdConfig vc_red = vc;
        vc_red.enable_cut_cell_redistribution = true;
        const auto vres_red = lab::solve_viscous_3d_cfd(wv, wi, vc_red);
        LAB_CHECK(vres_red.valid && vres_red.redistribution_conservation_ok &&
                  vres_red.redistribution_method_label == "FirstOrder_OverlapWeighted_VelIncrement_Redistribution");

        // Backward-compatible legacy project JSON migration + NaN coefficient UI cache contract
        aerolab::EmbeddedCfdFeaCache empty_cache;
        LAB_CHECK(std::isnan(empty_cache.integrated_cl) && std::isnan(empty_cache.integrated_cd));
        aerolab::AircraftDesignParams mig_p;
        const bool legacy_ok = aerolab::WorkerIPC::load_project_payload_json(
            "{\"name\":\"legacy_drone\",\"aircraft_family\":\"multirotor\",\"rotor_count\":4,\"battery_cells_s\":6,\"payload_mass_kg\":0.5}",
            mig_p);
        LAB_CHECK(legacy_ok && mig_p.viscous_cfd_max_iters == 420 &&
                  std::abs(mig_p.viscous_cfd_cont_tol - 5e-4f) < 1e-7f &&
                  std::abs(mig_p.viscous_cfd_mom_tol - 1e-3f) < 1e-7f);
        mig_p.viscous_cfd_max_iters = 720;
        mig_p.viscous_cfd_mom_tol = 2e-4f;
        aerolab::WorkerIPC ipc_ser(std::filesystem::current_path());
        const std::string roundtrip_js = ipc_ser.build_project_payload_json(mig_p);
        aerolab::AircraftDesignParams rt_p;
        LAB_CHECK(aerolab::WorkerIPC::load_project_payload_json(roundtrip_js, rt_p));
        LAB_CHECK(rt_p.viscous_cfd_max_iters == 720 && std::abs(rt_p.viscous_cfd_mom_tol - 2e-4f) < 1e-7f);

        lab::UnstructuredCompRansConfig rc_ok;
        rc_ok.max_iters = 8; rc_ok.ref_area_m2 = 0.30; rc_ok.chord_ref_m = 0.25;
        const auto r_ok = lab::solve_unstructured_compressible_rans(m_ok, wv, wi, rc_ok);
        LAB_CHECK(r_ok.valid && r_ok.interior_face_conservation_verified && r_ok.redistribution_conservation_verified &&
                  !r_ok.redistribution_method_label.empty() && !r_ok.energy_convention_spec.empty());

        // Invalid ref_area_m2 == 0 refuses dimensionless coefficients cleanly
        lab::UnstructuredCompRansConfig rc_bad;
        rc_bad.max_iters = 8; rc_bad.ref_area_m2 = 0.0; rc_bad.chord_ref_m = 0.25;
        const auto r_badref = lab::solve_unstructured_compressible_rans(m_ok, wv, wi, rc_bad);
        LAB_CHECK(r_badref.valid && !r_badref.coeffs_available && std::isnan(r_badref.cl) && std::isnan(r_badref.cd));
    }

    // 14. Phase 2 Universal Engineering Document v2.0 Workbench & Roundtrip Verification
    {
        const auto tmp_wb = std::filesystem::temp_directory_path() / ("aerolab_wb_phase2_" + lab::generate_uuid_v4().substr(0, 8));
        std::filesystem::remove_all(tmp_wb);
        std::filesystem::create_directories(tmp_wb);

        aerolab::AppWorkbench wb;
        wb.init_headless_for_tests(tmp_wb);
        wb.set_no_python_mode(true);
        const std::string pid_a = wb.doc_meta.project_id;
        LAB_CHECK(lab::is_valid_uuid(pid_a));

        // Modify fields previously omitted by legacy flat serializer
        wb.params.fuselage_length_m = 2.15f;
        wb.params.fuselage_radius_m = 0.145f;
        wb.params.fea_fixed_face_ids = {1, 4, 7};
        wb.params.cfd_inlet_face_ids = {2};
        wb.params.cfd_outlet_face_ids = {5};
        wb.params.composite_plies.push_back({"T300_3K_TWILL", 30.0, 0.22});
        aerolab::InsertedLibraryPart ip;
        ip.instance_id = "inst_rot_test";
        ip.catalog_id = "motor_mn3508_kv380";
        ip.name = "MN3508 Test";
        ip.pos_m = {0.25f, -0.25f, 0.03f};
        ip.rot_deg = {5.0f, -10.0f, 35.0f};
        wb.params.inserted_parts.push_back(ip);
        wb.rebuild_geometry();

        // Inject a CURRENT evidence record bound to this engineering input
        lab::DocumentEvidenceRecord ev;
        ev.evidence_id = lab::generate_uuid_v4();
        ev.status = "CURRENT";
        ev.qualification_state = "DEVELOPMENT";
        ev.solver_id = "lab_core_viscous_cfd";
        ev.document_revision = wb.doc_meta.document_revision;
        ev.revision_id = wb.doc_meta.revision_id;
        ev.summary = "Smoke CFD verification record";
        wb.doc_meta.evidence_records.push_back(ev);

        // Save v1 -> edit presentation -> evidence MUST stay CURRENT
        wb.camera.yaw_deg = 73.0f;
        wb.shading_mode = aerolab::ShadingMode::SurfaceCp;
        wb.rebuild_geometry();
        LAB_CHECK(wb.doc_meta.evidence_records.size() == 1 && wb.doc_meta.evidence_records[0].status == "CURRENT");

        const auto proj_file = tmp_wb / "alpha_proj.v2.json";
        LAB_CHECK(wb.save_project_file(proj_file));
        LAB_CHECK(wb.save_version_snapshot("Initial Alpha Baseline"));

        // Edit physical input -> evidence transitions CURRENT -> STALE while preserved!
        wb.params.arm_length_m = 0.42f;
        wb.rebuild_geometry();
        LAB_CHECK(wb.doc_meta.evidence_records.size() == 1 && wb.doc_meta.evidence_records[0].status == "STALE");

        // Transactional fault injection on save leaves proj_file untouched
        const std::string pre_fault_bytes = [&]() {
            std::ifstream ifs(proj_file, std::ios::binary);
            return std::string((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
        }();
        lab::TransactionalFaultHook hook{lab::TransactionalFaultHook::Stage::BeforeAtomicReplace};
        LAB_CHECK(!wb.save_project_file(proj_file, &hook));
        const std::string post_fault_bytes = [&]() {
            std::ifstream ifs(proj_file, std::ios::binary);
            return std::string((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
        }();
        LAB_CHECK(pre_fault_bytes == post_fault_bytes);

        // Failed open does NOT corrupt currently loaded state
        const auto bad_file = tmp_wb / "bad_dup.json";
        {
            std::ofstream bfs(bad_file, std::ios::binary);
            bfs << "{\"document_version\":\"2.0\",\"metadata\":{\"project_id\":\"" << pid_a << "\",\"project_id\":\"" << pid_a << "\"}}";
        }
        LAB_CHECK(!wb.open_project_file(bad_file));
        LAB_CHECK(std::abs(wb.params.arm_length_m - 0.42f) < 1e-6f);

        // Copy preserves ID; Fork allocates brand-new UUIDv4 with lineage
        const auto copy_file = tmp_wb / "alpha_copy.v2.json";
        const auto fork_file = tmp_wb / "alpha_fork.v2.json";
        LAB_CHECK(wb.save_project_copy_preserving_id(copy_file));
        LAB_CHECK(wb.fork_project_to_file(fork_file, "Forked Alpha"));

        aerolab::AppWorkbench wb_reopen;
        wb_reopen.init_headless_for_tests(tmp_wb);
        LAB_CHECK(wb_reopen.open_project_file(proj_file));
        LAB_CHECK(wb_reopen.doc_meta.project_id == pid_a);
        LAB_CHECK(std::abs(wb_reopen.params.fuselage_length_m - 2.15f) < 1e-5f);
        LAB_CHECK(std::abs(wb_reopen.params.fuselage_radius_m - 0.145f) < 1e-5f);
        LAB_CHECK(wb_reopen.params.fea_fixed_face_ids == std::vector<int>({1, 4, 7}));
        LAB_CHECK(wb_reopen.params.cfd_inlet_face_ids == std::vector<int>({2}));
        LAB_CHECK(wb_reopen.params.cfd_outlet_face_ids == std::vector<int>({5}));
        LAB_CHECK(wb_reopen.params.composite_plies.size() == 9);
        LAB_CHECK(wb_reopen.params.inserted_parts.size() == 1);
        LAB_CHECK(std::abs(wb_reopen.params.inserted_parts[0].rot_deg[2] - 35.0f) < 1e-3f);
        LAB_CHECK(std::abs(wb_reopen.camera.yaw_deg - 73.0f) < 1e-3f);

        aerolab::AppWorkbench wb_fork;
        wb_fork.init_headless_for_tests(tmp_wb);
        LAB_CHECK(wb_fork.open_project_file(fork_file));
        LAB_CHECK(wb_fork.doc_meta.project_id != pid_a);
        LAB_CHECK(wb_fork.doc_meta.forked_from_project_id == pid_a);
        LAB_CHECK(wb_fork.params.project_name == "Forked Alpha");

        // Isolated versioning & recovery in pure --no-python mode
        const auto vers = wb_reopen.list_versions();
        LAB_CHECK(vers.size() == 1);
        LAB_CHECK(wb_fork.list_versions().empty());

        std::filesystem::remove_all(tmp_wb);
    }

    // 15. Phase 2 Final Acceptance Tests A-K: Lossless Native Roundtrip, Hierarchy, Assets, Lineage & Recovery Integrity
    {
        auto locate_repo_for_tests = []() -> std::filesystem::path {
            auto walk_up = [](std::filesystem::path p) -> std::filesystem::path {
                for (int i = 0; i < 8; ++i) {
                    if (!p.empty() && std::filesystem::exists(p / "data" / "benchmarks" / "assembly-200" / "project.json")) {
                        return p;
                    }
                    if (!p.has_parent_path() || p == p.parent_path()) break;
                    p = p.parent_path();
                }
                return {};
            };
            if (auto r = walk_up(std::filesystem::current_path()); !r.empty()) return r;
            return walk_up(std::filesystem::path(__FILE__).parent_path());
        };
        const auto repo_root = locate_repo_for_tests();
        LAB_CHECK(!repo_root.empty());

        const auto suite_root = std::filesystem::temp_directory_path() / ("aerolab_phase2_tests_ak_" + lab::generate_uuid_v4().substr(0, 8));
        std::filesystem::remove_all(suite_root);
        std::filesystem::create_directories(suite_root);

        auto read_str = [](const std::filesystem::path &p) -> std::string {
            std::ifstream ifs(p, std::ios::binary);
            LAB_CHECK(ifs.is_open());
            return std::string((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
        };

        // Test A: Asset-preserving native roundtrip using Benchmark200 (21 assets, 200 instances)
        {
            const auto b200_src = repo_root / "data" / "benchmarks" / "assembly-200" / "project.json";
            aerolab::AppWorkbench wb_a;
            wb_a.init_headless_for_tests(suite_root / "wb_bench_state");
            wb_a.set_no_python_mode(true);
            LAB_CHECK(wb_a.open_project_file(b200_src));
            LAB_CHECK(wb_a.doc_meta.geometry_assets.size() == 21);
            LAB_CHECK(wb_a.params.inserted_parts.size() == 200);
            const std::string eng_before = wb_a.doc_meta.engineering_input_sha256;
            const auto assets_before = wb_a.doc_meta.geometry_assets;

            const auto reloc_dir = suite_root / "reloc_bench200";
            const auto reloc_proj = reloc_dir / "bench200.v2.json";
            const auto reloc_save_res = wb_a.save_project_file_detailed(reloc_proj);
            if (reloc_save_res.status != lab::SaveStatus::CompleteSuccess) {
                std::cerr << "Test A reloc save failed: " << reloc_save_res.detail
                          << " | banner=" << wb_a.export_banner << "\n";
            }
            LAB_CHECK(reloc_save_res.status == lab::SaveStatus::CompleteSuccess);
            for (const auto &ga : assets_before) {
                LAB_CHECK(std::filesystem::exists(reloc_dir / std::filesystem::path(ga.path)));
            }

            aerolab::AppWorkbench wb_a2;
            wb_a2.init_headless_for_tests(suite_root / "wb_bench_state2");
            wb_a2.set_no_python_mode(true);
            LAB_CHECK(wb_a2.open_project_file(reloc_proj));
            LAB_CHECK(wb_a2.doc_meta.geometry_assets.size() == 21);
            LAB_CHECK(wb_a2.params.inserted_parts.size() == 200);
            LAB_CHECK(wb_a2.doc_meta.engineering_input_sha256 == eng_before);
            for (std::size_t i = 0; i < assets_before.size(); ++i) {
                LAB_CHECK(wb_a2.doc_meta.geometry_assets[i].id == assets_before[i].id);
                LAB_CHECK(wb_a2.doc_meta.geometry_assets[i].path == assets_before[i].path);
                LAB_CHECK(wb_a2.doc_meta.geometry_assets[i].sha256 == assets_before[i].sha256);
            }
        }

        // Tests B, C, D, E, H, I, J, K: Populated synthetic V2 fixture through full AppWorkbench workflow
        {
            const auto work_a = suite_root / "proj_work_a";
            std::filesystem::create_directories(work_a / "assets");
            const std::string step_bytes = "ISO-10303-21;HEADER;SYNTHETIC_WING_BAY;ENDSEC;DATA;ENDSEC;END-ISO-10303-21;";
            const std::string mesh_bytes = "{\"synthetic_mesh\":true,\"tris\":12}";
            const std::string step_sha = lab::sha256_hex_str(step_bytes);
            const std::string mesh_sha = lab::sha256_hex_str(mesh_bytes);
            LAB_CHECK(lab::atomic_write_file(work_a / "assets" / "wing_bay.step", step_bytes).ok);
            LAB_CHECK(lab::atomic_write_file(work_a / "assets" / "rib.mesh.json", mesh_bytes).ok);

            const std::string pid = lab::generate_uuid_v4();
            const std::string rid = lab::generate_uuid_v4();
            const std::string ev_id = lab::generate_uuid_v4();

            // Build populated synthetic V2 fixture first without evidence hash, compute exact H(E), then attach CURRENT evidence
            std::string doc_base_json = std::string(R"({
                "schema_id": "aeroforge.engineering_document.v2",
                "document_version": "2.0",
                "conventions": {
                    "units": "SI",
                    "world_frame": "local_right_handed_z_up",
                    "quaternion_order": "wxyz",
                    "rotation_convention": "active_hamilton",
                    "length_unit": "m", "mass_unit": "kg", "time_unit": "s",
                    "angle_unit": "rad", "temperature_unit": "K", "pressure_unit": "Pa", "force_unit": "N"
                },
                "metadata": {
                    "project_id": ")") + pid + R"(",
                    "name": "[SYNTHETIC_FIXTURE] Populated Assembly Twin",
                    "document_revision": 1,
                    "revision_id": ")" + rid + R"(",
                    "author": "test_runner"
                },
                "classification": {
                    "vehicle_family": "fixed_wing",
                    "design_template": null,
                    "benchmark_preset": null,
                    "native_family_enum": 1
                },
                "assembly": {
                    "part_definitions": [
                        {
                            "part_def_id": "def_bay",
                            "catalog_id": "cat_wing_bay",
                            "name": "Wing Bay",
                            "category": "Structures",
                            "shape": "structural_tube",
                            "mass_kg": 0.42,
                            "geometry_asset_id": "wing_bay_exact"
                        },
                        {
                            "part_def_id": "def_unused_spare",
                            "catalog_id": "cat_unused",
                            "name": "Intentionally Unreferenced Spare Def",
                            "category": "Spares",
                            "mass_kg": 0.15,
                            "geometry_asset_id": "rib_mesh"
                        }
                    ],
                    "instances": [
                        {
                            "instance_id": "inst_parent",
                            "part_def_id": "def_bay",
                            "name": "Root Bay",
                            "parent_instance_id": null,
                            "attached_body_id": "chassis",
                            "position_m": [1.0, 2.0, 0.0],
                            "orientation_wxyz": [-0.7071067811865476, 0.0, 0.0, -0.7071067811865475]
                        },
                        {
                            "instance_id": "inst_child",
                            "part_def_id": "def_bay",
                            "name": "Child Bracket",
                            "parent_instance_id": "inst_parent",
                            "attached_body_id": "gimbal",
                            "position_m": [1.0, 0.0, 0.0],
                            "orientation_wxyz": [1.0, 0.0, 0.0, 0.0]
                        }
                    ],
                    "bodies": [
                        {"id": "chassis", "name": "Airframe", "grounded": true, "parent_body_id": null},
                        {"id": "gimbal", "name": "Payload Bay", "grounded": false, "parent_body_id": "chassis"}
                    ],
                    "mechanical_mates": [
                        {"id": "m_pivot", "kind": "revolute", "parent_body": "chassis", "child_body": "gimbal", "drive_value": 12.5}
                    ],
                    "electrical_connections": [
                        {"id": "wire_hv_1", "source_node": "bat_main", "target_node": "esc_left", "wire_awg": 10, "length_m": 0.45, "net_name": "HV_BUS"}
                    ]
                },
                "geometry": {
                    "assets": [
                        {"id": "wing_bay_exact", "path": "assets/wing_bay.step", "sha256": ")" + step_sha + R"(", "role": "exact_geometry"},
                        {"id": "rib_mesh", "path": "assets/rib.mesh.json", "sha256": ")" + mesh_sha + R"(", "role": "display_mesh"}
                    ],
                    "legacy_parts": [{"name": "legacy_spar", "mass_kg": 0.3}],
                    "legacy_rotors": [{"position_m": [0.25, 0.0, 0.02], "spin_direction": 1}]
                },
                "experiment": {
                    "scenario": "synthetic_aero_struct_sweep",
                    "backend_id": "custom_synthetic_panel_solver",
                    "seed": 4242,
                    "parameters": {"mach": 0.22, "nested": {"tier": "fine", "tags": ["s1", "s2"]}}
                },
                "evidence_records": []
            })";
            auto doc_pop = lab::json::parse(doc_base_json);
            LAB_CHECK(doc_pop.has_value());
            const std::string eng_hash0 = lab::compute_v2_engineering_input_sha256(*doc_pop);

            lab::json::Value ev0{lab::json::Object{}};
            ev0.set("evidence_id", ev_id);
            ev0.set("status", "CURRENT");
            ev0.set("qualification_state", "SYNTHETIC");
            ev0.set("solver_id", "custom_synthetic_panel_solver");
            ev0.set("document_revision", 1);
            ev0.set("revision_id", rid);
            ev0.set("engineering_input_sha256", eng_hash0);
            ev0.set("summary", "Synthetic baseline run [SYNTHETIC]");
            lab::json::Value met0{lab::json::Object{}};
            met0.set("cl", 0.842);
            met0.set("cd", 0.0391);
            met0.set("cells", 32000);
            ev0.set("metrics", std::move(met0));
            ev0.set("artifacts", lab::json::Array{"results/polar.csv", "fields/cp.vtu"});
            doc_pop->set("evidence_records", lab::json::Array{ev0});

            const auto pop_path = work_a / "populated.v2.json";
            LAB_CHECK(lab::atomic_write_file(pop_path, lab::json::serialize_pretty(*doc_pop)).ok);

            // Test B & E: Native Open -> Unchanged Save -> Reopen semantic + fingerprint + hierarchy equality
            aerolab::AppWorkbench wb_b;
            wb_b.init_headless_for_tests(suite_root / "wb_state_b");
            wb_b.set_no_python_mode(true);
            LAB_CHECK(wb_b.open_project_file(pop_path));
            LAB_CHECK(wb_b.doc_meta.engineering_input_sha256 == eng_hash0);
            LAB_CHECK(wb_b.doc_meta.evidence_records.size() == 1 && wb_b.doc_meta.evidence_records[0].status == "CURRENT");

            // Verify Test E nested scene transform (root_p at (1,2,0) rotated +90 deg Z + child (1,0,0) -> (1,3,0))
            bool found_child_in_scene = false;
            for (const auto &ap : wb_b.scene.assembly_parts) {
                if (ap.name == "Child Bracket") {
                    found_child_in_scene = true;
                    LAB_CHECK(std::abs(ap.position_m[0] - 1.0) < 1e-4);
                    LAB_CHECK(std::abs(ap.position_m[1] - 3.0) < 1e-4);
                    LAB_CHECK(std::abs(ap.position_m[2] - 0.0) < 1e-4);
                }
            }
            LAB_CHECK(found_child_in_scene);

            const auto roundtrip_dir = suite_root / "proj_work_rt";
            const auto roundtrip_path = roundtrip_dir / "populated_rt.v2.json";
            LAB_CHECK(wb_b.save_project_file(roundtrip_path));
            LAB_CHECK(std::filesystem::exists(roundtrip_dir / "assets" / "wing_bay.step"));
            LAB_CHECK(std::filesystem::exists(roundtrip_dir / "assets" / "rib.mesh.json"));

            const auto saved_rt_json = lab::json::parse(read_str(roundtrip_path));
            LAB_CHECK(saved_rt_json.has_value());
            LAB_CHECK(lab::compute_v2_engineering_input_sha256(*saved_rt_json) == eng_hash0);
            LAB_CHECK(saved_rt_json->find("geometry")->find("assets")->as_array()->size() == 2);
            LAB_CHECK(saved_rt_json->find("geometry")->find("legacy_parts")->as_array()->size() == 1);
            LAB_CHECK(saved_rt_json->find("geometry")->find("legacy_rotors")->as_array()->size() == 1);
            LAB_CHECK(saved_rt_json->find("assembly")->find("part_definitions")->as_array()->size() == 2);
            LAB_CHECK((*saved_rt_json->find("assembly")->find("part_definitions")->as_array())[1].find("part_def_id")->get_string() == "def_unused_spare");
            LAB_CHECK((*saved_rt_json->find("assembly")->find("part_definitions")->as_array())[0].find("geometry_asset_id")->get_string() == "wing_bay_exact");
            LAB_CHECK(saved_rt_json->find("assembly")->find("electrical_connections")->as_array()->size() == 1);
            LAB_CHECK((*saved_rt_json->find("assembly")->find("instances")->as_array())[1].find("parent_instance_id")->get_string() == "inst_parent");
            // Exact quaternion sign preserved on unchanged parent instance
            double qw0 = 0.0;
            LAB_CHECK((*(*saved_rt_json->find("assembly")->find("instances")->as_array())[0].find("orientation_wxyz")->as_array())[0].try_double(qw0) && qw0 < 0.0);
            double mach_val = 0.0;
            LAB_CHECK(saved_rt_json->find("experiment")->find("parameters")->find("mach")->try_double(mach_val) && std::abs(mach_val - 0.22) < 1e-12);
            LAB_CHECK(saved_rt_json->find("evidence_records")->as_array()->size() == 1);
            LAB_CHECK((*saved_rt_json->find("evidence_records")->as_array())[0].find("status")->get_string() == "CURRENT");
            LAB_CHECK((*saved_rt_json->find("evidence_records")->as_array())[0].find("artifacts")->as_array()->size() == 2);
            double cl_val = 0.0;
            LAB_CHECK((*saved_rt_json->find("evidence_records")->as_array())[0].find("metrics")->find("cl")->try_double(cl_val) && std::abs(cl_val - 0.842) < 1e-12);

            // Reopen in fresh AppWorkbench & test SE(3) world poses
            aerolab::AppWorkbench wb_rt;
            wb_rt.init_headless_for_tests(suite_root / "wb_state_rt");
            wb_rt.set_no_python_mode(true);
            LAB_CHECK(wb_rt.open_project_file(roundtrip_path));
            std::map<std::string, lab::RigidTransform3D> wposes;
            LAB_CHECK(lab::compute_assembly_world_transforms(*saved_rt_json, wposes));
            LAB_CHECK(std::abs(wposes.at("inst_child").position_m[0] - 1.0) < 1e-6);
            LAB_CHECK(std::abs(wposes.at("inst_child").position_m[1] - 3.0) < 1e-6);

            // Test D: Presentation-only edit preserves H(E) & CURRENT evidence
            wb_rt.camera.yaw_deg = 123.5f;
            wb_rt.shading_mode = aerolab::ShadingMode::ZebraStripes;
            wb_rt.section_cut.enabled = true;
            wb_rt.rebuild_geometry();
            LAB_CHECK(wb_rt.save_project_file(roundtrip_path));
            const auto after_pres = lab::json::parse(read_str(roundtrip_path));
            LAB_CHECK(after_pres.has_value());
            LAB_CHECK(lab::compute_v2_engineering_input_sha256(*after_pres) == eng_hash0);
            LAB_CHECK((*after_pres->find("evidence_records")->as_array())[0].find("status")->get_string() == "CURRENT");

            // Test J (save v1 with CURRENT evidence & metrics/artifacts) BEFORE engineering edit
            LAB_CHECK(wb_rt.save_version_snapshot("Pre-edit CURRENT snapshot"));

            // Test C: Edit single supported field (wingspan_m), preserve ALL unrelated fields & mark evidence STALE
            wb_rt.params.wingspan_m = 3.45f;
            wb_rt.rebuild_geometry();
            LAB_CHECK(wb_rt.save_project_file(roundtrip_path));
            const auto after_edit = lab::json::parse(read_str(roundtrip_path));
            LAB_CHECK(after_edit.has_value());
            LAB_CHECK(lab::compute_v2_engineering_input_sha256(*after_edit) != eng_hash0);
            LAB_CHECK(after_edit->find("assembly")->find("electrical_connections")->as_array()->size() == 1);
            LAB_CHECK(after_edit->find("assembly")->find("part_definitions")->as_array()->size() == 2);
            LAB_CHECK(after_edit->find("geometry")->find("assets")->as_array()->size() == 2);
            LAB_CHECK((*after_edit->find("evidence_records")->as_array())[0].find("status")->get_string() == "STALE");
            LAB_CHECK((*after_edit->find("evidence_records")->as_array())[0].find("metrics")->find("cl")->try_double(cl_val) && std::abs(cl_val - 0.842) < 1e-12);

            // Test I: Copy (preserves ID, keeps active path, stages assets), Fork (new ID + lineage + assets + evidence)
            const auto copy_file = suite_root / "copy_dir" / "copy.v2.json";
            const auto fork_file = suite_root / "fork_dir" / "fork.v2.json";
            LAB_CHECK(wb_rt.save_project_copy_preserving_id(copy_file));
            LAB_CHECK(wb_rt.doc_meta.active_file_path == roundtrip_path.string());
            LAB_CHECK(std::filesystem::exists(suite_root / "copy_dir" / "assets" / "wing_bay.step"));
            LAB_CHECK(wb_rt.fork_project_to_file(fork_file, "Forked Synthetic"));
            LAB_CHECK(std::filesystem::exists(suite_root / "fork_dir" / "assets" / "wing_bay.step"));
            aerolab::AppWorkbench wb_fork_check;
            wb_fork_check.init_headless_for_tests(suite_root / "wb_state_fork");
            wb_fork_check.set_no_python_mode(true);
            LAB_CHECK(wb_fork_check.open_project_file(fork_file));
            LAB_CHECK(wb_fork_check.doc_meta.project_id != pid);
            LAB_CHECK(wb_fork_check.doc_meta.forked_from_project_id == pid);
            LAB_CHECK(wb_fork_check.doc_meta.forked_from_revision_id == wb_rt.doc_meta.revision_id);
            LAB_CHECK(wb_fork_check.doc_meta.evidence_records.size() == 1);
            LAB_CHECK(wb_fork_check.doc_meta.evidence_records[0].artifacts.size() == 2);

            // Test K: Restore historical version does NOT redirect active_file_path to versions/ & refuses overwrite of immutable snapshot
            const auto vers = wb_rt.list_versions();
            LAB_CHECK(vers.size() == 1);
            const auto v1_hist_path = (suite_root / "wb_state_rt" / ".local" / "state" / std::filesystem::path(vers[0].path));
            const std::string v1_hist_bytes = read_str(v1_hist_path);
            LAB_CHECK(!wb_rt.save_project_file(v1_hist_path));
            LAB_CHECK(read_str(v1_hist_path) == v1_hist_bytes);
            LAB_CHECK(wb_rt.restore_version_snapshot(vers[0]));
            LAB_CHECK(wb_rt.doc_meta.active_file_path == roundtrip_path.string());
            LAB_CHECK(wb_rt.doc_meta.evidence_records[0].status == "CURRENT");
            LAB_CHECK(wb_rt.save_project_file(roundtrip_path));
            LAB_CHECK(read_str(v1_hist_path) == v1_hist_bytes);

            // Test H (native partial failure propagation & Phase 2 stale-writer safeguard before primary file publication)
            lab::RecoveryFaultHook rfail{lab::RecoveryFaultHook::Stage::AfterManifestBeforeCommitPointer};
            const auto partial = wb_rt.save_project_file_detailed(roundtrip_path, nullptr, &rfail);
            LAB_CHECK(partial.status == lab::SaveStatus::PartialRecoveryFailed);
            LAB_CHECK(partial.main_document_saved);
            LAB_CHECK(!partial.recovery_snapshot_saved);
            LAB_CHECK(!partial.conflict_detected);

            // An external partial write has no canonical hash. Never overwrite it on Save.
            const auto before_external_write = read_str(roundtrip_path);
            for (const std::string external : {std::string("{\"incomplete\":"), std::string{}}) {
                {
                    std::ofstream file(roundtrip_path, std::ios::binary | std::ios::trunc);
                    file << external;
                    file.close();
                    LAB_CHECK(file.good());
                }
                const auto blocked = wb_rt.save_project_file_detailed(roundtrip_path);
                LAB_CHECK(blocked.status == lab::SaveStatus::Failed && blocked.conflict_detected);
                LAB_CHECK(!blocked.main_document_saved && !blocked.recovery_snapshot_saved);
                LAB_CHECK(read_str(roundtrip_path) == external);
            }
            {
                std::ofstream file(roundtrip_path, std::ios::binary | std::ios::trunc);
                file << before_external_write;
                file.close();
                LAB_CHECK(file.good());
            }

            // Sequential stale-session safeguard: Session A saves RA; Session B from R0 MUST fail BEFORE modifying RA on disk
            aerolab::AppWorkbench wb_sess1, wb_sess2;
            wb_sess1.init_headless_for_tests(suite_root / "wb_shared_state");
            wb_sess1.set_no_python_mode(true);
            wb_sess2.init_headless_for_tests(suite_root / "wb_shared_state");
            wb_sess2.set_no_python_mode(true);
            LAB_CHECK(wb_sess1.open_project_file(roundtrip_path));
            LAB_CHECK(wb_sess2.open_project_file(roundtrip_path));
            wb_sess1.params.wingspan_m = 4.1f;
            wb_sess1.rebuild_geometry();
            const auto s1_res = wb_sess1.save_project_file_detailed(roundtrip_path);
            LAB_CHECK(s1_res.status == lab::SaveStatus::CompleteSuccess);
            const std::string ra_bytes = read_str(roundtrip_path);
            const std::string ra_sha = lab::sha256_hex_str(ra_bytes);

            wb_sess2.params.wingspan_m = 4.9f;
            wb_sess2.rebuild_geometry();
            const auto s2_res = wb_sess2.save_project_file_detailed(roundtrip_path);
            LAB_CHECK(s2_res.status == lab::SaveStatus::Failed);
            LAB_CHECK(s2_res.conflict_detected);
            LAB_CHECK(!s2_res.main_document_saved);
            LAB_CHECK(!s2_res.recovery_snapshot_saved);
            LAB_CHECK(read_str(roundtrip_path) == ra_bytes);
            LAB_CHECK(lab::sha256_hex_str(read_str(roundtrip_path)) == ra_sha);

            // Genuinely overlapping concurrent threads saving from same base revision:
            // exactly one wins and writes disk cleanly; the loser is rejected without touching winner bytes.
            aerolab::AppWorkbench wb_race1, wb_race2;
            wb_race1.init_headless_for_tests(suite_root / "wb_shared_state");
            wb_race1.set_no_python_mode(true);
            wb_race2.init_headless_for_tests(suite_root / "wb_shared_state");
            wb_race2.set_no_python_mode(true);
            LAB_CHECK(wb_race1.open_project_file(roundtrip_path));
            LAB_CHECK(wb_race2.open_project_file(roundtrip_path));
            wb_race1.params.wingspan_m = 5.25f;
            wb_race1.rebuild_geometry();
            wb_race2.params.wingspan_m = 6.75f;
            wb_race2.rebuild_geometry();
            lab::SaveOperationResult r1_res{}, r2_res{};
            std::thread t1([&]() { r1_res = wb_race1.save_project_file_detailed(roundtrip_path); });
            std::thread t2([&]() { r2_res = wb_race2.save_project_file_detailed(roundtrip_path); });
            t1.join();
            t2.join();
            const bool one_ok = (r1_res.status == lab::SaveStatus::CompleteSuccess) !=
                                (r2_res.status == lab::SaveStatus::CompleteSuccess);
            const bool one_conflict = (r1_res.status == lab::SaveStatus::Failed && r1_res.conflict_detected && !r1_res.main_document_saved) !=
                                      (r2_res.status == lab::SaveStatus::Failed && r2_res.conflict_detected && !r2_res.main_document_saved);
            LAB_CHECK(one_ok && one_conflict);
            aerolab::AppWorkbench wb_race_chk;
            wb_race_chk.init_headless_for_tests(suite_root / "wb_race_chk");
            wb_race_chk.set_no_python_mode(true);
            LAB_CHECK(wb_race_chk.open_project_file(roundtrip_path));
            const float expected_span = (r1_res.status == lab::SaveStatus::CompleteSuccess) ? 5.25f : 6.75f;
            LAB_CHECK(std::abs(wb_race_chk.params.wingspan_m - expected_span) < 1e-4f);
        }

        lab::remove_all_long_safe(suite_root);
    }

    // 10. Original Phase 3: Professional CAD, Preview Classification, Sketch Solver, SE(3) Orientation, Mates & STEP Units
    {
        const auto p3_root = std::filesystem::temp_directory_path() / "aerolab_phase3_cad_suite";
        lab::remove_all_long_safe(p3_root);
        std::filesystem::create_directories(p3_root);

        // A. Preview vs Authoritative Geometry Classification & Scientific Solver Refusal + Last-Valid Retention
        aerolab::AppWorkbench wb_p3;
        wb_p3.init_headless_for_tests(p3_root / "wb");
        wb_p3.set_no_python_mode(true);
        wb_p3.params.family = aerolab::VehicleFamily::CustomPart;
        wb_p3.params.active_part.sketch_kind = aerolab::SketchShapeKind::FreeformBrep;
        wb_p3.params.active_part.freeform_mode = true;
        aerolab::init_default_freeform_sketch(wb_p3.params.active_part);
        wb_p3.brep_cache = aerolab::FreeformBrepCache{}; // Pending / no OCCT B-rep yet
        wb_p3.rebuild_geometry();
        LAB_CHECK(wb_p3.scene.has_approximate_preview_geometry);
        LAB_CHECK(!wb_p3.scene.has_authoritative_custom_mass);
        LAB_CHECK(wb_p3.scene.custom_part_mass_kg == 0.0);
        LAB_CHECK(wb_p3.scene.assembly_parts.empty());
        LAB_CHECK(wb_p3.scene.custom_part_validity == aerolab::GeometryValidityStatus::Pending);
        wb_p3.run_conformal_3d_arbitrary_solve_cpp();
        wb_p3.wait_for_native_solver();
        LAB_CHECK(!wb_p3.cfd_fea_cache.has_field);
        LAB_CHECK(wb_p3.export_banner.find("Refused") != std::string::npos);

        // Load a valid OCCT mesh payload, then simulate a subsequent failing OCCT rebuild and verify retention + recovery
        const std::filesystem::path valid_mesh_p = p3_root / "valid_occt.json";
        {
            std::ofstream ofs(valid_mesh_p);
            ofs << occt_test_payload(aerolab::compute_design_revision_hash(wb_p3.params));
        }
        LAB_CHECK(aerolab::load_occt_mesh_json(valid_mesh_p, wb_p3.brep_cache));
        LAB_CHECK(wb_p3.brep_cache.validity_status == aerolab::GeometryValidityStatus::ValidAuthoritative);
        LAB_CHECK(wb_p3.brep_cache.last_valid_available);
        wb_p3.rebuild_geometry();
        LAB_CHECK(!wb_p3.scene.has_approximate_preview_geometry);
        LAB_CHECK(wb_p3.scene.has_authoritative_custom_mass);
        LAB_CHECK(std::abs(wb_p3.scene.custom_part_mass_kg - 0.45) < 1e-6);

        // A same-revision rebuild that cannot start must immediately revoke analysis authority.
        const auto before_retry = wb_p3.doc_meta.engineering_input_sha256;
        wb_p3.trigger_freeform_occt_build();
        LAB_CHECK(wb_p3.doc_meta.engineering_input_sha256 == before_retry);
        LAB_CHECK(wb_p3.brep_cache.validity_status == aerolab::GeometryValidityStatus::Failed);
        LAB_CHECK(!wb_p3.analysis_scene.has_authoritative_custom_mass);
        LAB_CHECK(wb_p3.analysis_scene.has_approximate_preview_geometry);
        LAB_CHECK(wb_p3.brep_cache.last_valid_available);
        wb_p3.run_nonlinear_fea_cpp();
        LAB_CHECK(wb_p3.export_banner.find("non-authoritative preview") != std::string::npos);

        const std::filesystem::path fail_mesh_p = p3_root / "fail_occt.json";
        {
            std::ofstream ofs(fail_mesh_p);
            ofs << "{\"ok\": false, \"error\": \"Self-intersecting fillet radius\"}";
        }
        LAB_CHECK(!aerolab::load_occt_mesh_json(fail_mesh_p, wb_p3.brep_cache));
        LAB_CHECK(wb_p3.brep_cache.validity_status == aerolab::GeometryValidityStatus::Failed);
        LAB_CHECK(!wb_p3.brep_cache.has_occt_mesh);
        LAB_CHECK(wb_p3.brep_cache.last_valid_available);
        wb_p3.rebuild_geometry();
        LAB_CHECK(wb_p3.scene.custom_part_validity == aerolab::GeometryValidityStatus::Failed);
        LAB_CHECK(wb_p3.scene.custom_part_mass_kg == 0.0);
        LAB_CHECK(aerolab::restore_last_valid_brep_cache(wb_p3.brep_cache));
        wb_p3.rebuild_geometry();
        LAB_CHECK(wb_p3.scene.has_authoritative_custom_mass);
        LAB_CHECK(std::abs(wb_p3.scene.custom_part_mass_kg - 0.45) < 1e-6);

        // B. 2D Sketch Solver 5-Way Classification + Preserve Last Valid on Contradiction
        {
            aerolab::FreeformSketchState sk;
            sk.entities = {{"l0", aerolab::FreeformEntityKind::Line, false, true, 0.0f, 0.0f, 0.08f, 0.0f}};
            sk.constraints = {{aerolab::FreeformConstraintKind::Horizontal, "l0"}};
            LAB_CHECK(aerolab::solve_sketch_constraints_cpp(sk));
            LAB_CHECK(sk.constraint_status == aerolab::SketchConstraintStatus::UnderConstrained);
            LAB_CHECK(sk.dof == 3);

            sk.constraints = {
                {aerolab::FreeformConstraintKind::Fixed, "l0", "", 0, 0, 0.0f, 0.0f, 0.0f},
                {aerolab::FreeformConstraintKind::Horizontal, "l0"},
                {aerolab::FreeformConstraintKind::Length, "l0", "", 0, 0, 0.12f},
            };
            LAB_CHECK(aerolab::solve_sketch_constraints_cpp(sk));
            LAB_CHECK(sk.constraint_status == aerolab::SketchConstraintStatus::FullyConstrained);
            LAB_CHECK(sk.dof == 0);
            LAB_CHECK(std::abs(sk.entities[0].x1 - 0.12f) < 1e-4f);

            // Compatibly redundant constraint (duplicate horizontal) -> converges & classified RedundantlyConstrained
            sk.constraints.push_back({aerolab::FreeformConstraintKind::Horizontal, "l0"});
            LAB_CHECK(aerolab::solve_sketch_constraints_cpp(sk));
            LAB_CHECK(sk.constraint_status == aerolab::SketchConstraintStatus::RedundantlyConstrained);
            LAB_CHECK(sk.redundant_constraints >= 1);

            // Contradictory length -> MUST reject without modifying valid l0 length (0.12 m)
            sk.constraints.push_back({aerolab::FreeformConstraintKind::Length, "l0", "", 0, 0, 0.25f});
            LAB_CHECK(!aerolab::solve_sketch_constraints_cpp(sk));
            LAB_CHECK(sk.constraint_status == aerolab::SketchConstraintStatus::Inconsistent);
            LAB_CHECK(sk.preserved_last_valid_on_fail);
            LAB_CHECK(std::abs(sk.entities[0].x1 - 0.12f) < 1e-4f);

            // Singular degenerate zero-rank geometry
            aerolab::FreeformSketchState sk_sing;
            sk_sing.entities = {{"l0", aerolab::FreeformEntityKind::Line, false, true, 0.0f, 0.0f, 0.0f, 0.0f}};
            sk_sing.constraints = {{aerolab::FreeformConstraintKind::Perpendicular, "l0", "l0"}};
            LAB_CHECK(!aerolab::solve_sketch_constraints_cpp(sk_sing) || sk_sing.constraint_status == aerolab::SketchConstraintStatus::Singular);
        }

        // C. Section 14 Exact Deterministic SE(3) Assembly Transform & Authoritative Dimension Preservation
        {
            aerolab::AircraftDesignParams ap;
            ap.family = aerolab::VehicleFamily::FixedWing;
            aerolab::InsertedLibraryPart parent_b;
            parent_b.instance_id = "parent_box";
            parent_b.name = "ParentMount";
            parent_b.shape = lab::StandardPartShape::PcbModule;
            parent_b.pos_m = {1.0f, 2.0f, 0.0f};
            parent_b.has_orientation_quat = true;
            const double c45 = std::cos(3.14159265358979323846 * 0.25);
            parent_b.orientation_wxyz = {c45, 0.0, 0.0, c45}; // Rz(90 deg)
            parent_b.length_mm = 100.0f;
            parent_b.width_mm = 100.0f;
            parent_b.height_mm = 100.0f;

            aerolab::InsertedLibraryPart child_b;
            child_b.instance_id = "child_box";
            child_b.parent_instance_id = "parent_box";
            child_b.name = "ChildSensor";
            child_b.shape = lab::StandardPartShape::PcbModule;
            child_b.pos_m = {1.0f, 0.0f, 0.0f}; // t_C = (1, 0, 0) -> world origin (1, 3, 0)
            child_b.has_orientation_quat = true;
            child_b.orientation_wxyz = {1.0, 0.0, 0.0, 0.0};
            child_b.length_mm = 400.0f; // local p_C = (+0.2, 0, 0) -> p_W = (1, 3.2, 0), v_W = (0, 1, 0)
            child_b.width_mm = 200.0f;
            child_b.height_mm = 100.0f;

            // Unclamped long boom (800 mm, previously truncated at 450 mm) and small M3 bolt (od=3mm, previously inflated to 8mm)
            aerolab::InsertedLibraryPart long_tube;
            long_tube.instance_id = "long_tube";
            long_tube.name = "LongTube";
            long_tube.shape = lab::StandardPartShape::StructuralTube;
            long_tube.pos_m = {10.0f, 0.0f, 0.0f};
            long_tube.od_mm = 16.0f;
            long_tube.length_mm = 800.0f;

            aerolab::InsertedLibraryPart m3_bolt;
            m3_bolt.instance_id = "m3_bolt";
            m3_bolt.name = "M3Bolt";
            m3_bolt.shape = lab::StandardPartShape::FastenerBolt;
            m3_bolt.pos_m = {-10.0f, 0.0f, 0.0f};
            m3_bolt.od_mm = 3.0f;
            m3_bolt.length_mm = 10.0f;

            const auto base_scene = aerolab::build_cad_scene(ap);
            const std::size_t base_v_count = base_scene.vertices.size();
            ap.inserted_parts = {parent_b, child_b, long_tube, m3_bolt};
            const auto asm_scene = aerolab::build_cad_scene(ap);

            bool found_pw = false;
            float max_tube_x = -1e9f, min_tube_x = 1e9f;
            float max_bolt_rad = 0.0f;
            for (std::size_t vi = base_v_count; vi < asm_scene.vertices.size(); ++vi) {
                const auto &v = asm_scene.vertices[vi];
                if (std::abs(v.py - 3.2f) < 1e-4f && std::abs(v.px - 1.0f) < 0.15f && std::abs(v.ny - 1.0f) < 1e-4f &&
                    std::abs(v.nx) < 1e-4f && std::abs(v.nz) < 1e-4f) {
                    found_pw = true;
                }
                if (v.px > 5.0f) {
                    max_tube_x = std::max(max_tube_x, v.px);
                    min_tube_x = std::min(min_tube_x, v.px);
                }
                if (v.px < -5.0f) {
                    max_bolt_rad = std::max(max_bolt_rad, std::hypot(v.px + 10.0f, v.py));
                }
            }
            LAB_CHECK(found_pw);
            LAB_CHECK((max_tube_x - min_tube_x) > 0.795f); // exact 0.800 m preserved (not clamped to 0.45 m!)
            LAB_CHECK(max_bolt_rad < 0.0025f);              // M3 bolt head (0.55*0.003=0.00165 m), not inflated to 0.0044 m!
        }

        // D. Mechanical Mates: Inconsistent Loop & Disconnected Subassembly Detection
        {
            std::vector<lab::RigidBodyNode> bodies{
                {"b0", "Base", 1.0, {0.05, 0.05, 0.02}, true},
                {"b1", "Link1", 0.3, {0.05, 0.02, 0.02}, false},
                {"iso", "FloatingPart", 0.2, {0.02, 0.02, 0.02}, false},
            };
            std::vector<lab::MechanicalMateSpec> bad_loop{
                {"m01", lab::MateKind::Rigid, "b0", "b1", {0.2, 0, 0}, {0, 0, 0}},
                {"m_bad", lab::MateKind::Rigid, "b0", "b1", {0.5, 0, 0}, {0, 0, 0}}, // 300 mm closing conflict
            };
            const auto sol_bad = lab::solve_mechanical_mates(bodies, bad_loop);
            LAB_CHECK(!sol_bad.valid);
            LAB_CHECK(sol_bad.has_inconsistent_loop);
            LAB_CHECK(sol_bad.max_loop_error_mm > 290.0);
            LAB_CHECK(sol_bad.disconnected_body_count == 1);
            LAB_CHECK(sol_bad.disconnected_bodies.size() == 1 && sol_bad.disconnected_bodies[0] == "iso");
        }

        // E. STEP AP214 Explicit Units (mm->m) & Benchmarks 200 / 2000 Rebuild + Save/Open Timing
        {
            const std::string step_mm =
                "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n"
                "#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));\n"
                "#10=CARTESIAN_POINT('',(0,0,0));#11=VERTEX_POINT('',#10);\n"
                "#12=CARTESIAN_POINT('',(200,0,0));#13=VERTEX_POINT('',#12);\n"
                "#14=CARTESIAN_POINT('',(200,100,0));#15=VERTEX_POINT('',#14);\n"
                "#16=CARTESIAN_POINT('',(0,100,0));#17=VERTEX_POINT('',#16);\n"
                "#18=EDGE_CURVE('',#11,#13,$,.T.);#19=EDGE_CURVE('',#13,#15,$,.T.);"
                "#20=EDGE_CURVE('',#15,#17,$,.T.);#21=EDGE_CURVE('',#17,#11,$,.T.);\n"
                "#22=ORIENTED_EDGE('',*,*,#18,.T.);#23=ORIENTED_EDGE('',*,*,#19,.T.);"
                "#24=ORIENTED_EDGE('',*,*,#20,.T.);#25=ORIENTED_EDGE('',*,*,#21,.T.);\n"
                "#26=EDGE_LOOP('',(#22,#23,#24,#25));#27=FACE_OUTER_BOUND('',#26,.T.);\n"
                "ENDSEC;\nEND-ISO-10303-21;\n";
            const auto mm_body = lab::import_step_ap214_to_mesh(step_mm);
            LAB_CHECK(mm_body.valid && !mm_body.verts.empty());
            double max_x = 0.0;
            for (const auto &v : mm_body.verts) max_x = std::max<double>(max_x, v[0]);
            LAB_CHECK(std::abs(max_x - 0.200) < 1e-5); // 200 mm scaled cleanly to 0.200 m

            const auto measure_bench = [&](aerolab::VehicleFamily fam, const char *label) {
                aerolab::AircraftDesignParams bp;
                bp.family = fam;
                const auto t0 = std::chrono::steady_clock::now();
                const auto bsc = aerolab::build_cad_scene(bp);
                const auto t1 = std::chrono::steady_clock::now();
                aerolab::AppWorkbench bwb;
                bwb.init_headless_for_tests(p3_root / label);
                bwb.set_no_python_mode(true);
                bwb.params.family = fam;
                bwb.rebuild_geometry();
                const auto fp = p3_root / (std::string(label) + ".aerolab.json");
                const auto t2 = std::chrono::steady_clock::now();
                LAB_CHECK(bwb.save_project_file(fp));
                const auto t3 = std::chrono::steady_clock::now();
                LAB_CHECK(bwb.open_project_file(fp));
                const auto t4 = std::chrono::steady_clock::now();
                const double build_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
                const double save_ms = std::chrono::duration<double, std::milli>(t3 - t2).count();
                const double open_ms = std::chrono::duration<double, std::milli>(t4 - t3).count();
                std::cout << "[BENCH] " << label << " | verts=" << bsc.vertices.size()
                          << " tris=" << bsc.indices.size() / 3
                          << " instances=" << bsc.instances.size()
                          << " build_ms=" << build_ms
                          << " save_ms=" << save_ms
                          << " open_ms=" << open_ms << "\n";
                LAB_CHECK(!bsc.vertices.empty());
                LAB_CHECK(build_ms < 5000.0);
            };
            measure_bench(aerolab::VehicleFamily::Benchmark200, "Benchmark200");
            measure_bench(aerolab::VehicleFamily::Benchmark2000, "Benchmark2000");

            // Regression: deep (>270 char) recovery staging path across Win32 MAX_PATH boundary
            const std::filesystem::path deep_root = p3_root /
                "win32_max_path_regression_0123456789abcdef_0123456789abcdef" /
                "nested_segment_0123456789abcdef_0123456789abcdef_tier3_longpath";
            const std::filesystem::path deep_file = deep_root / "deep_part_roundtrip.v2.json";
            const auto deep_snap_probe = deep_root / "wb_state_long_root_0123456789_0123456789abcdef" / ".local" / "state" / "recovery" /
                "00000000-0000-4000-8000-000000000000" / ".s12345_1" / "snapshot.v2.json";
            LAB_CHECK(deep_snap_probe.wstring().size() > 270);
            aerolab::AppWorkbench wb_deep;
            wb_deep.init_headless_for_tests(deep_root / "wb_state_long_root_0123456789_0123456789abcdef");
            wb_deep.set_no_python_mode(true);
            wb_deep.params.family = aerolab::VehicleFamily::Benchmark200;
            wb_deep.rebuild_geometry();
            const auto deep_res = wb_deep.save_project_file_detailed(deep_file);
            if (deep_res.status != lab::SaveStatus::CompleteSuccess) {
                std::cerr << "Deep path save failed: " << deep_res.detail << "\n";
            }
            LAB_CHECK(deep_res.status == lab::SaveStatus::CompleteSuccess);
            LAB_CHECK(wb_deep.open_project_file(deep_file));
            lab::remove_all_long_safe(p3_root / "win32_max_path_regression_0123456789abcdef_0123456789abcdef");
        }

        lab::remove_all_long_safe(p3_root);
    }

    // 9. Native Custom-Invention Project Workflow (create -> run -> modify -> compare -> save & reopen)
    {
        const std::filesystem::path inv_dir = std::filesystem::temp_directory_path() / "aerolab_native_invention_phase9";
        lab::remove_all_long_safe(inv_dir);
        std::filesystem::create_directories(inv_dir);

        aerolab::AircraftDesignParams cp;
        cp.project_name = "Custom_Civilian_Survey_VTOL";
        cp.family = aerolab::VehicleFamily::VTOL;
        cp.frame_mass_kg = 1.4f;
        cp.battery_mass_kg = 0.8f;
        cp.payload_mass_kg = 0.5f;
        cp.motor_mass_kg = 0.12f;
        cp.rotor_count = 4;
        cp.arm_length_m = 0.42f;
        cp.wingspan_m = 1.80f;
        cp.root_chord_m = 0.24f;
        cp.tip_chord_m = 0.16f;
        cp.airspeed_m_s = 18.0f;

        aerolab::DocumentIdentityMeta meta_v1;
        meta_v1.project_id = "11111111-2222-4333-8444-555555555555";
        meta_v1.revision_id = "22222222-3333-4444-8555-666666666661";
        meta_v1.document_revision = 1;
        meta_v1.experiment_backend_id = "lab_core";

        const std::string payload_v1 = ipc.build_custom_invention_payload_json(
            cp, &meta_v1, 1.0, aerolab::WorkerIPC::InventionExperimentMode::SyntheticConceptScreening);
        LAB_CHECK(ipc.launch_python_command("invent-vehicle-sim", payload_v1));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        LAB_CHECK(ipc.snapshot_status().last_ok);

        const std::string out_json_1 = [&]() {
            const auto out_p = ipc.last_output_path();
            if (out_p.empty() || !std::filesystem::exists(out_p)) return std::string{};
            std::ifstream fin(out_p);
            return std::string((std::istreambuf_iterator<char>(fin)), std::istreambuf_iterator<char>());
        }();
        const auto jv1_opt = lab::json::parse(out_json_1);
        LAB_CHECK(jv1_opt.has_value());
        const auto &jv1 = *jv1_opt;
        const auto *mass1_v = jv1.find("total_mass_kg");
        double mass_v1 = 0.0;
        LAB_CHECK(mass1_v && mass1_v->try_double(mass_v1));
        const auto *iv1 = jv1.find("input_valid");
        const auto *pm1 = jv1.find("physical_model_available");
        const auto *mf1 = jv1.find("mathematical_feasibility");
        const auto *sq1 = jv1.find("scientific_qualification");
        const auto *pv1 = jv1.find("independent_physical_validation");
        LAB_CHECK(iv1 && iv1->get_bool(false));
        LAB_CHECK(pm1 && pm1->get_bool(false));
        LAB_CHECK(mf1 && mf1->get_bool(false));
        LAB_CHECK(sq1 && sq1->get_string("") == "REDUCED_ORDER_UNQUALIFIED");
        LAB_CHECK(pv1 && pv1->get_string("") == "UNVALIDATED");
        LAB_CHECK(mass_v1 > 2.5);

        // Modify payload mass by +1.5 kg -> bump revision -> compare revised experiment -> save & reopen v2 doc
        cp.payload_mass_kg = 2.0f;
        meta_v1.document_revision = 2;
        meta_v1.revision_id = "22222222-3333-4444-8555-666666666662";
        const std::string payload_v2 = ipc.build_custom_invention_payload_json(
            cp, &meta_v1, 1.0, aerolab::WorkerIPC::InventionExperimentMode::SyntheticConceptScreening);
        LAB_CHECK(ipc.launch_python_command("invent-vehicle-sim", payload_v2));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        LAB_CHECK(ipc.snapshot_status().last_ok);

        const std::string out_json_2 = [&]() {
            const auto out_p = ipc.last_output_path();
            std::ifstream fin(out_p);
            return std::string((std::istreambuf_iterator<char>(fin)), std::istreambuf_iterator<char>());
        }();
        const auto jv2_opt = lab::json::parse(out_json_2);
        LAB_CHECK(jv2_opt.has_value());
        const auto *mass2_v = jv2_opt->find("total_mass_kg");
        double mass_v2 = 0.0;
        LAB_CHECK(mass2_v && mass2_v->try_double(mass_v2));
        LAB_CHECK(std::abs((mass_v2 - mass_v1) - 1.5) < 0.05);

        // Attach invention experiment evidence record and verify save + reopen persistence
        lab::DocumentEvidenceRecord inv_ev;
        inv_ev.evidence_id = "33333333-4444-4555-8666-777777777771";
        inv_ev.status = "CURRENT";
        inv_ev.qualification_state = "SYNTHETIC";
        inv_ev.solver_id = "universal_inventor_6dof_lsq_linear";
        inv_ev.document_revision = 2;
        inv_ev.revision_id = "22222222-3333-4444-8555-666666666662";
        inv_ev.summary = "Custom civilian survey VTOL rev2 reduced-order bounded trim + RK4 test";
        meta_v1.evidence_records.push_back(inv_ev);

        const std::string doc_v2_json = aerolab::WorkerIPC::build_document_v2_json(cp, meta_v1);
        const auto doc_path = inv_dir / "custom_invention.v2.json";
        {
            std::ofstream fout(doc_path, std::ios::binary);
            fout << doc_v2_json;
        }
        aerolab::AircraftDesignParams loaded_cp;
        aerolab::DocumentIdentityMeta loaded_meta;
        std::string err;
        LAB_CHECK(aerolab::WorkerIPC::load_document_v2_json(doc_v2_json, loaded_cp, loaded_meta, nullptr, nullptr, nullptr, nullptr, &err, inv_dir));
        LAB_CHECK(std::abs(loaded_cp.payload_mass_kg - 2.0f) < 1e-4f);
        LAB_CHECK(loaded_meta.document_revision == 2);
        LAB_CHECK(loaded_meta.revision_id == "22222222-3333-4444-8555-666666666662");
        LAB_CHECK(loaded_meta.evidence_records.size() == 1 &&
                  loaded_meta.evidence_records[0].evidence_id == "33333333-4444-4555-8666-777777777771");
        lab::remove_all_long_safe(inv_dir);
    }

    // 10. Phase 10 Mandatory Native Invention Evidence Integrity Regression Cases
    {
        auto read_last_out_json = [&ipc]() -> std::optional<lab::json::Value> {
            const auto out_p = ipc.last_output_path();
            if (out_p.empty() || !std::filesystem::exists(out_p)) return std::nullopt;
            std::ifstream fin(out_p);
            const std::string txt((std::istreambuf_iterator<char>(fin)), std::istreambuf_iterator<char>());
            return lab::json::parse(txt);
        };

        auto read_int = [](const lab::json::Value *obj, const char *k, int &out) -> bool {
            const auto *v = obj ? obj->find(k) : nullptr;
            return v != nullptr && v->try_int(out);
        };
        auto read_dbl = [](const lab::json::Value *obj, const char *k, double &out) -> bool {
            const auto *v = obj ? obj->find(k) : nullptr;
            return v != nullptr && v->try_double(out);
        };
        auto arr_dbl = [](const lab::json::Array *arr, std::size_t idx, double &out) -> bool {
            return arr != nullptr && idx < arr->size() && (*arr)[idx].try_double(out);
        };

        // Case 1: Project containing zero rotors must NOT acquire a fabricated rotor
        aerolab::AircraftDesignParams zero_p;
        zero_p.project_name = "ZeroRotorGlider";
        zero_p.family = aerolab::VehicleFamily::FixedWing;
        zero_p.rotor_count = 0;
        zero_p.wingspan_m = 2.0f;
        zero_p.root_chord_m = 0.25f;
        zero_p.tip_chord_m = 0.15f;
        zero_p.airspeed_m_s = 15.0f;
        aerolab::DocumentIdentityMeta zero_meta;
        zero_meta.project_id = "aaaa0001-0000-4000-8000-000000000001";
        zero_meta.revision_id = "rev-zero-1";
        zero_meta.document_revision = 3;
        const std::string p_zero = ipc.build_custom_invention_payload_json(zero_p, &zero_meta, 0.8);
        const auto pz_json = lab::json::parse(p_zero);
        LAB_CHECK(pz_json.has_value());
        LAB_CHECK(pz_json->find("experiment_mode")->get_string("") == "authoritative_project");
        LAB_CHECK(pz_json->find("effectors")->as_array()->empty());
        LAB_CHECK(ipc.launch_python_command("invent-vehicle-sim", p_zero));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(15));
        LAB_CHECK(ipc.snapshot_status().last_ok);
        const auto rz = read_last_out_json();
        LAB_CHECK(rz.has_value());
        int eff_cnt = 99, z_doc_rev = 0;
        LAB_CHECK(read_int(&*rz, "effector_count", eff_cnt) && eff_cnt == 0);
        LAB_CHECK(rz->find("status")->get_string("") == "NO_CONTROL_EFFECTORS");
        LAB_CHECK(read_int(&*rz, "document_revision", z_doc_rev) && z_doc_rev == 3);
        LAB_CHECK(rz->find("geometry_revision")->get_string("") == "rev-zero-1");

        // Case 2 & 6 & 7: Asymmetric rotor arrangement preserves actual positions, orientations, catalog provenance & project revision
        aerolab::AircraftDesignParams asym_p;
        asym_p.project_name = "AsymmetricTriTilt";
        asym_p.family = aerolab::VehicleFamily::Multirotor;
        asym_p.rotor_count = 3;
        asym_p.frame_mass_kg = 1.0f;
        asym_p.battery_mass_kg = 0.7f;
        asym_p.payload_mass_kg = 0.4f;
        asym_p.active_propulsion_part_id = "motor_mn3508_kv380";
        aerolab::DocumentIdentityMeta asym_meta;
        asym_meta.project_id = "aaaa0002-0000-4000-8000-000000000002";
        asym_meta.revision_id = "rev-asym-7";
        asym_meta.document_revision = 7;
        lab::json::Array legacy_rotor_arr;
        auto add_legacy_r = [&](const char *id, double x, double y, double z, double fx, double fy, double fz, int spin) {
            lab::json::Value r{lab::json::Object{}};
            r.set("id", id);
            r.set("position_m", lab::json::Array{lab::json::Value(x), lab::json::Value(y), lab::json::Value(z)});
            r.set("force_dir", lab::json::Array{lab::json::Value(fx), lab::json::Value(fy), lab::json::Value(fz)});
            r.set("spin_direction", spin);
            legacy_rotor_arr.push_back(std::move(r));
        };
        add_legacy_r("asym_front", 0.55, 0.12, 0.04, 0.10, 0.0, 0.994987, 1);
        add_legacy_r("asym_rear_l", -0.31, 0.44, 0.01, 0.0, 0.08, 0.996795, -1);
        add_legacy_r("asym_rear_r", -0.29, -0.39, 0.01, 0.0, -0.08, 0.996795, 1);
        asym_meta.legacy_rotors = lab::json::Value(std::move(legacy_rotor_arr));

        const std::string p_asym = ipc.build_custom_invention_payload_json(asym_p, &asym_meta, 0.8);
        const auto pa_json = lab::json::parse(p_asym);
        LAB_CHECK(pa_json.has_value());
        const auto *effs_a = pa_json->find("effectors")->as_array();
        LAB_CHECK(effs_a && effs_a->size() == 3);
        double max_f_payload_04 = 0.0;
        LAB_CHECK(read_dbl(&(*effs_a)[0], "max_force_n", max_f_payload_04));
        LAB_CHECK(std::abs(max_f_payload_04 - 24.5) < 1e-6); // Exact MN3508 catalog limit, not weight-scaled!
        LAB_CHECK((*effs_a)[0].find("model_id")->get_string("") == "motor_mn3508_kv380");
        LAB_CHECK((*effs_a)[0].find("data_source")->get_string("") == "DEVELOPMENT_BENCH_NOMINAL");

        // A project thrust declaration constrains the aggregate, without replacing catalogue limits.
        asym_p.use_bench_calibration = true;
        asym_p.cal_measured_max_thrust_n = 10.0f;
        const auto budget_json = lab::json::parse(ipc.build_custom_invention_payload_json(asym_p, &asym_meta, 0.8));
        LAB_CHECK(budget_json.has_value());
        double limit = 0.0;
        LAB_CHECK(read_dbl(&*budget_json, "declared_total_propulsion_thrust_limit_n", limit) && limit == 10.0);
        for (const auto &eff : *budget_json->find("effectors")->as_array()) {
            double cap = 0.0;
            LAB_CHECK(read_dbl(&eff, "max_force_n", cap) && cap == 24.5);
        }
        asym_p.use_bench_calibration = false;

        // Verify exact asymmetric positions and force directions preserved in payload
        const auto *pos0 = (*effs_a)[0].find("pos_m")->as_array();
        const auto *dir1 = (*effs_a)[1].find("force_dir")->as_array();
        double p0x = 0.0, p0y = 0.0, d1y = 0.0;
        LAB_CHECK(arr_dbl(pos0, 0, p0x) && std::abs(p0x - 0.55) < 1e-9);
        LAB_CHECK(arr_dbl(pos0, 1, p0y) && std::abs(p0y - 0.12) < 1e-9);
        LAB_CHECK(arr_dbl(dir1, 1, d1y) && std::abs(d1y - 0.08) < 1e-9);

        LAB_CHECK(ipc.launch_python_command("invent-vehicle-sim", p_asym));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(15));
        LAB_CHECK(ipc.snapshot_status().last_ok);
        const auto ra = read_last_out_json();
        LAB_CHECK(ra.has_value());
        int a_doc_rev = 0;
        LAB_CHECK(read_int(&*ra, "document_revision", a_doc_rev) && a_doc_rev == 7);
        LAB_CHECK(ra->find("geometry_revision")->get_string("") == "rev-asym-7");
        LAB_CHECK(ra->find("scientific_qualification")->get_string("") == "REDUCED_ORDER_UNQUALIFIED");
        LAB_CHECK(ra->find("independent_physical_validation")->get_string("") == "UNVALIDATED");

        // Case 3: Changing payload mass must NOT increase the installed rotor's declared max capability
        asym_p.payload_mass_kg = 12.0f;
        const std::string p_heavy = ipc.build_custom_invention_payload_json(asym_p, &asym_meta, 0.8);
        const auto ph_json = lab::json::parse(p_heavy);
        LAB_CHECK(ph_json.has_value());
        double max_f_payload_12 = 0.0;
        LAB_CHECK(read_dbl(&(*ph_json->find("effectors")->as_array())[0], "max_force_n", max_f_payload_12));
        LAB_CHECK(std::abs(max_f_payload_12 - max_f_payload_04) < 1e-9);

        // Case 4: Missing propulsion operating data cannot produce an authoritative propulsion-feasibility result
        aerolab::AircraftDesignParams miss_p;
        miss_p.project_name = "MissingPropDataQuad";
        miss_p.rotor_count = 4;
        miss_p.active_propulsion_part_id = "unregistered_custom_motor_xyz";
        miss_p.use_bench_calibration = true;
        miss_p.cal_measured_max_thrust_n = 89.0f;
        const std::string p_miss = ipc.build_custom_invention_payload_json(miss_p, &asym_meta, 0.8);
        LAB_CHECK(ipc.launch_python_command("invent-vehicle-sim", p_miss));
        while (ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(15));
        LAB_CHECK(ipc.snapshot_status().last_ok);
        const auto rm = read_last_out_json();
        LAB_CHECK(rm.has_value());
        LAB_CHECK(rm->find("status")->get_string("") == "MISSING_PROPULSION_OPERATING_DATA");
        LAB_CHECK(!rm->find("physical_model_available")->get_bool(true));
        LAB_CHECK(!rm->find("propulsion_feasibility_available")->get_bool(true));
        LAB_CHECK(!rm->find("trim_feasible")->get_bool(true));

        // Case 5: Explicit synthetic actuators & synthetic concept screening disclose limitations honestly
        const std::string p_synth = ipc.build_custom_invention_payload_json(
            miss_p, &asym_meta, 0.8, aerolab::WorkerIPC::InventionExperimentMode::SyntheticConceptScreening);
        const auto ps_json = lab::json::parse(p_synth);
        LAB_CHECK(ps_json.has_value());
        LAB_CHECK(ps_json->find("experiment_mode")->get_string("") == "synthetic_concept_screening");
        LAB_CHECK(ps_json->find("synthetic_assumptions_disclosed")->get_bool(false));
        LAB_CHECK(!ps_json->find("claims_installed_component_capability")->get_bool(true));
    }

    // 25. Phase 11 Installed Paths, Unicode/Space Paths, Concurrent Worker Isolation, Timeout, Cancel & Superseding
    run_phase11_native_tests();

    // 26. Phase 12 Runtime Discovery Fail-Closed Guards, Process-Tree Containment & Conformal Cancel Safety
    run_phase12_native_tests();

    // 27. Independent Audit Remediation (D01-D19, S02, Section 30 Presentation Invariance)
    run_audit_remediation_native_tests();

    // 28. Professional Interface, CAD Interaction & Graphics Modernization Tests
    run_modernization_native_tests();

    // 29. Foundation F1: Universal Physical-Object Foundation & Engineering Integrity Tests
    run_f1_foundation_native_tests();

    std::cout << "native_cad_tests: ALL PASSED\n";
    return 0;
}

static void run_audit_remediation_native_tests() {
    const auto audit_dir = std::filesystem::temp_directory_path() / "aerolab_audit_remediation_tests";
    std::filesystem::remove_all(audit_dir);
    std::filesystem::create_directories(audit_dir);

    auto wb = std::make_unique<aerolab::AppWorkbench>();
    wb->init_headless_for_tests(audit_dir);
    wb->set_no_python_mode(true);

    // A33: The editor's exported graph must verify arbitrary input IDs, not
    // merely the default flight controller's named channels.
    {
        aerolab::AircraftDesignParams controls;
        controls.ctrl_nodes = {
            {10, "custom_sensor", "input", 30, 40, 0, 0, 0, -1},
            {20, "reference_channel", "input", 30, 150, 0, 0, 0, -1},
            {30, "difference", "sum", 210, 90, 1, -1, 0, 10, 20},
            {99, "custom_notch", "biquad_notch", 390, 90, 20, 2, 0, 30},
        };
        controls.ctrl_output_node_id = 99;
        const auto checked = aerolab::compile_active_controls(controls);
        LAB_CHECK(checked.inputs_checked == 2 && checked.inputs_varied == 2);
        LAB_CHECK(checked.source_scan_passed && checked.header_h.find("double custom_sensor;") != std::string::npos);
        if (checked.sil_compiled_executed) {
            LAB_CHECK(checked.valid && checked.sil_verified);
            LAB_CHECK(checked.summary.find("inputs varied=2/2") != std::string::npos);
            LAB_CHECK(checked.summary.find("Host only") != std::string::npos);
        }
        controls.ctrl_nodes.back().kind = "gain";
        controls.ctrl_nodes.back().p0 = std::numeric_limits<double>::max();
        const auto unsafe = aerolab::compile_active_controls(controls);
        LAB_CHECK(!unsafe.valid && unsafe.summary.find("Nonfinite control reference output") != std::string::npos);
    }

    // D01 & Section 30: Presentation invariance (explode, camera, section cut, shading, selection, display flags, replay)
    wb->switch_family(aerolab::VehicleFamily::FixedWing);
    wb->params.explode_factor = 0.0f;
    wb->rebuild_geometry();
    const std::string base_mesh_sha = wb->analysis_scene.analysis_mesh_sha256;
    const std::string base_eng_sha = wb->doc_meta.engineering_input_sha256;
    const double base_mass = wb->evidence.total_mass_kg;
    const double base_cl = wb->evidence.cl;
    const double base_cd = wb->evidence.cd;
    wb->run_nonlinear_fea_cpp();
    wb->wait_for_native_solver();
    LAB_CHECK(wb->cfd_fea_cache.has_nonlinear_fea);
    const int base_el = wb->cfd_fea_cache.n_solid_elems;
    const double base_disp = wb->cfd_fea_cache.max_disp_mm;
    const double base_vm = wb->cfd_fea_cache.peak_vm_mpa;

    // Perturb every presentation control
    wb->params.explode_factor = 1.25f;
    wb->camera.yaw_deg = 125.0f;
    wb->camera.pitch_deg = -15.0f;
    wb->camera.distance_m = 4.5f;
    wb->section_cut.enabled = true;
    wb->section_cut.axis = aerolab::SectionCutAxis::X;
    wb->section_cut.offset_m = 0.15f;
    wb->section_cut.flip = true;
    wb->shading_mode = aerolab::ShadingMode::StressVonMises;
    wb->selected_part_idx = 1;
    wb->dark_canvas = true;
    wb->viewport_layout = aerolab::ViewportLayout::Ortho4View;
    wb->params.show_class_a_gordon = true;
    wb->params.spin_phase_rad = 1.4f;
    wb->evidence.playing = true;
    wb->evidence.playback_time_s = 0.8f;
    wb->rebuild_geometry();
    LAB_CHECK(wb->analysis_scene.analysis_mesh_sha256 == base_mesh_sha);
    LAB_CHECK(wb->doc_meta.engineering_input_sha256 == base_eng_sha);
    LAB_CHECK(std::abs(wb->evidence.total_mass_kg - base_mass) < 1e-12);
    LAB_CHECK(std::abs(wb->evidence.cl - base_cl) < 1e-12);
    LAB_CHECK(std::abs(wb->evidence.cd - base_cd) < 1e-12);
    wb->run_nonlinear_fea_cpp();
    wb->wait_for_native_solver();
    LAB_CHECK(wb->cfd_fea_cache.n_solid_elems == base_el);
    LAB_CHECK(std::abs(wb->cfd_fea_cache.max_disp_mm - base_disp) < 1e-12);
    LAB_CHECK(std::abs(wb->cfd_fea_cache.peak_vm_mpa - base_vm) < 1e-12);

    // Reset explode -> must match reassembled
    wb->params.explode_factor = 0.0f;
    wb->section_cut.enabled = false;
    wb->dark_canvas = false;
    wb->params.show_class_a_gordon = false;
    wb->rebuild_geometry();
    LAB_CHECK(wb->analysis_scene.analysis_mesh_sha256 == base_mesh_sha);

    // D17: Fasteners decoupled from bulk structural modulus
    wb->params.nonlinear_fea_mode = 0; // Isotropic TotalLagrangian
    wb->params.structural_material_id = "alu_6061_t6";
    wb->params.structural_youngs_modulus_pa = 68.9e9;
    wb->params.titanium_screws = false;
    wb->rebuild_geometry();
    wb->run_nonlinear_fea_cpp();
    wb->wait_for_native_solver();
    LAB_CHECK(wb->cfd_fea_cache.has_nonlinear_fea);
    const double disp_alu_no_ti = wb->cfd_fea_cache.max_disp_mm;
    const auto emb_no_ti = aerolab::build_embedded_cfd_fea_payload_json(
        wb->params, wb->analysis_scene, wb->evidence, audit_dir / "f1.json", audit_dir / "e1");
    wb->params.titanium_screws = true;
    wb->rebuild_geometry();
    wb->run_nonlinear_fea_cpp();
    wb->wait_for_native_solver();
    LAB_CHECK(wb->cfd_fea_cache.has_nonlinear_fea);
    LAB_CHECK(std::abs(wb->cfd_fea_cache.max_disp_mm - disp_alu_no_ti) < 1e-9);
    const auto emb_ti_bolt = aerolab::build_embedded_cfd_fea_payload_json(
        wb->params, wb->analysis_scene, wb->evidence, audit_dir / "f2.json", audit_dir / "e2");
    LAB_CHECK(emb_no_ti.find("\"structural_material_id\": \"alu_6061_t6\"") != std::string::npos);
    LAB_CHECK(emb_ti_bolt.find("\"structural_material_id\": \"alu_6061_t6\"") != std::string::npos);
    const auto payload_has_modulus = [](const std::string& payload, double expected_pa) {
        const auto obj = lab::json::parse(payload);
        const auto* value = obj ? obj->find("youngs_modulus_pa") : nullptr;
        double actual_pa = 0;
        return value && value->try_double(actual_pa) && actual_pa == expected_pa;
    };
    LAB_CHECK(payload_has_modulus(emb_ti_bolt, 68.9e9));
    wb->params.structural_material_id = "ti_6al_4v";
    wb->params.structural_youngs_modulus_pa = 113.8e9;
    wb->rebuild_geometry();
    const auto emb_mat_ti = aerolab::build_embedded_cfd_fea_payload_json(
        wb->params, wb->analysis_scene, wb->evidence, audit_dir / "f3.json", audit_dir / "e3");
    LAB_CHECK(payload_has_modulus(emb_mat_ti, 113.8e9));
    wb->run_nonlinear_fea_cpp();
    wb->wait_for_native_solver();
    LAB_CHECK(wb->cfd_fea_cache.has_nonlinear_fea && wb->cfd_fea_cache.max_disp_mm < disp_alu_no_ti);

    // D02: CustomPart & non-flight families refused by RK4 flight
    wb->new_project(aerolab::VehicleFamily::CustomPart);
    wb->params.attach_custom_part = false;
    wb->rebuild_geometry();
    wb->worker()->run_cpp_rk4_flight(wb->params, wb->evidence);
    LAB_CHECK(!wb->evidence.has_trajectory);
    LAB_CHECK(wb->evidence.validation_status == "UNSUPPORTED");

    // D03: RoundedPlate dimensions preserved in OCCT build payload (no init_default_freeform_sketch overwrite)
    wb->params.active_part.sketch_kind = aerolab::SketchShapeKind::RoundedPlate;
    wb->params.active_part.width_m = 0.145f;
    wb->params.active_part.length_m = 0.453f;
    wb->params.active_part.freeform_mode = false;
    const auto occt_pl = aerolab::build_part_occt_cad_payload_json(
        wb->params.active_part, audit_dir / "occt_mesh.json", audit_dir / "exp_d03", 1);
    LAB_CHECK(occt_pl.find("0.145") != std::string::npos && occt_pl.find("0.453") != std::string::npos);

    // D04 & D11 & D19: Transient replay, arm_length_m leak, and engineering_input_sha256 across new_project / switch_family
    wb->new_project(aerolab::VehicleFamily::FixedWing);
    wb->worker()->run_cpp_rk4_flight(wb->params, wb->evidence);
    LAB_CHECK(wb->evidence.has_trajectory && wb->evidence.playing);
    const std::string fw_sha = wb->doc_meta.engineering_input_sha256;
    wb->switch_family(aerolab::VehicleFamily::Multirotor);
    LAB_CHECK(!wb->evidence.has_trajectory && !wb->evidence.playing && wb->evidence.traj_pos_m.empty());
    LAB_CHECK(!wb->doc_meta.engineering_input_sha256.empty() && wb->doc_meta.engineering_input_sha256 != fw_sha);
    wb->params.arm_length_m = 0.029f;
    wb->rebuild_geometry();
    LAB_CHECK(!wb->evidence.clearance_ok);
    wb->new_project(aerolab::VehicleFamily::Multirotor);
    LAB_CHECK(std::abs(wb->params.arm_length_m - 0.30f) < 1e-4f);
    LAB_CHECK(wb->evidence.clearance_ok);

    // D05: FAIL status does not artificially throttle thrust_to_weight=2.0 at t=0
    wb->evidence.thrust_to_weight = 2.0;
    wb->evidence.validation_status = "FAIL";
    wb->worker()->run_cpp_rk4_flight(wb->params, wb->evidence);
    LAB_CHECK(wb->evidence.has_trajectory && wb->evidence.max_altitude_m > 2.5);

    // D01: the stock frame has full region coverage and view-invariant screening.
    LAB_CHECK(wb->new_project(aerolab::VehicleFamily::Multirotor));
    const auto &regions = wb->analysis_scene.solid_regions;
    std::set<std::uint32_t> frame_ids(wb->analysis_scene.tri_solid_ids.begin(), wb->analysis_scene.tri_solid_ids.end());
    LAB_CHECK(frame_ids.size() == 57 && regions.size() == frame_ids.size());
    std::size_t participating = 0;
    for (const auto &region : regions) {
        LAB_CHECK(frame_ids.erase(region.solid_id) == 1);
        if (region.participate_structural) {
            LAB_CHECK(region.material_resolved && region.material_provenance == "UNVERIFIED_ESTIMATE");
            ++participating;
        }
    }
    LAB_CHECK(frame_ids.empty() && participating == 26);
    wb->run_nonlinear_fea_cpp();
    wb->wait_for_native_solver();
    LAB_CHECK(wb->cfd_fea_cache.has_nonlinear_fea && wb->study_history.size() == 1);
    const auto &frame = wb->cfd_fea_cache.nonlinear_res;
    LAB_CHECK(frame.valid && frame.equilibrium.all_regions_mapped);
    LAB_CHECK(frame.load_source_label == "Explicit_Nodal_And_Body_Loads" && frame.tri_vm_mpa.empty());
    LAB_CHECK(!frame.authoritative_result_accepted && !frame.structural_fos_available);
    LAB_CHECK(std::abs(frame.equilibrium.structural_mass_kg - 1.10913520380977) < 1e-7);
    LAB_CHECK(std::abs(frame.equilibrium.region_masses_kg.at("alu_6061_t6") - 0.01789396825435485) < 1e-8);
    LAB_CHECK(std::abs(frame.equilibrium.center_of_mass_m[2] + 0.0004562738030046503) < 1e-9);
    LAB_CHECK(frame.equilibrium.mass_consistency_status == "COMPONENT_MASS_INTEGRATED");
    const double gravity_load = frame.equilibrium.structural_mass_kg * 9.80665 * wb->params.fea_load_factor_g;
    LAB_CHECK(std::abs(frame.equilibrium.applied_force_total_n[2] + gravity_load) < 1e-7);
    const auto frame_result_sha = wb->study_history.front().result_sha256;
    LAB_CHECK(frame_result_sha.size() == 64 && wb->study_history.front().kind == "Multirotor frame screening");
    wb->params.explode_factor = 1.0f;
    wb->params.spin_phase_rad = 1.3f;
    wb->rebuild_geometry();
    wb->run_nonlinear_fea_cpp();
    wb->wait_for_native_solver();
    LAB_CHECK(wb->study_history.size() == 2 && wb->study_history.back().result_sha256 == frame_result_sha);

    // D15: Watertight Multirotor analysis_scene & converged 3D viscous CFD
    wb->new_project(aerolab::VehicleFamily::Multirotor);
    wb->rebuild_geometry();
    {
        std::vector<std::array<float, 3>> vpos;
        vpos.reserve(wb->analysis_scene.vertices.size());
        for (const auto &v : wb->analysis_scene.vertices) vpos.push_back({v.px, v.py, v.pz});
        const auto srep = lab::validate_cad_surface_integrity(
            vpos, wb->analysis_scene.indices, wb->analysis_scene.tri_face_ids, false);
        LAB_CHECK(srep.valid && srep.closed && srep.degenerate_triangles == 0 &&
                  srep.duplicate_triangles == 0 && srep.open_boundary_edges == 0 && srep.nonmanifold_edges == 0);
    }
    // Coarse grid on thin-armed Multirotor misses >75% of solid volume -> fail-closed GAP01/N04 refusal
    wb->params.viscous_cfd_res = 0;
    wb->run_viscous_3d_cfd_cpp();
    wb->wait_for_native_solver();
    LAB_CHECK(!wb->cfd_fea_cache.has_viscous_3d);
    LAB_CHECK(wb->export_banner.find("SEVERE_SOLID_VOLUME_UNDERREPRESENTATION") != std::string::npos);
    LAB_CHECK(wb->study_history.empty());
    auto &mesh_detail = wb->cfd_fea_cache.viscous_mesh_failure_detail;
    LAB_CHECK(mesh_detail.find("Grid 24 x 14 x 12") != std::string::npos);
    LAB_CHECK(mesh_detail.find("Affected CAD solid IDs") != std::string::npos);
    const auto coarse_detail = mesh_detail;
    wb->params.explode_factor = 1.0f;
    wb->rebuild_geometry();
    LAB_CHECK(mesh_detail == coarse_detail);
    wb->params.viscous_cfd_res = 1;
    wb->rebuild_geometry();
    LAB_CHECK(mesh_detail.empty());
    wb->run_viscous_3d_cfd_cpp();
    wb->wait_for_native_solver();
    LAB_CHECK(!wb->cfd_fea_cache.has_viscous_3d && wb->study_history.empty());
    LAB_CHECK(wb->export_banner.find("MULTI_FRAGMENT_SPLIT_CELL_DETECTED") != std::string::npos);
    LAB_CHECK(mesh_detail.find("Grid 32 x 18 x 14") != std::string::npos);
    LAB_CHECK(mesh_detail.find("split fluid faces") != std::string::npos);
    LAB_CHECK(mesh_detail.find("Cell (") != std::string::npos);

    // Geometrically resolved thick closed CustomPart -> admissible 3D viscous CFD passes cleanly
    wb->new_project(aerolab::VehicleFamily::CustomPart);
    wb->params.active_part.freeform_mode = false;
    wb->params.active_part.sketch_kind = aerolab::SketchShapeKind::RoundedPlate;
    wb->params.active_part.length_m = 0.40f;
    wb->params.active_part.width_m = 0.24f;
    wb->params.active_part.thickness_m = 0.12f;
    wb->params.viscous_cfd_res = 0;
    wb->rebuild_geometry();
    wb->run_viscous_3d_cfd_cpp();
    wb->wait_for_native_solver();
    if (!wb->cfd_fea_cache.has_viscous_3d) {
        std::cerr << "CFD failed banner: " << wb->export_banner << "\n";
    }
    LAB_CHECK(wb->cfd_fea_cache.has_viscous_3d && wb->cfd_fea_cache.n_fluid_cells > 1000);

    // An invalid follow-up must not leave the last successful field on screen.
    wb->params.show_isosurface = true;
    wb->rebuild_geometry();
    aerolab::rebuild_isosurface_and_vectors(wb->scene, wb->params, wb->cfd_fea_cache, nullptr);
    LAB_CHECK(!wb->cfd_fea_cache.velocity_cone_lines.empty());
    wb->analysis_scene.indices[1] = wb->analysis_scene.indices[0];
    wb->run_viscous_3d_cfd_cpp();
    wb->wait_for_native_solver();
    LAB_CHECK(wb->export_banner.find("INVALID_MESH") != std::string::npos);
    LAB_CHECK(!wb->cfd_fea_cache.has_field && wb->cfd_fea_cache.velocity_cone_lines.empty() &&
              wb->cfd_fea_cache.isosurface_indices.empty() && wb->cfd_fea_cache.cfd_result_sha256.empty());
    wb->params.show_isosurface = false;

    // D06 & D18: Opposing mates order-independence & duplicate mate redundant constraint count
    {
        std::vector<lab::RigidBodyNode> lb{
            {"base", "Base", 1.0, {0.1, 0.1, 0.05}, true, false},
            {"link", "Link", 0.5, {0.1, 0.05, 0.05}, false, false},
        };
        lab::MechanicalMateSpec ma{"m1", lab::MateKind::Revolute, "base", "link", {0.2, 0, 0}, {0, 0, 0}, {0, 0, 1}, 90.0};
        lab::MechanicalMateSpec mb{"m2", lab::MateKind::Revolute, "base", "link", {0.2, 0, 0}, {0, 0, 0}, {0, 0, 1}, -90.0};
        const auto s_fwd = lab::solve_mechanical_mates(lb, {ma, mb}, false, 0.0, 1.0);
        const auto s_rev = lab::solve_mechanical_mates(lb, {mb, ma}, false, 0.0, 1.0);
        LAB_CHECK(!s_fwd.valid && !s_rev.valid);
        LAB_CHECK(s_fwd.has_inconsistent_loop && s_rev.has_inconsistent_loop);
        LAB_CHECK(s_fwd.max_rot_error_deg > 170.0 && s_rev.max_rot_error_deg > 170.0);

        auto m_base = lab::solve_mechanical_mates(wb->params.mate_bodies, wb->params.mechanical_mates, false, 0.0, 1.0);
        auto dup_m = wb->params.mechanical_mates;
        dup_m.push_back(dup_m[0]);
        dup_m.back().id = "dup_mate_extra";
        auto m_dup = lab::solve_mechanical_mates(wb->params.mate_bodies, dup_m, false, 0.0, 1.0);
        LAB_CHECK(m_dup.independent_dof == m_base.independent_dof);
        LAB_CHECK(m_dup.redundant_constraints > m_base.redundant_constraints);
    }

    // D12: C++ / Python engineering_input_sha256 consistency when part_studio.active_workplane defaulted
    {
        const std::string doc_s = aerolab::WorkerIPC::build_document_v2_json(
            wb->params, wb->doc_meta, &wb->camera, &wb->section_cut, wb->shading_mode, wb->viewport_layout);
        auto p_with_wp = lab::json::parse(doc_s);
        LAB_CHECK(p_with_wp.has_value());
        const std::string sha_with_wp = lab::compute_v2_engineering_input_sha256(*p_with_wp);
        auto p_no_wp = *p_with_wp;
        if (const auto *ps = p_no_wp.find("part_studio"); ps && ps->as_object()) {
            lab::json::Object ps_obj = *ps->as_object();
            std::erase_if(ps_obj, [](const auto &kv) { return kv.first == "active_workplane"; });
            p_no_wp.set("part_studio", lab::json::Value{std::move(ps_obj)});
        }
        LAB_CHECK(lab::compute_v2_engineering_input_sha256(p_no_wp) == sha_with_wp);
    }

    // S02: Failed freeform-cad execution MUST overwrite stale ok:true occt_mesh.json
    {
        const auto s02_root = audit_dir / "s02_stale_mesh";
        std::filesystem::create_directories(s02_root);
        {
            std::ofstream pm(s02_root / "package_manifest.json", std::ios::trunc);
            pm << "{\"schema_version\":\"1.0\",\"python_runtime_bundled\":false}\n";
        }
        std::filesystem::create_directories(s02_root / "scripts");
        {
            std::ofstream lp(s02_root / "scripts" / "lab_project.py", std::ios::trunc);
            lp << "import sys; sys.exit(2)\n";
        }
        aerolab::WorkerIPC s02_ipc(s02_root);
        const auto stale_mesh = s02_ipc.tmp_dir() / "occt_mesh.json";
        std::filesystem::create_directories(stale_mesh.parent_path());
        {
            std::ofstream sf(stale_mesh, std::ios::trunc);
            sf << "{\"ok\": true, \"is_valid\": true, \"volume_m3\": 0.123}\n";
        }
        aerolab::WorkerJobContext s02_ctx{"p_s02", "r1", 1, "abc", 5000};
        s02_ipc.launch_python_command("freeform-cad", "{}", "", &s02_ctx);
        while (s02_ipc.is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(15));
        aerolab::FreeformBrepCache s02_cache;
        s02_cache.design_rev_hash = 912;
        LAB_CHECK(s02_ipc.consume_pending_occt_mesh(s02_cache));
        LAB_CHECK(!s02_ipc.consume_pending_occt_mesh(s02_cache));
        LAB_CHECK(s02_cache.validity_status == aerolab::GeometryValidityStatus::Failed);
        LAB_CHECK(!s02_cache.failure_reason.empty());
        LAB_CHECK(s02_cache.design_rev_hash == 0);
        LAB_CHECK(!s02_cache.has_occt_mesh);
        LAB_CHECK(!s02_cache.occt_exact_brep);
    }

    wb->shutdown();
    std::filesystem::remove_all(audit_dir);
}

static void run_modernization_native_tests() {
    const auto mod_dir = std::filesystem::temp_directory_path() / ("aerolab_mod_" + lab::generate_uuid_v4().substr(0, 8));
    std::filesystem::remove_all(mod_dir);
    std::filesystem::create_directories(mod_dir);

    auto wb = std::make_unique<aerolab::AppWorkbench>();
    wb->init_headless_for_tests(mod_dir / "wb_state");
    wb->set_no_python_mode(true);

    // N05: Authoritative CFRP default matches catalog lookup (45 GPa, 500 MPa)
    LAB_CHECK(wb->params.structural_material_id == "cfrp_quasi_iso");
    LAB_CHECK(std::abs(wb->params.structural_youngs_modulus_pa - 45.0e9) < 1e3);
    LAB_CHECK(std::abs(wb->params.structural_yield_mpa - 500.0) < 1e-3);
    {
        lab::StructuralMaterialSpec ms{};
        LAB_CHECK(lab::lookup_structural_material("cfrp_quasi_iso", ms));
        LAB_CHECK(std::abs(ms.youngs_modulus_pa - wb->params.structural_youngs_modulus_pa) < 1e3);
    }

    // N01: FixedWing & Airliner tailplane presentation rc_pitch MUST NOT mutate analysis_scene
    wb->new_project(aerolab::VehicleFamily::FixedWing);
    wb->params.rc_pitch = 0.0f;
    wb->rebuild_geometry();
    const std::string fw_sha_0 = wb->analysis_scene.analysis_mesh_sha256;
    wb->params.rc_pitch = 0.9f;
    wb->rebuild_geometry();
    LAB_CHECK(wb->analysis_scene.analysis_mesh_sha256 == fw_sha_0);

    wb->new_project(aerolab::VehicleFamily::Airliner);
    wb->params.rc_pitch = 0.0f;
    wb->rebuild_geometry();
    const std::string al_sha_0 = wb->analysis_scene.analysis_mesh_sha256;
    wb->params.rc_pitch = -0.8f;
    wb->rebuild_geometry();
    LAB_CHECK(wb->analysis_scene.analysis_mesh_sha256 == al_sha_0);

    // N03: Non-freeform CustomPart (RoundedPlate 453x145x12 mm) uses exact procedural stadium + consumes OCCT B-Rep when present
    wb->new_project(aerolab::VehicleFamily::CustomPart);
    wb->params.active_part.sketch_kind = aerolab::SketchShapeKind::RoundedPlate;
    wb->params.active_part.freeform_mode = false;
    wb->params.active_part.length_m = 0.453f;
    wb->params.active_part.width_m = 0.145f;
    wb->params.active_part.thickness_m = 0.012f;
    wb->params.active_part.hole_radius_m = 0.008f;
    wb->rebuild_geometry();
    {
        float min_x = 1e9f, max_x = -1e9f, min_y = 1e9f, max_y = -1e9f, min_z = 1e9f, max_z = -1e9f;
        for (const auto &v : wb->analysis_scene.vertices) {
            min_x = std::min(min_x, v.px); max_x = std::max(max_x, v.px);
            min_y = std::min(min_y, v.py); max_y = std::max(max_y, v.py);
            min_z = std::min(min_z, v.pz); max_z = std::max(max_z, v.pz);
        }
        LAB_CHECK(std::abs((max_x - min_x) - 0.453f) < 0.002f);
        LAB_CHECK(std::abs((max_y - min_y) - 0.145f) < 0.002f);
        LAB_CHECK(std::abs((max_z - min_z) - 0.012f) < 0.001f);
        LAB_CHECK(std::abs(wb->analysis_scene.custom_part_volume_m3 - 0.0007316632134672193) < 1e-10);
        auto changed = wb->params;
        changed.active_part.hole_radius_m = 0.068f;
        const auto wide = aerolab::build_cad_analysis_scene(changed);
        double min_radius = 1.0;
        for (const auto& v : wide.vertices)
            min_radius = std::min(min_radius, std::hypot(double(v.px), double(v.py)));
        LAB_CHECK(std::abs(min_radius - 0.068) < 1e-7);
        changed.active_part.hole_radius_m = 0.080f;
        const auto bad = aerolab::build_cad_analysis_scene(changed);
        LAB_CHECK(!bad.has_authoritative_custom_mass && bad.has_approximate_preview_geometry);
        LAB_CHECK(aerolab::build_part_occt_cad_payload_json(changed.active_part, {}, {}, 1).empty());
    }
    {
        // Now inject an exact OCCT B-Rep result even though freeform_mode == false
        const auto rev = aerolab::compute_design_revision_hash(wb->params);
        wb->brep_cache.has_occt_mesh = true;
        wb->brep_cache.occt_exact_brep = true;
        wb->brep_cache.design_rev_hash = rev;
        wb->brep_cache.validity_status = aerolab::GeometryValidityStatus::ValidAuthoritative;
        wb->brep_cache.volume_m3 = 0.00073166321;
        wb->brep_cache.mass_kg = 1.156028;
        wb->brep_cache.vertices = wb->analysis_scene.vertices;
        wb->brep_cache.indices = wb->analysis_scene.indices;
        wb->brep_cache.tri_face_ids = wb->analysis_scene.tri_face_ids;
        wb->rebuild_geometry();
        LAB_CHECK(std::abs(wb->analysis_scene.custom_part_mass_kg - 1.156028) < 1e-6);
        LAB_CHECK(!wb->scene.assembly_parts.empty());
        LAB_CHECK(wb->scene.assembly_parts[0].validity == aerolab::ComponentValidityKind::ExactBrep);
    }

    // N10: VTOL duct mount coordinates & tilt vectors reflect actual VTOL geometry
    {
        aerolab::AircraftDesignParams vp;
        vp.family = aerolab::VehicleFamily::VTOL;
        vp.wingspan_m = 1.80f;
        vp.prop_diameter_m = 0.36f;
        vp.vtol_tilt_deg = 0.0f;
        const auto ducts_hover = aerolab::compute_vtol_duct_mounts(vp);
        LAB_CHECK(ducts_hover.size() == 4);
        for (const auto &d : ducts_hover) {
            LAB_CHECK(std::abs(d.thrust_dir[2] - 1.0f) < 1e-4f);
            LAB_CHECK(std::abs(d.center_m[1]) > 0.25f);
        }
        vp.vtol_tilt_deg = 90.0f;
        const auto ducts_cruise = aerolab::compute_vtol_duct_mounts(vp);
        for (const auto &d : ducts_cruise) {
            if (d.is_front) {
                LAB_CHECK(std::abs(d.thrust_dir[0] - 1.0f) < 1e-4f);
                LAB_CHECK(std::abs(d.thrust_dir[2]) < 1e-4f);
            } else {
                LAB_CHECK(std::abs(d.thrust_dir[2] - 1.0f) < 1e-4f);
                LAB_CHECK(std::abs(d.thrust_dir[0]) < 1e-4f);
            }
        }
    }

    // N07: Unified ScalarTransferFunction, VTOL y+ auto range (not 0-120), global Damage FI suppression, and colormap LUT
    {
        aerolab::EmbeddedCfdFeaCache sc_cache;
        sc_cache.has_field = true;
        sc_cache.has_viscous_3d = true;
        sc_cache.has_nonlinear_fea = true;
        sc_cache.panel_y_plus = {2.4f, 18.0f, 74.5f};
        const auto tf_yp = aerolab::compute_scalar_transfer_function(
            aerolab::ShadingMode::ViscousYPlusThermal, wb->params, &sc_cache);
        LAB_CHECK(tf_yp.available && !tf_yp.is_global_only);
        LAB_CHECK(std::abs(tf_yp.disp_min - 2.4f) < 1e-4f && std::abs(tf_yp.disp_max - 74.5f) < 1e-4f);

        sc_cache.panel_damage_fi = {0.31f, 0.31f, 0.31f, 0.31f};
        sc_cache.global_damage_fi = 0.31;
        const auto tf_dmg = aerolab::compute_scalar_transfer_function(
            aerolab::ShadingMode::PlasticCompositeDamage, wb->params, &sc_cache);
        LAB_CHECK(tf_dmg.is_global_only && !tf_dmg.available);

        auto overlay_params = wb->params;
        overlay_params.show_isosurface = true;
        sc_cache.panel_cp = {-0.5f, 0.25f};
        sc_cache.panel_vm_mpa = {0.5f, 2.0f};
        const auto dmg_with_overlay = aerolab::compute_scalar_transfer_function(
            aerolab::ShadingMode::PlasticCompositeDamage, overlay_params, &sc_cache);
        LAB_CHECK(dmg_with_overlay.field == aerolab::ScalarFieldId::DamageGlobalSummary);
        LAB_CHECK(dmg_with_overlay.is_global_only && !dmg_with_overlay.available);
        const auto stress_with_overlay = aerolab::compute_scalar_transfer_function(
            aerolab::ShadingMode::StressVonMises, overlay_params, &sc_cache);
        LAB_CHECK(stress_with_overlay.field == aerolab::ScalarFieldId::StressVonMises);
        LAB_CHECK(stress_with_overlay.available && stress_with_overlay.disp_max == 2.0f);
        const auto cp_overlay = aerolab::compute_scalar_transfer_function(
            aerolab::ShadingMode::ShadedEdges, overlay_params, &sc_cache);
        LAB_CHECK(cp_overlay.field == aerolab::ScalarFieldId::Cp && cp_overlay.available);

        for (auto cm : {aerolab::ColormapPreset::ParaViewCoolWarm, aerolab::ColormapPreset::Viridis,
                        aerolab::ColormapPreset::Plasma, aerolab::ColormapPreset::Turbo}) {
            const auto c0 = aerolab::eval_scientific_colormap(cm, 0.0f);
            const auto c1 = aerolab::eval_scientific_colormap(cm, 1.0f);
            for (int ch = 0; ch < 3; ++ch) {
                LAB_CHECK(std::isfinite(c0[ch]) && c0[ch] >= 0.0f && c0[ch] <= 1.0f);
                LAB_CHECK(std::isfinite(c1[ch]) && c1[ch] >= 0.0f && c1[ch] <= 1.0f);
            }
            LAB_CHECK(std::abs(c0[0] - c1[0]) + std::abs(c0[1] - c1[1]) + std::abs(c0[2] - c1[2]) > 0.2f);
        }
    }

    // Chordal circle tessellation scales adaptively with radius & quality
    LAB_CHECK(aerolab::compute_chordal_circle_segments(0.01f, 0.0005f, 1.0f) >= 12);
    LAB_CHECK(aerolab::compute_chordal_circle_segments(0.80f, 0.0005f, 1.0f) >
              aerolab::compute_chordal_circle_segments(0.01f, 0.0005f, 1.0f));

    // Graphics Quality Preset + Projection + Hidden Solids MUST NEVER mutate engineering SHA or physics
    wb->new_project(aerolab::VehicleFamily::Multirotor);
    wb->rebuild_geometry();
    const std::string inv_eng_sha = wb->doc_meta.engineering_input_sha256;
    const std::string inv_mesh_sha = wb->analysis_scene.analysis_mesh_sha256;
    const double inv_mass = wb->evidence.total_mass_kg;

    wb->apply_graphics_preset(aerolab::GraphicsQualityPreset::Low);
    LAB_CHECK(wb->doc_meta.engineering_input_sha256 == inv_eng_sha);
    LAB_CHECK(wb->analysis_scene.analysis_mesh_sha256 == inv_mesh_sha);
    LAB_CHECK(std::abs(wb->evidence.total_mass_kg - inv_mass) < 1e-12);

    wb->apply_graphics_preset(aerolab::GraphicsQualityPreset::High);
    wb->graphics.perspective_projection = false;
    wb->graphics.colormap = aerolab::ColormapPreset::Viridis;
    wb->rebuild_geometry();
    LAB_CHECK(wb->doc_meta.engineering_input_sha256 == inv_eng_sha);
    LAB_CHECK(wb->analysis_scene.analysis_mesh_sha256 == inv_mesh_sha);
    LAB_CHECK(std::abs(wb->evidence.total_mass_kg - inv_mass) < 1e-12);

    // Unsaved changes guard, Fit Camera, Ray Pick & 2-point Measurement
    const auto p_file = mod_dir / "guard_test.v2.json";
    LAB_CHECK(wb->save_project_file(p_file));
    LAB_CHECK(!wb->has_unsaved_changes());
    wb->params.wingspan_m += 0.25f;
    wb->rebuild_geometry();
    LAB_CHECK(wb->has_unsaved_changes());

    wb->fit_camera_to_selection_or_scene(false);
    wb->measure_ui.active = true;
    wb->execute_viewport_pick(0.50f, 0.50f, true);
    LAB_CHECK(wb->measure_ui.has_p0);
    LAB_CHECK(wb->export_banner.find("Face #-1") == std::string::npos);
    wb->execute_viewport_pick(0.501f, 0.50f, true);
    LAB_CHECK(wb->measure_ui.has_p1 && wb->measure_ui.last_distance_m > 0.0f);
    wb->graphics.perspective_projection = true;
    wb->rebuild_geometry();
    LAB_CHECK(wb->measure_ui.has_p1);

    // Completed and first-point-only measurements both belong to the picked mesh.
    wb->params.arm_length_m += 0.10f;
    wb->rebuild_geometry();
    LAB_CHECK(wb->measure_ui.active && !wb->measure_ui.has_p0 && !wb->measure_ui.has_p1);
    LAB_CHECK(wb->measure_ui.last_distance_m == 0.0f && wb->export_banner.empty());
    wb->execute_viewport_pick(0.50f, 0.50f, true);
    LAB_CHECK(wb->measure_ui.has_p0 && !wb->measure_ui.has_p1);
    wb->set_measure_active(false);
    LAB_CHECK(!wb->measure_ui.active && !wb->measure_ui.has_p0 && wb->export_banner.empty());
    wb->set_measure_active(true);
    wb->execute_viewport_pick(0.50f, 0.50f, true);
    LAB_CHECK(wb->measure_ui.has_p0 && !wb->measure_ui.has_p1);
    wb->export_banner = "Unrelated worker status";
    wb->params.arm_length_m -= 0.10f;
    wb->rebuild_geometry();
    LAB_CHECK(!wb->measure_ui.has_p0 && wb->export_banner == "Unrelated worker status");

    wb->shutdown();
    std::filesystem::remove_all(mod_dir);
}

static void run_f1_foundation_native_tests() {
    const auto f1_dir = std::filesystem::temp_directory_path() / ("aerolab_f1_" + lab::generate_uuid_v4().substr(0, 8));
    std::filesystem::remove_all(f1_dir);
    std::filesystem::create_directories(f1_dir);

    auto wb = std::make_unique<aerolab::AppWorkbench>();
    wb->init_headless_for_tests(f1_dir);
    wb->set_no_python_mode(true);

    // UI01 + UI13 + UI14: Unsaved new template has empty active_file_path; saving alu_6061_t6 trainer round-trips cleanly & keeps 1550 kg/m3 CFRP default
    wb->new_project(aerolab::VehicleFamily::FixedWing);
    LAB_CHECK(wb->doc_meta.active_file_path.empty());
    LAB_CHECK(std::abs(wb->params.active_part.density_kg_m3 - 1550.0f) < 1e-4f);
    wb->params.structural_material_id = "alu_6061_t6";
    lab::StructuralMaterialSpec al_spec{};
    LAB_CHECK(lab::lookup_structural_material("alu_6061_t6", al_spec));
    wb->params.structural_youngs_modulus_pa = al_spec.youngs_modulus_pa;
    wb->params.structural_yield_mpa = al_spec.yield_strength_pa * 1e-6;
    wb->rebuild_geometry();
    const auto trainer_path = f1_dir / "trainer_alu.v2.json";
    LAB_CHECK(wb->save_project_file(trainer_path));
    LAB_CHECK(!wb->doc_meta.active_file_path.empty());

    auto wb_open = std::make_unique<aerolab::AppWorkbench>();
    wb_open->init_headless_for_tests(f1_dir);
    wb_open->set_no_python_mode(true);
    LAB_CHECK(wb_open->open_project_file(trainer_path));
    LAB_CHECK(wb_open->params.structural_material_id == "alu_6061_t6");
    LAB_CHECK(std::abs(wb_open->params.structural_youngs_modulus_pa - al_spec.youngs_modulus_pa) < 1e3);

    {
        wb->new_project(aerolab::VehicleFamily::CustomPart);
        wb->params.structural_material_id = "alu_6061_t6";
        wb->rebuild_geometry();
        auto &part = wb->params.active_part;
        LAB_CHECK(part.density_kg_m3 == 2700.0f);
        LAB_CHECK(part.density_source() == "material_catalog:alu_6061_t6");
        LAB_CHECK(!wb->analysis_scene.solid_regions.empty());
        LAB_CHECK(wb->analysis_scene.solid_regions.front().density_kg_m3 == 2700.0);
        LAB_CHECK(std::abs(wb->analysis_scene.custom_part_mass_kg -
            wb->analysis_scene.custom_part_volume_m3 * 2700.0) < 1e-6);
        part.custom_density_override = true;
        part.density_kg_m3 = 2450.0f;
        part.density_provenance = "UNVERIFIED_ESTIMATE: \"density A\"";
        wb->rebuild_geometry();
        const auto overridden = wb->doc_meta.engineering_input_sha256;
        const auto path = f1_dir / "density.aero.json";
        LAB_CHECK(wb->save_project_file(path));
        wb->new_project(aerolab::VehicleFamily::CustomPart);
        LAB_CHECK(wb->open_project_file(path));
        LAB_CHECK(part.custom_density_override && part.density_kg_m3 == 2450.0f);
        LAB_CHECK(part.density_source() == "UNVERIFIED_ESTIMATE: \"density A\"");
        LAB_CHECK(wb->analysis_scene.solid_regions.front().density_kg_m3 == 2450.0);
        LAB_CHECK(wb->doc_meta.engineering_input_sha256 == overridden);
        part.sketch_kind = aerolab::SketchShapeKind::RoundedPlate;
        wb->params.nonlinear_fea_mode = 0;
        wb->params.fea_load_factor_g = 2.0f;
        wb->rebuild_geometry();
        wb->run_nonlinear_fea_cpp();
        wb->wait_for_native_solver();
        const auto &screen = wb->cfd_fea_cache.nonlinear_res;
        const auto &eq = screen.equilibrium;
        LAB_CHECK(screen.valid && eq.mass_consistency_verified);
        LAB_CHECK(std::abs(eq.mass_discrepancy_ratio - 1.0) < 0.001);
        LAB_CHECK(std::abs(eq.structural_mass_kg - eq.geometry_solid_mass_kg) < 1e-7);
        LAB_CHECK(!screen.authoritative_result_accepted && !screen.structural_fos_available);
        LAB_CHECK(screen.structural_fos_status == "UNQUALIFIED_CUT_CELL_STIFFNESS");
    }

    {
        aerolab::AircraftDesignParams design;
        design.family = aerolab::VehicleFamily::CustomPart;
        auto &part = design.active_part;
        aerolab::init_default_freeform_sketch(part);
        auto &feature = part.freeform_features.front();
        const auto hash = [&]() { return aerolab::compute_design_revision_hash(design); };
        const auto original = hash();
        feature.depth_m += 0.003f;
        const auto deeper = hash();
        LAB_CHECK(original != deeper);
        feature.suppressed = true;
        LAB_CHECK(deeper != hash());
        feature.suppressed = false;
        LAB_CHECK(deeper == hash());
        feature.target_indices.push_back(7);
        LAB_CHECK(deeper != hash());
        part.freeform_sketch = {};
        aerolab::init_default_freeform_sketch(part);
        LAB_CHECK(part.freeform_sketch.entities.empty());
        LAB_CHECK(!part.freeform_features.front().sketch.entities.empty());
    }

    // UI09: Right-handed canonical XY workplane basis (u=+X, v=+Y, n=+Z)
    {
        aerolab::CustomPartParams wp_part;
        aerolab::init_default_freeform_sketch(wp_part);
        const auto &wp_xy = wp_part.active_workplane;
        LAB_CHECK(std::abs(wp_xy.u_axis[0] - 1.0f) < 1e-5f && std::abs(wp_xy.u_axis[1]) < 1e-5f);
        LAB_CHECK(std::abs(wp_xy.v_axis[1] - 1.0f) < 1e-5f && std::abs(wp_xy.v_axis[0]) < 1e-5f);
        LAB_CHECK(std::abs(wp_xy.normal[2] - 1.0f) < 1e-5f);
    }

    // UI06 + UI10: CustomPart scalar mapping AND PbrAppearance tint + Canopy Glass translucent flags
    {
        wb->new_project(aerolab::VehicleFamily::CustomPart);
        wb->params.active_part.sketch_kind = aerolab::SketchShapeKind::RoundedPlate;
        wb->rebuild_geometry();
        const std::size_t n_tris = wb->scene.indices.size() / 3;
        LAB_CHECK(n_tris > 0);
        aerolab::EmbeddedCfdFeaCache cp_cache;
        cp_cache.has_field = true;
        cp_cache.design_rev_hash = aerolab::compute_design_revision_hash(wb->params);
        cp_cache.panel_vm_mpa.assign(n_tris, 42.5f);
        aerolab::PbrAppearance glass_app{"canopy_glass", {0.20f, 0.42f, 0.75f}, 0.0f, 0.06f, 0.05f, 0.36f};
        const auto sc_stress = aerolab::build_cad_scene(
            wb->params, -1, &wb->brep_cache, &cp_cache, aerolab::ShadingMode::StressVonMises,
            aerolab::SceneBuildPurpose::Presentation, &wb->graphics, &glass_app);
        LAB_CHECK(sc_stress.scalar_tf.available);
        LAB_CHECK(!sc_stress.vertices.empty() && std::abs(sc_stress.vertices.front().cp - 42.5f) < 1e-3f);

        const auto sc_glass = aerolab::build_cad_scene(
            wb->params, -1, &wb->brep_cache, nullptr, aerolab::ShadingMode::ShadedEdges,
            aerolab::SceneBuildPurpose::Presentation, &wb->graphics, &glass_app);
        LAB_CHECK(sc_glass.tri_translucent_flags.size() == sc_glass.indices.size() / 3);
        LAB_CHECK(sc_glass.tri_translucent_flags.front() == 1);
        LAB_CHECK(std::abs(sc_glass.vertices.front().r - 0.20f) < 1e-3f);
        LAB_CHECK(std::abs(sc_glass.custom_translucent_alpha - 0.36f) < 1e-3f);
        const auto physical_sha = wb->doc_meta.engineering_input_sha256;
        const auto mesh_sha = wb->analysis_scene.analysis_mesh_sha256;
        wb->params.custom_part_appearance = glass_app;
        wb->rebuild_geometry();
        LAB_CHECK(wb->doc_meta.engineering_input_sha256 == physical_sha);
        LAB_CHECK(wb->analysis_scene.analysis_mesh_sha256 == mesh_sha);
        const auto appearance_path = f1_dir / "glass.aero.json";
        LAB_CHECK(wb->save_project_file(appearance_path));
        wb->new_project(aerolab::VehicleFamily::CustomPart);
        LAB_CHECK(wb->params.custom_part_appearance.preset_id == "anodized_alu");
        LAB_CHECK(wb->open_project_file(appearance_path));
        const auto &finish = wb->params.custom_part_appearance;
        LAB_CHECK(finish.preset_id == glass_app.preset_id && finish.base_color == glass_app.base_color);
        LAB_CHECK(finish.opacity == glass_app.opacity && finish.metalness == glass_app.metalness);
        LAB_CHECK(finish.roughness == glass_app.roughness && finish.f0 == glass_app.f0);
        LAB_CHECK(wb->doc_meta.engineering_input_sha256 == physical_sha);
        LAB_CHECK(wb->analysis_scene.analysis_mesh_sha256 == mesh_sha);
    }

    // Edits without geometry changes must invalidate in-flight AND unconsumed results.
    {
        auto flight_wb = std::make_unique<aerolab::AppWorkbench>();
        flight_wb->init_headless_for_tests(aerolab::detect_repo_root());
        flight_wb->new_project(aerolab::VehicleFamily::FixedWing);
        flight_wb->set_no_python_mode(false);
        flight_wb->rebuild_geometry();
        auto *worker = flight_wb->worker();
        const auto initial = flight_wb->doc_meta.document_revision;
        const auto mesh = flight_wb->analysis_scene.analysis_mesh_sha256;
        auto launch = [&]() {
            return worker->launch_python_command("6dof-fixed-wing",
                worker->build_fixed_wing_flight_json(flight_wb->params, flight_wb->evidence));
        };
        auto wait = [&]() {
            while (worker->is_busy()) std::this_thread::sleep_for(std::chrono::milliseconds(15));
        };
        LAB_CHECK(launch());
        flight_wb->params.stealth_shaping = !flight_wb->params.stealth_shaping;
        flight_wb->rebuild_geometry();
        wait();
        LAB_CHECK(flight_wb->analysis_scene.analysis_mesh_sha256 == mesh);
        LAB_CHECK(flight_wb->doc_meta.document_revision == initial + 1);
        LAB_CHECK(!worker->poll_completed_results(flight_wb->evidence));
        LAB_CHECK(worker->snapshot_status().result_superseded);
        LAB_CHECK(launch());
        wait();
        LAB_CHECK(worker->poll_completed_results(flight_wb->evidence));
        LAB_CHECK(!flight_wb->evidence.traj_pos_m.empty());
        flight_wb->params.explode_factor = 0.7f;
        flight_wb->rebuild_geometry();
        LAB_CHECK(!flight_wb->evidence.traj_pos_m.empty());
        LAB_CHECK(launch());
        wait();
        LAB_CHECK(worker->snapshot_status().last_ok);
        flight_wb->params.wingspan_m += 0.05f;
        flight_wb->rebuild_geometry();
        LAB_CHECK(flight_wb->evidence.traj_pos_m.empty());
        LAB_CHECK(!worker->poll_completed_results(flight_wb->evidence));
        LAB_CHECK(worker->snapshot_status().result_superseded);
    }

    // UI03 + UI04 + UI07 + #43: Structural run without CFD pressure must NOT credit CFD study ID; metrics isolated by discipline; study_history scoped per project
    {
        wb->new_project(aerolab::VehicleFamily::CustomPart);
        wb->params.active_part.freeform_mode = false;
        wb->params.active_part.sketch_kind = aerolab::SketchShapeKind::RoundedPlate;
        wb->params.active_part.length_m = 0.40f;
        wb->params.active_part.width_m = 0.24f;
        wb->params.active_part.thickness_m = 0.12f;
        wb->params.viscous_cfd_res = 0;
        wb->rebuild_geometry();
        wb->run_viscous_3d_cfd_cpp();
        wb->wait_for_native_solver();
        LAB_CHECK(wb->study_history.size() == 1);
        const std::string cfd_id = wb->study_history[0].study_id;
        LAB_CHECK(wb->doc_meta.evidence_records.size() == 1);

        // Increase part length -> invalidates rev1 CFD pressure -> run Nonlinear FEA (uses IntegratedForceElliptical!)
        wb->params.active_part.length_m = 0.42f;
        wb->rebuild_geometry();
        wb->run_nonlinear_fea_cpp();
        wb->wait_for_native_solver();
        LAB_CHECK(wb->study_history.size() == 2);
        LAB_CHECK(wb->study_history[1].cfd_source_study_id.empty());
        LAB_CHECK(!wb->cfd_fea_cache.structural_loaded_from_cfd);
        const auto &fea_ev = wb->doc_meta.evidence_records.back();
        LAB_CHECK(fea_ev.metrics.find("cl") == nullptr);
        LAB_CHECK(fea_ev.metrics.find("cd") == nullptr);
        LAB_CHECK(fea_ev.metrics.find("cfd_source_study_id") == nullptr);
        (void)cfd_id;

        // Re-running CFD after FEA must NOT retain FEA metrics in the fluid evidence record (UI07)
        wb->run_viscous_3d_cfd_cpp();
        wb->wait_for_native_solver();
        const auto &cfd2_ev = wb->doc_meta.evidence_records.back();
        LAB_CHECK(cfd2_ev.metrics.find("peak_vm_mpa") == nullptr);
        LAB_CHECK(cfd2_ev.metrics.find("max_disp_mm") == nullptr);

        // Save, open trainer (another project) -> study_history resets to trainer's history, NOT quad's! (UI04)
        const auto study_f1 = f1_dir / "study_f1.v2.json";
        LAB_CHECK(wb->save_project_file(study_f1));
        LAB_CHECK(wb->open_project_file(trainer_path));
        LAB_CHECK(wb->study_history.empty());
        LAB_CHECK(wb->open_project_file(study_f1));
        LAB_CHECK(wb->study_history.size() == wb->doc_meta.evidence_records.size());
    }

    // N02/D05: Zero thrust summary refused cleanly (no 0.05/0.55*lift fabricated capacity)
    {
        aerolab::AircraftDesignParams fw_zero;
        fw_zero.family = aerolab::VehicleFamily::FixedWing;
        aerolab::LiveEvidenceSummary ev_zero;
        ev_zero.total_mass_kg = 2.0;
        ev_zero.lift_n = 19.6133;
        ev_zero.thrust_to_weight = 0.0;
        wb->worker()->run_cpp_rk4_flight(fw_zero, ev_zero);
        LAB_CHECK(!wb->worker()->snapshot_status().last_ok);
        LAB_CHECK(!ev_zero.has_trajectory);
    }

    // A43: static disk capacity cannot come from lift or survive loss of drive.
    for (auto family : {aerolab::VehicleFamily::FixedWing, aerolab::VehicleFamily::FlyingWing,
                        aerolab::VehicleFamily::Seaplane, aerolab::VehicleFamily::MorphingWing}) {
        aerolab::AircraftDesignParams p;
        p.family = family;
        p.airspeed_m_s = 8.0f;
        auto scene = aerolab::build_cad_scene(p);
        aerolab::LiveEvidenceSummary low, high;
        aerolab::evaluate_live_physics_and_curves(p, scene, low);
        p.airspeed_m_s = 32.0f;
        aerolab::evaluate_live_physics_and_curves(p, scene, high);
        LAB_CHECK(low.lift_n < high.lift_n && low.thrust_to_weight > 0.0);
        LAB_CHECK(std::abs(low.thrust_to_weight - high.thrust_to_weight) < 1e-10);
        LAB_CHECK(low.hover_throttle_pct == 0.0 && high.hover_throttle_pct == 0.0);
        const auto rpm = p.rotor_rpm;
        p.rotor_rpm *= 0.5f;
        aerolab::LiveEvidenceSummary half;
        aerolab::evaluate_live_physics_and_curves(p, scene, half);
        LAB_CHECK(std::abs(4.0 * half.thrust_to_weight - low.thrust_to_weight) < 1e-10);
        p.rotor_rpm = 0.0f;
        wb->worker()->run_cpp_rk4_flight(p, high, &scene);
        LAB_CHECK(!high.has_trajectory && !wb->worker()->snapshot_status().last_ok);
        p.use_bench_calibration = true;
        p.cal_measured_max_thrust_n = 10.0f;
        aerolab::evaluate_live_physics_and_curves(p, scene, high);
        LAB_CHECK(high.thrust_to_weight == 0.0);
        p.rotor_rpm = rpm;
        aerolab::evaluate_live_physics_and_curves(p, scene, high);
        LAB_CHECK(std::abs(high.thrust_to_weight * high.total_mass_kg * 9.80665 -
                           std::min(10.0, low.thrust_to_weight * low.total_mass_kg * 9.80665)) < 1e-8);
        for (auto &part : scene.assembly_parts) {
            if (part.name == "propulsion_pack" || part.name == "pusher_propulsion" ||
                part.name == "morph_propulsion") part.suppressed = true;
        }
        LAB_CHECK(aerolab::wing_static_thrust_estimate_n(p, scene, 1.225) == 0.0);
        wb->worker()->run_cpp_rk4_flight(p, high, &scene);
        LAB_CHECK(!high.has_trajectory && !wb->worker()->snapshot_status().last_ok);
        p.motor_mass_kg = 0.0f;
        aerolab::evaluate_live_physics_and_curves(p, aerolab::build_cad_scene(p), high);
        LAB_CHECK(high.thrust_to_weight == 0.0 && high.predicted_readiness_pct == 0.0);
    }

    // A45: never fabricate missing stations or redistribute capacity across surviving drives.
    for (int fault = 0; fault <= 10; ++fault) {
        aerolab::AircraftDesignParams p;
        p.family = aerolab::VehicleFamily::Multirotor;
        auto scene = aerolab::build_cad_scene(p);
        aerolab::LiveEvidenceSummary ev;
        aerolab::evaluate_live_physics_and_curves(p, scene, ev);
        wb->worker()->run_cpp_rk4_flight(p, ev, &scene);
        LAB_CHECK(ev.has_trajectory);
        switch (fault) {
        case 0: p.motor_mass_kg = 0.0f; break;
        case 1: p.rotor_rpm = 0.0f; break;
        case 2: scene.installed_rotors.clear(); break;
        case 3: scene.installed_rotors.pop_back(); break;
        case 4: scene.installed_rotors.back() = scene.installed_rotors.front(); break;
        case 5: p.rotor_count = 0; break;
        case 6: scene.installed_rotors.front().diameter_m = 0.0; break;
        case 7: p.battery_mass_kg = 0.0f; break;
        case 8: scene.installed_rotors.push_back(scene.installed_rotors.front()); break;
        default:
            for (auto &part : scene.assembly_parts)
                if (part.name == (fault == 9 ? "motor_esc_rotor_1" : "flight_battery_6s")) part.suppressed = true;
        }
        p.use_bench_calibration = true;
        p.cal_measured_max_thrust_n = 50.0f;
        wb->worker()->run_cpp_rk4_flight(p, ev, &scene);
        LAB_CHECK(!ev.has_trajectory && !ev.playing && ev.traj_pos_m.empty());
        LAB_CHECK(!wb->worker()->snapshot_status().last_ok);
        aerolab::evaluate_live_physics_and_curves(p, scene, ev);
        LAB_CHECK(ev.thrust_to_weight == 0.0 && ev.monte_carlo_trials == 0);
        LAB_CHECK(ev.validation_status == "UNAVAILABLE" || ev.validation_status == "FAIL");
    }

    // A43: current catalog ceiling limits the unverified static estimate.
    {
        aerolab::AircraftDesignParams p;
        p.family = aerolab::VehicleFamily::FixedWing;
        p.rotor_rpm = 24000.0f;
        const auto scene = aerolab::build_cad_scene(p);
        LAB_CHECK(aerolab::wing_static_thrust_estimate_n(p, scene, 1.225) == 24.5);
        p.active_propulsion_part_id.clear();
        p.use_bench_calibration = true;
        p.cal_measured_max_thrust_n = 89.0f;
        LAB_CHECK(aerolab::wing_static_thrust_estimate_n(p, scene, 1.225) == 0.0);
    }

    // A44: no artificial minimum percentage when every sampled demand exceeds capacity.
    {
        aerolab::AircraftDesignParams p;
        p.family = aerolab::VehicleFamily::FixedWing;
        p.rotor_rpm = 1.0f;
        aerolab::LiveEvidenceSummary ev;
        aerolab::evaluate_live_physics_and_curves(p, aerolab::build_cad_scene(p), ev);
        LAB_CHECK(ev.monte_carlo_trials == 200 && ev.monte_carlo_passed == 0);
        LAB_CHECK(ev.predicted_readiness_pct == 0.0);

        // A46/A47: literal labels, truthful counts, no invented release or tolerance.
        p.project_name = "Wind & Water <R2>";
        auto drawing = aerolab::build_cad_scene(p);
        drawing.assembly_parts.front().name = "Al & Ti <bracket>";
        const auto output = f1_dir / "margin-check.svg";
        for (bool sampled : {true, false}) {
            if (!sampled) {
                p.rotor_rpm = 0.0f;
                aerolab::evaluate_live_physics_and_curves(p, drawing, ev);
            }
            LAB_CHECK(aerolab::export_vehicle_blueprint_svg(p, drawing, ev, output.string()));
            std::ifstream input(output);
            const std::string svg((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
            LAB_CHECK(svg.find("Wind &amp; Water &lt;R2&gt;") != std::string::npos);
            LAB_CHECK(svg.find("Al &amp; Ti &lt;bracket&gt;") != std::string::npos);
            LAB_CHECK(svg.find("FLIGHT SUCCESS") == std::string::npos);
            LAB_CHECK(svg.find("2026-12-01") == std::string::npos);
            LAB_CHECK(svg.find("NOT FOR MANUFACTURE") != std::string::npos);
            LAB_CHECK(svg.find(sampled ? "SAMPLED MARGINS: 0/200" : "SAMPLED MARGINS: NOT RUN") != std::string::npos);
        }
    }

    // N04/GAP01: Coarse thin geometry with >75% solid volume deficit must NOT report numerical_admissibility_ok or valid
    {
        std::vector<std::array<float, 3>> thin_v;
        std::vector<std::uint32_t> thin_i;
        lab::build_verification_wing_mesh(1.5, 0.25, 0.20, 0.0, 0.008, thin_v, thin_i);
        lab::ViscousCfdConfig thin_cfg;
        thin_cfg.boundary_mode = lab::ViscousBoundaryMode::ExternalAeroSlipFarfield;
        thin_cfg.nx = 12; thin_cfg.ny = 10; thin_cfg.nz = 10;
        thin_cfg.max_outer_iters = 4;
        const auto r_thin = lab::solve_viscous_3d_cfd(thin_v, thin_i, thin_cfg);
        if (std::isfinite(r_thin.volume_error_rel) && r_thin.volume_error_rel > 0.75) {
            LAB_CHECK(!r_thin.numerical_admissibility_ok);
            LAB_CHECK(!r_thin.valid);
            LAB_CHECK(r_thin.termination_reason == "SEVERE_SOLID_VOLUME_UNDERREPRESENTATION");
        }
    }

    // N05 & N08: Metal material_id with ProgressiveCompositeCDM refused; gross structural mesh mass discrepancy blocks authoritative acceptance
    {
        std::vector<std::array<float, 3>> wv;
        std::vector<std::uint32_t> wi;
        lab::build_verification_wing_mesh(1.2, 0.25, 0.14, 12.0, 0.12, wv, wi);
        lab::NonlinearFeaConfig bad_cdm;
        bad_cdm.mode = lab::NonlinearFeaMode::ProgressiveCompositeCDM;
        bad_cdm.material_id = "alu_6061_t6";
        bad_cdm.aero_lift_n = 150.0;
        const auto res_n05 = lab::solve_nonlinear_fea_and_composites(wv, wi, bad_cdm);
        LAB_CHECK(!res_n05.valid);
        LAB_CHECK(res_n05.termination_reason == "MATERIAL_CONSTITUTIVE_MISMATCH_METAL_WITH_COMPOSITE_CDM");

        lab::NonlinearFeaConfig bad_mass;
        bad_mass.mode = lab::NonlinearFeaMode::TotalLagrangianElastic;
        bad_mass.material_id = "alu_6061_t6";
        bad_mass.expected_assembly_mass_kg = 0.01; // gross (>2x) voxel structural mass mismatch
        bad_mass.aero_lift_n = 150.0;
        const auto res_n08 = lab::solve_nonlinear_fea_and_composites(wv, wi, bad_mass);
        LAB_CHECK(res_n08.valid);
        LAB_CHECK(!res_n08.equilibrium.mass_consistency_verified);
        LAB_CHECK(!res_n08.authoritative_result_accepted);
    }

    // F3 Native Dispatch Check: zero airspeed + CustomPart/zero-thrust never invents airspeed floor or phantom VTOL rotors
    {
        auto &wp = wb->params;
        wp.family = aerolab::VehicleFamily::CustomPart;
        wp.airspeed_m_s = 0.0f;
        wp.oat_c = -30.0f;
        wp.cfd_include_rotors = true;
        wb->rebuild_geometry();
        const auto &vl = wb->cfd_fea_cache.live_vlm_polar;
        const double expected_a = std::sqrt(1.4 * 287.052874 * (273.15 - 30.0));
        LAB_CHECK(vl.valid && std::abs(vl.sound_speed_m_s - expected_a) < 1e-4);
    }

    // F4 Native Foundation Check: fastener toggle preserves airframe structural material,
    // DamageGlobalSummary rejects fabricated uniform contour, and assembly mass stays separated.
    {
        auto &wp = wb->params;
        wp.family = aerolab::VehicleFamily::CustomPart;
        wp.structural_material_id = "alu_6061_t6";
        wp.titanium_screws = false;
        wb->rebuild_geometry();
        const std::string mat_before = wp.structural_material_id;
        wp.titanium_screws = true;
        wb->rebuild_geometry();
        LAB_CHECK(wp.structural_material_id == mat_before);

        wb->cfd_fea_cache.has_nonlinear_fea = true;
        wb->cfd_fea_cache.nonlinear_res.spatial_damage_field_available = false;
        wb->cfd_fea_cache.nonlinear_res.global_worst_ply_hashin_fi = 0.42;
        wb->cfd_fea_cache.global_damage_fi = 0.42f;
        wb->cfd_fea_cache.panel_damage_fi.clear();
        const auto dmg_eval = aerolab::compute_scalar_transfer_function(
            aerolab::ShadingMode::PlasticCompositeDamage, wp, &wb->cfd_fea_cache);
        LAB_CHECK(dmg_eval.field == aerolab::ScalarFieldId::DamageGlobalSummary &&
                  dmg_eval.is_global_only && !dmg_eval.available);
    }

    // F5 Native Integration Check: low-speed FixedWing refused instead of clamped to 8 m/s;
    // Multirotor uses coupled electrothermal + computed geometry inertia + explicit nonstructural equipment mass;
    // CustomPart runs passive rigid-body 6-DoF without propulsion & omits fabricated circular rotors in invention JSON.
    {
        wb->new_project(aerolab::VehicleFamily::FixedWing);
        wb->params.airspeed_m_s = 0.5f;
        wb->rebuild_geometry();
        wb->worker()->run_cpp_rk4_flight(wb->params, wb->evidence);
        LAB_CHECK(!wb->evidence.has_trajectory);
        LAB_CHECK(wb->evidence.flight_dynamics_model == "FIXED_WING_6DOF_INAPPLICABLE");

        wb->new_project(aerolab::VehicleFamily::Multirotor);
        wb->rebuild_geometry();
        LAB_CHECK(wb->evidence.inertia_tensor_valid);
        LAB_CHECK(wb->evidence.inertia_provenance == "BOUNDING_BOX_EXTENTS_APPROXIMATION");
        LAB_CHECK(wb->evidence.nonstructural_lumped_mass_kg > 0.5);
        LAB_CHECK(wb->evidence.nonstructural_mass_provenance == "EXPLICIT_NONSTRUCTURAL_ASSEMBLY_PARTS");
        wb->worker()->run_cpp_rk4_flight(wb->params, wb->evidence);
        LAB_CHECK(wb->evidence.has_trajectory);
        LAB_CHECK(wb->evidence.flight_dynamics_model.find("COUPLED_6DOF_COMPONENT_ROTOR_ELECTROTHERMAL") != std::string::npos);

        wb->new_project(aerolab::VehicleFamily::CustomPart);
        wb->rebuild_geometry();
        LAB_CHECK(wb->evidence.nonstructural_lumped_mass_kg == 0.0);
        LAB_CHECK(wb->evidence.nonstructural_mass_provenance == "NONE_INSTALLED");
        const std::string inv_json = wb->worker()->build_custom_invention_payload_json(
            wb->params, &wb->doc_meta, 1.0, aerolab::WorkerIPC::InventionExperimentMode::AuthoritativeProject);
        LAB_CHECK(inv_json.find("\"rotor_0\"") == std::string::npos);

        lab::RigidBodyDynamicsConfig rb_cfg;
        const std::array<lab::MassObjectInput, 1> rb_objs{
            lab::make_rectangular_solid_mass_object("custom_part", 0.2, 0.1, 0.05, 2700.0)
        };
        rb_cfg.mass_props = lab::combine_mass_objects(rb_objs);
        rb_cfg.initial_cog_position_world_m = {0.0, 0.0, 2.0};
        rb_cfg.initial_vel_world_m_s = {1.5, 0.0, 0.0};
        rb_cfg.enable_gravity = false;
        rb_cfg.dt_s = 0.01;
        rb_cfg.duration_s = 1.0;
        wb->worker()->run_passive_rigid_body_rk4(wb->params, rb_cfg, wb->evidence);
        LAB_CHECK(wb->evidence.has_trajectory);
        LAB_CHECK(wb->evidence.flight_dynamics_model == "PASSIVE_RIGID_BODY_6DOF_FULL_INERTIA");
        LAB_CHECK(std::abs(wb->evidence.traj_pos_m.back()[0] - 1.5) < 1e-9);
    }

    // F6 Native Multiphysics, Trajectory Integrity, Region Completeness, Mass Override & Production Workflow (§87)
    {
        wb->new_project(aerolab::VehicleFamily::Multirotor);
        wb->params.rotor_count = 4;
        wb->params.arm_length_m = 0.30f;
        wb->params.wind_x_m_s = 6.0f;
        wb->params.wind_y_m_s = -3.0f;
        wb->rebuild_geometry();
        LAB_CHECK(wb->analysis_scene.installed_rotors.size() == 4);
        std::set<std::uint32_t> quad_sids(wb->analysis_scene.tri_solid_ids.begin(), wb->analysis_scene.tri_solid_ids.end());
        std::set<std::uint32_t> mapped_sids;
        for (const auto &sr : wb->analysis_scene.solid_regions) mapped_sids.insert(sr.solid_id);
        LAB_CHECK(!quad_sids.empty() && mapped_sids == quad_sids);

        // Full 6-DoF trajectory replay preserves initial & changing historical X/Y/quaternions (§71-72)
        wb->worker()->run_cpp_rk4_multirotor(wb->params, wb->evidence, &wb->analysis_scene);
        LAB_CHECK(wb->evidence.has_trajectory);
        LAB_CHECK(wb->evidence.traj_pos_m.size() == wb->evidence.traj_t_s.size());
        LAB_CHECK(wb->evidence.traj_quat_wxyz.size() == wb->evidence.traj_t_s.size());
        LAB_CHECK(std::abs(wb->evidence.traj_pos_m.front()[0]) < 1e-12 &&
                  std::abs(wb->evidence.traj_pos_m.front()[1]) < 1e-12);
        LAB_CHECK(std::abs(wb->evidence.traj_pos_m.back()[0] - wb->evidence.traj_pos_m.front()[0]) > 1e-3);
        LAB_CHECK(std::abs(wb->evidence.traj_pos_m.back()[1] - wb->evidence.traj_pos_m.front()[1]) > 1e-3);

        // Bench mass override flags inconsistency with unscaled component bounding-box inertia (§19)
        const double raw_m = wb->evidence.modelled_mass_kg;
        wb->params.use_bench_calibration = true;
        wb->params.cal_measured_mass_kg = static_cast<float>(raw_m + 1.5);
        wb->rebuild_geometry();
        LAB_CHECK(!wb->evidence.inertia_mass_consistent);
        LAB_CHECK(std::abs(wb->evidence.mass_override_discrepancy_kg - 1.5) < 1e-4);
        wb->params.use_bench_calibration = false;

        // Content-based result digest + DocumentV2 save -> reopen -> modify -> compare isolation (§75, §87)
        wb->new_project(aerolab::VehicleFamily::CustomPart);
        wb->params.active_part.sketch_kind = aerolab::SketchShapeKind::RoundedPlate;
        wb->params.structural_material_id = "alu_6061_t6";
        wb->params.nonlinear_fea_mode = 0; // Isotropic TotalLagrangian for alu_6061_t6
        wb->params.fea_load_factor_g = 2.0f;
        wb->rebuild_geometry();
        const std::filesystem::path f6_proj_path = f1_dir / "f6_workflow.aero.json";
        LAB_CHECK(wb->save_project_file(f6_proj_path));

        aerolab::AircraftDesignParams p_mod = wb->params;
        p_mod.structural_material_id = "cfrp_quasi_iso";
        const std::string doc_v2_a = aerolab::WorkerIPC::build_document_v2_json(
            wb->params, wb->doc_meta, &wb->camera, &wb->section_cut, wb->shading_mode, wb->viewport_layout);
        const std::string doc_v2_b = aerolab::WorkerIPC::build_document_v2_json(
            p_mod, wb->doc_meta, &wb->camera, &wb->section_cut, wb->shading_mode, wb->viewport_layout);
        const auto p_a = lab::json::parse(doc_v2_a), p_b = lab::json::parse(doc_v2_b);
        LAB_CHECK(p_a.has_value() && p_b.has_value());
        LAB_CHECK(lab::compute_v2_engineering_input_sha256(*p_a) != lab::compute_v2_engineering_input_sha256(*p_b));

        // Verify Nonlinear FEA receives all solid regions and distinct result hashes across distinct solves
        wb->run_nonlinear_fea_cpp();
        wb->wait_for_native_solver();
        LAB_CHECK(wb->cfd_fea_cache.has_nonlinear_fea);
        LAB_CHECK(wb->cfd_fea_cache.nonlinear_res.equilibrium.all_regions_mapped);
        const std::string res_hash_1 = wb->cfd_fea_cache.result_sha256;
        LAB_CHECK(!res_hash_1.empty());
        const auto old_study_cnt = wb->study_history.size();
        LAB_CHECK(old_study_cnt > 0);
        const auto first_study = wb->study_history.back();
        LAB_CHECK(first_study.result_digest_version == 5 && first_study.result_sha256 == res_hash_1);
        LAB_CHECK(first_study.request_sha256.size() == 64 && first_study.computational_mesh_sha256.size() == 64);
        LAB_CHECK(first_study.boundary_conditions_sha256.size() == 64);
        LAB_CHECK(first_study.computational_mesh_sha256 != first_study.analysis_mesh_sha256);
        // Verify malformed publication state without changing the actual solver inputs.
        wb->run_nonlinear_fea_cpp();
        const auto midpoint = wb->analysis_scene.vertices.size() / 2;
        const auto previous = wb->analysis_scene.vertices[midpoint].px;
        wb->analysis_scene.vertices[midpoint].px += 0.001f;
        wb->wait_for_native_solver();
        LAB_CHECK(wb->study_history.size() == old_study_cnt);
        LAB_CHECK(wb->export_banner.find("Discarded stale") != std::string::npos);
        wb->analysis_scene.vertices[midpoint].px = previous;

        aerolab::StudyContent sample;
        sample.source = first_study.analysis_mesh_sha256;
        sample.mesh = first_study.computational_mesh_sha256;
        sample.units = "Pa";
        sample.support = "elements";
        auto identity = [](const auto &content) {
            aerolab::EmbeddedCfdFeaCache cache;
            content.publish(cache, "solve", "input", true, true);
            return cache.result_sha256;
        };
        auto mutated = sample;
        mutated.units = "MPa";
        LAB_CHECK(identity(mutated) != identity(sample));
        mutated = sample;
        mutated.support = "nodes";
        LAB_CHECK(identity(mutated) != identity(sample));
        mutated = sample;
        mutated.upstream = "different_result";
        LAB_CHECK(identity(mutated) != identity(sample));

        wb->params.fea_load_factor_g = 9.0f;
        wb->rebuild_geometry();
        wb->run_nonlinear_fea_cpp();
        wb->wait_for_native_solver();
        LAB_CHECK(wb->cfd_fea_cache.has_nonlinear_fea);
        LAB_CHECK(wb->cfd_fea_cache.result_sha256 != res_hash_1);
        LAB_CHECK(wb->study_history.size() > old_study_cnt);
        LAB_CHECK(wb->study_history.back().request_sha256 != first_study.request_sha256);
        LAB_CHECK(wb->study_history.back().boundary_conditions_sha256 != first_study.boundary_conditions_sha256);
        LAB_CHECK(wb->study_history.back().computational_mesh_sha256 == first_study.computational_mesh_sha256);
        LAB_CHECK(wb->save_project_file(f6_proj_path) && wb->open_project_file(f6_proj_path));
        LAB_CHECK(wb->study_history.size() > old_study_cnt);
        const auto &saved = wb->study_history[old_study_cnt - 1];
        LAB_CHECK(saved.study_id == first_study.study_id && saved.result_digest_version == 5);
        LAB_CHECK(saved.request_sha256 == first_study.request_sha256 && saved.result_sha256 == res_hash_1);
        LAB_CHECK(saved.computational_mesh_sha256 == first_study.computational_mesh_sha256);
        LAB_CHECK(saved.boundary_conditions_sha256 == first_study.boundary_conditions_sha256);
    }

    // F7 Material Fallback Honesty, Result Digest v3 & Study Isolation (§12, §15-16)
    {
        // 1. Unresolved structural material fails closed without substituting CFRP constants (§12)
        wb->new_project(aerolab::VehicleFamily::CustomPart);
        wb->params.active_part.sketch_kind = aerolab::SketchShapeKind::RoundedPlate;
        wb->params.structural_material_id = "nonexistent_alloy_f7";
        wb->params.nonlinear_fea_mode = 0;
        wb->rebuild_geometry();
        LAB_CHECK(!wb->analysis_scene.all_solid_materials_resolved);
        LAB_CHECK(wb->analysis_scene.has_unrecognized_material_fallback);
        wb->run_nonlinear_fea_cpp();
        wb->wait_for_native_solver();
        LAB_CHECK(!wb->cfd_fea_cache.has_nonlinear_fea);

        // 2. Study isolation: structural solve -> fluid-only solve clears stale structural fields;
        //    uncoupled structural solve clears stale fluid fields (§16)
        wb->new_project(aerolab::VehicleFamily::CustomPart);
        wb->params.active_part.sketch_kind = aerolab::SketchShapeKind::RoundedPlate;
        wb->params.structural_material_id = "alu_6061_t6";
        wb->params.nonlinear_fea_mode = 0;
        wb->params.fea_load_factor_g = 3.0f;
        wb->rebuild_geometry();
        LAB_CHECK(!std::isfinite(wb->evidence.lift_n) && !std::isfinite(wb->evidence.drag_n));
        LAB_CHECK(!std::isfinite(wb->evidence.thrust_to_weight) && wb->evidence.curve_cl.empty());
        const auto part_report = wb->build_engineering_report_request("part-report.html");
        LAB_CHECK(!part_report.find("cl") && !part_report.find("cd"));
        LAB_CHECK(wb->worker()->build_compare_payload_json(
            wb->evidence, wb->doc_meta.engineering_input_sha256, "{}").empty());
        LAB_CHECK(wb->worker()->build_ewis_payload_json(wb->params, wb->evidence, f1_dir).empty());
        wb->run_nonlinear_fea_cpp();
        wb->wait_for_native_solver();
        LAB_CHECK(wb->cfd_fea_cache.has_nonlinear_fea);
        LAB_CHECK(!wb->cfd_fea_cache.panel_vm_mpa.empty());
        const auto &eq = wb->cfd_fea_cache.nonlinear_res.equilibrium;
        LAB_CHECK(std::abs(eq.applied_force_total_n[2] + eq.structural_mass_kg * 9.80665 * 3.0) < 1e-8);
        const std::string fea_hash_a = wb->cfd_fea_cache.result_sha256;
        LAB_CHECK(!fea_hash_a.empty());

        // Repeat identical solve produces identical deterministic content hash
        wb->run_nonlinear_fea_cpp();
        wb->wait_for_native_solver();
        LAB_CHECK(wb->cfd_fea_cache.result_sha256 == fea_hash_a);

        // Fluid-only solve clears prior structural fields & sets fluid digest
        wb->params.viscous_cfd_res = 0;
        wb->params.viscous_cfd_max_iters = 40;
        wb->rebuild_geometry();
        wb->run_viscous_3d_cfd_cpp();
        wb->wait_for_native_solver();
        if (wb->cfd_fea_cache.has_viscous_3d) {
            LAB_CHECK(!wb->cfd_fea_cache.has_nonlinear_fea);
            LAB_CHECK(wb->cfd_fea_cache.panel_vm_mpa.empty());
            LAB_CHECK(wb->cfd_fea_cache.result_sha256 != fea_hash_a);
        } else {
            LAB_CHECK(wb->cfd_fea_cache.panel_vm_mpa.empty());
            LAB_CHECK(wb->cfd_fea_cache.result_sha256.empty());
        }

        // A standalone part without a pressure field uses only supported body loads.
        wb->cfd_fea_cache.has_viscous_3d = false;
        wb->cfd_fea_cache.panel_cp.clear();
        wb->run_nonlinear_fea_cpp();
        wb->wait_for_native_solver();
        LAB_CHECK(wb->cfd_fea_cache.has_nonlinear_fea);
        LAB_CHECK(wb->cfd_fea_cache.panel_cp.empty());
        LAB_CHECK(!wb->cfd_fea_cache.structural_loaded_from_cfd);
    }

    // F8 Audit Remediation, Digest v4, Study Isolation, Presentation Invariance & Exact Geometry Checks
    {
        // 1. §23 CustomPart assembly with inserted unmapped solid must fail closed on material resolution
        //    (never inherit custom_part's active structural material onto untagged inserted parts).
        wb->new_project(aerolab::VehicleFamily::CustomPart);
        wb->params.structural_material_id = "alu_6061_t6";
        aerolab::InsertedLibraryPart ins;
        ins.instance_id = "f8_unmapped_ins";
        ins.name = "Unmapped Housing";
        ins.category = "custom";
        ins.mass_kg = 0.05;
        ins.od_mm = 40.0f;
        ins.height_mm = 15.0f;
        ins.pos_m = {0.15f, 0.0f, 0.02f};
        wb->params.inserted_parts.push_back(ins);
        wb->rebuild_geometry();
        LAB_CHECK(!wb->analysis_scene.all_solid_materials_resolved);
        LAB_CHECK(wb->analysis_scene.has_unrecognized_material_fallback);
        LAB_CHECK(wb->analysis_scene.solid_regions.size() >= 2);
        bool saw_unassigned = false;
        for (const auto &sr : wb->analysis_scene.solid_regions) {
            if (!sr.material_resolved && sr.material_provenance == "UNASSIGNED_SOLID_GLOBAL_FALLBACK") {
                saw_unassigned = true;
            }
        }
        LAB_CHECK(saw_unassigned);
        const auto prior_studies = wb->study_history.size();
        for (const auto solve : {&aerolab::AppWorkbench::trigger_embedded_cfd_fea_solve,
                                 &aerolab::AppWorkbench::run_nonlinear_fea_cpp,
                                 &aerolab::AppWorkbench::run_conformal_3d_arbitrary_solve_cpp}) {
            wb->export_banner.clear();
            (wb.get()->*solve)();
            LAB_CHECK(wb->export_banner.find("unassigned structural material for solid ") != std::string::npos);
            LAB_CHECK(wb->export_banner.find("UNASSIGNED_SOLID_GLOBAL_FALLBACK") != std::string::npos);
            LAB_CHECK(!wb->cfd_fea_cache.cfd_running && !wb->worker()->is_busy());
            LAB_CHECK(wb->study_history.size() == prior_studies);
        }

        // 2. §28-29 Version 5 binds the effective flight request and sampled state.
        wb->new_project(aerolab::VehicleFamily::Multirotor);
        wb->rebuild_geometry();
        wb->worker()->run_cpp_rk4_flight(wb->params, wb->evidence);
        const std::string tdig_1 = wb->evidence.result_sha256;
        LAB_CHECK(tdig_1.size() == 64);
        wb->worker()->run_cpp_rk4_flight(wb->params, wb->evidence);
        LAB_CHECK(wb->evidence.result_sha256 == tdig_1);
        wb->params.battery_capacity_ah = 4.5f;
        wb->rebuild_geometry();
        wb->worker()->run_cpp_rk4_flight(wb->params, wb->evidence);
        LAB_CHECK(wb->evidence.result_sha256.size() == 64 && wb->evidence.result_sha256 != tdig_1);

        // A fluid field alone cannot supply an unavailable stress or load source.
        wb->new_project(aerolab::VehicleFamily::Multirotor);
        wb->params.prop_pitch_deg = 16.5f;
        wb->rebuild_geometry();
        wb->run_conformal_3d_arbitrary_solve_cpp();
        wb->wait_for_native_solver();
        {
            const auto &partial = wb->cfd_fea_cache;
            LAB_CHECK(partial.has_field && partial.last_unstruct_rans.valid && !partial.panel_cp.empty());
            LAB_CHECK(!partial.has_conformal_fea && partial.panel_vm_mpa.empty());
            LAB_CHECK(partial.structural_solver_label.empty() && !std::isfinite(partial.peak_vm_mpa));
            LAB_CHECK(!std::isfinite(partial.max_disp_mm) && !partial.structural_loaded_from_cfd);
            LAB_CHECK(wb->shading_mode == aerolab::ShadingMode::SurfaceCp);
            LAB_CHECK(!wb->doc_meta.evidence_records.empty());
            const auto &saved = wb->doc_meta.evidence_records.back();
            LAB_CHECK(saved.summary.find("FEA unavailable") != std::string::npos);
            LAB_CHECK(saved.summary.find("FEA VM=") == std::string::npos);
            LAB_CHECK(partial.last_conformal_fea_res.termination_reason ==
                      "multirotor assembly joint and load transfer unavailable");
            LAB_CHECK(!saved.metrics.find("load_source") && !saved.metrics.find("peak_vm_mpa"));
            LAB_CHECK(!saved.metrics.find("mass_consistency_status") && !saved.metrics.find("max_disp_mm"));
            LAB_CHECK(saved.metrics.find("structural_field_available") &&
                      !saved.metrics.find("structural_field_available")->get_bool());
            LAB_CHECK(saved.metrics.find("execution_status")->get_string() == "PARTIAL");

            // Verify the direction against the published RANS field, not the potential-flow prepass.
            LAB_CHECK(!partial.streamlines_3d.empty());
            const auto &cells = partial.last_cfd_mesh.cells;
            const auto &vel = partial.last_unstruct_rans.cell_vel_m_s;
            LAB_CHECK(!cells.empty() && cells.size() == vel.size());
            for (const auto &line : partial.streamlines_3d) {
                LAB_CHECK(line.size() > 1);
                const auto &p = line.front();
                auto distance2 = [&](const auto &cell) {
                    double sum = 0.0;
                    for (int k = 0; k < 3; ++k) {
                        const double delta = cell.centroid_m[k] - p[k];
                        sum += delta * delta;
                    }
                    return sum;
                };
                const auto nearest = std::min_element(cells.begin(), cells.end(),
                    [&](const auto &x, const auto &y) { return distance2(x) < distance2(y); });
                const auto &u = vel[nearest - cells.begin()];
                double dot = 0.0, du = 0.0, dx = 0.0;
                for (int k = 0; k < 3; ++k) {
                    const double step = line[1][k] - p[k];
                    dot += u[k] * step;
                    du += u[k] * u[k];
                    dx += step * step;
                }
                LAB_CHECK(dot > 0 && dot / std::sqrt(du * dx) > 0.99999999);
            }
        }

        // 3. §30 Reloaded unconverged study history preserves converged=false + Conformal 3D C3D8I label & digest
        wb->new_project(aerolab::VehicleFamily::CustomPart);
        wb->params.active_part.sketch_kind = aerolab::SketchShapeKind::RoundedPlate;
        wb->params.structural_material_id = "missing_material_for_regression";
        wb->rebuild_geometry();
        const auto before_refusal = wb->study_history.size();
        wb->run_conformal_3d_arbitrary_solve_cpp();
        wb->wait_for_native_solver();
        LAB_CHECK(wb->study_history.size() == before_refusal);
        LAB_CHECK(wb->export_banner.find("unknown structural material") != std::string::npos);
        wb->params.structural_material_id = "alu_6061_t6";
        wb->params.nonlinear_fea_mode = 0;
        wb->params.fea_load_factor_g = 2.0f;
        wb->params.altitude_asl_m = 3500.0f;
        wb->params.oat_c = 20.0f;
        wb->params.airspeed_m_s = 18.0f;
        wb->rebuild_geometry();
        wb->cfd_fea_cache.viewed_pressure_cp = {-137.0f};
        wb->cfd_fea_cache.viewed_pressure_frame = 0;
        wb->run_conformal_3d_arbitrary_solve_cpp();
        wb->wait_for_native_solver();
        LAB_CHECK(wb->cfd_fea_cache.has_conformal_fea);
        LAB_CHECK(wb->cfd_fea_cache.viewed_pressure_cp.empty());
        LAB_CHECK(wb->cfd_fea_cache.viewed_pressure_frame == -1);
        LAB_CHECK(wb->cfd_fea_cache.last_conformal_fea_res.exploratory_unqualified_cfd_load);
        LAB_CHECK(!wb->cfd_fea_cache.last_conformal_fea_res.structural_fos_available);
        LAB_CHECK(std::isnan(wb->cfd_fea_cache.structural_fos));
        LAB_CHECK(wb->cfd_fea_cache.structural_solver_label == "Native Conformal C3D8I FEM");
        LAB_CHECK(wb->cfd_fea_cache.structural_loaded_from_cfd);
        LAB_CHECK(wb->cfd_fea_cache.cfd_source_study_id.empty());
        LAB_CHECK(wb->shading_mode == aerolab::ShadingMode::StressVonMises);
        const double expected_cp_scale = 0.5 * 101325.0 * 18.0 * 18.0 / (287.052874 * 293.15);
        LAB_CHECK(wb->cfd_fea_cache.last_unstruct_rans.valid);
        LAB_CHECK(std::abs(wb->cfd_fea_cache.cfd_ref_dynamic_pressure_pa - expected_cp_scale) < 1e-8);
        const auto &coupled_metrics = wb->doc_meta.evidence_records.back().metrics;
        LAB_CHECK(wb->cfd_fea_cache.last_conformal_potential.valid);
        const auto *potential_digest = coupled_metrics.find("potential_field_sha256");
        LAB_CHECK(potential_digest && potential_digest->get_string() == lab::conformal_potential_field_sha256(
            wb->cfd_fea_cache.last_cfd_mesh, wb->cfd_fea_cache.last_conformal_potential));
        const auto *saved_scale = coupled_metrics.find("surface_cp_pressure_scale_pa");
        double scale = 0.0;
        LAB_CHECK(saved_scale && saved_scale->try_double(scale) && std::abs(scale - expected_cp_scale) < 1e-8);
        LAB_CHECK(coupled_metrics.find("load_source") && coupled_metrics.find("load_source")->get_string() ==
                  wb->cfd_fea_cache.last_conformal_fea_res.load_source_label);
        LAB_CHECK(coupled_metrics.find("structural_field_available") &&
                  coupled_metrics.find("structural_field_available")->get_bool());
        LAB_CHECK(coupled_metrics.find("peak_vm_mpa") && coupled_metrics.find("max_disp_mm"));
        const std::string conf_digest = wb->cfd_fea_cache.result_sha256;
        LAB_CHECK(conf_digest.size() == 64);

        aerolab::AppWorkbench::StudyLineageRecord unconv_rec;
        unconv_rec.study_id = "f8_unconv_study";
        unconv_rec.kind = "UnconvergedTest";
        unconv_rec.solver_label = "TestSolver";
        unconv_rec.engineering_input_sha256 = wb->doc_meta.engineering_input_sha256;
        unconv_rec.analysis_mesh_sha256 = wb->analysis_scene.analysis_mesh_sha256;
        unconv_rec.document_revision = wb->doc_meta.document_revision;
        unconv_rec.converged = false;
        unconv_rec.accepted = false;
        unconv_rec.summary = "NOT_CONVERGED";
        wb->study_history.push_back(std::move(unconv_rec));
        const std::filesystem::path f8_unconv_path = f1_dir / "f8_unconv.aero.json";
        LAB_CHECK(wb->save_project_file(f8_unconv_path));
        LAB_CHECK(wb->open_project_file(f8_unconv_path));
        LAB_CHECK(!wb->study_history.empty());
        LAB_CHECK(!wb->study_history.back().converged);
        LAB_CHECK(!wb->cfd_fea_cache.last_conformal_potential.valid);
        auto& saved_screen = wb->doc_meta.evidence_records.back();
        saved_screen.solver_id = "python_vlm_fea_screening";
        saved_screen.metrics.set("converged", true); // Old files stored has_field here.
        const auto legacy_screen_path = f1_dir / "legacy-screening.json";
        LAB_CHECK(wb->save_project_file(legacy_screen_path));
        LAB_CHECK(wb->open_project_file(legacy_screen_path));
        LAB_CHECK(!wb->study_history.empty());
        LAB_CHECK(wb->study_history.back().iterative_status == "NOT_APPLICABLE");
        LAB_CHECK(!wb->study_history.back().converged && !wb->study_history.back().accepted);

        // 4. §33-34 Cross-discipline study isolation & load_embedded_cfd_fea_json clearing stale native cache
        const std::filesystem::path f8_vlm_json = f1_dir / "f8_vlm_screening.json";
        {
            std::ofstream vf(f8_vlm_json);
            vf << "{\n"
               << "  \"n_aero_panels\": 2,\n"
               << "  \"n_fluid_cells\": 128,\n"
               << "  \"n_solid_elems\": 16,\n"
               << "  \"peak_suction_cp\": -0.75,\n"
               << "  \"peak_vm_mpa\": 12.5,\n"
               << "  \"structural_fos\": null,\n"
               << "  \"panel_cp\": [-0.5, -0.3],\n"
               << "  \"panel_von_mises_mpa\": [10.0, 12.5],\n"
               << "  \"streamlines\": [[[0.0, 0.0, 0.0], [0.2, 0.0, 0.0]]]\n"
               << "}\n";
        }
        aerolab::EmbeddedCfdFeaCache iso_cache = wb->cfd_fea_cache;
        iso_cache.has_conformal_fea = true;
        iso_cache.has_nonlinear_fea = true;
        iso_cache.has_viscous_3d = true;
        iso_cache.cfd_ref_dynamic_pressure_pa = 250.0;
        iso_cache.structural_loaded_from_cfd = true;
        LAB_CHECK(aerolab::load_embedded_cfd_fea_json(f8_vlm_json, iso_cache));
        LAB_CHECK(iso_cache.has_field);
        LAB_CHECK(!std::isfinite(iso_cache.structural_fos));
        LAB_CHECK(!iso_cache.has_conformal_fea);
        LAB_CHECK(!iso_cache.has_nonlinear_fea);
        LAB_CHECK(!iso_cache.has_viscous_3d);
        LAB_CHECK(iso_cache.cfd_ref_dynamic_pressure_pa == 0.0);
        LAB_CHECK(!iso_cache.structural_loaded_from_cfd);
        LAB_CHECK(iso_cache.status_summary.find("Python VLM") != std::string::npos);
        LAB_CHECK(iso_cache.panel_cp[0] == -0.5f && iso_cache.panel_vm_mpa[0] == 10.f);
        {
            std::ofstream vf(f8_vlm_json);
            vf << R"({"field_support":{"panel_cp":"surface_triangle"},"panel_cp":[1,2],"panel_von_mises_mpa":[3]})";
        }
        LAB_CHECK(!aerolab::load_embedded_cfd_fea_json(f8_vlm_json, iso_cache));
        LAB_CHECK(iso_cache.panel_cp[0] == -0.5f);

        // 5. Presentation invariance across Low/Medium/High tessellation, Ortho, Section Cut, Explode & Appearance
        wb->new_project(aerolab::VehicleFamily::CustomPart);
        wb->params.active_part.sketch_kind = aerolab::SketchShapeKind::RoundedPlate;
        wb->params.structural_material_id = "alu_6061_t6";
        wb->rebuild_geometry();
        const std::size_t ref_an_verts = wb->analysis_scene.vertices.size();
        const std::string ref_an_sha = wb->analysis_scene.analysis_mesh_sha256;
        const double ref_mass = wb->evidence.total_mass_kg;

        wb->graphics.visual_tessellation_scale = 0.5f; // Low
        wb->graphics.perspective_projection = false;   // Ortho
        wb->section_cut.enabled = true;
        wb->params.explode_factor = 0.8f;
        wb->params.custom_part_appearance = {"matte_carbon", {0.2f, 0.25f, 0.3f}, 0.15f, 0.85f, 0.04f, 1.0f};
        wb->rebuild_geometry();
        LAB_CHECK(wb->scene.has_custom_pbr);
        LAB_CHECK(std::abs(wb->scene.custom_pbr_roughness - 0.85f) < 1e-5f);
        LAB_CHECK(wb->analysis_scene.vertices.size() == ref_an_verts);
        LAB_CHECK(wb->analysis_scene.analysis_mesh_sha256 == ref_an_sha);
        LAB_CHECK(std::abs(wb->evidence.total_mass_kg - ref_mass) < 1e-12);

        wb->graphics.visual_tessellation_scale = 2.0f; // High
        wb->graphics.perspective_projection = true;
        wb->section_cut.enabled = false;
        wb->params.explode_factor = 0.0f;
        wb->rebuild_geometry();
        LAB_CHECK(wb->analysis_scene.vertices.size() == ref_an_verts);
        LAB_CHECK(wb->analysis_scene.analysis_mesh_sha256 == ref_an_sha);
        LAB_CHECK(std::abs(wb->evidence.total_mass_kg - ref_mass) < 1e-12);
    }

    wb->shutdown();
    std::filesystem::remove_all(f1_dir);
}
