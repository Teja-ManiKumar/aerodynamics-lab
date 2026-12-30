#include "worker_ipc.hpp"

#include "cad_mesh_builder.hpp"
#include "flight_identity.hpp"
#include "freeform_sketch_cad.hpp"
#include "library_and_mates_ui.hpp"
#include "lab/engineering_document.hpp"
#include "lab/flight_rk4.hpp"
#include "lab/peer_bundle.hpp"
#include "lab/thermal_physics.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <set>
#include <sstream>
#include <stdexcept>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <commdlg.h>
#include <imgui.h>
#else
#include <cerrno>
#include <limits.h>
#include <signal.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>
#ifdef __APPLE__
#include <mach-o/dyld.h>
#endif
#endif

namespace aerolab {
namespace {

std::string json_escape(const std::string &s) {
    std::ostringstream oss;
    for (unsigned char ch : s) {
        switch (ch) {
        case '"': oss << "\\\""; break;
        case '\\': oss << "\\\\"; break;
        case '\b': oss << "\\b"; break;
        case '\f': oss << "\\f"; break;
        case '\n': oss << "\\n"; break;
        case '\r': oss << "\\r"; break;
        case '\t': oss << "\\t"; break;
        default:
            if (ch < 0x20) {
                oss << "\\u" << std::hex << std::setw(4) << std::setfill('0') << static_cast<unsigned>(ch) << std::dec;
            } else {
                oss << static_cast<char>(ch);
            }
            break;
        }
    }
    return oss.str();
}

struct ResolvedHardwareIds {
    std::string motor_id;
    std::string propeller_id;
    std::string esc_id;
    std::string battery_id;
    std::string catalog_power_id;
};

ResolvedHardwareIds resolve_hardware_ids(const AircraftDesignParams &params) {
    ResolvedHardwareIds hw;
    switch (params.hardware_catalog_idx) {
    case 1: hw.catalog_power_id = "motor_ecoii_2807_1300kv"; break;
    case 2: hw.catalog_power_id = "edf_70mm_12b_6s"; break;
    case 3: hw.catalog_power_id = "motor_coreless_7x20_1s"; break;
    case 4: hw.catalog_power_id = "turbine_kingtech_k45g4"; break;
    case 5: hw.catalog_power_id = "turbine_jetcat_p100rx"; break;
    default: hw.catalog_power_id = !params.active_propulsion_part_id.empty() ? params.active_propulsion_part_id : "motor_mn3508_kv380"; break;
    }

    const bool heavy_power = (params.battery_cells_s >= 10) || (params.installed_prop_diameter_m() >= 0.65f) ||
                             (params.active_propulsion_part_id.find("p80") != std::string::npos) ||
                             (params.active_propulsion_part_id.find("u8ii") != std::string::npos) ||
                             (params.active_propulsion_part_id.find("x11") != std::string::npos);
    if (heavy_power) {
        hw.motor_id = "tmotor_p80iii_kv100";
        hw.propeller_id = "tmotor_g30x105_cf";
        hw.esc_id = "esc_80a_12s";
        hw.battery_id = "generic_12s_22000mah";
    } else {
        hw.motor_id = "tmotor_mn3508_kv380";
        hw.propeller_id = "tmotor_p15x5_cf";
        hw.esc_id = "generic_esc_20a";
        hw.battery_id = "generic_6s_lipo_16000mah";
    }
    return hw;
}

} // namespace

namespace {

std::filesystem::path detect_executable_dir() {
    std::error_code ec;
#ifdef _WIN32
    wchar_t buf[32768];
    const DWORD len = GetModuleFileNameW(nullptr, buf, 32768);
    if (len > 0 && len < 32768) {
        return std::filesystem::path(buf).parent_path();
    }
#elif defined(__APPLE__)
    uint32_t sz = 0;
    _NSGetExecutablePath(nullptr, &sz);
    if (sz > 0) {
        std::string buf(sz, '\0');
        if (_NSGetExecutablePath(buf.data(), &sz) == 0) {
            return std::filesystem::weakly_canonical(std::filesystem::path(buf.c_str()), ec).parent_path();
        }
    }
#else
    char buf[PATH_MAX]{};
    const ssize_t len = readlink("/proc/self/exe", buf, sizeof(buf) - 1);
    if (len > 0) {
        buf[len] = '\0';
        return std::filesystem::path(buf).parent_path();
    }
#endif
    return {};
}

bool is_aerolab_resource_root(const std::filesystem::path &cand) {
    std::error_code ec;
    if (cand.empty()) return false;
    if (std::filesystem::exists(cand / "scripts" / "lab_project.py", ec)) return true;
    if (std::filesystem::exists(cand / "data" / "components", ec) &&
        std::filesystem::exists(cand / "package_manifest.json", ec)) {
        return true;
    }
    return false;
}

std::filesystem::path walk_up_for_resource_root(std::filesystem::path cur) {
    for (int i = 0; i < 6 && !cur.empty(); ++i) {
        if (is_aerolab_resource_root(cur)) return cur;
        if (!cur.has_parent_path() || cur == cur.parent_path()) break;
        cur = cur.parent_path();
    }
    return {};
}

int command_default_timeout_ms(const std::string &cmd) {
    if (cmd == "embedded-cfd-fea" || cmd == "vv-dossier" || cmd == "opt-design" || cmd == "opt-sweep") {
        return 180000;
    }
    if (cmd == "freeform-cad" || cmd == "export-assembly-step") {
        return 90000;
    }
    return 120000;
}

struct ResolvedPythonRuntime {
    std::filesystem::path exe;
    std::string source;
    bool bundled = false;
    std::string error;
};

bool manifest_declares_bundled_python(const std::filesystem::path &repo_root) {
    std::error_code ec;
    const auto manifest = repo_root / "package_manifest.json";
    if (!std::filesystem::exists(manifest, ec)) return false;
    std::ifstream ifs(lab::to_fs_path(manifest));
    std::string content((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    return content.find("\"python_runtime_bundled\": true") != std::string::npos ||
           content.find("\"python_runtime_bundled\":true") != std::string::npos;
}

#ifdef _WIN32
std::wstring utf8_to_wide(const std::string &s) {
    if (s.empty()) return {};
    const int n = MultiByteToWideChar(CP_UTF8, 0, s.c_str(), -1, nullptr, 0);
    if (n <= 0) return std::wstring(s.begin(), s.end());
    std::wstring out(static_cast<std::size_t>(n - 1), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.c_str(), -1, out.data(), n);
    return out;
}

ResolvedPythonRuntime resolve_python_executable_win(const std::filesystem::path &repo_root) {
    std::error_code ec;
    if (const wchar_t *py_env = _wgetenv(L"LAB_PYTHON"); py_env && *py_env) {
        const std::filesystem::path p(py_env);
        if (std::filesystem::exists(p, ec)) return {p, "explicit_env_override", false, ""};
        wchar_t found[MAX_PATH]{};
        if (SearchPathW(nullptr, py_env, L".exe", MAX_PATH, found, nullptr) > 0) {
            return {std::filesystem::path(found), "explicit_env_override", false, ""};
        }
        return {{}, "explicit_env_override_invalid", false, "LAB_PYTHON override does not point to an existing Python executable"};
    }
    const bool expect_bundled = std::filesystem::exists(repo_root / "python_runtime", ec) || manifest_declares_bundled_python(repo_root);
    const auto bundled_exe = repo_root / "python_runtime" / "python.exe";
    if (expect_bundled) {
        if (std::filesystem::is_regular_file(bundled_exe, ec)) {
            return {bundled_exe, "bundled_runtime", true, ""};
        }
        return {{}, "bundled_runtime_broken", false,
                "Bundled python_runtime is declared/present but python_runtime/python.exe is missing (refusing silent system-Python fallback)"};
    }
    const auto dev_venv = repo_root / ".local" / "cad-venv" / "Scripts" / "python.exe";
    if (std::filesystem::is_regular_file(dev_venv, ec)) {
        return {dev_venv, "dev_venv", false, ""};
    }
    if (std::filesystem::exists(repo_root / "package_manifest.json", ec) && !std::filesystem::exists(repo_root / ".git", ec)) {
        return {{}, "unbundled_installed_no_runtime", false,
                "Installed distribution has no bundled python_runtime and LAB_PYTHON is not set (use --no-python or install runtime)"};
    }
    wchar_t found[MAX_PATH]{};
    if (SearchPathW(nullptr, L"python.exe", nullptr, MAX_PATH, found, nullptr) > 0) {
        return {std::filesystem::path(found), "external_system_python_fallback", false, ""};
    }
    return {{}, "missing", false, "Python runtime executable not found (checked LAB_PYTHON, bundled runtime, dev venv, PATH)"};
}
#else
ResolvedPythonRuntime resolve_python_executable_posix(const std::filesystem::path &repo_root) {
    std::error_code ec;
    auto check_exec = [&](const std::filesystem::path &p) -> bool {
        return !p.empty() && std::filesystem::is_regular_file(p, ec) && (access(p.c_str(), X_OK) == 0);
    };
    if (const char *py_env = std::getenv("LAB_PYTHON"); py_env && *py_env) {
        const std::filesystem::path p(py_env);
        if (p.has_parent_path()) {
            if (check_exec(p)) return {p, "explicit_env_override", false, ""};
            return {{}, "explicit_env_override_invalid", false, "LAB_PYTHON override does not resolve to an executable"};
        }
        if (const char *path_env = std::getenv("PATH")) {
            std::stringstream ss(path_env);
            std::string dir;
            while (std::getline(ss, dir, ':')) {
                if (check_exec(std::filesystem::path(dir) / py_env)) {
                    return {std::filesystem::path(dir) / py_env, "explicit_env_override", false, ""};
                }
            }
        }
        return {{}, "explicit_env_override_invalid", false, "LAB_PYTHON override not found on PATH"};
    }
    const bool expect_bundled = std::filesystem::exists(repo_root / "python_runtime", ec) || manifest_declares_bundled_python(repo_root);
    if (expect_bundled) {
        for (const auto &cand : {
                 repo_root / "python_runtime" / "bin" / "python3",
                 repo_root / "python_runtime" / "bin" / "python",
             }) {
            if (check_exec(cand)) return {cand, "bundled_runtime", true, ""};
        }
        return {{}, "bundled_runtime_broken", false,
                "Bundled python_runtime is declared/present but interpreter is missing or non-executable (refusing silent system-Python fallback)"};
    }
    const auto dev_venv = repo_root / ".local" / "cad-venv" / "bin" / "python";
    if (check_exec(dev_venv)) return {dev_venv, "dev_venv", false, ""};
    if (std::filesystem::exists(repo_root / "package_manifest.json", ec) && !std::filesystem::exists(repo_root / ".git", ec)) {
        return {{}, "unbundled_installed_no_runtime", false,
                "Installed distribution has no bundled python_runtime and LAB_PYTHON is not set (use --no-python or install runtime)"};
    }
    if (const char *path_env = std::getenv("PATH")) {
        for (const char *exe_name : {"python3", "python"}) {
            std::stringstream ss(path_env);
            std::string dir;
            while (std::getline(ss, dir, ':')) {
                const auto cand = std::filesystem::path(dir) / exe_name;
                if (check_exec(cand)) return {cand, "external_system_python_fallback", false, ""};
            }
        }
    }
    return {{}, "missing", false, "Python runtime executable not found (checked LAB_PYTHON, bundled runtime, dev venv, PATH)"};
}
#endif

} // namespace

std::filesystem::path detect_repo_root() {
    std::error_code ec;
#ifdef _WIN32
    if (const wchar_t *res_env = _wgetenv(L"AEROLAB_RESOURCES_DIR"); res_env && *res_env) {
        const auto p = std::filesystem::path(res_env);
        if (is_aerolab_resource_root(p)) return p;
    }
#else
    if (const char *res_env = std::getenv("AEROLAB_RESOURCES_DIR"); res_env && *res_env) {
        const auto p = std::filesystem::path(res_env);
        if (is_aerolab_resource_root(p)) return p;
    }
#endif
    if (const auto exe_dir = detect_executable_dir(); !exe_dir.empty()) {
        for (const auto &bundle_rel : {
                 exe_dir / ".." / "share" / "aerodynamics-lab", // Linux AppDir (usr/bin/../share/aerodynamics-lab)
                 exe_dir / ".." / "Resources",                  // macOS .app (Contents/MacOS/../Resources)
             }) {
            const auto cand = std::filesystem::weakly_canonical(bundle_rel, ec);
            if (!cand.empty() && is_aerolab_resource_root(cand)) return cand;
        }
        if (const auto found = walk_up_for_resource_root(exe_dir); !found.empty()) {
            return found;
        }
    }
    if (const auto found = walk_up_for_resource_root(std::filesystem::current_path(ec)); !found.empty()) {
        return found;
    }
    if (const auto exe_dir = detect_executable_dir(); !exe_dir.empty()) {
        return exe_dir;
    }
    return std::filesystem::current_path(ec);
}

WorkerIPC::WorkerIPC(std::filesystem::path repo_root)
    : repo_root_(std::move(repo_root)),
      session_id_(lab::generate_uuid_v4()),
      log_dir_(lab::resolve_writable_state_dir(repo_root_, "logs")),
      exports_dir_(lab::resolve_writable_state_dir(repo_root_, "exports") / "native_exports"),
      tmp_dir_(lab::resolve_writable_state_dir(repo_root_, "cache") / "native_ipc" / ("session_" + session_id_)) {
    std::error_code ec;
    lab::create_directories_long_safe(tmp_dir_, ec);
    lab::create_directories_long_safe(log_dir_, ec);
    lab::create_directories_long_safe(exports_dir_, ec);
    status_.session_id = session_id_;
    append_log("Aerodynamics Lab C++20 engine initialized. Resources: " + repo_root_.string() +
               " | Session: " + session_id_);
}

WorkerIPC::~WorkerIPC() {
    shutdown_worker();
}

void WorkerIPC::shutdown_worker() {
    shutting_down_.store(true);
    cancel_active_job();
    if (worker_thread_.joinable()) {
        worker_thread_.join();
    }
    std::error_code ec;
    if (!tmp_dir_.empty()) {
        lab::remove_all_long_safe(tmp_dir_);
    }
}

void WorkerIPC::set_active_project_context(
    const std::string &project_id,
    const std::string &revision_id,
    int doc_rev) {
    std::lock_guard lock(mu_);
    const bool project_switched = !active_project_id_.empty() && active_project_id_ != project_id;
    const bool switched = !active_project_id_.empty() &&
        (project_switched || active_revision_id_ != revision_id || active_doc_revision_ != doc_rev);
    active_project_id_ = project_id;
    active_revision_id_ = revision_id;
    active_doc_revision_ = doc_rev;
    if (switched) {
        // Drain each independent mailbox, even if the general flag was already set.
        const bool had_result = pending_result_.exchange(false);
        const bool had_mesh = pending_occt_mesh_.exchange(false);
        const bool had_field = pending_cfd_fea_.exchange(false);
        if (project_switched && !busy_.load()) {
            WorkerJobStatus ready;
            ready.session_id = session_id_;
            ready.log_lines = std::move(status_.log_lines);
            status_ = std::move(ready);
        }
        if (had_result || had_mesh || had_field) {
            status_.lifecycle_state = WorkerLifecycleState::ResultSuperseded;
            status_.result_superseded = true;
            status_.summary_line = "Discarded worker output from a previous project or revision.";
        }
    }
}

void WorkerIPC::append_log(const std::string &line) {
    std::lock_guard lock(mu_);
    status_.log_lines.push_back(line);
    if (status_.log_lines.size() > 200) {
        status_.log_lines.erase(status_.log_lines.begin());
    }
    std::error_code ec;
    lab::create_directories_long_safe(log_dir_, ec);
#ifdef _WIN32
    const unsigned long pid = static_cast<unsigned long>(GetCurrentProcessId());
#else
    const unsigned long pid = static_cast<unsigned long>(getpid());
#endif
    const std::string pid_suffix = std::to_string(pid);
    const auto log_path = log_dir_ / ("aerolab_" + pid_suffix + ".log");
    if (std::filesystem::exists(log_path, ec) && std::filesystem::file_size(log_path, ec) > 262144) {
        std::filesystem::rename(log_path, log_dir_ / ("aerolab_" + pid_suffix + ".log.1"), ec);
    }
    std::ofstream lfs(lab::to_fs_path(log_path), std::ios::app);
    if (lfs.is_open()) {
        lfs << line << "\n";
    }
}

bool WorkerIPC::cancel_active_job() {
    {
        std::lock_guard lock(mu_);
        // Completion also clears busy_ under mu_. Only one operation can win.
        if (!busy_.load()) return false;
        cancel_requested_.store(true);
        status_.lifecycle_state = WorkerLifecycleState::CancellationRequested;
        status_.summary_line = "Cancellation requested by user for active worker job.";
    }
    append_log("Cancellation requested by user for active worker job.");
    return true;
}

WorkerJobStatus WorkerIPC::snapshot_status() const {
    std::lock_guard lock(mu_);
    auto snapshot = status_;
    if (snapshot.lifecycle_state == WorkerLifecycleState::Idle && no_python_mode())
        snapshot.summary_line = "Ready (local C++20 lab_core, Python worker disabled)";
    return snapshot;
}

void WorkerIPC::run_cpp_rk4_multirotor(const AircraftDesignParams &params, LiveEvidenceSummary &summary,
                                       const GeneratedCADScene *scene) {
    run_cpp_rk4_flight(params, summary, scene);
}

namespace {
void capture_flight_input(const AircraftDesignParams &params, LiveEvidenceSummary &summary) {
    const auto doc = lab::json::parse(WorkerIPC::build_document_v2_json(params, {}));
    if (doc) summary.flight_input_sha256 = lab::compute_v2_engineering_input_sha256(*doc);
}

template<class Result>
void copy_motion(LiveEvidenceSummary &summary, const Result &r) {
    summary.traj_t_s = r.times_s;
    summary.traj_pos_m = r.positions_m;
    summary.traj_quat_wxyz = r.quaternions_wxyz;
    summary.traj_vel_world_m_s = r.velocities_m_s;
    summary.traj_omega_body_rad_s = r.omegas_body_rad_s;
}

void finish_trajectory(LiveEvidenceSummary &summary) {
    summary.result_sha256 = WorkerIPC::compute_trajectory_result_digest_v5(summary);
    summary.trajectory_digest_version = summary.result_sha256.empty() ? 0 : 5;
}
} // namespace

void WorkerIPC::publish_native_flight(const LiveEvidenceSummary &summary, bool ok, std::string message) {
    std::lock_guard lock(mu_);
    // An active background job owns the status panel and cancellation controls.
    status_.log_lines.push_back(message);
    if (status_.log_lines.size() > 200) status_.log_lines.erase(status_.log_lines.begin());
    if (busy_.load()) return;
    WorkerJobStatus result;
    result.session_id = session_id_;
    result.project_id = active_project_id_;
    result.revision_id = active_revision_id_;
    result.document_revision = active_doc_revision_;
    result.input_sha256 = summary.flight_input_sha256;
    result.active_command = "native-rk4";
    result.last_ok = ok;
    result.lifecycle_state = ok ? WorkerLifecycleState::Completed : WorkerLifecycleState::Failed;
    result.summary_line = std::move(message);
    result.log_lines = std::move(status_.log_lines);
    status_ = std::move(result);
}

void WorkerIPC::run_cpp_rk4_flight(const AircraftDesignParams &params, LiveEvidenceSummary &summary,
                                   const GeneratedCADScene *scene) {
    summary.clear_trajectory();
    summary.flight_dynamics_model = "NOT_RUN";
    const bool no_flight_model =
        (params.family == VehicleFamily::CustomPart && !params.attach_custom_part) ||
        params.family == VehicleFamily::RocketSpacecraft ||
        params.family == VehicleFamily::Benchmark200 ||
        params.family == VehicleFamily::Benchmark2000;
    if (no_flight_model) {
        summary.validation_status = "UNSUPPORTED";
        summary.status_detail =
            "6-DoF Sim Refused: Selected CAD/benchmark configuration has no aircraft propulsion/flight dynamics model.";
        publish_native_flight(summary, false, summary.status_detail);
        return;
    }

    const bool is_winged = (params.family == VehicleFamily::FixedWing || params.family == VehicleFamily::Seaplane ||
                            params.family == VehicleFamily::Jet || params.family == VehicleFamily::MorphingWing ||
                            params.family == VehicleFamily::Tailsitter || params.family == VehicleFamily::FlyingWing ||
                            params.family == VehicleFamily::Airliner);
    const double rho = (summary.air_density_kg_m3 > 0.2) ? summary.air_density_kg_m3 : 1.225;
    const double rho_ratio = std::max(0.25, rho / 1.225);
    const double gust_gain = 1.0 + 0.5 * std::clamp(static_cast<double>(params.turbulence_pct) / 100.0, 0.0, 0.6);
    const int cells = std::clamp(params.battery_cells_s, 1, 14);
    const double nom_v = (params.family == VehicleFamily::Jet && (params.hardware_catalog_idx == 4 || params.hardware_catalog_idx == 5))
                             ? 7.4
                             : (static_cast<double>(cells) * 3.85);
    const double min_v = (summary.cutoff_voltage_v > 1.0) ? summary.cutoff_voltage_v : (static_cast<double>(cells) * 3.20);
    GeneratedCADScene derived_scene;
    if (!scene && params.family == VehicleFamily::Multirotor) {
        derived_scene = build_cad_analysis_scene(params, nullptr);
        scene = &derived_scene;
    }
    bool inconsistent_drive = params.family == VehicleFamily::Multirotor &&
                              !multirotor_drive_available(params, *scene);
    if (uses_wing_propeller(params.family)) {
        const double capacity = scene
            ? wing_static_thrust_estimate_n(params, *scene, summary.air_density_kg_m3)
            : wing_static_thrust_estimate_n(params, build_cad_scene(params), summary.air_density_kg_m3);
        const double declared = summary.total_mass_kg * 9.80665 * summary.thrust_to_weight;
        inconsistent_drive = !(capacity > 0.0) || !std::isfinite(declared) ||
            std::abs(declared - capacity) > 1e-9 * capacity;
    }
    if (inconsistent_drive || !std::isfinite(summary.total_mass_kg) || summary.total_mass_kg <= 0.0 ||
        !std::isfinite(summary.thrust_to_weight) || summary.thrust_to_weight <= 0.0) {
        if (summary.validation_status != "FAIL") {
            summary.validation_status = "UNAVAILABLE";
        }
        summary.status_detail = inconsistent_drive ?
            "6-DoF Sim Refused: unavailable or inconsistent propulsion capacity." :
            "6-DoF Sim Refused: Zero or non-finite declared propulsion thrust/mass capacity (no fabricated thrust fallback).";
        publish_native_flight(summary, false, summary.status_detail);
        return;
    }

    capture_flight_input(params, summary);
    const double mass_kg = summary.total_mass_kg;

    lab::MultirotorSimStepResult res;
    if (is_winged) {
        lab::FixedWingSimConfig fw_cfg;
        fw_cfg.mass_kg = mass_kg;
        const double b = std::max(0.15, static_cast<double>(params.wingspan_m));
        const double c_mean = std::max(0.04, 0.5 * (static_cast<double>(params.root_chord_m) + static_cast<double>(params.tip_chord_m)));
        const double s_ref = std::max(0.02, b * c_mean);
        fw_cfg.wing_area_m2 = s_ref;
        fw_cfg.wingspan_m = b;
        fw_cfg.mean_chord_m = c_mean;
        fw_cfg.aspect_ratio = std::max(2.0, (b * b) / s_ref);
        fw_cfg.span_efficiency = 0.82;
        if (summary.inertia_tensor_valid) {
            fw_cfg.inertia_tensor_kg_m2 = summary.inertia_about_cog_kg_m2;
        } else {
            // Explicit category screening inertia estimate when assembly part extents are unavailable
            fw_cfg.inertia_diag_kg_m2 = {
                std::max(0.005, 0.06 * mass_kg * b * b),
                std::max(0.005, 0.08 * mass_kg * c_mean * c_mean * 4.0),
                std::max(0.008, 0.12 * mass_kg * b * b),
            };
        }
        const double declared_tw = summary.thrust_to_weight;
        fw_cfg.max_thrust_n = (mass_kg * 9.80665 * declared_tw) / rho_ratio;
        fw_cfg.air_density_kg_m3 = rho;
        fw_cfg.wind_world_m_s = {params.wind_x_m_s * gust_gain, params.wind_y_m_s * gust_gain, 0.0};
        // Never silently clamp low user airspeed up to 8.0 m/s: pass actual initial airspeed and let applicability reject < 2.0 m/s
        fw_cfg.initial_airspeed_m_s = static_cast<double>(params.airspeed_m_s);
        fw_cfg.target_airspeed_m_s = fw_cfg.initial_airspeed_m_s;
        fw_cfg.initial_altitude_m = 1.5;
        fw_cfg.target_altitude_m = 4.5;
        fw_cfg.dt_s = 0.01;
        fw_cfg.duration_s = 3.2;
        fw_cfg.nominal_bus_voltage_v = nom_v;
        fw_cfg.min_bus_voltage_v = min_v;
        fw_cfg.pack_r0_ohm = std::max(0.005, static_cast<double>(params.battery_r0_ohm));
        fw_cfg.current_per_n_a = std::clamp(summary.hover_or_cruise_current_a / std::max(0.05, mass_kg * 9.80665), 0.15, 12.0);
        try {
            if (summary.inertia_tensor_valid && !summary.inertia_mass_consistent) {
                throw std::invalid_argument("Assembly mass and inertia refer to different mass distributions");
            }
            fw_cfg.dt_s = lab::fixed_wing_screening_step_s(fw_cfg);
            summary.flight_config_sha256 = flight_digest(fw_cfg);
            res = lab::run_fixed_wing_rk4(fw_cfg);
        } catch (const std::exception &ex) {
            summary.flight_dynamics_model = "FIXED_WING_6DOF_INAPPLICABLE";
            if (summary.validation_status != "FAIL") summary.validation_status = "UNSUPPORTED";
            summary.status_detail = std::string("6-DoF Sim Refused: ") + ex.what();
            publish_native_flight(summary, false, summary.status_detail);
            return;
        }
        summary.flight_dynamics_model = res.model_fidelity;
    } else if (params.family == VehicleFamily::Multirotor) {
        // Connected component-rotor coupled electro-thermal 6-DoF solver (replaces legacy constant voltage sag ramp)
        lab::CoupledMultirotorConfig ccfg;
        ccfg.mass_kg = mass_kg;
        if (summary.inertia_tensor_valid) {
            ccfg.inertia_tensor_kg_m2 = summary.inertia_about_cog_kg_m2;
            ccfg.inertia_provenance = summary.inertia_provenance;
        } else {
            ccfg.inertia_provenance = "PARAMETRIC_CATEGORY_ESTIMATE";
        }
        const double declared_tw = summary.thrust_to_weight;
        const double max_total_t = (mass_kg * 9.80665 * declared_tw);
        const int nr_inst = static_cast<int>(scene->installed_rotors.size());
        const double per_rotor_max = max_total_t / static_cast<double>(nr_inst);
        for (const auto &ir : scene->installed_rotors) {
            lab::RotorComponentSpec rs;
            rs.position_body_m = ir.center_m;
            rs.thrust_axis_body = ir.thrust_axis;
            rs.spin_direction = ir.spin_direction;
            rs.torque_per_thrust_nm_n = ir.torque_per_thrust_nm_n;
            rs.max_thrust_n = per_rotor_max;
            ccfg.rotors.push_back(rs);
        }
        ccfg.closed_loop_altitude_hold = true;
        ccfg.target_altitude_m = 4.5;
        ccfg.initial_position_m = {0.0, 0.0, 1.5};
        ccfg.cd_a_m2 = 0.06;
        ccfg.air_density_kg_m3 = rho;
        ccfg.wind_world_m_s = {params.wind_x_m_s * gust_gain, params.wind_y_m_s * gust_gain, 0.0};
        ccfg.battery_ocv_full_v = static_cast<double>(cells) * 4.20;
        ccfg.battery_ocv_empty_v = min_v;
        ccfg.battery_capacity_ah = std::max(0.05, static_cast<double>(params.battery_capacity_ah));
        ccfg.battery_r0_ohm = std::max(0.002, static_cast<double>(params.battery_r0_ohm));
        ccfg.min_bus_voltage_v = min_v;
        ccfg.ambient_temp_c = static_cast<double>(params.oat_c);
        ccfg.rotor_current_per_n_a = std::max(0.05, summary.hover_or_cruise_current_a / std::max(0.05, mass_kg * 9.80665));
        ccfg.dt_s = 0.01;
        ccfg.duration_s = 3.2;
        summary.flight_config_sha256 = flight_digest(ccfg);
        summary.flight_mesh_sha256 = scene->analysis_mesh_sha256;
        const auto cres = lab::run_coupled_multirotor_rk4(ccfg);
        summary.flight_output_sha256 = flight_digest(cres);
        summary.has_trajectory = cres.ok && !cres.times_s.empty();
        summary.playing = summary.has_trajectory && !cres.aborted;
        summary.playback_time_s = 0.0f;
        summary.duration_s = static_cast<float>(cres.final_time_s);
        double max_z = ccfg.initial_position_m[2];
        copy_motion(summary, cres);
        summary.traj_soc_fraction = cres.soc_fractions;
        summary.traj_pack_temperature_c = cres.pack_temperatures_c;
        summary.traj_electrical_energy_j = cres.cumulative_energy_j;
        for (const auto &pos : cres.positions_m) max_z = std::max(max_z, pos[2]);
        summary.max_altitude_m = max_z;
        summary.min_bus_voltage_v = cres.min_bus_voltage_v;
        summary.flight_dynamics_model = cres.model_fidelity + " (" + ccfg.inertia_provenance + ")";
        const bool thrust_starved = cres.saturated && (max_z < ccfg.initial_position_m[2] + 0.1) && (declared_tw < 1.0);
        const bool sim_aborted = cres.aborted || !cres.ok || thrust_starved;
        std::string message;
        if (sim_aborted) {
            const std::string why = cres.aborted || !cres.ok
                ? cres.error_or_reason
                : "Rotor thrust saturated below hover weight (T/W < 1.0)";
            message = "6-DoF ABORTED at t=" + std::to_string(cres.final_time_s).substr(0, 4) + " s: " + why;
            summary.predicted_readiness_pct = 0.0;
            summary.status_detail = "6-DoF Sim Aborted: " + why;
        } else {
            message = "C++20 Coupled 6-DoF complete: " + std::to_string(cres.step_count) +
                                   " steps, max Z=" + std::to_string(summary.max_altitude_m).substr(0, 4) +
                                   " m, Vmin=" + std::to_string(cres.min_bus_voltage_v).substr(0, 4) + " V";
        }
        if (sim_aborted) summary.validation_status =
            (thrust_starved || cres.voltage_cutoff_triggered || cres.charge_exhausted || cres.thermal_limit_exceeded)
                ? "FAIL" : "INCONCLUSIVE";
        summary.flight_termination = thrust_starved && !cres.aborted ? "INSUFFICIENT_THRUST" :
            (sim_aborted ? cres.error_or_reason : "COMPLETED");
        finish_trajectory(summary);
        publish_native_flight(summary, !sim_aborted, std::move(message));
        return;
    } else {
        lab::MultirotorSimConfig cfg;
        cfg.mass_kg = mass_kg;
        cfg.n_rotors = (params.family == VehicleFamily::InsectFlapper)
                           ? 2
                           : (params.family == VehicleFamily::CargoUAV ? 6 : std::clamp(params.rotor_count, 2, 32));
        cfg.air_density_kg_m3 = rho;
        const double declared_tw = summary.thrust_to_weight;
        // flight_rk4 scales max_total_thrust_n by (rho / 1.225); divide here so density is applied once cleanly.
        cfg.max_total_thrust_n = (cfg.mass_kg * 9.80665 * declared_tw) / rho_ratio;
        cfg.cd_a_m2 = (params.family == VehicleFamily::InsectFlapper) ? 0.003 : 0.06;
        cfg.wind_world_m_s = {params.wind_x_m_s * gust_gain, params.wind_y_m_s * gust_gain, 0.0};
        cfg.nominal_bus_voltage_v = nom_v;
        cfg.min_bus_voltage_v = min_v;
        cfg.pack_r0_ohm = std::max(0.005, static_cast<double>(params.battery_r0_ohm));
        cfg.current_per_n_a = std::clamp(summary.hover_or_cruise_current_a / std::max(0.05, cfg.mass_kg * 9.80665), 0.15, 12.0);
        cfg.initial_altitude_m = 1.5;
        cfg.target_altitude_m = 4.5;
        cfg.dt_s = 0.01;
        cfg.duration_s = 3.2;
        summary.flight_config_sha256 = flight_digest(cfg);
        res = lab::run_multirotor_rk4(cfg);
        summary.flight_dynamics_model = res.model_fidelity;
    }

    summary.has_trajectory = res.ok && !res.positions_m.empty();
    summary.playing = summary.has_trajectory && !res.aborted;
    summary.playback_time_s = 0.0f;
    summary.duration_s = static_cast<float>(res.final_time_s);
    summary.max_altitude_m = res.max_altitude_m;
    summary.min_bus_voltage_v = res.min_bus_voltage_v;
    copy_motion(summary, res);
    summary.flight_output_sha256 = flight_digest(res);
    summary.flight_termination = res.aborted || !res.ok ? res.error_or_reason : "COMPLETED";

    std::string message;
    if (res.aborted || !res.ok) {
        message = "6-DoF ABORTED at t=" + std::to_string(res.final_time_s).substr(0, 4) +
                               " s: " + res.error_or_reason;
        summary.validation_status = res.aborted ? "FAIL" : "INCONCLUSIVE";
        summary.predicted_readiness_pct = 0.0;
        summary.status_detail = "6-DoF Sim Aborted: " + res.error_or_reason;
    } else {
        const char *mode_lbl = is_winged ? "Fixed-Wing/Jet 6-DoF" : "Rotary 6-DoF";
        message = std::string("C++20 ") + mode_lbl + " complete: " + std::to_string(res.step_count) +
                               " steps, max Z=" + std::to_string(res.max_altitude_m).substr(0, 4) +
                               " m, range X=" + std::to_string(res.final_position_m[0]).substr(0, 5) + " m";
    }
    finish_trajectory(summary);
    publish_native_flight(summary, res.ok && !res.aborted, std::move(message));
}

void WorkerIPC::run_passive_rigid_body_rk4(
    const AircraftDesignParams &params,
    const lab::RigidBodyDynamicsConfig &cfg,
    LiveEvidenceSummary &summary) {
    summary.clear_trajectory();
    capture_flight_input(params, summary);
    summary.flight_config_sha256 = flight_digest(cfg);
    const auto rb = lab::integrate_rigid_body_rk4(cfg);
    if (!rb.ok) {
        summary.has_trajectory = false;
        summary.playing = false;
        summary.flight_dynamics_model = "PASSIVE_RIGID_BODY_6DOF_REFUSED";
        summary.status_detail = "Passive Rigid-Body 6-DoF Refused: " + rb.error_or_reason;
        publish_native_flight(summary, false, summary.status_detail);
        return;
    }
    summary.has_trajectory = true;
    summary.playing = false;
    summary.playback_time_s = 0.0f;
    summary.duration_s = static_cast<float>(rb.final_time_s);
    summary.max_altitude_m = cfg.initial_cog_position_world_m[2];
    for (const auto &pos : rb.positions_m) summary.max_altitude_m = std::max(summary.max_altitude_m, pos[2]);
    copy_motion(summary, rb);
    summary.traj_external_work_j = rb.external_work_j;
    summary.flight_termination = rb.error_or_reason;
    summary.flight_output_sha256 = flight_digest(rb);
    summary.flight_dynamics_model = "PASSIVE_RIGID_BODY_6DOF_FULL_INERTIA";
    summary.status_detail = "Passive 6-DoF rigid-body RK4 complete (no propulsion required).";
    finish_trajectory(summary);
    publish_native_flight(summary, true, summary.status_detail);
}

std::string WorkerIPC::build_fixed_wing_flight_json(const AircraftDesignParams &params,
                                                    const LiveEvidenceSummary &summary) const {
    if (!(summary.total_mass_kg > 0.0) || !std::isfinite(summary.total_mass_kg)) return {};
    auto request = lab::json::parse(build_project_payload_json(params));
    if (!request) return {};
    request->set("mass_kg", summary.total_mass_kg);
    if (summary.inertia_tensor_valid) {
        if (!summary.inertia_mass_consistent) return {};
        const auto &tensor = summary.inertia_about_cog_kg_m2;
        request->set("inertia_diag_kg_m2", lab::json::Array{tensor[0], tensor[4], tensor[8]});
        request->set("inertia_tensor_kg_m2", lab::json::Array{
            lab::json::Array{tensor[0], tensor[1], tensor[2]},
            lab::json::Array{tensor[3], tensor[4], tensor[5]},
            lab::json::Array{tensor[6], tensor[7], tensor[8]},
        });
    }
    return lab::json::serialize_pretty(*request);
}

std::string WorkerIPC::build_rotorcraft_flight_json(const AircraftDesignParams &params,
                                                    const LiveEvidenceSummary &summary, double wing_area_m2) const {
    const auto positive = [](double x) { return std::isfinite(x) && x > 0.0; };
    if (!positive(summary.total_mass_kg)) return {};
    lab::json::Value request{lab::json::Object{}};
    request.set("mass_kg", summary.total_mass_kg);
    if (params.family == VehicleFamily::VTOL) {
        if (!positive(wing_area_m2) || !positive(summary.rotor_thrust_limit_n) || !std::isfinite(params.oat_c)) return {};
        request.set("wing_area_m2", wing_area_m2);
        request.set("max_rotor_thrust_n", summary.rotor_thrust_limit_n);
        request.set("ambient_temp_c", static_cast<double>(params.oat_c));
    } else if (params.family == VehicleFamily::Helicopter) {
        if (!positive(params.main_rotor_diameter_m) || !positive(params.rotor_rpm) ||
            !std::isfinite(params.heli_descent_m_s)) return {};
        request.set("rotor_radius_m", 0.5 * params.main_rotor_diameter_m);
        request.set("initial_rpm", static_cast<double>(params.rotor_rpm));
        request.set("initial_vertical_speed_m_s", static_cast<double>(params.heli_descent_m_s));
    } else {
        return {};
    }
    return lab::json::serialize_pretty(request);
}

std::string WorkerIPC::build_project_payload_json(const AircraftDesignParams &params) const {
    const char *fam = "multirotor";
    if (params.family == VehicleFamily::FixedWing) fam = "fixed_wing";
    else if (params.family == VehicleFamily::Helicopter) fam = "helicopter";
    else if (params.family == VehicleFamily::VTOL) fam = "vtol";
    else if (params.family == VehicleFamily::Benchmark200) fam = "benchmark_200";
    else if (params.family == VehicleFamily::Seaplane) fam = "seaplane";
    else if (params.family == VehicleFamily::Jet) fam = "jet";
    else if (params.family == VehicleFamily::InsectFlapper) fam = "insect_flapper";
    else if (params.family == VehicleFamily::MorphingWing) fam = "morphing_wing";
    else if (params.family == VehicleFamily::CargoUAV) fam = "cargo_uav";
    else if (params.family == VehicleFamily::Tailsitter) fam = "tailsitter";
    else if (params.family == VehicleFamily::FlyingWing) fam = "flying_wing";
    else if (params.family == VehicleFamily::RocketSpacecraft) fam = "rocket_spacecraft";
    else if (params.family == VehicleFamily::Airliner) fam = "airliner";
    else if (params.family == VehicleFamily::HumanScale) fam = "human_scale";
    else if (params.family == VehicleFamily::Benchmark2000) fam = "benchmark_2000";
    else if (params.family == VehicleFamily::CustomPart) fam = "custom_part";

    const char *kind = "rounded_plate";
    if (params.active_part.sketch_kind == SketchShapeKind::RingDuct) kind = "ring_duct";
    else if (params.active_part.sketch_kind == SketchShapeKind::AirfoilSection) kind = "airfoil_section";
    else if (params.active_part.sketch_kind == SketchShapeKind::HexMount) kind = "hex_mount";
    else if (params.active_part.sketch_kind == SketchShapeKind::CustomPropeller) kind = "custom_propeller";
    else if (params.active_part.sketch_kind == SketchShapeKind::CustomBodyShell) kind = "custom_body_shell";
    else if (params.active_part.sketch_kind == SketchShapeKind::FreeformBrep) kind = "freeform_brep";

    const int count = std::clamp(params.rotor_count, 1, 32);
    double est_mass = params.frame_mass_kg + params.battery_mass_kg + params.payload_mass_kg +
                      params.motor_mass_kg * count;
    if (params.has_custom_rotors()) {
        const auto &part = params.active_part;
        est_mass += count * part.propeller_preview_volume_m3() * part.density_kg_m3;
    }

    const auto hw = resolve_hardware_ids(params);
    std::ostringstream oss;
    oss << std::setprecision(17)
        << "{\n"
        << "  \"name\": \"" << json_escape(params.project_name) << "\",\n"
        << "  \"aircraft_family\": \"" << fam << "\",\n"
        << "  \"mass_kg\": " << est_mass << ",\n"
        << "  \"frame_mass_kg\": " << params.frame_mass_kg << ",\n"
        << "  \"motor_mass_kg\": " << params.motor_mass_kg << ",\n"
        << "  \"frame_width_m\": " << params.frame_width_m << ",\n"
        << "  \"hub_height_m\": " << params.hub_height_m << ",\n"
        << "  \"fuselage_length_m\": " << params.fuselage_length_m << ",\n"
        << "  \"fuselage_radius_m\": " << params.fuselage_radius_m << ",\n"
        << "  \"wingspan_m\": " << params.wingspan_m << ",\n"
        << "  \"root_chord_m\": " << params.root_chord_m << ",\n"
        << "  \"tip_chord_m\": " << params.tip_chord_m << ",\n"
        << "  \"sweep_deg\": " << params.sweep_deg << ",\n"
        << "  \"dihedral_deg\": " << params.dihedral_deg << ",\n"
        << "  \"twist_tip_deg\": " << params.twist_tip_deg << ",\n"
        << "  \"vtol_tilt_deg\": " << params.vtol_tilt_deg << ",\n"
        << "  \"airfoil_code\": \"" << json_escape(params.airfoil_code) << "\",\n"
        << "  \"alpha_deg\": " << params.alpha_deg << ",\n"
        << "  \"airspeed_m_s\": " << params.airspeed_m_s << ",\n"
        << "  \"arm_length_m\": " << params.arm_length_m << ",\n"
        << "  \"n_rotors\": " << params.rotor_count << ",\n"
        << "  \"prop_diameter_m\": " << params.installed_prop_diameter_m() << ",\n"
        << "  \"prop_pitch_deg\": " << params.prop_pitch_deg << ",\n"
        << "  \"prop_blades\": " << params.installed_prop_blades() << ",\n"
        << "  \"main_rotor_diameter_m\": " << params.main_rotor_diameter_m << ",\n"
        << "  \"tail_boom_length_m\": " << params.tail_boom_length_m << ",\n"
        << "  \"battery_mass_kg\": " << params.battery_mass_kg << ",\n"
        << "  \"payload_mass_kg\": " << params.payload_mass_kg << ",\n"
        << "  \"battery_cells_s\": " << params.battery_cells_s << ",\n"
        << "  \"battery_capacity_ah\": " << params.battery_capacity_ah << ",\n"
        << "  \"battery_r0_ohm\": " << params.battery_r0_ohm << ",\n"
        << "  \"rotor_rpm\": " << params.rotor_rpm << ",\n"
        << "  \"wind_x_m_s\": " << params.wind_x_m_s << ",\n"
        << "  \"wind_y_m_s\": " << params.wind_y_m_s << ",\n"
        << "  \"turbulence_pct\": " << params.turbulence_pct << ",\n"
        << "  \"mfg_tolerance_pct\": " << params.mfg_tolerance_pct << ",\n"
        << "  \"altitude_asl_m\": " << params.altitude_asl_m << ",\n"
        << "  \"motor_cooling_grade\": " << params.motor_cooling_grade << ",\n"
        << "  \"rain_mm_h\": " << params.rain_mm_h << ",\n"
        << "  \"oat_c\": " << params.oat_c << ",\n"
        << "  \"hardware_catalog_idx\": " << params.hardware_catalog_idx << ",\n"
        << "  \"float_beam_m\": " << params.float_beam_m << ",\n"
        << "  \"float_deadrise_deg\": " << params.float_deadrise_deg << ",\n"
        << "  \"water_chop_m\": " << params.water_chop_m << ",\n"
        << "  \"jet_throttle_pct\": " << params.jet_throttle_pct << ",\n"
        << "  \"wing_tc_ratio\": " << params.wing_tc_ratio << ",\n"
        << "  \"intake_area_m2\": " << params.intake_area_m2 << ",\n"
        << "  \"nozzle_area_ratio\": " << params.nozzle_area_ratio << ",\n"
        << "  \"fuel_mass_kg\": " << params.fuel_mass_kg << ",\n"
        << "  \"cargo_mass_kg\": " << params.cargo_mass_kg << ",\n"
        << "  \"cable_length_m\": " << params.cable_length_m << ",\n"
        << "  \"payload_released\": " << (params.payload_released ? "true" : "false") << ",\n"
        << "  \"transition_pitch_deg\": " << params.transition_pitch_deg << ",\n"
        << "  \"duct_area_ratio\": " << params.duct_area_ratio << ",\n"
        << "  \"screw_size_idx\": " << params.screw_size_idx << ",\n"
        << "  \"titanium_screws\": " << (params.titanium_screws ? "true" : "false") << ",\n"
        << "  \"wire_awg\": " << params.wire_awg << ",\n"
        << "  \"explode_factor\": " << params.explode_factor << ",\n"
        << "  \"stealth_shaping\": " << (params.stealth_shaping ? "true" : "false") << ",\n"
        << "  \"vortex_generators\": " << (params.vortex_generators ? "true" : "false") << ",\n"
        << "  \"use_stealth_ram\": " << (params.use_stealth_ram ? "true" : "false") << ",\n"
        << "  \"ram_thickness_mm\": " << params.ram_thickness_mm << ",\n"
        << "  \"lightning_ka\": " << params.lightning_ka << ",\n"
        << "  \"orbit_target_alt_km\": " << params.orbit_target_alt_km << ",\n"
        << "  \"hyd_pressure_bar\": " << params.hyd_pressure_bar << ",\n"
        << "  \"redundant_fcc_channels\": " << params.redundant_fcc_channels << ",\n"
        << "  \"initial_crack_mm\": " << params.initial_crack_mm << ",\n"
        << "  \"alt_prop_mode\": " << params.alt_prop_mode << ",\n"
        << "  \"toroidal_prop_enabled\": " << (params.toroidal_prop_enabled ? "true" : "false") << ",\n"
        << "  \"ehd_voltage_kv\": " << params.ehd_voltage_kv << ",\n"
        << "  \"ehd_gap_mm\": " << params.ehd_gap_mm << ",\n"
        << "  \"cyclorotor_rpm\": " << params.cyclorotor_rpm << ",\n"
        << "  \"rf_distance_km\": " << params.rf_distance_km << ",\n"
        << "  \"heli_descent_m_s\": " << params.heli_descent_m_s << ",\n"
        << "  \"use_bench_calibration\": " << (params.use_bench_calibration ? "true" : "false") << ",\n"
        << "  \"cal_measured_mass_kg\": " << params.cal_measured_mass_kg << ",\n"
        << "  \"cal_measured_max_thrust_n\": " << params.cal_measured_max_thrust_n << ",\n"
        << "  \"cal_measured_r0_ohm\": " << params.cal_measured_r0_ohm << ",\n"
        << "  \"cal_measured_hover_a\": " << params.cal_measured_hover_a << ",\n"
        << "  \"human_scale_mode\": " << params.human_scale_mode << ",\n"
        << "  \"pilot_mass_kg\": " << params.pilot_mass_kg << ",\n"
        << "  \"brs_canopy_area_m2\": " << params.brs_canopy_area_m2 << ",\n"
        << "  \"brs_deploy_alt_m\": " << params.brs_deploy_alt_m << ",\n"
        << "  \"seat_stroke_m\": " << params.seat_stroke_m << ",\n"
        << "  \"rocket_stage1_prop_kg\": " << params.rocket_stage1_prop_kg << ",\n"
        << "  \"rocket_stage2_prop_kg\": " << params.rocket_stage2_prop_kg << ",\n"
        << "  \"rocket_isp1_s\": " << params.rocket_isp1_s << ",\n"
        << "  \"rocket_thrust_kn\": " << params.rocket_thrust_kn << ",\n"
        << "  \"rocket_nose_radius_m\": " << params.rocket_nose_radius_m << ",\n"
        << "  \"reentry_speed_km_s\": " << params.reentry_speed_km_s << ",\n"
        << "  \"reentry_alt_km\": " << params.reentry_alt_km << ",\n"
        << "  \"jet_afterburner\": " << (params.jet_afterburner ? "true" : "false") << ",\n"
        << "  \"jet_ramjet\": " << (params.jet_ramjet ? "true" : "false") << ",\n"
        << "  \"rocket_saturn_v_preset\": " << (params.rocket_saturn_v_preset ? "true" : "false") << ",\n"
        << "  \"viscous_cfd_closure\": " << params.viscous_cfd_closure << ",\n"
        << "  \"viscous_cfd_res\": " << params.viscous_cfd_res << ",\n"
        << "  \"viscous_cfd_max_iters\": " << params.viscous_cfd_max_iters << ",\n"
        << "  \"viscous_cfd_cont_tol\": " << params.viscous_cfd_cont_tol << ",\n"
        << "  \"viscous_cfd_mom_tol\": " << params.viscous_cfd_mom_tol << ",\n"
        << "  \"wall_heat_flux_w_m2\": " << params.wall_heat_flux_w_m2 << ",\n"
        << "  \"cfd_turbulence_intensity_pct\": " << params.cfd_turbulence_intensity_pct << ",\n"
        << "  \"cfd_wall_roughness_mm\": " << params.cfd_wall_roughness_mm << ",\n"
        << "  \"cfd_outlet_gauge_pa\": " << params.cfd_outlet_gauge_pa << ",\n"
        << "  \"cfd_include_rotors\": " << (params.cfd_include_rotors ? "true" : "false") << ",\n"
        << "  \"flap_freq_hz\": " << params.flap_freq_hz << ",\n"
        << "  \"stroke_amp_deg\": " << params.stroke_amp_deg << ",\n"
        << "  \"morph_tuck_pct\": " << params.morph_tuck_pct << ",\n"
        << "  \"wing_asymmetry_diff\": " << params.wing_asymmetry_diff << ",\n"
        << "  \"tail_spread_pct\": " << params.tail_spread_pct << ",\n"
        << "  \"tail_tilt_deg\": " << params.tail_tilt_deg << ",\n"
        << "  \"attach_custom_part\": " << (params.attach_custom_part ? "true" : "false") << ",\n"
        << "  \"part_name\": \"" << json_escape(params.active_part.part_name) << "\",\n"
        << "  \"sketch_kind\": \"" << kind << "\",\n"
        << "  \"part_width_m\": " << params.active_part.width_m << ",\n"
        << "  \"part_length_m\": " << params.active_part.length_m << ",\n"
        << "  \"part_thickness_m\": " << params.active_part.thickness_m << ",\n"
        << "  \"part_hole_radius_m\": " << params.active_part.hole_radius_m << ",\n"
        << "  \"part_revolve_360\": " << (params.active_part.revolve_360 ? "true" : "false") << ",\n"
        << "  \"part_circular_pattern_count\": " << params.active_part.circular_pattern_count << ",\n"
        << "  \"freeform_payload\": " << serialize_freeform_part_json(params.active_part) << ",\n"
        << "  \"library_mates_payload\": " << serialize_library_and_mates_json(params) << ",\n"
        << "  \"selected_catalog_power_id\": \"" << json_escape(hw.catalog_power_id) << "\",\n"
        << "  \"active_propulsion_part_id\": \"" << json_escape(params.active_propulsion_part_id) << "\",\n"
        << "  \"active_battery_part_id\": \"" << json_escape(params.active_battery_part_id) << "\",\n"
        << "  \"motor_id\": \"" << json_escape(hw.motor_id) << "\",\n"
        << "  \"propeller_id\": \"" << json_escape(hw.propeller_id) << "\",\n"
        << "  \"esc_id\": \"" << json_escape(hw.esc_id) << "\",\n"
        << "  \"battery_id\": \"" << json_escape(hw.battery_id) << "\",\n"
        << "  \"frame_parts\": [\n"
        << "    {\"name\": \"center_frame_plate\", \"material_id\": \"cfrp_quasi_iso\", \"dimensions_m\": ["
        << params.frame_width_m << ", " << (params.frame_width_m * 1.15f) << ", " << (params.hub_height_m * 0.45f)
        << "], \"shape\": \"box\", \"position_m\": [0.0, 0.0, 0.0]}\n"
        << "  ],\n"
        << "  \"rotors\": [\n";
    const int nr = std::clamp(params.rotor_count, 1, 32);
    constexpr double kPiD = 3.14159265358979323846;
    for (int i = 0; i < nr; ++i) {
        if (nr == 1) {
            oss << "    {\"position_m\": [0.0, 0.0, 0.030], \"spin_direction\": 1}\n";
        } else {
            const double ang = (nr == 2) ? (static_cast<double>(i) * kPiD)
                                         : ((kPiD / static_cast<double>(nr)) + 2.0 * kPiD * static_cast<double>(i) / static_cast<double>(nr));
            const double rx = params.arm_length_m * std::cos(ang);
            const double ry = params.arm_length_m * std::sin(ang);
            oss << "    {\"position_m\": [" << rx << ", " << ry << ", 0.015], \"spin_direction\": " << (i % 2 == 0 ? 1 : -1)
                << "}" << (i + 1 < nr ? "," : "") << "\n";
        }
    }
    oss << "  ]\n"
        << "}\n";
    return oss.str();
}

std::string WorkerIPC::build_part_payload_json(const AircraftDesignParams &params, const std::filesystem::path &export_dir) const {
    const char *kind = "rounded_plate";
    if (params.active_part.sketch_kind == SketchShapeKind::RingDuct) kind = "ring_duct";
    else if (params.active_part.sketch_kind == SketchShapeKind::AirfoilSection) kind = "airfoil_section";
    else if (params.active_part.sketch_kind == SketchShapeKind::HexMount) kind = "hex_mount";
    else if (params.active_part.sketch_kind == SketchShapeKind::CustomPropeller) kind = "custom_propeller";
    else if (params.active_part.sketch_kind == SketchShapeKind::CustomBodyShell) kind = "custom_body_shell";
    else if (params.active_part.sketch_kind == SketchShapeKind::FreeformBrep) kind = "freeform_brep";

    std::ostringstream oss;
    oss << "{\n"
        << "  \"part_name\": \"" << json_escape(params.active_part.part_name) << "\",\n"
        << "  \"sketch_kind\": \"" << kind << "\",\n"
        << "  \"width_m\": " << params.active_part.width_m << ",\n"
        << "  \"length_m\": " << params.active_part.length_m << ",\n"
        << "  \"thickness_m\": " << params.active_part.thickness_m << ",\n"
        << "  \"hole_radius_m\": " << params.active_part.hole_radius_m << ",\n"
        << "  \"revolve_360\": " << (params.active_part.revolve_360 ? "true" : "false") << ",\n"
        << "  \"circular_pattern_count\": " << params.active_part.circular_pattern_count << ",\n"
        << "  \"density_kg_m3\": " << params.active_part.density_kg_m3 << ",\n"
        << "  \"density_source\": \"" << json_escape(params.active_part.density_source()) << "\",\n"
        << "  \"material_id\": \"" << json_escape(params.structural_material_id) << "\",\n"
        << "  \"airfoil_code\": \"" << json_escape(params.airfoil_code) << "\",\n"
        << "  \"export_dir\": \"" << json_escape(export_dir.generic_string()) << "\"\n"
        << "}\n";
    return oss.str();
}

std::string WorkerIPC::build_drawing_payload_json(const AircraftDesignParams &params, const std::filesystem::path &export_dir) const {
    const auto svg = (export_dir / "wing_drawing.svg").generic_string();
    const auto dxf = (export_dir / "wing_drawing.dxf").generic_string();
    std::ostringstream oss;
    oss << "{\n"
        << "  \"name\": \"" << json_escape(params.project_name) << "\",\n"
        << "  \"wingspan_m\": " << params.wingspan_m << ",\n"
        << "  \"root_chord_m\": " << params.root_chord_m << ",\n"
        << "  \"tip_chord_m\": " << params.tip_chord_m << ",\n"
        << "  \"airfoil_code\": \"" << json_escape(params.airfoil_code) << "\",\n"
        << "  \"svg_path\": \"" << json_escape(svg) << "\",\n"
        << "  \"dxf_path\": \"" << json_escape(dxf) << "\"\n"
        << "}\n";
    return oss.str();
}

std::string WorkerIPC::build_assembly_step_payload_json(const AircraftDesignParams &params, const std::filesystem::path &export_dir) const {
    const auto step_p = (export_dir / "assembly_envelopes.step").generic_string();
    std::ostringstream oss;
    oss << "{\n"
        << "  \"assembly_name\": \"Mate bounding boxes - " << json_escape(params.project_name) << "\",\n"
        << "  \"exploded_factor\": " << params.explode_factor << ",\n"
        << "  \"export_step_path\": \"" << json_escape(step_p) << "\",\n"
        << "  \"bodies\": [\n";
    for (std::size_t i = 0; i < params.mate_bodies.size(); ++i) {
        const auto &b = params.mate_bodies[i];
        oss << "    {\"id\": \"" << json_escape(b.id) << "\", \"name\": \"" << json_escape(b.name)
            << "\", \"subassembly_id\": \"" << json_escape(b.subassembly_id)
            << "\", \"mass_kg\": " << b.mass_kg
            << ", \"half_extents_m\": [" << b.half_extents_m[0] << ", " << b.half_extents_m[1] << ", " << b.half_extents_m[2]
            << "], \"grounded\": " << (b.grounded ? "true" : "false") << "}"
            << (i + 1 < params.mate_bodies.size() ? "," : "") << "\n";
    }
    oss << "  ],\n  \"mates\": [\n";
    for (std::size_t i = 0; i < params.mechanical_mates.size(); ++i) {
        const auto &m = params.mechanical_mates[i];
        oss << "    {\"id\": \"" << json_escape(m.id) << "\", \"kind\": \"" << lab::mate_kind_name(m.kind)
            << "\", \"parent_body\": \"" << json_escape(m.parent_body)
            << "\", \"child_body\": \"" << json_escape(m.child_body)
            << "\", \"anchor_parent_m\": [" << m.anchor_parent_m[0] << ", " << m.anchor_parent_m[1] << ", " << m.anchor_parent_m[2]
            << "], \"anchor_child_m\": [" << m.anchor_child_m[0] << ", " << m.anchor_child_m[1] << ", " << m.anchor_child_m[2]
            << "], \"axis_local\": [" << m.axis_local[0] << ", " << m.axis_local[1] << ", " << m.axis_local[2]
            << "], \"drive_value\": " << m.drive_value << "}"
            << (i + 1 < params.mechanical_mates.size() ? "," : "") << "\n";
    }
    oss << "  ]\n}\n";
    return oss.str();
}

std::string WorkerIPC::build_ewis_payload_json(const AircraftDesignParams &params, const LiveEvidenceSummary &summary, const std::filesystem::path &export_dir) const {
    if (params.family == VehicleFamily::CustomPart || !std::isfinite(summary.hover_or_cruise_current_a)) return {};
    std::ostringstream oss;
    oss << "{\n"
        << "  \"export_dir\": \"" << json_escape(export_dir.generic_string()) << "\",\n"
        << "  \"export_3d_step\": true,\n"
        << "  \"ambient_temp_c\": " << params.oat_c << ",\n"
        << "  \"altitude_m\": " << params.altitude_asl_m << ",\n"
        << "  \"nodes\": [\n"
        << "    {\"id\": \"BATT_XT90\", \"pos_m\": [-0.08, 0.0, 0.01]},\n"
        << "    {\"id\": \"PDB_ESC\", \"pos_m\": [0.0, 0.0, 0.025]},\n"
        << "    {\"id\": \"FC_PIXHAWK\", \"pos_m\": [0.03, 0.0, 0.045]},\n"
        << "    {\"id\": \"GNSS_MAST\", \"pos_m\": [0.05, 0.04, 0.12]}\n"
        << "  ],\n"
        << "  \"wires\": [\n"
        << "    {\"id\": \"PWR_POS\", \"from_node\": \"BATT_XT90\", \"from_pin\": \"+\", \"to_node\": \"PDB_ESC\", \"to_pin\": \"V+\", \"awg\": " << params.wire_awg
        << ", \"current_a\": " << summary.hover_or_cruise_current_a << ", \"signal_class\": \"POWER_HV\"},\n"
        << "    {\"id\": \"CAN_GPS\", \"from_node\": \"FC_PIXHAWK\", \"from_pin\": \"CAN1\", \"to_node\": \"GNSS_MAST\", \"to_pin\": \"J1\", \"awg\": 24, \"current_a\": 0.4, \"signal_class\": \"CAN_BUS\", \"shielded\": true}\n"
        << "  ]\n}\n";
    return oss.str();
}

std::string WorkerIPC::build_example_ecad_payload_json(const std::filesystem::path &export_dir) const {
    std::ostringstream oss;
    oss << "{\n"
        << "  \"board_name\": \"Example_FC\",\n"
        << "  \"board_width_mm\": 84.0,\n"
        << "  \"board_length_mm\": 44.0,\n"
        << "  \"board_thickness_mm\": 1.6,\n"
        << "  \"export_dir\": \"" << json_escape(export_dir.generic_string()) << "\",\n"
        << "  \"export_idf\": true,\n"
        << "  \"holes\": [\n"
        << "    {\"diam_mm\": 3.2, \"x_mm\": -36.0, \"y_mm\": -16.0},\n"
        << "    {\"diam_mm\": 3.2, \"x_mm\": 36.0, \"y_mm\": -16.0},\n"
        << "    {\"diam_mm\": 3.2, \"x_mm\": 36.0, \"y_mm\": 16.0},\n"
        << "    {\"diam_mm\": 3.2, \"x_mm\": -36.0, \"y_mm\": 16.0}\n"
        << "  ],\n"
        << "  \"components\": [\n"
        << "    {\"refdes\": \"U1\", \"package\": \"LQFP_100\", \"x_mm\": 0.0, \"y_mm\": 0.0, \"width_mm\": 14.0, \"length_mm\": 14.0, \"height_mm\": 2.2, \"side\": \"TOP\", \"power_w\": 1.2},\n"
        << "    {\"refdes\": \"J1\", \"package\": \"GH_10PIN\", \"x_mm\": -22.0, \"y_mm\": 0.0, \"width_mm\": 12.0, \"length_mm\": 6.0, \"height_mm\": 4.5, \"side\": \"TOP\", \"power_w\": 0.1}\n"
        << "  ]\n}\n";
    return oss.str();
}

std::string WorkerIPC::build_example_drawing_mbd_payload_json(const std::filesystem::path &export_dir) const {
    return lab::json::serialize_pretty(lab::json::Object{
        {"title", "Example drilled block"},
        {"drawing_number", "EXAMPLE-001"},
        {"export_dir", export_dir.generic_string()},
    });
}

std::string WorkerIPC::build_compare_payload_json(const LiveEvidenceSummary &flight,
                                                  const std::string &engineering_input_sha256,
                                                  const std::string &measurement_json) {
    using lab::json::Array;
    using lab::json::Object;
    using lab::json::Value;
    if (!flight.has_trajectory || flight.trajectory_digest_version != 5 ||
        flight.flight_termination != "COMPLETED" || engineering_input_sha256.empty() ||
        flight.flight_input_sha256 != engineering_input_sha256 ||
        flight.traj_t_s.size() < 2 || flight.traj_t_s.size() != flight.traj_pos_m.size() ||
        flight.result_sha256.empty() || compute_trajectory_result_digest_v5(flight) != flight.result_sha256) {
        return {};
    }

    // A catalog selection identifies neither a measured run nor its conditions.
    // Only the explicitly supplied, same-design altitude record is comparable.
    auto source = lab::json::parse(measurement_json);
    if (!source || !source->is_object()) return {};
    const auto field = [&](const char *key) {
        const auto *v = source->find(key);
        return v ? v->get_string() : std::string{};
    };
    if (field("source_id").empty() || field("kind") != "measured" ||
        field("engineering_input_sha256") != engineering_input_sha256 ||
        field("channel") != "z" || field("unit") != "m" ||
        field("frame") != "local_right_handed_z_up" || field("time_base") != "flight_elapsed_s") return {};
    const auto *tol = source->find("tolerance_abs");
    const auto *unc = source->find("measurement_uncertainty_abs");
    double tolerance = 0.0, uncertainty = 0.0;
    if (!tol || !tol->try_double(tolerance) || tolerance <= 0 ||
        !unc || !unc->try_double(uncertainty) || uncertainty < 0) return {};

    Array times, heights;
    for (std::size_t i = 0; i < flight.traj_t_s.size(); ++i) {
        const double t = flight.traj_t_s[i], z = flight.traj_pos_m[i][2];
        if (!std::isfinite(t) || !std::isfinite(z) || (i && t <= flight.traj_t_s[i - 1])) return {};
        times.emplace_back(t);
        heights.emplace_back(z);
    }
    // The worker checks sample order and overlap before interpolation.
    source->set("source_sha256", lab::sha256_hex_str(measurement_json));
    Value telemetry{Object{}};
    telemetry.set("t", std::move(times));
    telemetry.set("z", std::move(heights));
    Value frozen{Object{}};
    frozen.set("telemetry", std::move(telemetry));
    frozen.set("project_sha256", engineering_input_sha256);
    frozen.set("result_sha256", flight.result_sha256);
    frozen.set("status", "inconclusive"); // The trace alone establishes no design pass probability.
    Value request{Object{}};
    request.set("channel", "z");
    request.set("unit", "m");
    request.set("tolerance_abs", tolerance);
    request.set("frozen_run", std::move(frozen));
    request.set("source_record", std::move(*source));
    return lab::json::serialize_jcs(request);
}

namespace {

std::array<double, 3> rotate_z_by_quat_wxyz(const std::array<double, 4> &q) {
    const double n2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    if (!std::isfinite(n2) || n2 <= 1e-24) {
        return {0.0, 0.0, 1.0};
    }
    const double inv = 1.0 / std::sqrt(n2);
    const double w = q[0] * inv, x = q[1] * inv, y = q[2] * inv, z = q[3] * inv;
    // Active Hamilton rotation R(q) * [0, 0, 1]^T
    return {
        2.0 * (x * z + w * y),
        2.0 * (y * z - w * x),
        1.0 - 2.0 * (x * x + y * y),
    };
}

std::array<double, 3> rotate_z_by_euler_deg(const std::array<float, 3> &rot_deg) {
    constexpr double kPiL = 3.14159265358979323846;
    const double rx = static_cast<double>(rot_deg[0]) * kPiL / 180.0;
    const double ry = static_cast<double>(rot_deg[1]) * kPiL / 180.0;
    const double rz = static_cast<double>(rot_deg[2]) * kPiL / 180.0;
    const double cx = std::cos(rx), sx = std::sin(rx);
    const double cy = std::cos(ry), sy = std::sin(ry);
    const double cz = std::cos(rz), sz = std::sin(rz);
    // Z * Y * X applied to [0, 0, 1]^T
    return {
        cz * sy * cx + sz * sx,
        sz * sy * cx - cz * sx,
        cy * cx,
    };
}

struct ResolvedRotorCapability {
    bool data_available = false;
    double max_force_n = 0.0;
    double min_force_n = 0.0;
    double mass_kg = 0.1;
    std::string model_id;
    std::string data_source = "MISSING_OPERATING_DATA";
};

ResolvedRotorCapability resolve_authoritative_rotor_capability(
    const std::string &part_id,
    double fallback_mass_kg) {
    ResolvedRotorCapability out;
    out.mass_kg = (fallback_mass_kg > 0.0) ? fallback_mass_kg : 0.1;
    if (!part_id.empty()) {
        if (const auto *cat = lab::find_standard_part_by_id(part_id); cat != nullptr && cat->max_thrust_n > 0.0) {
            out.data_available = true;
            out.max_force_n = cat->max_thrust_n;
            out.mass_kg = (cat->mass_kg > 0.0) ? cat->mass_kg : out.mass_kg;
            out.model_id = cat->id;
            out.data_source = cat->provenance;
            return out;
        }
    }
    out.data_available = false;
    out.model_id = part_id.empty() ? "UNSPECIFIED" : part_id;
    out.data_source = "MISSING_PROPULSION_OPERATING_DATA";
    return out;
}

} // namespace

std::string WorkerIPC::build_custom_invention_payload_json(
    const AircraftDesignParams &params,
    const DocumentIdentityMeta *meta,
    double duration_s,
    InventionExperimentMode mode) const {
    const bool synthetic_mode = (mode == InventionExperimentMode::SyntheticConceptScreening);
    const double fuselage_mass = std::max(0.0, static_cast<double>(params.frame_mass_kg) + static_cast<double>(params.battery_mass_kg));
    const double payload_mass = std::max(0.0, static_cast<double>(params.payload_mass_kg));
    const double arm_len = std::max(0.08, static_cast<double>(params.arm_length_m));
    const double span_m = static_cast<double>(params.wingspan_m);
    const double root_c = static_cast<double>(params.root_chord_m);
    const double tip_c = static_cast<double>(params.tip_chord_m);
    const double mean_c = std::max(0.04, 0.5 * (root_c + tip_c));
    const double wing_area = std::max(0.02, span_m * mean_c);
    const bool include_wing = (params.family == VehicleFamily::FixedWing ||
                               (!synthetic_mode && params.family == VehicleFamily::Seaplane) ||
                               params.family == VehicleFamily::VTOL ||
                               params.family == VehicleFamily::FlyingWing ||
                               params.family == VehicleFamily::MorphingWing ||
                               params.family == VehicleFamily::Tailsitter ||
                               params.family == VehicleFamily::CustomPart) &&
                              (span_m > 0.1 && root_c > 0.02);
    const bool wing_prop = uses_wing_propeller(params.family);
    // The authoritative frame already includes the wing. Split its mass only once.
    const double wing_mass = synthetic_mode ? std::max(0.15, 0.35 * std::max(0.1, fuselage_mass))
        : !include_wing ? 0.0 : wing_prop ? wing_propeller_layout(params).wing_mass_kg
        : 0.35 * params.frame_mass_kg;
    const std::string geom_rev = (meta && !meta->revision_id.empty()) ? meta->revision_id : "rev1";
    const int doc_rev_num = meta ? meta->document_revision : 1;
    const std::string proj_id = (meta && !meta->project_id.empty()) ? meta->project_id : "unsaved-local-project";
    const std::string input_sha = meta ? meta->engineering_input_sha256 : "";

    std::ostringstream oss;
    oss << std::setprecision(15)
        << "{\n"
        << "  \"name\": \"" << json_escape(params.project_name) << "\",\n"
        << "  \"experiment_mode\": \"" << (synthetic_mode ? "synthetic_concept_screening" : "authoritative_project") << "\",\n"
        << "  \"synthetic_assumptions_disclosed\": " << (synthetic_mode ? "true" : "false") << ",\n"
        << "  \"claims_installed_component_capability\": " << (synthetic_mode ? "false" : "true") << ",\n"
        << "  \"provenance\": \"" << (synthetic_mode ? "SYNTHETIC_CONCEPT_SCREENING" : "AUTHORITATIVE_PROJECT_COMPONENTS") << "\",\n"
        << "  \"geometry_revision\": \"" << json_escape(geom_rev) << "\",\n"
        << "  \"document_revision\": " << doc_rev_num << ",\n"
        << "  \"engineering_input_sha256\": \"" << json_escape(input_sha) << "\",\n"
        << "  \"document_identity\": {\n"
        << "    \"doc_uuid\": \"" << json_escape(proj_id) << "\",\n"
        << "    \"project_name\": \"" << json_escape(params.project_name) << "\",\n"
        << "    \"document_revision\": " << doc_rev_num << ",\n"
        << "    \"geometry_revision\": \"" << json_escape(geom_rev) << "\"\n"
        << "  },\n"
        << "  \"experiment\": {\n"
        << "    \"backend_id\": \"" << (meta ? json_escape(meta->experiment_backend_id) : "lab_core") << "\",\n"
        << "    \"duration_s\": " << std::max(0.25, duration_s) << "\n"
        << "  },\n"
        << "  \"fuselage_mass_kg\": " << (synthetic_mode ? std::max(0.1, fuselage_mass) : fuselage_mass - wing_mass) << ",\n"
        << "  \"payload_mass_kg\": " << payload_mass << ",\n";

    if (synthetic_mode) {
        const int nr = std::clamp(params.rotor_count, 1, 32);
        const bool use_cruise = include_wing && (params.airspeed_m_s > 6.0f);
        const double cruise_v = use_cruise ? static_cast<double>(params.airspeed_m_s) : 0.0;
        const double est_weight_n = (std::max(0.1, fuselage_mass) + payload_mass + (include_wing ? wing_mass : 0.0) +
                                     nr * std::max(0.05, static_cast<double>(params.motor_mass_kg))) *
                                    9.80665;
        const double per_rotor_max_n = std::max(25.0, (2.4 * est_weight_n) / static_cast<double>(nr));
        oss << "  \"payload_pos_m\": [0.04, 0.0, -0.02],\n"
            << "  \"airspeed_m_s\": " << cruise_v << ",\n"
            << "  \"duration_s\": " << std::max(0.25, duration_s) << ",\n";
        if (include_wing) {
            oss << "  \"surfaces\": [\n"
                << "    {\"id\": \"main_wing\", \"pos_m\": [-0.05, 0.0, 0.0], \"area_m2\": " << wing_area
                << ", \"span_m\": " << span_m << ", \"mean_chord_m\": " << mean_c
                << ", \"mass_kg\": " << wing_mass << ", \"provenance\": \"SYNTHETIC_WING_ESTIMATE\""
                << ", \"geometry_revision\": \"" << json_escape(geom_rev) << "\"}\n"
                << "  ],\n";
        } else {
            oss << "  \"surfaces\": [],\n";
        }
        oss << "  \"effectors\": [\n";
        constexpr double kPiInv = 3.14159265358979323846;
        for (int i = 0; i < nr; ++i) {
            const double ang = (kPiInv / static_cast<double>(nr)) + 2.0 * kPiInv * static_cast<double>(i) / static_cast<double>(nr);
            const double rx = arm_len * std::cos(ang);
            const double ry = arm_len * std::sin(ang);
            const double yaw_coeff = (i % 2 == 0) ? -0.025 : 0.025;
            oss << "    {\"id\": \"rotor_" << i << "\", \"kind\": \"rotor\", \"pos_m\": ["
                << rx << ", " << ry << ", 0.02], \"force_dir\": [0.0, 0.0, 1.0], \"yaw_torque_per_n\": "
                << yaw_coeff << ", \"min_force_n\": 0.0, \"max_force_n\": " << per_rotor_max_n
                << ", \"mass_kg\": " << std::max(0.05, static_cast<double>(params.motor_mass_kg))
                << ", \"propulsion_data_available\": true, \"data_source\": \"SYNTHETIC_WEIGHT_SCALED_ASSUMPTION\""
                << ", \"model_id\": \"synthetic_concept_rotor\""
                << ", \"claims_installed_component_capability\": false"
                << ", \"geometry_revision\": \"" << json_escape(geom_rev) << "\"}";
            if (i + 1 < nr || use_cruise) oss << ",";
            oss << "\n";
        }
        if (use_cruise) {
            oss << "    {\"id\": \"cruise_pusher\", \"kind\": \"rotor\", \"pos_m\": [-0.25, 0.0, 0.0], "
                << "\"force_dir\": [1.0, 0.0, 0.0], \"min_force_n\": 0.0, \"max_force_n\": "
                << std::max(25.0, 0.8 * est_weight_n) << ", \"mass_kg\": 0.20"
                << ", \"propulsion_data_available\": true, \"data_source\": \"SYNTHETIC_SCREENING_PUSHER\""
                << ", \"model_id\": \"synthetic_cruise_pusher\""
                << ", \"claims_installed_component_capability\": false"
                << ", \"geometry_revision\": \"" << json_escape(geom_rev) << "\"}\n";
        }
        oss << "  ]\n}\n";
        return oss.str();
    }

    // Authoritative Current Project Mode: never invent rotors from 0, never scale thrust from weight,
    // never fabricate circular positions or pusher thrusters absent from the project.
    // The project thrust-stand capacity is shared by the propulsion effectors.
    // Individual force limits still require explicit or catalogue data.
    if (params.use_bench_calibration && params.cal_measured_max_thrust_n != 0.0f) {
        const double total = params.cal_measured_max_thrust_n;
        if (!std::isfinite(total) || total <= 0.0) {
            oss << "  \"declared_total_propulsion_thrust_limit_n\": -1,\n";
        } else {
            oss << "  \"declared_total_propulsion_thrust_limit_n\": " << total << ",\n";
        }
    }
    const double airspeed = std::max(0.0, static_cast<double>(params.airspeed_m_s));
    oss << "  \"payload_pos_m\": [0.0, 0.0, 0.0],\n"
        << "  \"airspeed_m_s\": " << airspeed << ",\n"
        << "  \"duration_s\": " << std::max(0.25, duration_s) << ",\n"
        << "  \"propulsion_catalog_id\": \"" << json_escape(params.active_propulsion_part_id) << "\",\n";

    if (include_wing) {
        oss << "  \"surfaces\": [\n"
            << "    {\"id\": \"main_wing\", \"pos_m\": [0.0, 0.0, 0.0], \"area_m2\": " << wing_area
            << ", \"span_m\": " << span_m << ", \"mean_chord_m\": " << mean_c
            << ", \"mass_kg\": " << wing_mass << ", \"provenance\": \"PARAMETRIC_SURFACE_ESTIMATE\""
            << ", \"geometry_revision\": \"" << json_escape(geom_rev) << "\"}\n"
            << "  ],\n";
    } else {
        oss << "  \"surfaces\": [],\n";
    }

    oss << "  \"effectors\": [\n";
    bool wrote_effector = false;
    auto emit_comma_if_needed = [&]() {
        if (wrote_effector) oss << ",\n";
        wrote_effector = true;
    };

    const bool has_legacy_rotors = (meta != nullptr && meta->legacy_rotors.is_array() && !meta->legacy_rotors.as_array()->empty());
    std::vector<const InsertedLibraryPart *> motor_parts;
    for (const auto &ip : params.inserted_parts) {
        if (ip.category == "Motors" || ip.category == "Turbines & EDFs" ||
            ip.shape == lab::StandardPartShape::MotorCan || ip.shape == lab::StandardPartShape::Turbine) {
            motor_parts.push_back(&ip);
        }
    }

    if (has_legacy_rotors) {
        const auto &arr = *meta->legacy_rotors.as_array();
        for (std::size_t i = 0; i < arr.size(); ++i) {
            const auto &ro = arr[i];
            std::string eid = "rotor_" + std::to_string(i);
            if (const auto *idv = ro.find("id"); idv && idv->is_string() && !idv->get_string().empty()) {
                eid = idv->get_string();
            }
            std::string ekind = "rotor";
            if (const auto *kv = ro.find("kind"); kv && kv->is_string() && !kv->get_string().empty()) {
                ekind = kv->get_string();
            }
            std::array<double, 3> pos{0.0, 0.0, 0.0};
            if (const auto *pv = ro.find("position_m") ? ro.find("position_m") : ro.find("pos_m");
                pv && pv->as_array() && pv->as_array()->size() == 3) {
                for (int k = 0; k < 3; ++k) (*pv->as_array())[k].try_double(pos[k]);
            }
            std::array<double, 3> fdir{0.0, 0.0, 1.0};
            if (const auto *fv = ro.find("force_dir"); fv && fv->as_array() && fv->as_array()->size() == 3) {
                for (int k = 0; k < 3; ++k) (*fv->as_array())[k].try_double(fdir[k]);
            } else if (const auto *qv = ro.find("orientation_wxyz"); qv && qv->as_array() && qv->as_array()->size() == 4) {
                std::array<double, 4> q{1.0, 0.0, 0.0, 0.0};
                for (int k = 0; k < 4; ++k) (*qv->as_array())[k].try_double(q[k]);
                fdir = rotate_z_by_quat_wxyz(q);
            }
            int spin_dir = (i % 2 == 0) ? 1 : -1;
            if (const auto *sv = ro.find("spin_direction")) sv->try_int(spin_dir);
            double yaw_coeff = (spin_dir >= 0) ? -0.025 : 0.025;
            bool yaw_explicit = false;
            if (const auto *yv = ro.find("yaw_torque_per_n"); yv && yv->try_double(yaw_coeff)) {
                yaw_explicit = true;
            }

            std::string part_id = params.active_propulsion_part_id;
            if (const auto *pp = ro.find("propulsion_part_id"); pp && pp->is_string()) part_id = pp->get_string();

            ResolvedRotorCapability cap;
            double explicit_max = 0.0;
            double explicit_min = 0.0;
            double explicit_mass = static_cast<double>(params.motor_mass_kg);
            if (const auto *mv = ro.find("mass_kg")) mv->try_double(explicit_mass);
            if (const auto *mxv = ro.find("max_force_n"); mxv && mxv->try_double(explicit_max) && explicit_max > 0.0) {
                cap.data_available = true;
                cap.max_force_n = explicit_max;
                if (const auto *mnv = ro.find("min_force_n")) mnv->try_double(explicit_min);
                cap.min_force_n = explicit_min;
                cap.mass_kg = explicit_mass;
                cap.model_id = (ekind == "prescribed_actuator") ? eid : (part_id.empty() ? eid : part_id);
                cap.data_source = (ekind == "prescribed_actuator") ? "PRESCRIBED_MATHEMATICAL_ACTUATOR" : "PROJECT_EXPLICIT_ROTOR_SPEC";
                if (const auto *drv = ro.find("provenance"); drv && drv->is_string() && !drv->get_string().empty()) {
                    cap.data_source = drv->get_string();
                }
            } else {
                cap = resolve_authoritative_rotor_capability(part_id, explicit_mass);
            }

            emit_comma_if_needed();
            oss << "    {\"id\": \"" << json_escape(eid) << "\", \"kind\": \"" << json_escape(ekind) << "\", "
                << "\"pos_m\": [" << pos[0] << ", " << pos[1] << ", " << pos[2] << "], "
                << "\"force_dir\": [" << fdir[0] << ", " << fdir[1] << ", " << fdir[2] << "], "
                << "\"yaw_torque_per_n\": " << yaw_coeff << ", "
                << "\"yaw_torque_provenance\": \"" << (yaw_explicit ? "PROJECT_EXPLICIT_YAW_COEFF" : "ASSUMED_DEFAULT_YAW_TORQUE_COEFF") << "\", "
                << "\"placement_provenance\": \"PROJECT_LEGACY_ROTORS_EXACT\", "
                << "\"mass_kg\": " << cap.mass_kg << ", "
                << "\"propulsion_data_available\": " << (cap.data_available ? "true" : "false") << ", "
                << "\"data_source\": \"" << json_escape(cap.data_source) << "\", "
                << "\"model_id\": \"" << json_escape(cap.model_id) << "\", "
                << "\"geometry_revision\": \"" << json_escape(geom_rev) << "\"";
            if (cap.data_available) {
                oss << ", \"min_force_n\": " << cap.min_force_n << ", \"max_force_n\": " << cap.max_force_n;
            }
            oss << "}";
        }
    } else if (!motor_parts.empty()) {
        for (std::size_t i = 0; i < motor_parts.size(); ++i) {
            const auto *ip = motor_parts[i];
            const std::array<double, 3> fdir = ip->has_orientation_quat
                ? rotate_z_by_quat_wxyz(ip->orientation_wxyz)
                : rotate_z_by_euler_deg(ip->rot_deg);
            const ResolvedRotorCapability cap = resolve_authoritative_rotor_capability(ip->catalog_id, ip->mass_kg);
            const std::string eid = !ip->instance_id.empty() ? ip->instance_id : ("inserted_motor_" + std::to_string(i));
            const double yaw_coeff = (i % 2 == 0) ? -0.025 : 0.025;
            emit_comma_if_needed();
            oss << "    {\"id\": \"" << json_escape(eid) << "\", \"kind\": \"rotor\", "
                << "\"pos_m\": [" << ip->pos_m[0] << ", " << ip->pos_m[1] << ", " << ip->pos_m[2] << "], "
                << "\"force_dir\": [" << fdir[0] << ", " << fdir[1] << ", " << fdir[2] << "], "
                << "\"yaw_torque_per_n\": " << yaw_coeff << ", "
                << "\"yaw_torque_provenance\": \"ASSUMED_DEFAULT_YAW_TORQUE_COEFF\", "
                << "\"placement_provenance\": \"PROJECT_INSERTED_PARTS_EXACT\", "
                << "\"mass_kg\": " << cap.mass_kg << ", "
                << "\"propulsion_data_available\": " << (cap.data_available ? "true" : "false") << ", "
                << "\"data_source\": \"" << json_escape(cap.data_source) << "\", "
                << "\"model_id\": \"" << json_escape(cap.model_id) << "\", "
                << "\"geometry_revision\": \"" << json_escape(geom_rev) << "\"";
            if (cap.data_available) {
                oss << ", \"min_force_n\": " << cap.min_force_n << ", \"max_force_n\": " << cap.max_force_n;
            }
            oss << "}";
        }
    } else if (params.rotor_count > 0) {
        std::vector<RotorOccurrenceSpec> drives;
        if (wing_prop) {
            const auto [x, y, z] = wing_propeller_layout(params).hub_m;
            drives.push_back({"wing_propeller", {x, y, z}, {1.0, 0.0, 0.0}});
        } else if (params.family == VehicleFamily::Multirotor || params.family == VehicleFamily::CargoUAV ||
                   params.family == VehicleFamily::VTOL) {
            // Loose inserted propellers are not powered template motors.
            auto airframe = params;
            airframe.inserted_parts.clear();
            drives = build_cad_analysis_scene(airframe).installed_rotors;
        }
        const auto cap = resolve_authoritative_rotor_capability(params.active_propulsion_part_id, params.motor_mass_kg);
        for (const auto &drive : drives) {
            const auto &[x, y, z] = drive.center_m;
            const auto &[ax, ay, az] = drive.thrust_axis;
            const double yaw_coeff = -drive.spin_direction * drive.torque_per_thrust_nm_n * az;
            emit_comma_if_needed();
            oss << "    {\"id\": \"" << json_escape(drive.id) << "\", \"kind\": \"rotor\", \"pos_m\": ["
                << x << ", " << y << ", " << z << "], \"force_dir\": [" << ax << ", " << ay << ", " << az
                << "], \"yaw_torque_per_n\": " << yaw_coeff
                << ", \"yaw_torque_provenance\": \"TEMPLATE_AXIS_PROJECTION_ESTIMATE\""
                << ", \"placement_provenance\": \"PARAMETRIC_TEMPLATE\""
                << ", \"mass_kg\": " << params.motor_mass_kg
                << ", \"propulsion_data_available\": " << (cap.data_available ? "true" : "false")
                << ", \"data_source\": \"" << json_escape(cap.data_source) << "\""
                << ", \"model_id\": \"" << json_escape(cap.model_id) << "\""
                << ", \"geometry_revision\": \"" << json_escape(geom_rev) << "\"";
            if (cap.data_available) {
                oss << ", \"min_force_n\": " << cap.min_force_n << ", \"max_force_n\": " << cap.max_force_n;
            }
            oss << "}";
        }
    }
    if (wrote_effector) oss << "\n";
    oss << "  ]\n}\n";
    return oss.str();
}

namespace {

constexpr double kPiDoc = 3.14159265358979323846;
constexpr double kDeg2RadDoc = kPiDoc / 180.0;
constexpr double kRad2DegDoc = 180.0 / kPiDoc;

const char *sketch_kind_to_str(SketchShapeKind k) {
    switch (k) {
    case SketchShapeKind::RingDuct: return "ring_duct";
    case SketchShapeKind::AirfoilSection: return "airfoil_section";
    case SketchShapeKind::HexMount: return "hex_mount";
    case SketchShapeKind::CustomPropeller: return "custom_propeller";
    case SketchShapeKind::CustomBodyShell: return "custom_body_shell";
    case SketchShapeKind::FreeformBrep: return "freeform_brep";
    default: return "rounded_plate";
    }
}

SketchShapeKind sketch_kind_from_str(const std::string &s) {
    if (s == "ring_duct") return SketchShapeKind::RingDuct;
    if (s == "airfoil_section") return SketchShapeKind::AirfoilSection;
    if (s == "hex_mount") return SketchShapeKind::HexMount;
    if (s == "custom_propeller") return SketchShapeKind::CustomPropeller;
    if (s == "custom_body_shell") return SketchShapeKind::CustomBodyShell;
    if (s == "freeform_brep") return SketchShapeKind::FreeformBrep;
    return SketchShapeKind::RoundedPlate;
}

const char *entity_kind_to_str(FreeformEntityKind k) {
    switch (k) {
    case FreeformEntityKind::Circle: return "circle";
    case FreeformEntityKind::Arc: return "arc";
    case FreeformEntityKind::Spline: return "spline";
    case FreeformEntityKind::Slot: return "slot";
    case FreeformEntityKind::Polygon: return "polygon";
    default: return "line";
    }
}

FreeformEntityKind entity_kind_from_str(const std::string &s) {
    if (s == "circle") return FreeformEntityKind::Circle;
    if (s == "arc") return FreeformEntityKind::Arc;
    if (s == "spline") return FreeformEntityKind::Spline;
    if (s == "slot") return FreeformEntityKind::Slot;
    if (s == "polygon") return FreeformEntityKind::Polygon;
    return FreeformEntityKind::Line;
}

const char *constraint_kind_to_str(FreeformConstraintKind k) {
    switch (k) {
    case FreeformConstraintKind::Horizontal: return "horizontal";
    case FreeformConstraintKind::Vertical: return "vertical";
    case FreeformConstraintKind::Radius: return "radius";
    case FreeformConstraintKind::Fixed: return "fixed";
    case FreeformConstraintKind::Coincident: return "coincident";
    case FreeformConstraintKind::Perpendicular: return "perpendicular";
    case FreeformConstraintKind::Parallel: return "parallel";
    case FreeformConstraintKind::Tangent: return "tangent";
    case FreeformConstraintKind::Equal: return "equal";
    case FreeformConstraintKind::Distance: return "distance";
    case FreeformConstraintKind::Collinear: return "collinear";
    case FreeformConstraintKind::Symmetric: return "symmetric";
    case FreeformConstraintKind::Concentric: return "concentric";
    case FreeformConstraintKind::Midpoint: return "midpoint";
    case FreeformConstraintKind::Angle: return "angle";
    case FreeformConstraintKind::CurvatureG3: return "curvature_g3";
    default: return "length";
    }
}

FreeformConstraintKind constraint_kind_from_str(const std::string &s) {
    if (s == "horizontal") return FreeformConstraintKind::Horizontal;
    if (s == "vertical") return FreeformConstraintKind::Vertical;
    if (s == "radius") return FreeformConstraintKind::Radius;
    if (s == "fixed") return FreeformConstraintKind::Fixed;
    if (s == "coincident") return FreeformConstraintKind::Coincident;
    if (s == "perpendicular") return FreeformConstraintKind::Perpendicular;
    if (s == "parallel") return FreeformConstraintKind::Parallel;
    if (s == "tangent") return FreeformConstraintKind::Tangent;
    if (s == "equal") return FreeformConstraintKind::Equal;
    if (s == "distance") return FreeformConstraintKind::Distance;
    if (s == "collinear") return FreeformConstraintKind::Collinear;
    if (s == "symmetric") return FreeformConstraintKind::Symmetric;
    if (s == "concentric") return FreeformConstraintKind::Concentric;
    if (s == "midpoint") return FreeformConstraintKind::Midpoint;
    if (s == "angle") return FreeformConstraintKind::Angle;
    if (s == "curvature_g3" || s == "g3_flow") return FreeformConstraintKind::CurvatureG3;
    return FreeformConstraintKind::Length;
}

const char *op_kind_to_str(FreeformOpKind k) {
    switch (k) {
    case FreeformOpKind::ExtrudeCut: return "extrude_cut";
    case FreeformOpKind::Revolve: return "revolve";
    case FreeformOpKind::Loft: return "loft";
    case FreeformOpKind::Fillet: return "fillet";
    case FreeformOpKind::Chamfer: return "chamfer";
    case FreeformOpKind::Shell: return "shell";
    case FreeformOpKind::Sweep: return "sweep";
    case FreeformOpKind::AeroLoft: return "aero_loft";
    case FreeformOpKind::TwistedLoft: return "twisted_loft";
    case FreeformOpKind::SubdivShell: return "subdiv_shell";
    case FreeformOpKind::DirectPushPull: return "direct_push_pull";
    case FreeformOpKind::SheetMetalFlange: return "sheet_metal_flange";
    case FreeformOpKind::WeldmentFrame: return "weldment_frame";
    case FreeformOpKind::MirrorSolid: return "mirror_solid";
    case FreeformOpKind::LinearPattern3d: return "linear_pattern_3d";
    default: return "extrude_boss";
    }
}

FreeformOpKind op_kind_from_str(const std::string &s) {
    if (s == "extrude_cut") return FreeformOpKind::ExtrudeCut;
    if (s == "revolve") return FreeformOpKind::Revolve;
    if (s == "loft") return FreeformOpKind::Loft;
    if (s == "fillet") return FreeformOpKind::Fillet;
    if (s == "chamfer") return FreeformOpKind::Chamfer;
    if (s == "shell") return FreeformOpKind::Shell;
    if (s == "sweep") return FreeformOpKind::Sweep;
    if (s == "aero_loft") return FreeformOpKind::AeroLoft;
    if (s == "twisted_loft") return FreeformOpKind::TwistedLoft;
    if (s == "subdiv_shell" || s == "tspline_cage") return FreeformOpKind::SubdivShell;
    if (s == "direct_push_pull") return FreeformOpKind::DirectPushPull;
    if (s == "sheet_metal_flange") return FreeformOpKind::SheetMetalFlange;
    if (s == "weldment_frame") return FreeformOpKind::WeldmentFrame;
    if (s == "mirror_solid") return FreeformOpKind::MirrorSolid;
    if (s == "linear_pattern_3d") return FreeformOpKind::LinearPattern3d;
    return FreeformOpKind::ExtrudeBoss;
}

const char *shape_kind_to_str(lab::StandardPartShape s) {
    switch (s) {
    case lab::StandardPartShape::Turbine: return "turbine";
    case lab::StandardPartShape::Propeller: return "propeller";
    case lab::StandardPartShape::BatteryBox: return "battery_box";
    case lab::StandardPartShape::PcbModule: return "pcb_module";
    case lab::StandardPartShape::FastenerBolt: return "fastener_bolt";
    case lab::StandardPartShape::BallBearing: return "ball_bearing";
    case lab::StandardPartShape::StructuralTube: return "structural_tube";
    case lab::StandardPartShape::ServoBlock: return "servo_block";
    default: return "motor_can";
    }
}

lab::StandardPartShape shape_kind_from_str(const std::string &s) {
    if (s == "turbine") return lab::StandardPartShape::Turbine;
    if (s == "propeller") return lab::StandardPartShape::Propeller;
    if (s == "battery_box") return lab::StandardPartShape::BatteryBox;
    if (s == "pcb_module") return lab::StandardPartShape::PcbModule;
    if (s == "fastener_bolt") return lab::StandardPartShape::FastenerBolt;
    if (s == "ball_bearing") return lab::StandardPartShape::BallBearing;
    if (s == "structural_tube") return lab::StandardPartShape::StructuralTube;
    if (s == "servo_block") return lab::StandardPartShape::ServoBlock;
    return lab::StandardPartShape::MotorCan;
}

const char *mate_kind_to_str(lab::MateKind k) {
    switch (k) {
    case lab::MateKind::Rigid: return "rigid";
    case lab::MateKind::Prismatic: return "prismatic";
    case lab::MateKind::Cylindrical: return "cylindrical";
    case lab::MateKind::Spherical: return "spherical";
    case lab::MateKind::Gear: return "gear";
    case lab::MateKind::RackPinion: return "rack_pinion";
    case lab::MateKind::Planar: return "planar";
    default: return "revolute";
    }
}

lab::MateKind mate_kind_from_str(const std::string &s) {
    if (s == "rigid") return lab::MateKind::Rigid;
    if (s == "prismatic") return lab::MateKind::Prismatic;
    if (s == "cylindrical") return lab::MateKind::Cylindrical;
    if (s == "spherical") return lab::MateKind::Spherical;
    if (s == "gear") return lab::MateKind::Gear;
    if (s == "rack_pinion") return lab::MateKind::RackPinion;
    if (s == "planar") return lab::MateKind::Planar;
    return lab::MateKind::Revolute;
}

lab::json::Value vec3_to_json(double x, double y, double z) {
    return lab::json::Value(lab::json::Array{x, y, z});
}

lab::json::Value sketch_to_json(const FreeformSketchState &sk) {
    lab::json::Value out{lab::json::Object{}};
    out.set("name", "BaseSketch");
    lab::json::Value wp{lab::json::Object{}};
    wp.set("kind", sk.workplane.preset);
    wp.set("picked_face_id", sk.workplane.picked_face_id);
    wp.set("face_topo_id", sk.workplane.face_topo_id);
    wp.set("origin_m", vec3_to_json(sk.workplane.origin_m[0], sk.workplane.origin_m[1], sk.workplane.origin_m[2]));
    wp.set("normal", vec3_to_json(sk.workplane.normal[0], sk.workplane.normal[1], sk.workplane.normal[2]));
    wp.set("u_axis", vec3_to_json(sk.workplane.u_axis[0], sk.workplane.u_axis[1], sk.workplane.u_axis[2]));
    wp.set("v_axis", vec3_to_json(sk.workplane.v_axis[0], sk.workplane.v_axis[1], sk.workplane.v_axis[2]));
    out.set("workplane", std::move(wp));

    lab::json::Array ents;
    for (const auto &e : sk.entities) {
        lab::json::Value eo{lab::json::Object{}};
        eo.set("id", e.id);
        eo.set("kind", entity_kind_to_str(e.kind));
        eo.set("construction", e.construction);
        eo.set("closed", e.closed);
        if (e.kind == FreeformEntityKind::Circle) {
            eo.set("center", lab::json::Array{static_cast<double>(e.x0), static_cast<double>(e.y0)});
            eo.set("radius", static_cast<double>(e.radius));
        } else if (e.kind == FreeformEntityKind::Arc) {
            eo.set("center", lab::json::Array{static_cast<double>(e.x0), static_cast<double>(e.y0)});
            eo.set("radius", static_cast<double>(e.radius));
            eo.set("start_deg", static_cast<double>(e.start_deg));
            eo.set("end_deg", static_cast<double>(e.end_deg));
        } else if (e.kind == FreeformEntityKind::Spline) {
            lab::json::Array pts;
            for (const auto &pt : e.spline_pts) {
                pts.push_back(static_cast<double>(pt[0]));
                pts.push_back(static_cast<double>(pt[1]));
            }
            eo.set("points", std::move(pts));
        } else {
            eo.set("p0", lab::json::Array{static_cast<double>(e.x0), static_cast<double>(e.y0)});
            eo.set("p1", lab::json::Array{static_cast<double>(e.x1), static_cast<double>(e.y1)});
            eo.set("slot_width", static_cast<double>(e.width_m));
            eo.set("sides", e.sides);
        }
        ents.push_back(std::move(eo));
    }
    out.set("entities", std::move(ents));

    lab::json::Array cons;
    for (const auto &c : sk.constraints) {
        lab::json::Value co{lab::json::Object{}};
        co.set("kind", constraint_kind_to_str(c.kind));
        co.set("a", c.a);
        co.set("b", c.b);
        co.set("axis", c.axis);
        co.set("pt_a", c.pt_a);
        co.set("pt_b", c.pt_b);
        co.set("value", static_cast<double>(c.value));
        co.set("target_xy", lab::json::Array{static_cast<double>(c.target_x), static_cast<double>(c.target_y)});
        cons.push_back(std::move(co));
    }
    out.set("constraints", std::move(cons));
    return out;
}

void sketch_from_json(const lab::json::Value &sk_obj, FreeformSketchState &sk) {
    if (const auto *wp = sk_obj.find("workplane")) {
        if (const auto *k = wp->find("kind")) sk.workplane.preset = k->get_string("XY");
        if (const auto *pf = wp->find("picked_face_id")) pf->try_int(sk.workplane.picked_face_id);
        if (const auto *ft = wp->find("face_topo_id")) sk.workplane.face_topo_id = ft->get_string();
        auto read_v3 = [](const lab::json::Value &o, const char *key, std::array<float, 3> &dst) {
            if (const auto *av = o.find(key); av && av->as_array() && av->as_array()->size() == 3) {
                for (int i = 0; i < 3; ++i) (*av->as_array())[i].try_float(dst[i]);
            }
        };
        read_v3(*wp, "origin_m", sk.workplane.origin_m);
        read_v3(*wp, "normal", sk.workplane.normal);
        read_v3(*wp, "u_axis", sk.workplane.u_axis);
        read_v3(*wp, "v_axis", sk.workplane.v_axis);
    }
    if (const auto *ents = sk_obj.find("entities"); ents && ents->as_array()) {
        sk.entities.clear();
        for (const auto &eo : *ents->as_array()) {
            FreeformSketchEntity e;
            e.id = eo.find("id") ? eo.find("id")->get_string("e") : "e";
            e.kind = entity_kind_from_str(eo.find("kind") ? eo.find("kind")->get_string("line") : "line");
            e.construction = eo.find("construction") ? eo.find("construction")->get_bool(false) : false;
            e.closed = eo.find("closed") ? eo.find("closed")->get_bool(true) : true;
            if (const auto *c = eo.find("center"); c && c->as_array() && c->as_array()->size() >= 2) {
                (*c->as_array())[0].try_float(e.x0);
                (*c->as_array())[1].try_float(e.y0);
            }
            if (const auto *p0 = eo.find("p0"); p0 && p0->as_array() && p0->as_array()->size() >= 2) {
                (*p0->as_array())[0].try_float(e.x0);
                (*p0->as_array())[1].try_float(e.y0);
            }
            if (const auto *p1 = eo.find("p1"); p1 && p1->as_array() && p1->as_array()->size() >= 2) {
                (*p1->as_array())[0].try_float(e.x1);
                (*p1->as_array())[1].try_float(e.y1);
            }
            if (const auto *r = eo.find("radius")) r->try_float(e.radius);
            if (const auto *sd = eo.find("start_deg")) sd->try_float(e.start_deg);
            if (const auto *ed = eo.find("end_deg")) ed->try_float(e.end_deg);
            if (const auto *sw = eo.find("slot_width")) sw->try_float(e.width_m);
            if (const auto *si = eo.find("sides")) si->try_int(e.sides);
            if (const auto *pts = eo.find("points"); pts && pts->as_array()) {
                for (std::size_t i = 0; i + 1 < pts->as_array()->size(); i += 2) {
                    float px = 0.0f, py = 0.0f;
                    (*pts->as_array())[i].try_float(px);
                    (*pts->as_array())[i + 1].try_float(py);
                    e.spline_pts.push_back({px, py});
                }
            }
            sk.entities.push_back(std::move(e));
        }
    }
    if (const auto *cons = sk_obj.find("constraints"); cons && cons->as_array()) {
        sk.constraints.clear();
        for (const auto &co : *cons->as_array()) {
            FreeformSketchConstraint c;
            c.kind = constraint_kind_from_str(co.find("kind") ? co.find("kind")->get_string("length") : "length");
            c.a = co.find("a") ? co.find("a")->get_string() : "";
            c.b = co.find("b") ? co.find("b")->get_string() : "";
            c.axis = co.find("axis") ? co.find("axis")->get_string() : "";
            if (const auto *pa = co.find("pt_a")) pa->try_int(c.pt_a);
            if (const auto *pb = co.find("pt_b")) pb->try_int(c.pt_b);
            if (const auto *v = co.find("value")) v->try_float(c.value);
            if (const auto *tx = co.find("target_xy"); tx && tx->as_array() && tx->as_array()->size() >= 2) {
                (*tx->as_array())[0].try_float(c.target_x);
                (*tx->as_array())[1].try_float(c.target_y);
            }
            sk.constraints.push_back(std::move(c));
        }
    }
}

} // namespace

namespace {

lab::json::Value evidence_record_to_json(const lab::DocumentEvidenceRecord &ev) {
    lab::json::Value eo{lab::json::Object{}};
    eo.set("evidence_id", ev.evidence_id);
    eo.set("status", ev.status);
    eo.set("qualification_state", ev.qualification_state);
    eo.set("solver_id", ev.solver_id);
    eo.set("document_revision", std::max(1, ev.document_revision));
    eo.set("revision_id", ev.revision_id);
    eo.set("engineering_input_sha256", ev.engineering_input_sha256);
    eo.set("summary", ev.summary);
    eo.set("metrics", ev.metrics.is_object() ? ev.metrics : lab::json::Value(lab::json::Object{}));
    lab::json::Array arts;
    for (const auto &a : ev.artifacts) arts.push_back(a);
    eo.set("artifacts", std::move(arts));
    return eo;
}

lab::json::Value build_owned_v2_doc_impl(
    const AircraftDesignParams &params,
    const DocumentIdentityMeta &meta,
    const CameraOrbitState *camera,
    const SectionCutState *section_cut,
    ShadingMode shading_mode,
    ViewportLayout viewport_layout) {
    lab::json::Value doc{lab::json::Object{}};
    doc.set("schema_id", "aeroforge.engineering_document.v2");
    doc.set("document_version", "2.0");

    lab::json::Value conv{lab::json::Object{}};
    conv.set("units", "SI");
    conv.set("world_frame", "local_right_handed_z_up");
    conv.set("quaternion_order", "wxyz");
    conv.set("rotation_convention", "active_hamilton");
    conv.set("length_unit", "m");
    conv.set("mass_unit", "kg");
    conv.set("time_unit", "s");
    conv.set("angle_unit", "rad");
    conv.set("temperature_unit", "K");
    conv.set("pressure_unit", "Pa");
    conv.set("force_unit", "N");
    doc.set("conventions", std::move(conv));

    lab::json::Value mobj{lab::json::Object{}};
    mobj.set("project_id", lab::is_valid_uuid(meta.project_id) ? meta.project_id : lab::generate_uuid_v4());
    mobj.set("name", params.project_name.empty() ? std::string("Untitled Project") : params.project_name);
    mobj.set("document_revision", std::max(1, meta.document_revision));
    mobj.set("revision_id", lab::is_valid_uuid(meta.revision_id) ? meta.revision_id : lab::generate_uuid_v4());
    if (meta.parent_revision_id.empty()) mobj.set("parent_revision_id", nullptr);
    else mobj.set("parent_revision_id", meta.parent_revision_id);
    if (meta.forked_from_project_id.empty()) mobj.set("forked_from_project_id", nullptr);
    else mobj.set("forked_from_project_id", meta.forked_from_project_id);
    if (meta.forked_from_revision_id.empty()) mobj.set("forked_from_revision_id", nullptr);
    else mobj.set("forked_from_revision_id", meta.forked_from_revision_id);
    mobj.set("author", meta.author.empty() ? std::string("lead_eng") : meta.author);
    if (!meta.created_utc.empty()) mobj.set("created_utc", meta.created_utc);
    if (!meta.updated_utc.empty()) mobj.set("updated_utc", meta.updated_utc);
    if (meta.migrated_from_version.empty()) mobj.set("migrated_from_version", nullptr);
    else mobj.set("migrated_from_version", meta.migrated_from_version);
    mobj.set("legacy_uuid5_migrated", meta.legacy_uuid5_migrated);
    lab::json::Array mig_items;
    for (const auto &s : meta.legacy_migrated_items) mig_items.push_back(s);
    mobj.set("legacy_migrated_items", std::move(mig_items));
    lab::json::Array unsup;
    for (const auto &s : meta.unsupported_features) unsup.push_back(s);
    mobj.set("unsupported_features", std::move(unsup));
    doc.set("metadata", std::move(mobj));

    const auto cls = lab::classify_native_family_enum(static_cast<int>(params.family));
    lab::json::Value cobj{lab::json::Object{}};
    cobj.set("vehicle_family", cls.vehicle_family);
    const std::string tmpl = !meta.design_template.empty() ? meta.design_template : cls.design_template;
    const std::string bench = !meta.benchmark_preset.empty() ? meta.benchmark_preset : cls.benchmark_preset;
    if (tmpl.empty()) cobj.set("design_template", nullptr); else cobj.set("design_template", tmpl);
    if (bench.empty()) cobj.set("benchmark_preset", nullptr); else cobj.set("benchmark_preset", bench);
    cobj.set("native_family_enum", cls.native_family_enum);
    doc.set("classification", std::move(cobj));

    lab::json::Value vp{lab::json::Object{}};
    vp.set("rotor_count", params.rotor_count);
    vp.set("arm_length_m", static_cast<double>(params.arm_length_m));
    vp.set("frame_width_m", static_cast<double>(params.frame_width_m));
    vp.set("hub_height_m", static_cast<double>(params.hub_height_m));
    vp.set("prop_diameter_m", static_cast<double>(params.prop_diameter_m));
    vp.set("prop_pitch_rad", static_cast<double>(params.prop_pitch_deg) * kDeg2RadDoc);
    vp.set("prop_blades", params.prop_blades);
    vp.set("vtol_tilt_rad", static_cast<double>(params.vtol_tilt_deg) * kDeg2RadDoc);
    vp.set("wingspan_m", static_cast<double>(params.wingspan_m));
    vp.set("root_chord_m", static_cast<double>(params.root_chord_m));
    vp.set("tip_chord_m", static_cast<double>(params.tip_chord_m));
    vp.set("sweep_rad", static_cast<double>(params.sweep_deg) * kDeg2RadDoc);
    vp.set("dihedral_rad", static_cast<double>(params.dihedral_deg) * kDeg2RadDoc);
    vp.set("twist_tip_rad", static_cast<double>(params.twist_tip_deg) * kDeg2RadDoc);
    vp.set("airfoil_code", params.airfoil_code);
    vp.set("fuselage_length_m", static_cast<double>(params.fuselage_length_m));
    vp.set("fuselage_radius_m", static_cast<double>(params.fuselage_radius_m));
    vp.set("main_rotor_diameter_m", static_cast<double>(params.main_rotor_diameter_m));
    vp.set("tail_boom_length_m", static_cast<double>(params.tail_boom_length_m));
    vp.set("frame_mass_kg", static_cast<double>(params.frame_mass_kg));
    vp.set("motor_mass_kg", static_cast<double>(params.motor_mass_kg));
    vp.set("battery_mass_kg", static_cast<double>(params.battery_mass_kg));
    vp.set("payload_mass_kg", static_cast<double>(params.payload_mass_kg));
    vp.set("fuel_mass_kg", static_cast<double>(params.fuel_mass_kg));
    vp.set("cargo_mass_kg", static_cast<double>(params.cargo_mass_kg));
    vp.set("pilot_mass_kg", static_cast<double>(params.pilot_mass_kg));
    vp.set("battery_capacity_ah", static_cast<double>(params.battery_capacity_ah));
    vp.set("battery_r0_ohm", static_cast<double>(params.battery_r0_ohm));
    vp.set("battery_cells_s", params.battery_cells_s);
    vp.set("rotor_rpm", static_cast<double>(params.rotor_rpm));
    vp.set("alpha_rad", static_cast<double>(params.alpha_deg) * kDeg2RadDoc);
    vp.set("airspeed_m_s", static_cast<double>(params.airspeed_m_s));
    vp.set("wing_tc_ratio", static_cast<double>(params.wing_tc_ratio));
    vp.set("screw_size_idx", params.screw_size_idx);
    vp.set("titanium_screws", params.titanium_screws);
    vp.set("wire_awg", params.wire_awg);
    doc.set("vehicle_params", std::move(vp));

    lab::json::Value env{lab::json::Object{}};
    env.set("world_frame", "local_right_handed_z_up");
    env.set("ambient_temperature_k", static_cast<double>(params.oat_c) + 273.15);
    env.set("pressure_pa", 101325.0);
    env.set("altitude_asl_m", static_cast<double>(params.altitude_asl_m));
    env.set("rain_mm_h", static_cast<double>(params.rain_mm_h));
    env.set("relative_humidity", 0.0);
    env.set("snow_water_equivalent_mm_h", 0.0);
    env.set("icing_requested", false);
    env.set("wind_world_m_s", vec3_to_json(params.wind_x_m_s, params.wind_y_m_s, 0.0));
    env.set("turbulence_pct", static_cast<double>(params.turbulence_pct));
    env.set("terrain_asset_id", nullptr);
    doc.set("environment", std::move(env));

    lab::json::Value pws{lab::json::Object{}};
    pws.set("hardware_catalog_idx", params.hardware_catalog_idx);
    pws.set("active_propulsion_part_id", params.active_propulsion_part_id);
    pws.set("active_battery_part_id", params.active_battery_part_id);
    pws.set("motor_cooling_grade", params.motor_cooling_grade);
    pws.set("alt_prop_mode", params.alt_prop_mode);
    pws.set("toroidal_prop_enabled", params.toroidal_prop_enabled);
    pws.set("use_bench_calibration", params.use_bench_calibration);
    pws.set("cal_measured_mass_kg", static_cast<double>(params.cal_measured_mass_kg));
    pws.set("cal_measured_max_thrust_n", static_cast<double>(params.cal_measured_max_thrust_n));
    pws.set("cal_measured_r0_ohm", static_cast<double>(params.cal_measured_r0_ohm));
    pws.set("cal_measured_hover_a", static_cast<double>(params.cal_measured_hover_a));
    doc.set("powertrain_selection", std::move(pws));

    lab::json::Value dp{lab::json::Object{}};
    dp.set("mfg_tolerance_pct", static_cast<double>(params.mfg_tolerance_pct));
    dp.set("float_beam_m", static_cast<double>(params.float_beam_m));
    dp.set("float_deadrise_rad", static_cast<double>(params.float_deadrise_deg) * kDeg2RadDoc);
    dp.set("water_chop_m", static_cast<double>(params.water_chop_m));
    dp.set("jet_throttle_pct", static_cast<double>(params.jet_throttle_pct));
    dp.set("intake_area_m2", static_cast<double>(params.intake_area_m2));
    dp.set("nozzle_area_ratio", static_cast<double>(params.nozzle_area_ratio));
    dp.set("cable_length_m", static_cast<double>(params.cable_length_m));
    dp.set("payload_released", params.payload_released);
    dp.set("transition_pitch_rad", static_cast<double>(params.transition_pitch_deg) * kDeg2RadDoc);
    dp.set("duct_area_ratio", static_cast<double>(params.duct_area_ratio));
    dp.set("rf_distance_km", static_cast<double>(params.rf_distance_km));
    dp.set("stealth_shaping", params.stealth_shaping);
    dp.set("heli_descent_m_s", static_cast<double>(params.heli_descent_m_s));
    dp.set("vortex_generators", params.vortex_generators);
    dp.set("use_stealth_ram", params.use_stealth_ram);
    dp.set("ram_thickness_m", static_cast<double>(params.ram_thickness_mm) * 1e-3);
    dp.set("lightning_ka", static_cast<double>(params.lightning_ka));
    dp.set("orbit_target_alt_m", static_cast<double>(params.orbit_target_alt_km) * 1e3);
    dp.set("hyd_pressure_pa", static_cast<double>(params.hyd_pressure_bar) * 1e5);
    dp.set("redundant_fcc_channels", params.redundant_fcc_channels);
    dp.set("initial_crack_m", static_cast<double>(params.initial_crack_mm) * 1e-3);
    dp.set("ehd_voltage_v", static_cast<double>(params.ehd_voltage_kv) * 1e3);
    dp.set("ehd_gap_m", static_cast<double>(params.ehd_gap_mm) * 1e-3);
    dp.set("cyclorotor_rpm", static_cast<double>(params.cyclorotor_rpm));
    dp.set("rocket_stage1_prop_kg", static_cast<double>(params.rocket_stage1_prop_kg));
    dp.set("rocket_stage2_prop_kg", static_cast<double>(params.rocket_stage2_prop_kg));
    dp.set("rocket_isp1_s", static_cast<double>(params.rocket_isp1_s));
    dp.set("rocket_thrust_n", static_cast<double>(params.rocket_thrust_kn) * 1e3);
    dp.set("rocket_nose_radius_m", static_cast<double>(params.rocket_nose_radius_m));
    dp.set("reentry_speed_m_s", static_cast<double>(params.reentry_speed_km_s) * 1e3);
    dp.set("reentry_alt_m", static_cast<double>(params.reentry_alt_km) * 1e3);
    dp.set("jet_afterburner", params.jet_afterburner);
    dp.set("jet_ramjet", params.jet_ramjet);
    dp.set("rocket_saturn_v_preset", params.rocket_saturn_v_preset);
    dp.set("afc_enabled", params.afc_enabled);
    dp.set("afc_slots", params.afc_slots);
    dp.set("afc_bleed_pct", static_cast<double>(params.afc_bleed_pct));
    dp.set("afc_backup_flaps_locked", params.afc_backup_flaps_locked);
    dp.set("inventor_preset_idx", params.inventor_preset_idx);
    dp.set("human_scale_mode", params.human_scale_mode);
    dp.set("brs_canopy_area_m2", static_cast<double>(params.brs_canopy_area_m2));
    dp.set("brs_deploy_alt_m", static_cast<double>(params.brs_deploy_alt_m));
    dp.set("seat_stroke_m", static_cast<double>(params.seat_stroke_m));
    dp.set("flap_freq_hz", static_cast<double>(params.flap_freq_hz));
    dp.set("stroke_amp_rad", static_cast<double>(params.stroke_amp_deg) * kDeg2RadDoc);
    dp.set("morph_tuck_pct", static_cast<double>(params.morph_tuck_pct));
    dp.set("wing_asymmetry_diff", static_cast<double>(params.wing_asymmetry_diff));
    dp.set("tail_spread_pct", static_cast<double>(params.tail_spread_pct));
    dp.set("tail_tilt_rad", static_cast<double>(params.tail_tilt_deg) * kDeg2RadDoc);
    const auto *saved_discipline = meta.has_authoritative_doc ? meta.authoritative_doc.find("discipline_params") : nullptr;
    const auto was_explicit = [saved_discipline](const char *key) {
        const auto *value = saved_discipline ? saved_discipline->find(key) : nullptr;
        return value && !value->is_null();
    };
    const bool nondefault_material =
        !params.structural_material_id.empty() && params.structural_material_id != "cfrp_quasi_iso";
    // Keep the implicit default of older files, while updating catalog values
    // that a saved document explicitly mirrors even for the default material.
    if (nondefault_material || was_explicit("structural_material_id")) {
        dp.set("structural_material_id", params.structural_material_id);
    }
    if (nondefault_material || was_explicit("structural_youngs_modulus_pa")) {
        dp.set("structural_youngs_modulus_pa", params.structural_youngs_modulus_pa);
    }
    if (nondefault_material || was_explicit("structural_yield_mpa")) {
        dp.set("structural_yield_mpa", params.structural_yield_mpa);
    }
    doc.set("discipline_params", std::move(dp));

    // Part Studio
    lab::json::Value ps{lab::json::Object{}};
    {
        lab::json::Value awp{lab::json::Object{}};
        awp.set("kind", params.active_part.active_workplane.preset);
        awp.set("picked_face_id", params.active_part.active_workplane.picked_face_id);
        awp.set("face_topo_id", params.active_part.active_workplane.face_topo_id);
        awp.set("origin_m", vec3_to_json(params.active_part.active_workplane.origin_m[0],
                                         params.active_part.active_workplane.origin_m[1],
                                         params.active_part.active_workplane.origin_m[2]));
        awp.set("normal", vec3_to_json(params.active_part.active_workplane.normal[0],
                                       params.active_part.active_workplane.normal[1],
                                       params.active_part.active_workplane.normal[2]));
        awp.set("u_axis", vec3_to_json(params.active_part.active_workplane.u_axis[0],
                                       params.active_part.active_workplane.u_axis[1],
                                       params.active_part.active_workplane.u_axis[2]));
        awp.set("v_axis", vec3_to_json(params.active_part.active_workplane.v_axis[0],
                                       params.active_part.active_workplane.v_axis[1],
                                       params.active_part.active_workplane.v_axis[2]));
        ps.set("active_workplane", std::move(awp));
    }
    ps.set("part_name", params.active_part.part_name);
    ps.set("sketch_kind", sketch_kind_to_str(params.active_part.sketch_kind));
    ps.set("width_m", static_cast<double>(params.active_part.width_m));
    ps.set("length_m", static_cast<double>(params.active_part.length_m));
    ps.set("thickness_m", static_cast<double>(params.active_part.thickness_m));
    ps.set("hole_radius_m", static_cast<double>(params.active_part.hole_radius_m));
    ps.set("revolve_360", params.active_part.revolve_360);
    ps.set("circular_pattern_count", params.active_part.circular_pattern_count);
    ps.set("material_name", params.active_part.material_name);
    ps.set("density_kg_m3", static_cast<double>(params.active_part.density_kg_m3));
    if (params.active_part.custom_density_override) {
        ps.set("density_override_source", params.active_part.density_source());
    }
    ps.set("freeform_mode", params.active_part.freeform_mode);
    ps.set("picked_face_id", params.active_part.picked_face_id);
    ps.set("attach_custom_part", params.attach_custom_part);
    ps.set("freeform_sketch", sketch_to_json(params.active_part.freeform_sketch));
    lab::json::Array fts;
    for (const auto &ft : params.active_part.freeform_features) {
        lab::json::Value fo{lab::json::Object{}};
        fo.set("op", op_kind_to_str(ft.op));
        fo.set("suppressed", ft.suppressed);
        fo.set("symmetric", ft.symmetric);
        fo.set("depth_m", static_cast<double>(ft.depth_m));
        fo.set("angle_rad", static_cast<double>(ft.angle_deg) * kDeg2RadDoc);
        fo.set("radius_m", static_cast<double>(ft.radius_m));
        fo.set("loft_offset_m", static_cast<double>(ft.loft_offset_m));
        fo.set("loft_scale", static_cast<double>(ft.loft_scale));
        fo.set("k_factor", static_cast<double>(ft.k_factor));
        fo.set("flange_length_m", static_cast<double>(ft.flange_length_m));
        fo.set("plane", ft.mirror_plane);
        fo.set("count", ft.pattern_count);
        fo.set("step_m", vec3_to_json(ft.pattern_step_m[0], ft.pattern_step_m[1], ft.pattern_step_m[2]));
        lab::json::Array tids;
        for (int ti : ft.target_indices) tids.push_back(ti);
        fo.set("target_indices", std::move(tids));
        fo.set("sketch", sketch_to_json(ft.sketch));
        fts.push_back(std::move(fo));
    }
    ps.set("freeform_features", std::move(fts));
    doc.set("part_studio", std::move(ps));

    // Assembly (PartDefinition + AssemblyInstance + RigidBodyNode + MechanicalMate + ElectricalConnection)
    lab::json::Value assem{lab::json::Object{}};
    lab::json::Array pdefs;
    lab::json::Array insts;
    std::set<std::string> seen_defs;
    for (const auto &ip : params.inserted_parts) {
        const std::string def_id = !ip.part_def_id.empty()
                                       ? ip.part_def_id
                                       : (!ip.catalog_id.empty() ? ip.catalog_id : ip.instance_id);
        if (seen_defs.insert(def_id).second) {
            lab::json::Value pd{lab::json::Object{}};
            pd.set("part_def_id", def_id);
            pd.set("catalog_id", ip.catalog_id);
            pd.set("name", ip.name);
            pd.set("category", ip.category);
            pd.set("shape", shape_kind_to_str(ip.shape));
            pd.set("mass_kg", ip.mass_kg);
            pd.set("od_m", static_cast<double>(ip.od_mm) * 1e-3);
            pd.set("id_m", static_cast<double>(ip.id_mm) * 1e-3);
            pd.set("length_m", static_cast<double>(ip.length_mm) * 1e-3);
            pd.set("width_m", static_cast<double>(ip.width_mm) * 1e-3);
            pd.set("height_m", static_cast<double>(ip.height_mm) * 1e-3);
            pd.set("blades", ip.blades);
            pd.set("pitch_rad", static_cast<double>(ip.pitch_deg) * kDeg2RadDoc);
            pd.set("provenance", ip.provenance);
            pd.set("geometry_asset_id", nullptr);
            pdefs.push_back(std::move(pd));
        }
        lab::json::Value ins{lab::json::Object{}};
        ins.set("instance_id", ip.instance_id);
        ins.set("part_def_id", def_id);
        ins.set("name", ip.name);
        if (ip.parent_instance_id.empty()) ins.set("parent_instance_id", nullptr);
        else ins.set("parent_instance_id", ip.parent_instance_id);
        ins.set("attached_body_id", ip.attached_body_id);
        ins.set("position_m", vec3_to_json(ip.pos_m[0], ip.pos_m[1], ip.pos_m[2]));
        std::array<double, 4> q = ip.has_orientation_quat
                                      ? ip.orientation_wxyz
                                      : lab::euler_deg_to_quat_wxyz(ip.rot_deg[0], ip.rot_deg[1], ip.rot_deg[2]);
        if (ip.has_orientation_quat) {
            const auto from_eul = lab::euler_deg_to_quat_wxyz(ip.rot_deg[0], ip.rot_deg[1], ip.rot_deg[2]);
            const auto back_eul = lab::quat_wxyz_to_euler_deg(ip.orientation_wxyz);
            if (std::abs(ip.rot_deg[0] - static_cast<float>(back_eul[0])) > 1e-3f ||
                std::abs(ip.rot_deg[1] - static_cast<float>(back_eul[1])) > 1e-3f ||
                std::abs(ip.rot_deg[2] - static_cast<float>(back_eul[2])) > 1e-3f) {
                q = from_eul;
            }
        }
        ins.set("orientation_wxyz", lab::json::Array{q[0], q[1], q[2], q[3]});
        insts.push_back(std::move(ins));
    }
    assem.set("part_definitions", std::move(pdefs));
    assem.set("instances", std::move(insts));

    lab::json::Array bodies;
    for (const auto &b : params.mate_bodies) {
        lab::json::Value bo{lab::json::Object{}};
        bo.set("id", b.id);
        bo.set("name", b.name);
        bo.set("mass_kg", b.mass_kg);
        bo.set("half_extents_m", vec3_to_json(b.half_extents_m[0], b.half_extents_m[1], b.half_extents_m[2]));
        bo.set("grounded", b.grounded);
        bo.set("collision_enabled", b.collision_enabled);
        bo.set("subassembly_id", b.subassembly_id);
        if (b.parent_body_id.empty()) bo.set("parent_body_id", nullptr);
        else bo.set("parent_body_id", b.parent_body_id);
        bo.set("local_quat_wxyz", lab::json::Array{b.local_quat_wxyz[0], b.local_quat_wxyz[1], b.local_quat_wxyz[2], b.local_quat_wxyz[3]});
        bodies.push_back(std::move(bo));
    }
    assem.set("bodies", std::move(bodies));

    lab::json::Array mates;
    for (const auto &m : params.mechanical_mates) {
        lab::json::Value mo{lab::json::Object{}};
        mo.set("id", m.id);
        mo.set("kind", mate_kind_to_str(m.kind));
        mo.set("parent_body", m.parent_body);
        mo.set("child_body", m.child_body);
        mo.set("anchor_parent_m", vec3_to_json(m.anchor_parent_m[0], m.anchor_parent_m[1], m.anchor_parent_m[2]));
        mo.set("anchor_child_m", vec3_to_json(m.anchor_child_m[0], m.anchor_child_m[1], m.anchor_child_m[2]));
        mo.set("axis_local", vec3_to_json(m.axis_local[0], m.axis_local[1], m.axis_local[2]));
        mo.set("drive_value", m.drive_value);
        mo.set("secondary_value", m.secondary_value);
        mo.set("limit_min", m.limit_min);
        mo.set("limit_max", m.limit_max);
        mo.set("enforce_limits", m.enforce_limits);
        mo.set("gear_ratio", m.gear_ratio);
        mo.set("pitch_radius_m", m.pitch_radius_m);
        mo.set("coupled_mate_id", m.coupled_mate_id);
        mo.set("load_capacity_n", m.load_capacity_n);
        mo.set("suppressed", m.suppressed);
        mates.push_back(std::move(mo));
    }
    assem.set("mechanical_mates", std::move(mates));
    assem.set("electrical_connections", lab::json::Array{});
    doc.set("assembly", std::move(assem));

    lab::json::Value lay{lab::json::Object{}};
    lab::json::Array pl_arr;
    for (const auto &pl : params.composite_plies) {
        lab::json::Value po{lab::json::Object{}};
        po.set("material", pl.material);
        po.set("angle_rad", pl.angle_deg * kDeg2RadDoc);
        po.set("thickness_m", pl.thickness_mm * 1e-3);
        pl_arr.push_back(std::move(po));
    }
    lay.set("plies", std::move(pl_arr));
    doc.set("composite_layup", std::move(lay));

    auto int_vec = [](const std::vector<int> &vs) {
        lab::json::Array a;
        for (int x : vs) a.push_back(x);
        return a;
    };
    lab::json::Value bcs{lab::json::Object{}};
    bcs.set("conformal_mesh_tier", params.conformal_mesh_tier);
    bcs.set("fea_fixed_face_ids", int_vec(params.fea_fixed_face_ids));
    bcs.set("fea_loaded_face_ids", int_vec(params.fea_loaded_face_ids));
    bcs.set("cfd_inlet_face_ids", int_vec(params.cfd_inlet_face_ids));
    bcs.set("cfd_outlet_face_ids", int_vec(params.cfd_outlet_face_ids));
    doc.set("boundary_conditions", std::move(bcs));

    lab::json::Value scfg{lab::json::Object{}};
    scfg.set("viscous_cfd_closure", params.viscous_cfd_closure);
    scfg.set("viscous_cfd_res", params.viscous_cfd_res);
    scfg.set("viscous_cfd_max_iters", params.viscous_cfd_max_iters);
    scfg.set("viscous_cfd_cont_tol", static_cast<double>(params.viscous_cfd_cont_tol));
    scfg.set("viscous_cfd_mom_tol", static_cast<double>(params.viscous_cfd_mom_tol));
    scfg.set("wall_heat_flux_w_m2", static_cast<double>(params.wall_heat_flux_w_m2));
    scfg.set("cfd_turbulence_intensity_pct", static_cast<double>(params.cfd_turbulence_intensity_pct));
    scfg.set("cfd_wall_roughness_m", static_cast<double>(params.cfd_wall_roughness_mm) * 1e-3);
    scfg.set("cfd_outlet_gauge_pa", static_cast<double>(params.cfd_outlet_gauge_pa));
    scfg.set("cfd_include_rotors", params.cfd_include_rotors);
    scfg.set("nonlinear_fea_mode", params.nonlinear_fea_mode);
    scfg.set("fea_load_factor_g", static_cast<double>(params.fea_load_factor_g));
    scfg.set("bird_velocity_m_s", static_cast<double>(params.bird_velocity_m_s));
    scfg.set("bird_mass_kg", static_cast<double>(params.bird_mass_kg));
    doc.set("solver_config", std::move(scfg));

    lab::json::Value cg{lab::json::Object{}};
    cg.set("output_node_id", params.ctrl_output_node_id);
    lab::json::Array cnodes;
    for (const auto &cn : params.ctrl_nodes) {
        lab::json::Value no{lab::json::Object{}};
        no.set("id", cn.id);
        no.set("block_id", cn.block_id);
        no.set("kind", cn.kind);
        no.set("x", static_cast<double>(cn.x));
        no.set("y", static_cast<double>(cn.y));
        no.set("p0", cn.p0);
        no.set("p1", cn.p1);
        no.set("p2", cn.p2);
        no.set("in0", cn.in0);
        no.set("in1", cn.in1);
        no.set("in2", cn.in2);
        no.set("in3", cn.in3);
        cnodes.push_back(std::move(no));
    }
    cg.set("nodes", std::move(cnodes));
    doc.set("control_graph", std::move(cg));

    lab::json::Value geom{lab::json::Object{}};
    lab::json::Array g_assets;
    for (const auto &ga : meta.geometry_assets) {
        lab::json::Value ao{lab::json::Object{}};
        ao.set("id", ga.id);
        ao.set("path", ga.path);
        ao.set("sha256", ga.sha256);
        ao.set("role", ga.role);
        g_assets.push_back(std::move(ao));
    }
    geom.set("assets", std::move(g_assets));
    geom.set("legacy_parts", meta.legacy_parts.is_array() ? meta.legacy_parts : lab::json::Value(lab::json::Array{}));
    geom.set("legacy_rotors", meta.legacy_rotors.is_array() ? meta.legacy_rotors : lab::json::Value(lab::json::Array{}));
    doc.set("geometry", std::move(geom));

    lab::json::Value exp{lab::json::Object{}};
    exp.set("scenario", meta.experiment_scenario);
    exp.set("backend_id", meta.experiment_backend_id);
    exp.set("seed", meta.experiment_seed);
    exp.set("parameters", meta.experiment_parameters.is_object()
                              ? meta.experiment_parameters
                              : lab::json::Value(lab::json::Object{}));
    doc.set("experiment", std::move(exp));

    lab::json::Array evs;
    for (const auto &ev : meta.evidence_records) {
        evs.push_back(evidence_record_to_json(ev));
    }
    doc.set("evidence_records", std::move(evs));

    lab::json::Value prefs{lab::json::Object{}};
    prefs.set("unit_system", params.unit_system == DisplayUnitSystem::AviationImperial ? "AviationImperial" : "MetricSI");
    const char *nav_str = "Standard";
    if (params.nav_preset == CadNavPreset::Fusion360) nav_str = "Fusion360";
    else if (params.nav_preset == CadNavPreset::SolidWorks) nav_str = "SolidWorks";
    else if (params.nav_preset == CadNavPreset::Blender) nav_str = "Blender";
    else if (params.nav_preset == CadNavPreset::SiemensNX) nav_str = "SiemensNX";
    prefs.set("nav_preset", nav_str);
    prefs.set("shading_mode", static_cast<int>(shading_mode));
    prefs.set("viewport_layout", static_cast<int>(viewport_layout));
    if (camera) {
        prefs.set("camera_yaw_rad", static_cast<double>(camera->yaw_deg) * kDeg2RadDoc);
        prefs.set("camera_pitch_rad", static_cast<double>(camera->pitch_deg) * kDeg2RadDoc);
        prefs.set("camera_distance_m", static_cast<double>(camera->distance_m));
        prefs.set("camera_target_m", vec3_to_json(camera->target_m[0], camera->target_m[1], camera->target_m[2]));
    }
    if (section_cut) {
        lab::json::Value sc{lab::json::Object{}};
        sc.set("enabled", section_cut->enabled);
        sc.set("axis", static_cast<int>(section_cut->axis));
        sc.set("offset_m", static_cast<double>(section_cut->offset_m));
        sc.set("flip", section_cut->flip);
        prefs.set("section_cut", std::move(sc));
    }
    prefs.set("explode_factor", static_cast<double>(params.explode_factor));
    prefs.set("spin_phase_rad", static_cast<double>(params.spin_phase_rad));
    prefs.set("show_rc_hud", params.show_rc_hud);
    prefs.set("use_usb_joystick", params.use_usb_joystick);
    prefs.set("show_streamlines", params.show_streamlines);
    prefs.set("show_engineering_suites", params.show_engineering_suites);
    prefs.set("suites_active_tab", params.suites_active_tab);
    prefs.set("show_pfd_hud", params.show_pfd_hud);
    prefs.set("show_cfd_isosurface", params.show_cfd_isosurface);
    prefs.set("show_class_a_gordon", params.show_class_a_gordon);
    prefs.set("show_mate_gizmos", params.show_mate_gizmos);
    prefs.set("animate_mates", params.animate_mates);
    prefs.set("animate_flapping", params.animate_flapping);
    prefs.set("open_unified_workflow", params.open_unified_workflow);
    prefs.set("open_node_editor", params.open_node_editor);
    prefs.set("open_drawing_sheet", params.open_drawing_sheet);
    prefs.set("open_variables_window", params.open_variables_window);
    prefs.set("open_python_console", params.open_python_console);
    prefs.set("open_tutorial_gallery", params.open_tutorial_gallery);
    prefs.set("open_polar_convergence", params.open_polar_convergence);
    prefs.set("open_peer_sharing", params.open_peer_sharing);
    prefs.set("pdm_user", params.pdm_user);
    prefs.set("pdm_status_line", params.pdm_status_line);
    prefs.set("pick_face_action", params.pick_face_action);
    const auto &finish = params.custom_part_appearance;
    lab::json::Value appearance{lab::json::Object{}};
    appearance.set("preset_id", finish.preset_id);
    appearance.set("base_color_srgb", vec3_to_json(finish.base_color[0], finish.base_color[1], finish.base_color[2]));
    appearance.set("metalness", static_cast<double>(finish.metalness));
    appearance.set("roughness", static_cast<double>(finish.roughness));
    appearance.set("f0", static_cast<double>(finish.f0));
    appearance.set("opacity", static_cast<double>(finish.opacity));
    prefs.set("custom_part_appearance", std::move(appearance));
    doc.set("presentation_preferences", std::move(prefs));

    return doc;
}

} // namespace

lab::json::Value WorkerIPC::capture_owned_runtime_snapshot(
    const AircraftDesignParams &params,
    const DocumentIdentityMeta &meta,
    const CameraOrbitState *camera,
    const SectionCutState *section_cut,
    ShadingMode shading_mode,
    ViewportLayout viewport_layout) {
    return build_owned_v2_doc_impl(params, meta, camera, section_cut, shading_mode, viewport_layout);
}

std::string WorkerIPC::build_document_v2_json(
    const AircraftDesignParams &params,
    const DocumentIdentityMeta &meta,
    const CameraOrbitState *camera,
    const SectionCutState *section_cut,
    ShadingMode shading_mode,
    ViewportLayout viewport_layout) {
    lab::json::Value fresh = build_owned_v2_doc_impl(
        params, meta, camera, section_cut, shading_mode, viewport_layout);
    if (!meta.has_authoritative_doc || !meta.authoritative_doc.is_object()) {
        return lab::json::serialize_pretty(fresh);
    }

    auto jcs_eq = [](const lab::json::Value *a, const lab::json::Value *b) -> bool {
        if (!a && !b) return true;
        if (!a || !b) return false;
        return lab::json::serialize_jcs(*a) == lab::json::serialize_jcs(*b);
    };

    lab::json::Value doc = meta.authoritative_doc;
    const lab::json::Value &base = meta.baseline_owned_state;

    // 1. Metadata & Experiment are directly owned by meta
    if (const auto *fm = fresh.find("metadata")) {
        auto *dm = doc.find_mut("metadata");
        if (!dm || !dm->is_object()) {
            doc.set("metadata", *fm);
        } else {
            for (const auto &[k, v] : *fm->as_object()) {
                dm->set(k, v);
            }
        }
    }
    auto merge_section_diff = [&](const char *sec_name) {
        const auto *fs = fresh.find(sec_name);
        if (!fs || !fs->is_object()) return;
        const auto *bs = base.find(sec_name);
        auto *ds = doc.find_mut(sec_name);
        if (!ds || !ds->is_object()) {
            if (!bs || !jcs_eq(fs, bs)) {
                doc.set(sec_name, *fs);
            }
            return;
        }
        for (const auto &[k, fv] : *fs->as_object()) {
            const auto *bv = (bs && bs->is_object()) ? bs->find(k) : nullptr;
            if (!bv) {
                if (!ds->find(k)) {
                    ds->set(k, fv);
                }
            } else if (!jcs_eq(&fv, bv)) {
                if (std::string(sec_name) == "environment" && k == "wind_world_m_s" &&
                    fv.as_array() && fv.as_array()->size() >= 2 &&
                    ds->find(k) && ds->find(k)->as_array() && ds->find(k)->as_array()->size() == 3) {
                    auto wa = *ds->find(k)->as_array();
                    wa[0] = (*fv.as_array())[0];
                    wa[1] = (*fv.as_array())[1];
                    ds->set(k, lab::json::Value(std::move(wa)));
                } else {
                    ds->set(k, fv);
                }
            }
        }
        if (bs && bs->is_object()) {
            if (auto *ds_obj = std::get_if<lab::json::Object>(&ds->data)) {
                for (const auto &[bk, _bv] : *bs->as_object()) {
                    if (!fs->find(bk)) {
                        std::erase_if(*ds_obj, [&](const auto &kv) { return kv.first == bk; });
                    }
                }
            }
        }
    };

    for (const char *sec : {
             "classification", "vehicle_params", "environment", "powertrain_selection",
             "discipline_params", "part_studio", "composite_layup", "boundary_conditions",
             "solver_config", "control_graph", "experiment", "presentation_preferences"}) {
        merge_section_diff(sec);
    }

    // 3. Geometry (assets + legacy_parts + legacy_rotors preserved; asset manifest updates if modified on meta)
    {
        const auto *fg = fresh.find("geometry");
        const auto *bg = base.find("geometry");
        auto *dg = doc.find_mut("geometry");
        if (!dg || !dg->is_object()) {
            if (fg && (!bg || !jcs_eq(fg, bg))) doc.set("geometry", *fg);
        } else if (fg) {
            if (bg && !jcs_eq(fg->find("assets"), bg->find("assets"))) {
                dg->set("assets", *fg->find("assets"));
            }
            if (bg && !jcs_eq(fg->find("legacy_parts"), bg->find("legacy_parts"))) {
                dg->set("legacy_parts", *fg->find("legacy_parts"));
            }
            if (bg && !jcs_eq(fg->find("legacy_rotors"), bg->find("legacy_rotors"))) {
                dg->set("legacy_rotors", *fg->find("legacy_rotors"));
            }
        }
    }

    // 4. Assembly (preserve hierarchy, -q quaternions, unreferenced part_definitions, geometry_asset_id, electrical_connections)
    {
        const auto *fa = fresh.find("assembly");
        const auto *ba = base.find("assembly");
        auto *da = doc.find_mut("assembly");
        if (!da || !da->is_object()) {
            if (fa && (!ba || !jcs_eq(fa, ba))) doc.set("assembly", *fa);
        } else if (fa) {
            const auto *f_insts = fa->find("instances");
            const auto *b_insts = ba ? ba->find("instances") : nullptr;
            const auto *f_defs = fa->find("part_definitions");
            const auto *b_defs = ba ? ba->find("part_definitions") : nullptr;
            if (!jcs_eq(f_insts, b_insts) || !jcs_eq(f_defs, b_defs)) {
                // Keep all existing part_definitions (including unreferenced + geometry_asset_id), update/add any changed ones.
                lab::json::Array merged_defs;
                if (const auto *existing_defs = da->find("part_definitions"); existing_defs && existing_defs->as_array()) {
                    merged_defs = *existing_defs->as_array();
                }
                if (f_defs && f_defs->as_array()) {
                    for (const auto &fdef : *f_defs->as_array()) {
                        const std::string did = fdef.find("part_def_id") ? fdef.find("part_def_id")->get_string() : "";
                        bool updated = false;
                        const lab::json::Value *bdef_match = nullptr;
                        if (b_defs && b_defs->as_array()) {
                            for (const auto &bd : *b_defs->as_array()) {
                                if (bd.find("part_def_id") && bd.find("part_def_id")->get_string() == did) {
                                    bdef_match = &bd;
                                    break;
                                }
                            }
                        }
                        for (auto &ed : merged_defs) {
                            if (ed.find("part_def_id") && ed.find("part_def_id")->get_string() == did) {
                                updated = true;
                                if (!bdef_match || !jcs_eq(&fdef, bdef_match)) {
                                    for (const auto &[k, v] : *fdef.as_object()) {
                                        if (k == "geometry_asset_id" && v.is_null() && ed.find(k) && !ed.find(k)->is_null()) {
                                            continue;
                                        }
                                        ed.set(k, v);
                                    }
                                }
                                break;
                            }
                        }
                        if (!updated) {
                            merged_defs.push_back(fdef);
                        }
                    }
                }
                da->set("part_definitions", std::move(merged_defs));

                // Rebuild instances preserving untouched authoritative instances verbatim (exact q sign, hierarchy, etc.)
                lab::json::Array merged_insts;
                if (f_insts && f_insts->as_array()) {
                    for (const auto &fi : *f_insts->as_array()) {
                        const std::string iid = fi.find("instance_id") ? fi.find("instance_id")->get_string() : "";
                        const lab::json::Value *di_match = nullptr;
                        if (const auto *d_insts = da->find("instances"); d_insts && d_insts->as_array()) {
                            for (const auto &di : *d_insts->as_array()) {
                                if (di.find("instance_id") && di.find("instance_id")->get_string() == iid) {
                                    di_match = &di;
                                    break;
                                }
                            }
                        }
                        const lab::json::Value *bi_match = nullptr;
                        if (b_insts && b_insts->as_array()) {
                            for (const auto &bi : *b_insts->as_array()) {
                                if (bi.find("instance_id") && bi.find("instance_id")->get_string() == iid) {
                                    bi_match = &bi;
                                    break;
                                }
                            }
                        }
                        if (di_match && bi_match && jcs_eq(&fi, bi_match)) {
                            merged_insts.push_back(*di_match);
                        } else if (di_match && bi_match) {
                            lab::json::Value patched = *di_match;
                            for (const auto &[k, fv] : *fi.as_object()) {
                                const auto *bv = bi_match->find(k);
                                if (!bv || !jcs_eq(&fv, bv)) {
                                    patched.set(k, fv);
                                }
                            }
                            merged_insts.push_back(std::move(patched));
                        } else {
                            merged_insts.push_back(fi);
                        }
                    }
                }
                da->set("instances", std::move(merged_insts));
            }

            if (!jcs_eq(fa->find("bodies"), ba ? ba->find("bodies") : nullptr)) {
                da->set("bodies", *fa->find("bodies"));
            }
            if (!jcs_eq(fa->find("mechanical_mates"), ba ? ba->find("mechanical_mates") : nullptr)) {
                da->set("mechanical_mates", *fa->find("mechanical_mates"));
            }
        }
    }

    // 5. Evidence records (always emit meta.evidence_records with full metrics & artifacts)
    if (const auto *fevs = fresh.find("evidence_records")) {
        doc.set("evidence_records", *fevs);
    }

    return lab::json::serialize_pretty(doc);
}

bool WorkerIPC::load_document_v2_json(
    const std::string &json_text,
    AircraftDesignParams &params,
    DocumentIdentityMeta &meta,
    CameraOrbitState *camera,
    SectionCutState *section_cut,
    ShadingMode *shading_mode,
    ViewportLayout *viewport_layout,
    std::string *error_out,
    const std::filesystem::path &asset_root) {
    std::string perr;
    const auto parsed = lab::json::parse(json_text, &perr);
    if (!parsed.has_value()) {
        if (error_out) *error_out = "Strict JSON parse failed: " + perr;
        return false;
    }

    lab::json::Value v2;
    const auto norm = lab::normalize_to_v2_document(*parsed, v2);
    if (!norm.ok) {
        if (error_out) *error_out = norm.error_message;
        return false;
    }

    if (!asset_root.empty()) {
        std::string cat, det;
        if (!lab::verify_document_assets_safe(v2, asset_root, &cat, &det)) {
            if (error_out) *error_out = det;
            return false;
        }
    }

    AircraftDesignParams cand{};
    DocumentIdentityMeta cm{};

    const auto *mobj = v2.find("metadata");
    if (!mobj) return false;
    cm.project_id = mobj->find("project_id") ? mobj->find("project_id")->get_string() : lab::generate_uuid_v4();
    cm.revision_id = mobj->find("revision_id") ? mobj->find("revision_id")->get_string() : lab::generate_uuid_v4();
    cm.parent_revision_id = (mobj->find("parent_revision_id") && mobj->find("parent_revision_id")->is_string()) ? mobj->find("parent_revision_id")->get_string() : "";
    cm.forked_from_project_id = (mobj->find("forked_from_project_id") && mobj->find("forked_from_project_id")->is_string()) ? mobj->find("forked_from_project_id")->get_string() : "";
    cm.forked_from_revision_id = (mobj->find("forked_from_revision_id") && mobj->find("forked_from_revision_id")->is_string()) ? mobj->find("forked_from_revision_id")->get_string() : "";
    if (const auto *dr = mobj->find("document_revision")) dr->try_int(cm.document_revision);
    cm.author = mobj->find("author") ? mobj->find("author")->get_string("lead_eng") : "lead_eng";
    if (const auto *cu = mobj->find("created_utc"); cu && cu->is_string()) cm.created_utc = cu->get_string();
    if (const auto *uu = mobj->find("updated_utc"); uu && uu->is_string()) cm.updated_utc = uu->get_string();
    cm.migrated_from_version = (mobj->find("migrated_from_version") && mobj->find("migrated_from_version")->is_string()) ? mobj->find("migrated_from_version")->get_string() : "";
    cm.legacy_uuid5_migrated = mobj->find("legacy_uuid5_migrated") ? mobj->find("legacy_uuid5_migrated")->get_bool(false) : false;
    if (const auto *lmi = mobj->find("legacy_migrated_items"); lmi && lmi->as_array()) {
        for (const auto &it : *lmi->as_array()) {
            if (it.is_string()) cm.legacy_migrated_items.push_back(it.get_string());
        }
    }
    if (const auto *uf = mobj->find("unsupported_features"); uf && uf->as_array()) {
        for (const auto &it : *uf->as_array()) {
            if (it.is_string()) cm.unsupported_features.push_back(it.get_string());
        }
    }
    cand.project_name = mobj->find("name") ? mobj->find("name")->get_string("Quad MN3508 Baseline") : "Quad MN3508 Baseline";

    if (const auto *cobj = v2.find("classification")) {
        const std::string vf = cobj->find("vehicle_family") ? cobj->find("vehicle_family")->get_string("multirotor") : "multirotor";
        if (const auto *dt = cobj->find("design_template"); dt && dt->is_string()) cm.design_template = dt->get_string();
        if (const auto *bp = cobj->find("benchmark_preset"); bp && bp->is_string()) cm.benchmark_preset = bp->get_string();
        int ne = -1;
        if (const auto *nev = cobj->find("native_family_enum")) nev->try_int(ne);
        if (ne < 0 || ne > 16) ne = lab::native_family_enum_from_classification(vf, cm.design_template, cm.benchmark_preset, -1);
        if (ne < 0 || ne > 16) {
            if (error_out) *error_out = "Unsupported vehicle classification: " + vf;
            return false;
        }
        cand.family = static_cast<VehicleFamily>(ne);
    }

    bool valid = true;
    auto read_f = [&](const lab::json::Value &obj, const char *k, float &dst, bool req_pos = false) {
        const auto *v = obj.find(k);
        if (!v || v->is_null()) return;
        float f = dst;
        if (!v->try_float(f) || (req_pos && f <= 0.0f)) {
            valid = false;
            return;
        }
        dst = f;
    };
    auto read_f_rad2deg = [&](const lab::json::Value &obj, const char *k, float &dst) {
        const auto *v = obj.find(k);
        if (!v || v->is_null()) return;
        double d = 0.0;
        if (!v->try_double(d)) {
            valid = false;
            return;
        }
        dst = static_cast<float>(d * kRad2DegDoc);
    };
    auto read_f_scaled = [&](const lab::json::Value &obj, const char *k, double scale, float &dst) {
        const auto *v = obj.find(k);
        if (!v || v->is_null()) return;
        double d = 0.0;
        if (!v->try_double(d)) {
            valid = false;
            return;
        }
        dst = static_cast<float>(d * scale);
    };
    auto read_i = [&](const lab::json::Value &obj, const char *k, int &dst) {
        const auto *v = obj.find(k);
        if (!v || v->is_null()) return;
        int iv = dst;
        if (!v->try_int(iv)) {
            valid = false;
            return;
        }
        dst = iv;
    };
    auto read_b = [&](const lab::json::Value &obj, const char *k, bool &dst) {
        const auto *v = obj.find(k);
        if (!v || v->is_null()) return;
        if (!v->is_bool()) {
            valid = false;
            return;
        }
        dst = v->get_bool(dst);
    };

    if (const auto *vp = v2.find("vehicle_params")) {
        read_i(*vp, "rotor_count", cand.rotor_count);
        read_f(*vp, "arm_length_m", cand.arm_length_m, true);
        read_f(*vp, "frame_width_m", cand.frame_width_m, true);
        read_f(*vp, "hub_height_m", cand.hub_height_m, true);
        read_f(*vp, "prop_diameter_m", cand.prop_diameter_m, true);
        read_f_rad2deg(*vp, "prop_pitch_rad", cand.prop_pitch_deg);
        read_i(*vp, "prop_blades", cand.prop_blades);
        read_f_rad2deg(*vp, "vtol_tilt_rad", cand.vtol_tilt_deg);
        read_f(*vp, "wingspan_m", cand.wingspan_m, true);
        read_f(*vp, "root_chord_m", cand.root_chord_m, true);
        read_f(*vp, "tip_chord_m", cand.tip_chord_m, true);
        read_f_rad2deg(*vp, "sweep_rad", cand.sweep_deg);
        read_f_rad2deg(*vp, "dihedral_rad", cand.dihedral_deg);
        read_f_rad2deg(*vp, "twist_tip_rad", cand.twist_tip_deg);
        if (const auto *af = vp->find("airfoil_code"); af && af->is_string()) cand.airfoil_code = af->get_string();
        read_f(*vp, "fuselage_length_m", cand.fuselage_length_m, true);
        read_f(*vp, "fuselage_radius_m", cand.fuselage_radius_m, true);
        read_f(*vp, "main_rotor_diameter_m", cand.main_rotor_diameter_m, true);
        read_f(*vp, "tail_boom_length_m", cand.tail_boom_length_m, true);
        read_f(*vp, "frame_mass_kg", cand.frame_mass_kg, true);
        read_f(*vp, "motor_mass_kg", cand.motor_mass_kg, true);
        read_f(*vp, "battery_mass_kg", cand.battery_mass_kg);
        read_f(*vp, "payload_mass_kg", cand.payload_mass_kg);
        read_f(*vp, "fuel_mass_kg", cand.fuel_mass_kg);
        read_f(*vp, "cargo_mass_kg", cand.cargo_mass_kg);
        read_f(*vp, "pilot_mass_kg", cand.pilot_mass_kg);
        read_f(*vp, "battery_capacity_ah", cand.battery_capacity_ah, true);
        read_f(*vp, "battery_r0_ohm", cand.battery_r0_ohm, true);
        read_i(*vp, "battery_cells_s", cand.battery_cells_s);
        read_f(*vp, "rotor_rpm", cand.rotor_rpm);
        read_f_rad2deg(*vp, "alpha_rad", cand.alpha_deg);
        read_f(*vp, "airspeed_m_s", cand.airspeed_m_s);
        read_f(*vp, "wing_tc_ratio", cand.wing_tc_ratio, true);
        read_i(*vp, "screw_size_idx", cand.screw_size_idx);
        read_b(*vp, "titanium_screws", cand.titanium_screws);
        read_i(*vp, "wire_awg", cand.wire_awg);
    }

    if (const auto *env = v2.find("environment")) {
        if (const auto *tk = env->find("ambient_temperature_k")) {
            double k = 298.15;
            if (!tk->try_double(k) || k <= 0.0) valid = false;
            else cand.oat_c = static_cast<float>(k - 273.15);
        }
        read_f(*env, "altitude_asl_m", cand.altitude_asl_m);
        read_f(*env, "rain_mm_h", cand.rain_mm_h);
        read_f(*env, "turbulence_pct", cand.turbulence_pct);
        if (const auto *wv = env->find("wind_world_m_s"); wv && wv->as_array() && wv->as_array()->size() >= 2) {
            (*wv->as_array())[0].try_float(cand.wind_x_m_s);
            (*wv->as_array())[1].try_float(cand.wind_y_m_s);
        }
    }

    if (const auto *pws = v2.find("powertrain_selection")) {
        read_i(*pws, "hardware_catalog_idx", cand.hardware_catalog_idx);
        if (const auto *s = pws->find("active_propulsion_part_id"); s && s->is_string()) cand.active_propulsion_part_id = s->get_string();
        if (const auto *s = pws->find("active_battery_part_id"); s && s->is_string()) cand.active_battery_part_id = s->get_string();
        read_i(*pws, "motor_cooling_grade", cand.motor_cooling_grade);
        read_i(*pws, "alt_prop_mode", cand.alt_prop_mode);
        read_b(*pws, "toroidal_prop_enabled", cand.toroidal_prop_enabled);
        read_b(*pws, "use_bench_calibration", cand.use_bench_calibration);
        read_f(*pws, "cal_measured_mass_kg", cand.cal_measured_mass_kg);
        read_f(*pws, "cal_measured_max_thrust_n", cand.cal_measured_max_thrust_n);
        read_f(*pws, "cal_measured_r0_ohm", cand.cal_measured_r0_ohm);
        read_f(*pws, "cal_measured_hover_a", cand.cal_measured_hover_a);
    }

    if (const auto *dp = v2.find("discipline_params")) {
        read_f(*dp, "mfg_tolerance_pct", cand.mfg_tolerance_pct);
        read_f(*dp, "float_beam_m", cand.float_beam_m);
        read_f_rad2deg(*dp, "float_deadrise_rad", cand.float_deadrise_deg);
        read_f(*dp, "water_chop_m", cand.water_chop_m);
        read_f(*dp, "jet_throttle_pct", cand.jet_throttle_pct);
        read_f(*dp, "intake_area_m2", cand.intake_area_m2);
        read_f(*dp, "nozzle_area_ratio", cand.nozzle_area_ratio);
        read_f(*dp, "cable_length_m", cand.cable_length_m);
        read_b(*dp, "payload_released", cand.payload_released);
        read_f_rad2deg(*dp, "transition_pitch_rad", cand.transition_pitch_deg);
        read_f(*dp, "duct_area_ratio", cand.duct_area_ratio);
        read_f(*dp, "rf_distance_km", cand.rf_distance_km);
        read_b(*dp, "stealth_shaping", cand.stealth_shaping);
        read_f(*dp, "heli_descent_m_s", cand.heli_descent_m_s);
        read_b(*dp, "vortex_generators", cand.vortex_generators);
        read_b(*dp, "use_stealth_ram", cand.use_stealth_ram);
        read_f_scaled(*dp, "ram_thickness_m", 1e3, cand.ram_thickness_mm);
        read_f(*dp, "lightning_ka", cand.lightning_ka);
        read_f_scaled(*dp, "orbit_target_alt_m", 1e-3, cand.orbit_target_alt_km);
        read_f_scaled(*dp, "hyd_pressure_pa", 1e-5, cand.hyd_pressure_bar);
        read_i(*dp, "redundant_fcc_channels", cand.redundant_fcc_channels);
        read_f_scaled(*dp, "initial_crack_m", 1e3, cand.initial_crack_mm);
        read_f_scaled(*dp, "ehd_voltage_v", 1e-3, cand.ehd_voltage_kv);
        read_f_scaled(*dp, "ehd_gap_m", 1e3, cand.ehd_gap_mm);
        read_f(*dp, "cyclorotor_rpm", cand.cyclorotor_rpm);
        read_f(*dp, "rocket_stage1_prop_kg", cand.rocket_stage1_prop_kg);
        read_f(*dp, "rocket_stage2_prop_kg", cand.rocket_stage2_prop_kg);
        read_f(*dp, "rocket_isp1_s", cand.rocket_isp1_s);
        read_f_scaled(*dp, "rocket_thrust_n", 1e-3, cand.rocket_thrust_kn);
        read_f(*dp, "rocket_nose_radius_m", cand.rocket_nose_radius_m);
        read_f_scaled(*dp, "reentry_speed_m_s", 1e-3, cand.reentry_speed_km_s);
        read_f_scaled(*dp, "reentry_alt_m", 1e-3, cand.reentry_alt_km);
        read_b(*dp, "jet_afterburner", cand.jet_afterburner);
        read_b(*dp, "jet_ramjet", cand.jet_ramjet);
        read_b(*dp, "rocket_saturn_v_preset", cand.rocket_saturn_v_preset);
        read_b(*dp, "afc_enabled", cand.afc_enabled);
        read_i(*dp, "afc_slots", cand.afc_slots);
        read_f(*dp, "afc_bleed_pct", cand.afc_bleed_pct);
        read_b(*dp, "afc_backup_flaps_locked", cand.afc_backup_flaps_locked);
        read_i(*dp, "inventor_preset_idx", cand.inventor_preset_idx);
        read_i(*dp, "human_scale_mode", cand.human_scale_mode);
        read_f(*dp, "brs_canopy_area_m2", cand.brs_canopy_area_m2);
        read_f(*dp, "brs_deploy_alt_m", cand.brs_deploy_alt_m);
        read_f(*dp, "seat_stroke_m", cand.seat_stroke_m);
        read_f(*dp, "flap_freq_hz", cand.flap_freq_hz);
        read_f_rad2deg(*dp, "stroke_amp_rad", cand.stroke_amp_deg);
        read_f(*dp, "morph_tuck_pct", cand.morph_tuck_pct);
        read_f(*dp, "wing_asymmetry_diff", cand.wing_asymmetry_diff);
        read_f(*dp, "tail_spread_pct", cand.tail_spread_pct);
        read_f_rad2deg(*dp, "tail_tilt_rad", cand.tail_tilt_deg);
        if (const auto *smid = dp->find("structural_material_id"); smid && smid->is_string() && !smid->get_string().empty()) {
            cand.structural_material_id = smid->get_string();
            lab::StructuralMaterialSpec ms{};
            if (lab::lookup_structural_material(cand.structural_material_id, ms)) {
                cand.structural_youngs_modulus_pa = ms.youngs_modulus_pa;
                cand.structural_yield_mpa = ms.yield_strength_pa * 1e-6;
            }
        }
        if (const auto *sy = dp->find("structural_youngs_modulus_pa")) {
            double v = 0.0;
            if (sy->try_double(v) && v > 0.0) cand.structural_youngs_modulus_pa = v;
        }
        if (const auto *syld = dp->find("structural_yield_mpa")) {
            double v = 0.0;
            if (syld->try_double(v) && v > 0.0) cand.structural_yield_mpa = v;
        }
    }

    if (const auto *ps = v2.find("part_studio")) {
        if (const auto *pn = ps->find("part_name"); pn && pn->is_string()) cand.active_part.part_name = pn->get_string();
        if (const auto *sk = ps->find("sketch_kind"); sk && sk->is_string()) cand.active_part.sketch_kind = sketch_kind_from_str(sk->get_string());
        read_f(*ps, "width_m", cand.active_part.width_m, true);
        read_f(*ps, "length_m", cand.active_part.length_m, true);
        read_f(*ps, "thickness_m", cand.active_part.thickness_m, true);
        read_f(*ps, "hole_radius_m", cand.active_part.hole_radius_m);
        read_b(*ps, "revolve_360", cand.active_part.revolve_360);
        read_i(*ps, "circular_pattern_count", cand.active_part.circular_pattern_count);
        if (const auto *mn = ps->find("material_name"); mn && mn->is_string()) cand.active_part.material_name = mn->get_string();
        read_f(*ps, "density_kg_m3", cand.active_part.density_kg_m3, true);
        if (const auto *src = ps->find("density_override_source"); src && src->is_string()) {
            cand.active_part.custom_density_override = true;
            cand.active_part.density_provenance = src->get_string();
        } else {
            lab::StructuralMaterialSpec material{};
            if (lab::lookup_structural_material(cand.structural_material_id, material)) {
                if (!ps->find("density_kg_m3")) cand.active_part.density_kg_m3 = static_cast<float>(material.density_kg_m3);
                // Preserve authored legacy numbers without inventing a catalog source.
                cand.active_part.density_provenance =
                    std::abs(cand.active_part.density_kg_m3 - material.density_kg_m3) < 1e-3
                    ? "material_catalog:" + material.id : "UNVERIFIED_ESTIMATE:legacy_part_density";
            } else {
                cand.active_part.density_provenance = "UNVERIFIED_ESTIMATE:unknown_material";
            }
        }
        read_b(*ps, "freeform_mode", cand.active_part.freeform_mode);
        read_i(*ps, "picked_face_id", cand.active_part.picked_face_id);
        read_b(*ps, "attach_custom_part", cand.attach_custom_part);
        if (const auto *fsk = ps->find("freeform_sketch")) {
            sketch_from_json(*fsk, cand.active_part.freeform_sketch);
            cand.active_part.active_workplane = cand.active_part.freeform_sketch.workplane;
            solve_sketch_constraints_cpp(cand.active_part.freeform_sketch);
        }
        if (const auto *awp = ps->find("active_workplane")) {
            if (const auto *k = awp->find("kind")) cand.active_part.active_workplane.preset = k->get_string("XY");
            if (const auto *pf = awp->find("picked_face_id")) pf->try_int(cand.active_part.active_workplane.picked_face_id);
            if (const auto *ft = awp->find("face_topo_id")) cand.active_part.active_workplane.face_topo_id = ft->get_string();
            auto read_wp_v3 = [](const lab::json::Value &o, const char *key, std::array<float, 3> &dst) {
                if (const auto *av = o.find(key); av && av->as_array() && av->as_array()->size() == 3) {
                    for (int i = 0; i < 3; ++i) (*av->as_array())[i].try_float(dst[i]);
                }
            };
            read_wp_v3(*awp, "origin_m", cand.active_part.active_workplane.origin_m);
            read_wp_v3(*awp, "normal", cand.active_part.active_workplane.normal);
            read_wp_v3(*awp, "u_axis", cand.active_part.active_workplane.u_axis);
            read_wp_v3(*awp, "v_axis", cand.active_part.active_workplane.v_axis);
        }
        if (const auto *fts = ps->find("freeform_features"); fts && fts->as_array()) {
            cand.active_part.freeform_features.clear();
            for (const auto &fo : *fts->as_array()) {
                FreeformCadFeature ft;
                ft.op = op_kind_from_str(fo.find("op") ? fo.find("op")->get_string("extrude_boss") : "extrude_boss");
                read_b(fo, "suppressed", ft.suppressed);
                read_b(fo, "symmetric", ft.symmetric);
                read_f(fo, "depth_m", ft.depth_m);
                read_f_rad2deg(fo, "angle_rad", ft.angle_deg);
                read_f(fo, "radius_m", ft.radius_m);
                read_f(fo, "loft_offset_m", ft.loft_offset_m);
                read_f(fo, "loft_scale", ft.loft_scale);
                read_f(fo, "k_factor", ft.k_factor);
                read_f(fo, "flange_length_m", ft.flange_length_m);
                if (const auto *pl = fo.find("plane"); pl && pl->is_string()) ft.mirror_plane = pl->get_string();
                read_i(fo, "count", ft.pattern_count);
                if (const auto *sm = fo.find("step_m"); sm && sm->as_array() && sm->as_array()->size() == 3) {
                    for (int i = 0; i < 3; ++i) (*sm->as_array())[i].try_float(ft.pattern_step_m[i]);
                }
                if (const auto *tids = fo.find("target_indices"); tids && tids->as_array()) {
                    for (const auto &ti : *tids->as_array()) {
                        int tv = 0;
                        if (ti.try_int(tv)) ft.target_indices.push_back(tv);
                    }
                }
                if (const auto *fsk = fo.find("sketch")) {
                    sketch_from_json(*fsk, ft.sketch);
                }
                cand.active_part.freeform_features.push_back(std::move(ft));
            }
        }
    }

    if (const auto *assem = v2.find("assembly")) {
        std::map<std::string, const lab::json::Value *> defs_map;
        if (const auto *defs = assem->find("part_definitions"); defs && defs->as_array()) {
            for (const auto &d : *defs->as_array()) {
                if (const auto *did = d.find("part_def_id")) defs_map[did->get_string()] = &d;
            }
        }
        if (const auto *insts = assem->find("instances"); insts && insts->as_array()) {
            cand.inserted_parts.clear();
            for (const auto &inst : *insts->as_array()) {
                InsertedLibraryPart ip;
                ip.instance_id = inst.find("instance_id") ? inst.find("instance_id")->get_string("lib_1") : "lib_1";
                const std::string pdid = inst.find("part_def_id") ? inst.find("part_def_id")->get_string() : "";
                ip.part_def_id = pdid;
                if (const auto *pv = inst.find("parent_instance_id"); pv && pv->is_string()) {
                    ip.parent_instance_id = pv->get_string();
                }
                ip.name = inst.find("name") ? inst.find("name")->get_string("Standard Part") : "Standard Part";
                ip.attached_body_id = inst.find("attached_body_id") ? inst.find("attached_body_id")->get_string("chassis") : "chassis";
                if (const auto *pm = inst.find("position_m"); pm && pm->as_array() && pm->as_array()->size() == 3) {
                    for (int i = 0; i < 3; ++i) (*pm->as_array())[i].try_float(ip.pos_m[i]);
                }
                if (const auto *qm = inst.find("orientation_wxyz"); qm && qm->as_array() && qm->as_array()->size() == 4) {
                    std::array<double, 4> q{1, 0, 0, 0};
                    for (int i = 0; i < 4; ++i) (*qm->as_array())[i].try_double(q[i]);
                    ip.orientation_wxyz = q;
                    ip.has_orientation_quat = true;
                    const auto eul = lab::quat_wxyz_to_euler_deg(q);
                    ip.rot_deg = {static_cast<float>(eul[0]), static_cast<float>(eul[1]), static_cast<float>(eul[2])};
                }
                if (const auto it = defs_map.find(pdid); it != defs_map.end()) {
                    const auto &d = *it->second;
                    ip.catalog_id = d.find("catalog_id") ? d.find("catalog_id")->get_string(pdid) : pdid;
                    ip.category = d.find("category") ? d.find("category")->get_string("Motors") : "Motors";
                    ip.shape = shape_kind_from_str(d.find("shape") ? d.find("shape")->get_string("motor_can") : "motor_can");
                    if (const auto *mv = d.find("mass_kg")) mv->try_double(ip.mass_kg);
                    read_f_scaled(d, "od_m", 1e3, ip.od_mm);
                    read_f_scaled(d, "id_m", 1e3, ip.id_mm);
                    read_f_scaled(d, "length_m", 1e3, ip.length_mm);
                    read_f_scaled(d, "width_m", 1e3, ip.width_mm);
                    read_f_scaled(d, "height_m", 1e3, ip.height_mm);
                    read_i(d, "blades", ip.blades);
                    read_f_rad2deg(d, "pitch_rad", ip.pitch_deg);
                    ip.provenance = d.find("provenance") ? d.find("provenance")->get_string("UNVERIFIED_ESTIMATE") : "UNVERIFIED_ESTIMATE";
                }
                cand.inserted_parts.push_back(std::move(ip));
            }
        }
        if (const auto *ba = assem->find("bodies"); ba && ba->as_array()) {
            cand.mate_bodies.clear();
            for (const auto &bo : *ba->as_array()) {
                lab::RigidBodyNode bn;
                bn.id = bo.find("id") ? bo.find("id")->get_string("chassis") : "chassis";
                bn.name = bo.find("name") ? bo.find("name")->get_string(bn.id) : bn.id;
                if (const auto *mv = bo.find("mass_kg")) mv->try_double(bn.mass_kg);
                if (const auto *he = bo.find("half_extents_m"); he && he->as_array() && he->as_array()->size() == 3) {
                    for (int i = 0; i < 3; ++i) (*he->as_array())[i].try_double(bn.half_extents_m[i]);
                }
                bn.grounded = bo.find("grounded") ? bo.find("grounded")->get_bool(false) : false;
                bn.collision_enabled = bo.find("collision_enabled") ? bo.find("collision_enabled")->get_bool(true) : true;
                if (const auto *sa = bo.find("subassembly_id")) bn.subassembly_id = sa->get_string("root");
                if (const auto *pbid = bo.find("parent_body_id"); pbid && pbid->is_string()) bn.parent_body_id = pbid->get_string();
                if (const auto *lq = bo.find("local_quat_wxyz"); lq && lq->as_array() && lq->as_array()->size() == 4) {
                    for (int i = 0; i < 4; ++i) (*lq->as_array())[i].try_double(bn.local_quat_wxyz[i]);
                }
                cand.mate_bodies.push_back(std::move(bn));
            }
        }
        if (const auto *ma = assem->find("mechanical_mates"); ma && ma->as_array()) {
            cand.mechanical_mates.clear();
            for (const auto &mo : *ma->as_array()) {
                lab::MechanicalMateSpec m;
                m.id = mo.find("id") ? mo.find("id")->get_string("mate_1") : "mate_1";
                m.kind = mate_kind_from_str(mo.find("kind") ? mo.find("kind")->get_string("revolute") : "revolute");
                m.parent_body = mo.find("parent_body") ? mo.find("parent_body")->get_string("chassis") : "chassis";
                m.child_body = mo.find("child_body") ? mo.find("child_body")->get_string("chassis") : "chassis";
                auto read_v3d = [](const lab::json::Value &o, const char *k, std::array<double, 3> &dst) {
                    if (const auto *av = o.find(k); av && av->as_array() && av->as_array()->size() == 3) {
                        for (int i = 0; i < 3; ++i) (*av->as_array())[i].try_double(dst[i]);
                    }
                };
                read_v3d(mo, "anchor_parent_m", m.anchor_parent_m);
                read_v3d(mo, "anchor_child_m", m.anchor_child_m);
                read_v3d(mo, "axis_local", m.axis_local);
                if (const auto *v = mo.find("drive_value")) v->try_double(m.drive_value);
                if (const auto *v = mo.find("secondary_value")) v->try_double(m.secondary_value);
                if (const auto *v = mo.find("limit_min")) v->try_double(m.limit_min);
                if (const auto *v = mo.find("limit_max")) v->try_double(m.limit_max);
                m.enforce_limits = mo.find("enforce_limits") ? mo.find("enforce_limits")->get_bool(true) : true;
                if (const auto *v = mo.find("gear_ratio")) v->try_double(m.gear_ratio);
                if (const auto *v = mo.find("pitch_radius_m")) v->try_double(m.pitch_radius_m);
                if (const auto *v = mo.find("coupled_mate_id")) m.coupled_mate_id = v->get_string();
                if (const auto *v = mo.find("load_capacity_n")) v->try_double(m.load_capacity_n);
                m.suppressed = mo.find("suppressed") ? mo.find("suppressed")->get_bool(false) : false;
                cand.mechanical_mates.push_back(std::move(m));
            }
        }
    }

    if (const auto *cl = v2.find("composite_layup")) {
        if (const auto *pa = cl->find("plies"); pa && pa->as_array() && !pa->as_array()->empty()) {
            cand.composite_plies.clear();
            for (const auto &po : *pa->as_array()) {
                lab::CompositePlySpec pl;
                pl.material = po.find("material") ? po.find("material")->get_string("T700_EPOXY_UD") : "T700_EPOXY_UD";
                if (const auto *ar = po.find("angle_rad")) {
                    double d = 0.0;
                    if (!ar->try_double(d)) valid = false;
                    pl.angle_deg = d * kRad2DegDoc;
                }
                if (const auto *tm = po.find("thickness_m")) {
                    double d = 0.00015;
                    if (!tm->try_double(d) || d <= 0.0) valid = false;
                    pl.thickness_mm = d * 1e3;
                }
                cand.composite_plies.push_back(std::move(pl));
            }
        }
    }

    if (const auto *bcs = v2.find("boundary_conditions")) {
        read_i(*bcs, "conformal_mesh_tier", cand.conformal_mesh_tier);
        auto read_id_arr = [&](const char *k, std::vector<int> &dst) {
            if (const auto *av = bcs->find(k); av && av->as_array()) {
                dst.clear();
                for (const auto &iv : *av->as_array()) {
                    int id = -1;
                    if (!iv.try_int(id) || id < 0) {
                        valid = false;
                        return;
                    }
                    dst.push_back(id);
                }
            }
        };
        read_id_arr("fea_fixed_face_ids", cand.fea_fixed_face_ids);
        read_id_arr("fea_loaded_face_ids", cand.fea_loaded_face_ids);
        read_id_arr("cfd_inlet_face_ids", cand.cfd_inlet_face_ids);
        read_id_arr("cfd_outlet_face_ids", cand.cfd_outlet_face_ids);
    }

    if (const auto *scfg = v2.find("solver_config")) {
        read_i(*scfg, "viscous_cfd_closure", cand.viscous_cfd_closure);
        read_i(*scfg, "viscous_cfd_res", cand.viscous_cfd_res);
        read_i(*scfg, "viscous_cfd_max_iters", cand.viscous_cfd_max_iters);
        read_f(*scfg, "viscous_cfd_cont_tol", cand.viscous_cfd_cont_tol, true);
        read_f(*scfg, "viscous_cfd_mom_tol", cand.viscous_cfd_mom_tol, true);
        read_f(*scfg, "wall_heat_flux_w_m2", cand.wall_heat_flux_w_m2);
        read_f(*scfg, "cfd_turbulence_intensity_pct", cand.cfd_turbulence_intensity_pct);
        read_f_scaled(*scfg, "cfd_wall_roughness_m", 1e3, cand.cfd_wall_roughness_mm);
        read_f(*scfg, "cfd_outlet_gauge_pa", cand.cfd_outlet_gauge_pa);
        read_b(*scfg, "cfd_include_rotors", cand.cfd_include_rotors);
        read_i(*scfg, "nonlinear_fea_mode", cand.nonlinear_fea_mode);
        read_f(*scfg, "fea_load_factor_g", cand.fea_load_factor_g);
        read_f(*scfg, "bird_velocity_m_s", cand.bird_velocity_m_s);
        read_f(*scfg, "bird_mass_kg", cand.bird_mass_kg);
    }

    if (const auto *cg = v2.find("control_graph")) {
        read_i(*cg, "output_node_id", cand.ctrl_output_node_id);
        if (const auto *na = cg->find("nodes"); na && na->as_array() && !na->as_array()->empty()) {
            cand.ctrl_nodes.clear();
            for (const auto &no : *na->as_array()) {
                VisualCtrlNodeState n;
                read_i(no, "id", n.id);
                if (const auto *bi = no.find("block_id")) n.block_id = bi->get_string("node");
                if (const auto *ki = no.find("kind")) n.kind = ki->get_string("gain");
                read_f(no, "x", n.x);
                read_f(no, "y", n.y);
                if (const auto *v = no.find("p0")) v->try_double(n.p0);
                if (const auto *v = no.find("p1")) v->try_double(n.p1);
                if (const auto *v = no.find("p2")) v->try_double(n.p2);
                read_i(no, "in0", n.in0);
                read_i(no, "in1", n.in1);
                read_i(no, "in2", n.in2);
                read_i(no, "in3", n.in3);
                cand.ctrl_nodes.push_back(std::move(n));
            }
        }
    }

    if (const auto *geom = v2.find("geometry")) {
        if (const auto *assets = geom->find("assets"); assets && assets->as_array()) {
            for (const auto &ao : *assets->as_array()) {
                lab::GeometryAssetSpec gs;
                gs.id = ao.find("id") ? ao.find("id")->get_string() : "";
                gs.path = ao.find("path") ? ao.find("path")->get_string() : "";
                gs.sha256 = ao.find("sha256") ? ao.find("sha256")->get_string() : "";
                gs.role = ao.find("role") ? ao.find("role")->get_string("exact_geometry") : "exact_geometry";
                cm.geometry_assets.push_back(std::move(gs));
            }
        }
        if (const auto *lp = geom->find("legacy_parts"); lp && lp->is_array()) cm.legacy_parts = *lp;
        if (const auto *lr = geom->find("legacy_rotors"); lr && lr->is_array()) cm.legacy_rotors = *lr;
    }

    if (const auto *exp = v2.find("experiment")) {
        if (const auto *s = exp->find("scenario")) cm.experiment_scenario = s->get_string("hover-ideal");
        if (const auto *b = exp->find("backend_id")) cm.experiment_backend_id = b->get_string("lab_core");
        if (const auto *sd = exp->find("seed")) sd->try_int(cm.experiment_seed);
        if (const auto *ep = exp->find("parameters"); ep && ep->is_object()) cm.experiment_parameters = *ep;
    }

    if (const auto *evs = v2.find("evidence_records"); evs && evs->as_array()) {
        for (const auto &eo : *evs->as_array()) {
            lab::DocumentEvidenceRecord er;
            er.evidence_id = eo.find("evidence_id") ? eo.find("evidence_id")->get_string() : "";
            er.status = eo.find("status") ? eo.find("status")->get_string("STALE") : "STALE";
            er.qualification_state = eo.find("qualification_state") ? eo.find("qualification_state")->get_string("DEVELOPMENT") : "DEVELOPMENT";
            er.solver_id = eo.find("solver_id") ? eo.find("solver_id")->get_string("lab_core") : "lab_core";
            if (const auto *dr = eo.find("document_revision")) dr->try_int(er.document_revision);
            er.revision_id = eo.find("revision_id") ? eo.find("revision_id")->get_string() : "";
            er.engineering_input_sha256 = eo.find("engineering_input_sha256") ? eo.find("engineering_input_sha256")->get_string() : "";
            er.summary = eo.find("summary") ? eo.find("summary")->get_string() : "";
            if (const auto *mt = eo.find("metrics"); mt && mt->is_object()) er.metrics = *mt;
            if (const auto *ar = eo.find("artifacts"); ar && ar->as_array()) {
                for (const auto &a : *ar->as_array()) {
                    if (a.is_string()) er.artifacts.push_back(a.get_string());
                }
            }
            cm.evidence_records.push_back(std::move(er));
        }
    }

    if (const auto *prefs = v2.find("presentation_preferences")) {
        if (const auto *us = prefs->find("unit_system"); us && us->is_string()) {
            cand.unit_system = (us->get_string() == "AviationImperial") ? DisplayUnitSystem::AviationImperial : DisplayUnitSystem::MetricSI;
        }
        if (const auto *np = prefs->find("nav_preset"); np && np->is_string()) {
            const std::string nps = np->get_string();
            if (nps == "Fusion360") cand.nav_preset = CadNavPreset::Fusion360;
            else if (nps == "SolidWorks") cand.nav_preset = CadNavPreset::SolidWorks;
            else if (nps == "Blender") cand.nav_preset = CadNavPreset::Blender;
            else if (nps == "SiemensNX") cand.nav_preset = CadNavPreset::SiemensNX;
            else cand.nav_preset = CadNavPreset::Standard;
        }
        int sm = 0, vl = 0;
        if (shading_mode && prefs->find("shading_mode") && prefs->find("shading_mode")->try_int(sm)) {
            *shading_mode = static_cast<ShadingMode>(std::clamp(sm, 0, 8));
        }
        if (viewport_layout && prefs->find("viewport_layout") && prefs->find("viewport_layout")->try_int(vl)) {
            *viewport_layout = static_cast<ViewportLayout>(std::clamp(vl, 0, 1));
        }
        if (camera) {
            read_f_rad2deg(*prefs, "camera_yaw_rad", camera->yaw_deg);
            read_f_rad2deg(*prefs, "camera_pitch_rad", camera->pitch_deg);
            read_f(*prefs, "camera_distance_m", camera->distance_m);
            if (const auto *ct = prefs->find("camera_target_m"); ct && ct->as_array() && ct->as_array()->size() == 3) {
                for (int i = 0; i < 3; ++i) (*ct->as_array())[i].try_float(camera->target_m[i]);
            }
        }
        if (section_cut) {
            if (const auto *sc = prefs->find("section_cut")) {
                read_b(*sc, "enabled", section_cut->enabled);
                int ax = 1;
                if (sc->find("axis") && sc->find("axis")->try_int(ax)) {
                    section_cut->axis = static_cast<SectionCutAxis>(std::clamp(ax, 0, 2));
                }
                read_f(*sc, "offset_m", section_cut->offset_m);
                read_b(*sc, "flip", section_cut->flip);
            }
        }
        read_f(*prefs, "explode_factor", cand.explode_factor);
        read_f(*prefs, "spin_phase_rad", cand.spin_phase_rad);
        read_b(*prefs, "show_rc_hud", cand.show_rc_hud);
        read_b(*prefs, "use_usb_joystick", cand.use_usb_joystick);
        read_b(*prefs, "show_streamlines", cand.show_streamlines);
        read_b(*prefs, "show_engineering_suites", cand.show_engineering_suites);
        read_i(*prefs, "suites_active_tab", cand.suites_active_tab);
        read_b(*prefs, "show_pfd_hud", cand.show_pfd_hud);
        read_b(*prefs, "show_cfd_isosurface", cand.show_cfd_isosurface);
        read_b(*prefs, "show_class_a_gordon", cand.show_class_a_gordon);
        read_b(*prefs, "show_mate_gizmos", cand.show_mate_gizmos);
        read_b(*prefs, "animate_mates", cand.animate_mates);
        read_b(*prefs, "animate_flapping", cand.animate_flapping);
        read_b(*prefs, "open_unified_workflow", cand.open_unified_workflow);
        read_b(*prefs, "open_node_editor", cand.open_node_editor);
        read_b(*prefs, "open_drawing_sheet", cand.open_drawing_sheet);
        read_b(*prefs, "open_variables_window", cand.open_variables_window);
        read_b(*prefs, "open_python_console", cand.open_python_console);
        read_b(*prefs, "open_tutorial_gallery", cand.open_tutorial_gallery);
        read_b(*prefs, "open_polar_convergence", cand.open_polar_convergence);
        read_b(*prefs, "open_peer_sharing", cand.open_peer_sharing);
        if (const auto *pu = prefs->find("pdm_user"); pu && pu->is_string()) cand.pdm_user = pu->get_string();
        if (const auto *psl = prefs->find("pdm_status_line"); psl && psl->is_string()) cand.pdm_status_line = psl->get_string();
        read_i(*prefs, "pick_face_action", cand.pick_face_action);
        if (cand.pick_face_action < 0 || cand.pick_face_action > 2) cand.pick_face_action = 0;
        if (const auto *appearance = prefs->find("custom_part_appearance"); appearance && !appearance->is_null()) {
            auto &finish = cand.custom_part_appearance;
            const auto *preset = appearance->find("preset_id");
            const auto *color = appearance->find("base_color_srgb");
            const auto *rgb = color ? color->as_array() : nullptr;
            auto channel = [](const lab::json::Value *value, float &out) {
                return value && value->try_float(out) && out >= 0.0f && out <= 1.0f;
            };
            if (!preset || !preset->is_string() || !rgb || rgb->size() != 3 ||
                !channel(&(*rgb)[0], finish.base_color[0]) ||
                !channel(&(*rgb)[1], finish.base_color[1]) ||
                !channel(&(*rgb)[2], finish.base_color[2]) ||
                !channel(appearance->find("metalness"), finish.metalness) ||
                !channel(appearance->find("roughness"), finish.roughness) ||
                !channel(appearance->find("f0"), finish.f0) ||
                !channel(appearance->find("opacity"), finish.opacity)) {
                if (error_out) *error_out = "Invalid custom part appearance";
                return false;
            }
            finish.preset_id = preset->get_string();
        }
    }

    if (!valid || cand.rotor_count < 1 || cand.rotor_count > 32 || cand.battery_cells_s < 1 || cand.payload_mass_kg < 0.0f) {
        if (error_out) *error_out = "Semantic or physical range validation failed";
        return false;
    }

    cm.engineering_input_sha256 = lab::compute_v2_engineering_input_sha256(v2);
    cm.source_asset_root = asset_root.empty() ? std::string{} : asset_root.string();
    cm.has_authoritative_doc = true;
    cm.authoritative_doc = std::move(v2);
    cm.baseline_owned_state = capture_owned_runtime_snapshot(
        cand, cm, camera, section_cut,
        shading_mode ? *shading_mode : ShadingMode::ShadedEdges,
        viewport_layout ? *viewport_layout : ViewportLayout::Single3D);
    params = std::move(cand);
    meta = std::move(cm);
    return true;
}

bool WorkerIPC::load_project_payload_json(const std::string &json_text, AircraftDesignParams &params) {
    DocumentIdentityMeta unused_meta;
    return load_document_v2_json(json_text, params, unused_meta);
}

static std::string worker_result_summary(const std::string &cmd, const std::filesystem::path &file) {
    if (cmd != "compare-source" && cmd != "adverse-weather" && cmd != "hil-probe" && cmd != "multiphysics-audit" &&
        cmd != "vtol-transition" && cmd != "autorotation-sim" && cmd != "viscous-3d-cfd" &&
        cmd != "run-python-session") return {};
    std::error_code ec;
    const auto size = std::filesystem::file_size(file, ec);
    if (ec || size > 8 * 1024 * 1024) return {};
    std::ifstream input(lab::to_fs_path(file), std::ios::binary);
    std::string text(static_cast<std::size_t>(size), '\0');
    if (!input.read(text.data(), static_cast<std::streamsize>(size))) return {};
    const auto result = lab::json::parse(text);
    if (cmd == "run-python-session") {
        const auto *out = result ? result->find("stdout") : nullptr;
        if (!out || !out->is_string()) return {};
        const auto output = out->get_string();
        const auto last = output.find_last_not_of("\r\n");
        if (last == std::string::npos) return "Python finished without output";
        // Keep the status panel bounded and never split a UTF-8 character.
        auto end = std::min({last + 1, output.find_first_of("\r\n\0", 0, 3), std::size_t{160}});
        while (end && end < output.size() && (output[end] & 0xc0) == 0x80) --end;
        return "Python output: " + output.substr(0, end) + (end <= last ? " ... (see job_out.json)" : "");
    }
    if (cmd == "viscous-3d-cfd") {
        const auto *check = result ? result->find("tm4074_naca0012_check") : nullptr;
        const auto *available = check ? check->find("available") : nullptr;
        if (!available || !available->get_bool()) {
            const auto *reason = check ? check->find("reason") : nullptr;
            return std::string("NASA TM-4074 INCONCLUSIVE. ") +
                (reason && reason->is_string() ? reason->get_string() : "No reference comparison");
        }
        const auto *angle = check->find("ref_alpha_deg");
        const auto *measured = check->find("ref_cl_2d");
        const auto *model = check->find("model_cl_2d");
        const auto *delta = check->find("delta_cl_2d");
        double alpha, ref_cl, model_cl, delta_cl;
        if (!angle || !angle->try_double(alpha) || !measured || !measured->try_double(ref_cl) ||
            !model || !model->try_double(model_cl) || !delta || !delta->try_double(delta_cl))
            return "NASA TM-4074 INCONCLUSIVE. Missing angle or lift coefficient.";
        std::ostringstream out;
        out << "NASA TM-4074 NACA 0012 (DEVELOPMENT)\n" << std::fixed << std::setprecision(2)
            << alpha << " deg, 80-grit CL " << std::setprecision(4) << ref_cl
            << ", model " << model_cl << ", delta " << delta_cl;
        return out.str();
    }
    if (cmd == "hil-probe") {
        const auto *codec = result ? result->find("mavlink_loopback_ok") : nullptr;
        const auto *ports = result ? result->find("serial_ports_detected") : nullptr;
        if (!codec || !codec->is_bool() || !ports || !ports->is_array())
            return "HIL software probe INCONCLUSIVE (missing codec or port list)";
        std::string line = codec->get_bool() ? "MAVLink codec loopback passed." : "MAVLink codec loopback FAILED.";
        line += " No hardware link verified. Serial ports";
        if (ports->as_array()->empty()) line += " none detected";
        for (const auto &entry : *ports->as_array()) {
            if (const auto *port = entry.find("port"); port && port->is_string())
                line += " " + port->get_string();
        }
        return line;
    }
    if (cmd == "multiphysics-audit") {
        std::string line = "Multiphysics screening (UNVALIDATED, estimated parameters)";
        for (const char *key : {"aeroacoustics", "helicopter_highspeed", "cavitation", "rf_rcs"}) {
            const auto *screen = result ? result->find(key) : nullptr;
            const auto *verdict = screen ? screen->find("verdict") : nullptr;
            line += std::string("\n") + key + " " +
                (verdict && verdict->is_string() ? verdict->get_string() : "INCONCLUSIVE");
        }
        return line;
    }
    if (cmd != "compare-source") {
        const bool weather = cmd == "adverse-weather";
        const auto *screen = result ? (weather ? result->find("icing") : &*result) : nullptr;
        const auto *verdict = screen ? screen->find("verdict") : nullptr;
        if (!verdict || !verdict->is_string()) return cmd + " INCONCLUSIVE (missing verdict)";
        std::string line = weather ? "Rain screening complete. Icing " : cmd + " ";
        line += verdict->get_string() + " (UNVALIDATED)";
        if (const auto *reason = screen->find("abort_reason"); reason && reason->is_string())
            line += " " + reason->get_string();
        if (const auto *missing = screen->find("missing_inputs"); missing && missing->is_array()) {
            line += " Missing";
            for (const auto &key : *missing->as_array()) line += " " + key.get_string();
        }
        return line;
    }
    const auto *twin = result ? result->find("dual_digital_twin") : nullptr;
    const auto *score = twin ? twin->find("physical_evidence_match_pct") : nullptr;
    const auto *aligned = result ? result->find("measured_aligned") : nullptr;
    double pct = 0;
    if (!aligned || !aligned->get_bool() || !score || !score->try_double(pct) || pct < 0 || pct > 100) return {};
    std::ostringstream out;
    out << "DEVELOPMENT comparison for recorded revision " << std::fixed << std::setprecision(2) << pct << "% match";
    return out.str();
}

bool WorkerIPC::launch_python_command(
    const std::string &cmd,
    const std::string &input_json,
    const std::string &note,
    const WorkerJobContext *ctx) {
    if (shutting_down_.load()) {
        return false;
    }
    const std::string job_id = lab::generate_uuid_v4();
    WorkerJobContext eff_ctx = ctx ? *ctx : WorkerJobContext{};
    {
        std::lock_guard lock(mu_);
        if (eff_ctx.project_id.empty()) eff_ctx.project_id = active_project_id_;
        if (eff_ctx.revision_id.empty()) eff_ctx.revision_id = active_revision_id_;
        if (!ctx || eff_ctx.document_revision <= 0) eff_ctx.document_revision = active_doc_revision_;
    }
    if (eff_ctx.input_sha256.empty() && !input_json.empty()) {
        eff_ctx.input_sha256 = lab::sha256_hex_str(input_json);
    }
    const int budget_timeout_ms = (eff_ctx.timeout_ms == 0)
        ? 0
        : (eff_ctx.timeout_ms > 0 ? eff_ctx.timeout_ms : command_default_timeout_ms(cmd));

    if (no_python_mode_.load()) {
        std::lock_guard lock(mu_);
        status_.running = false;
        status_.last_ok = false;
        status_.skipped_no_python = true;
        status_.result_superseded = false;
        status_.lifecycle_state = WorkerLifecycleState::ResourceAdmissionRefused;
        status_.session_id = session_id_;
        status_.job_id = job_id;
        status_.project_id = eff_ctx.project_id;
        status_.revision_id = eff_ctx.revision_id;
        status_.document_revision = eff_ctx.document_revision;
        status_.input_sha256 = eff_ctx.input_sha256;
        status_.elapsed_ms = 0.0;
        status_.timeout_ms = budget_timeout_ms;
        status_.active_command = cmd;
        status_.failure_reason = "no_python_mode_active";
        status_.summary_line = "No-Python Mode (--no-python): Python worker '" + cmd + "' NOT executed (skipped).";
        status_.log_lines.push_back(status_.summary_line);
        return false;
    }
    if (cmd.empty() || budget_timeout_ms <= 0) {
        std::lock_guard lock(mu_);
        status_.running = false;
        status_.last_ok = false;
        status_.skipped_no_python = false;
        status_.lifecycle_state = WorkerLifecycleState::ResourceAdmissionRefused;
        status_.job_id = job_id;
        status_.failure_reason = cmd.empty() ? "empty_command" : "invalid_nonpositive_timeout";
        status_.summary_line = "Worker refused: " + status_.failure_reason;
        status_.log_lines.push_back(status_.summary_line);
        return false;
    }

    // Check writable scratch & disk headroom (>= 8 MiB)
    {
        std::error_code sec;
        lab::create_directories_long_safe(tmp_dir_, sec);
        const auto sp = std::filesystem::space(tmp_dir_, sec);
        if (sec || sp.available < 8ULL * 1024ULL * 1024ULL) {
            std::lock_guard lock(mu_);
            status_.running = false;
            status_.last_ok = false;
            status_.skipped_no_python = false;
            status_.lifecycle_state = WorkerLifecycleState::ResourceAdmissionRefused;
            status_.job_id = job_id;
            status_.failure_reason = sec ? ("unwritable_cache_dir: " + sec.message()) : "insufficient_disk_space_under_8MiB";
            status_.summary_line = "Worker admission refused: " + status_.failure_reason;
            status_.log_lines.push_back(status_.summary_line);
            return false;
        }
    }

    {
        std::lock_guard lock(mu_);
        if (busy_.load() || shutting_down_.load()) return false;
        cancel_requested_.store(false);
        busy_.store(true);
        // A new writer will reuse the channel's on-disk payload.
        if (cmd == "embedded-cfd-fea") pending_cfd_fea_.store(false);
        if (cmd == "freeform-cad") pending_occt_mesh_.store(false);
        status_.running = true;
        status_.last_ok = false;
        status_.skipped_no_python = false;
        status_.result_superseded = false;
        status_.lifecycle_state = WorkerLifecycleState::Queued;
        status_.session_id = session_id_;
        status_.job_id = job_id;
        status_.project_id = eff_ctx.project_id;
        status_.revision_id = eff_ctx.revision_id;
        status_.document_revision = eff_ctx.document_revision;
        status_.input_sha256 = eff_ctx.input_sha256;
        status_.elapsed_ms = 0.0;
        status_.timeout_ms = budget_timeout_ms;
        status_.active_command = cmd;
        status_.python_runtime_source.clear();
        status_.process_tree_contained = false;
        status_.failure_reason.clear();
        status_.summary_line = "Queued local worker: " + cmd + "...";
        status_.log_lines.push_back("> python scripts/lab_project.py " + cmd + " [job=" + job_id.substr(0, 8) + "]");
    }

    if (worker_thread_.joinable()) worker_thread_.join();
    const std::uint64_t seq = ++job_seq_;
    worker_thread_ = std::thread([this, cmd, input_json, note, eff_ctx, job_id, budget_timeout_ms, seq]() {
        const auto t_start = std::chrono::steady_clock::now();
        {
            std::lock_guard lock(mu_);
            if (!cancel_requested_.load()) status_.lifecycle_state = WorkerLifecycleState::Starting;
        }
        std::error_code ec;
        const auto job_dir = tmp_dir_ / ("job_" + std::to_string(seq) + "_" + job_id.substr(0, 8));
        lab::create_directories_long_safe(job_dir, ec);
        lab::create_directories_long_safe(exports_dir_, ec);
        const auto in_file = job_dir / "job_in.json";
        const auto out_file = job_dir / "job_out.json";
        const auto err_file = job_dir / "job_err.json";
        const auto meta_file = job_dir / "job_meta.json";
        {
            std::ofstream ofs(lab::to_fs_path(in_file), std::ios::binary | std::ios::trunc);
            ofs << input_json;
        }
        {
            std::ofstream mfs(lab::to_fs_path(meta_file), std::ios::binary | std::ios::trunc);
            mfs << "{\n"
                << "  \"session_id\": \"" << json_escape(session_id_) << "\",\n"
                << "  \"job_id\": \"" << json_escape(job_id) << "\",\n"
                << "  \"project_id\": \"" << json_escape(eff_ctx.project_id) << "\",\n"
                << "  \"revision_id\": \"" << json_escape(eff_ctx.revision_id) << "\",\n"
                << "  \"document_revision\": " << eff_ctx.document_revision << ",\n"
                << "  \"command\": \"" << json_escape(cmd) << "\",\n"
                << "  \"input_sha256\": \"" << json_escape(eff_ctx.input_sha256) << "\",\n"
                << "  \"timeout_ms\": " << budget_timeout_ms << "\n"
                << "}\n";
        }

        const auto script_path = repo_root_ / "scripts" / "lab_project.py";
        int rc = -1;
        bool timed_out = false;
        bool cancelled = false;
        bool tree_contained = false;
        std::string runtime_source;
        std::string spawn_error;

#ifdef _WIN32
        const auto rt = resolve_python_executable_win(repo_root_);
        runtime_source = rt.source;
        if (rt.exe.empty()) {
            spawn_error = rt.error;
        } else if (!std::filesystem::exists(script_path, ec)) {
            spawn_error = "Worker entry script missing: " + script_path.string();
        } else {
            auto win_quote_w = [](const std::wstring &arg) -> std::wstring {
                std::wstring q = L"\"";
                for (wchar_t c : arg) {
                    if (c == L'"') q += L"\\\"";
                    else q.push_back(c);
                }
                q.push_back(L'"');
                return q;
            };
            std::wstring cmdline = win_quote_w(rt.exe.wstring()) + L" ";
            if (rt.bundled) cmdline += L"-s ";
            cmdline += win_quote_w(script_path.wstring()) + L" " + utf8_to_wide(cmd) + L" " +
                       win_quote_w(in_file.wstring()) + L" " + win_quote_w(out_file.wstring()) +
                       L" --error-output " + win_quote_w(err_file.wstring());
            if (!note.empty()) {
                cmdline += L" --note " + win_quote_w(utf8_to_wide(note));
            }
            HANDLE hJob = CreateJobObjectW(nullptr, nullptr);
            bool job_configured = false;
            if (hJob != nullptr) {
                JOBOBJECT_EXTENDED_LIMIT_INFORMATION jeli{};
                jeli.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
                job_configured = SetInformationJobObject(hJob, JobObjectExtendedLimitInformation, &jeli, sizeof(jeli)) != FALSE;
            }
            if (!job_configured) {
                if (hJob != nullptr) CloseHandle(hJob);
                spawn_error = "Win32 Job Object process-tree containment setup failed (win32_err=" +
                              std::to_string(GetLastError()) + ")";
            } else {
                STARTUPINFOW si{};
                PROCESS_INFORMATION pi{};
                si.cb = sizeof(si);
                const DWORD create_flags = CREATE_NO_WINDOW | CREATE_SUSPENDED;
                if (CreateProcessW(nullptr, cmdline.data(), nullptr, nullptr, FALSE, create_flags, nullptr,
                                   repo_root_.wstring().c_str(), &si, &pi)) {
                    if (!AssignProcessToJobObject(hJob, pi.hProcess)) {
                        const DWORD assign_err = GetLastError();
                        TerminateProcess(pi.hProcess, 1);
                        WaitForSingleObject(pi.hProcess, 1000);
                        CloseHandle(pi.hThread);
                        CloseHandle(pi.hProcess);
                        spawn_error = "Win32 AssignProcessToJobObject failed (win32_err=" +
                                      std::to_string(assign_err) + "); worker aborted rather than running uncontained";
                    } else {
                        tree_contained = true;
                        ResumeThread(pi.hThread);
                        {
                            std::lock_guard lock(mu_);
                            status_.python_runtime_source = runtime_source;
                            status_.process_tree_contained = true;
                            if (!cancel_requested_.load()) {
                                status_.lifecycle_state = WorkerLifecycleState::Running;
                                status_.summary_line = "Running local worker: " + cmd + "...";
                            }
                        }
                        DWORD wait_rc = WAIT_TIMEOUT;
                        for (int ms = 0; ms < budget_timeout_ms; ms += 50) {
                            if (cancel_requested_.load()) {
                                cancelled = true;
                                TerminateJobObject(hJob, 130);
                                TerminateProcess(pi.hProcess, 130);
                                WaitForSingleObject(pi.hProcess, 1500);
                                rc = 130;
                                break;
                            }
                            const DWORD slice = static_cast<DWORD>(std::min(50, budget_timeout_ms - ms));
                            wait_rc = WaitForSingleObject(pi.hProcess, slice);
                            if (wait_rc != WAIT_TIMEOUT) break;
                        }
                        if (!cancelled && wait_rc == WAIT_TIMEOUT) {
                            timed_out = true;
                            TerminateJobObject(hJob, 124);
                            TerminateProcess(pi.hProcess, 124);
                            WaitForSingleObject(pi.hProcess, 2000);
                            rc = 124;
                        } else if (!cancelled) {
                            DWORD exit_code = 1;
                            GetExitCodeProcess(pi.hProcess, &exit_code);
                            rc = static_cast<int>(exit_code);
                        }
                        CloseHandle(pi.hThread);
                        CloseHandle(pi.hProcess);
                    }
                } else {
                    spawn_error = "CreateProcessW failed (win32_err=" + std::to_string(GetLastError()) + ")";
                }
                CloseHandle(hJob);
            }
        }
#else
        const auto rt = resolve_python_executable_posix(repo_root_);
        runtime_source = rt.source;
        if (rt.exe.empty()) {
            spawn_error = rt.error;
        } else if (!std::filesystem::exists(script_path, ec)) {
            spawn_error = "Worker entry script missing: " + script_path.string();
        } else {
            std::vector<std::string> args = {rt.exe.string()};
            if (rt.bundled) args.emplace_back("-s");
            args.emplace_back(script_path.string());
            args.emplace_back(cmd);
            args.emplace_back(in_file.string());
            args.emplace_back(out_file.string());
            args.emplace_back("--error-output");
            args.emplace_back(err_file.string());
            if (!note.empty()) {
                args.emplace_back("--note");
                args.emplace_back(note);
            }
            std::vector<char *> argv_exec;
            argv_exec.reserve(args.size() + 1);
            for (auto &a : args) argv_exec.push_back(a.data());
            argv_exec.push_back(nullptr);

            const pid_t pid = fork();
            if (pid == 0) {
                setpgid(0, 0);
                if (chdir(repo_root_.string().c_str()) != 0) {
                    _exit(127);
                }
                execvp(argv_exec[0], argv_exec.data());
                _exit(127);
            } else if (pid > 0) {
                if (setpgid(pid, pid) == 0 || errno == EACCES || errno == ESRCH) {
                    tree_contained = true;
                }
                {
                    std::lock_guard lock(mu_);
                    status_.python_runtime_source = runtime_source;
                    status_.process_tree_contained = tree_contained;
                    if (!cancel_requested_.load()) {
                        status_.lifecycle_state = WorkerLifecycleState::Running;
                        status_.summary_line = "Running local worker: " + cmd + "...";
                    }
                }
                int status = 0;
                bool finished = false;
                bool leader_reaped = false;
                auto pgroup_alive = [&]() -> bool {
                    return (kill(-pid, 0) == 0) || (errno == EPERM);
                };
                auto terminate_tree_posix = [&]() {
                    kill(-pid, SIGTERM);
                    for (int g = 0; g < 1500; g += 50) {
                        if (!leader_reaped && waitpid(pid, &status, WNOHANG) > 0) {
                            leader_reaped = true;
                        }
                        if (leader_reaped && !pgroup_alive()) return;
                        std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    }
                    kill(-pid, SIGKILL);
                    if (!leader_reaped) {
                        waitpid(pid, &status, 0);
                        leader_reaped = true;
                    }
                    for (int g = 0; g < 500 && pgroup_alive(); g += 25) {
                        kill(-pid, SIGKILL);
                        std::this_thread::sleep_for(std::chrono::milliseconds(25));
                    }
                };
                for (int ms = 0; ms < budget_timeout_ms; ms += 50) {
                    if (cancel_requested_.load()) {
                        cancelled = true;
                        terminate_tree_posix();
                        rc = 130;
                        finished = true;
                        break;
                    }
                    const pid_t wr = waitpid(pid, &status, WNOHANG);
                    if (wr > 0) {
                        leader_reaped = true;
                        rc = WIFEXITED(status) ? WEXITSTATUS(status) : 1;
                        finished = true;
                        break;
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                }
                if (!finished && !cancelled) {
                    timed_out = true;
                    terminate_tree_posix();
                    rc = 124;
                }
            } else {
                spawn_error = "fork() failed (errno=" + std::to_string(errno) + ")";
            }
        }
#endif
        const double elapsed_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_start).count();
        const auto result_summary = rc == 0 ? worker_result_summary(cmd, out_file) : std::string{};
        std::string err_detail = spawn_error;
        if (err_detail.empty() && rc != 0 && std::filesystem::exists(err_file, ec)) {
            std::ifstream efs(lab::to_fs_path(err_file));
            std::string etxt((std::istreambuf_iterator<char>(efs)), std::istreambuf_iterator<char>());
            if (!etxt.empty()) {
                err_detail = etxt.substr(0, std::min<std::size_t>(etxt.size(), 240));
            }
        }

        std::lock_guard lock(mu_);
        status_.running = false;
        status_.elapsed_ms = elapsed_ms;
        status_.python_runtime_source = runtime_source;
        status_.process_tree_contained = tree_contained;
        const bool project_changed = !active_project_id_.empty() &&
            (active_project_id_ != eff_ctx.project_id || active_revision_id_ != eff_ctx.revision_id ||
             active_doc_revision_ != eff_ctx.document_revision);
        if (cmd == "freeform-cad") {
            occt_result_ctx_ = eff_ctx;
            occt_failure_.clear();
            occt_failed_feature_.clear();
        }
        cancelled = cancelled || cancel_requested_.load();
        auto publish_occt_failure = [&]() {
            const auto mesh_p = tmp_dir_ / "occt_mesh.json";
            occt_failure_ = status_.summary_line;
            // Only take diagnostics from a bounded, explicit failure response.
            // Never load geometry from disk after a worker error, even if cleanup fails.
            if (!cancelled && !timed_out && spawn_error.empty() &&
                std::filesystem::file_size(mesh_p, ec) <= 65536 && !ec) {
                std::ifstream input(lab::to_fs_path(mesh_p));
                const std::string text((std::istreambuf_iterator<char>(input)), {});
                if (auto doc = lab::json::parse(text); doc && doc->is_object() &&
                    doc->find("ok") && !doc->find("ok")->get_bool(true) &&
                    doc->find("status") && doc->find("status")->get_string() == "failed") {
                    if (auto reason = doc->find("error"); reason && !reason->get_string().empty())
                        occt_failure_ = reason->get_string().substr(0, 512);
                    if (auto feature = doc->find("failed_feature"))
                        occt_failed_feature_ = feature->get_string().substr(0, 128);
                }
            }
            std::filesystem::remove(mesh_p, ec);
            pending_occt_mesh_.store(!project_changed && !shutting_down_.load());
        };
        if (cancelled) {
            status_.last_ok = false;
            status_.lifecycle_state = WorkerLifecycleState::Cancelled;
            status_.failure_reason = "cancelled_by_user";
            status_.summary_line = "Worker cancelled cleanly on " + cmd;
            if (cmd == "freeform-cad") publish_occt_failure();
        } else if (timed_out) {
            status_.last_ok = false;
            status_.lifecycle_state = WorkerLifecycleState::TimedOut;
            status_.failure_reason = "timeout_" + std::to_string(budget_timeout_ms) + "ms";
            status_.summary_line = "Worker timed out (" + std::to_string(budget_timeout_ms) + " ms) on " + cmd;
            if (cmd == "freeform-cad") publish_occt_failure();
        } else if (!spawn_error.empty() || rc != 0) {
            status_.last_ok = false;
            status_.lifecycle_state = WorkerLifecycleState::Failed;
            status_.failure_reason = err_detail.empty() ? ("exit_code_" + std::to_string(rc)) : err_detail;
            status_.summary_line = !spawn_error.empty()
                ? ("Worker launch failed on " + cmd + ": " + spawn_error)
                : ("Worker exited (" + std::to_string(rc) + ") on " + cmd);
            if (cmd == "freeform-cad") publish_occt_failure();
        } else if (project_changed || shutting_down_.load()) {
            status_.last_ok = false;
            status_.result_superseded = true;
            status_.lifecycle_state = WorkerLifecycleState::ResultSuperseded;
            status_.failure_reason = shutting_down_.load() ? "shutdown_in_progress" :
                (active_project_id_ == eff_ctx.project_id ? "revision_changed_during_execution" : "project_switched_during_execution");
            status_.summary_line = "Discarded worker result for " + cmd + " (" + status_.failure_reason + ")";
        } else {
            status_.last_ok = true;
            status_.result_superseded = false;
            status_.lifecycle_state = WorkerLifecycleState::Completed;
            last_out_file_ = out_file;
            last_result_ctx_ = eff_ctx;
            last_result_cmd_ = cmd;
            last_result_job_id_ = job_id;
            status_.summary_line = "Worker finished: " + cmd + " -> " + job_dir.filename().string() + "/" + out_file.filename().string();
            if (!result_summary.empty()) status_.summary_line = result_summary + " (rev " + std::to_string(eff_ctx.document_revision) + ")";
            if (cmd == "freeform-cad") {
                pending_occt_mesh_.store(true);
            } else if (cmd == "embedded-cfd-fea") {
                cfd_result_ctx_ = eff_ctx;
                pending_cfd_fea_.store(true);
            }
            pending_result_.store(true);
        }
        status_.log_lines.push_back(status_.summary_line);
        busy_.store(false);
    });
    return true;
}

bool WorkerIPC::consume_pending_occt_mesh(FreeformBrepCache &cache) {
    std::string failure, feature;
    {
        std::lock_guard lock(mu_);
        if (!pending_occt_mesh_.exchange(false)) return false;
        if (!active_project_id_.empty() &&
            (occt_result_ctx_.project_id != active_project_id_ ||
             occt_result_ctx_.revision_id != active_revision_id_ ||
             occt_result_ctx_.document_revision != active_doc_revision_)) {
            status_.result_superseded = true;
            status_.lifecycle_state = WorkerLifecycleState::ResultSuperseded;
            return false;
        }
        failure = occt_failure_;
        feature = occt_failed_feature_;
    }
    load_occt_mesh_json(tmp_dir_ / "occt_mesh.json", cache, failure);
    if (!failure.empty()) cache.failed_feature_id = feature;
    return true;
}

bool WorkerIPC::consume_pending_cfd_fea(EmbeddedCfdFeaCache &cache) {
    WorkerJobContext ctx_snap;
    {
        std::lock_guard lock(mu_);
        if (!pending_cfd_fea_.exchange(false)) return false;
        if (!active_project_id_.empty() &&
            (cfd_result_ctx_.project_id != active_project_id_ ||
             cfd_result_ctx_.revision_id != active_revision_id_ ||
             cfd_result_ctx_.document_revision != active_doc_revision_)) {
            status_.result_superseded = true;
            status_.lifecycle_state = WorkerLifecycleState::ResultSuperseded;
            return false;
        }
        ctx_snap = cfd_result_ctx_;
    }
    if (!load_embedded_cfd_fea_json(tmp_dir_ / "cfd_fea_field.json", cache)) {
        return false;
    }
    if (!ctx_snap.project_id.empty()) cache.project_id = ctx_snap.project_id;
    if (!ctx_snap.input_sha256.empty()) cache.engineering_input_sha256 = ctx_snap.input_sha256;
    if (ctx_snap.document_revision > 0) cache.document_revision = ctx_snap.document_revision;
    return true;
}

bool WorkerIPC::poll_completed_results(LiveEvidenceSummary &summary) {
    if (!pending_result_.exchange(false)) {
        return false;
    }
    std::filesystem::path out_file;
    WorkerJobContext request;
    {
        std::lock_guard lock(mu_);
        // CAD, sweep and screening outputs are not flight telemetry.
        if (last_result_cmd_ != "6dof-fixed-wing" && last_result_cmd_ != "simulate") return false;
        request = last_result_ctx_;
        if ((!active_project_id_.empty() && request.project_id != active_project_id_) ||
            request.revision_id != active_revision_id_ || request.document_revision != active_doc_revision_) {
            status_.result_superseded = true;
            status_.lifecycle_state = WorkerLifecycleState::ResultSuperseded;
            return false;
        }
        out_file = last_out_file_;
    }
    std::ifstream ifs(lab::to_fs_path(out_file));
    const std::string text((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    if (load_flight_telemetry(text, request.input_sha256, summary)) return true;
    summary.clear_trajectory();
    summary.status_detail = "Flight result unavailable. Missing or inconsistent telemetry.";
    std::lock_guard lock(mu_);
    status_.last_ok = false;
    status_.lifecycle_state = WorkerLifecycleState::Failed;
    status_.failure_reason = "INVALID_TRAJECTORY_TELEMETRY";
    status_.summary_line = summary.status_detail;
    return false;
}

std::string WorkerIPC::compute_trajectory_result_digest_v4(const LiveEvidenceSummary &summary) {
    lab::json::Value payload{lab::json::Object{}};
    payload.set("digest_version", 4);
    payload.set("result_type", "flight_6dof_trajectory");
    payload.set("flight_dynamics_model", summary.flight_dynamics_model);
    payload.set("validation_status", summary.validation_status);
    payload.set("termination_or_detail", summary.status_detail);
    payload.set("has_trajectory", summary.has_trajectory);
    payload.set("duration_s", static_cast<double>(summary.duration_s));
    if (std::isfinite(summary.total_mass_kg)) payload.set("total_mass_kg", summary.total_mass_kg);
    if (std::isfinite(summary.thrust_to_weight)) payload.set("thrust_to_weight", summary.thrust_to_weight);
    if (std::isfinite(summary.max_altitude_m)) payload.set("max_altitude_m", summary.max_altitude_m);
    if (std::isfinite(summary.min_bus_voltage_v)) payload.set("min_bus_voltage_v", summary.min_bus_voltage_v);
    lab::json::Value units{lab::json::Object{}};
    units.set("traj_t_s", "s");
    units.set("traj_pos_m", "m");
    units.set("traj_quat_wxyz", "unit_hamilton_wxyz");
    units.set("total_mass_kg", "kg");
    units.set("max_altitude_m", "m");
    units.set("min_bus_voltage_v", "V");
    payload.set("field_units", std::move(units));
    lab::json::Array t_arr, pos_arr, q_arr;
    for (double t : summary.traj_t_s) {
        t_arr.push_back(std::isfinite(t) ? lab::json::Value(t) : lab::json::Value(nullptr));
    }
    for (const auto &p : summary.traj_pos_m) {
        lab::json::Array tri;
        for (double c : p) tri.push_back(std::isfinite(c) ? lab::json::Value(c) : lab::json::Value(nullptr));
        pos_arr.push_back(std::move(tri));
    }
    for (const auto &q : summary.traj_quat_wxyz) {
        lab::json::Array qt;
        for (double c : q) qt.push_back(std::isfinite(c) ? lab::json::Value(c) : lab::json::Value(nullptr));
        q_arr.push_back(std::move(qt));
    }
    payload.set("traj_t_s", std::move(t_arr));
    payload.set("traj_pos_m", std::move(pos_arr));
    payload.set("traj_quat_wxyz", std::move(q_arr));
    return lab::json::jcs_sha256_hex(payload);
}

#ifdef _WIN32
namespace {
HWND project_dialog_owner() {
    // Activation may point at another instance while switching windows.
    return ImGui::GetCurrentContext()
               ? static_cast<HWND>(ImGui::GetMainViewport()->PlatformHandleRaw)
               : nullptr;
}

std::wstring resolve_default_projects_dir_w() {
    std::filesystem::path dir;
    if (const char *up = std::getenv("USERPROFILE"); up && *up) {
        dir = std::filesystem::path(up) / "Documents" / "AerodynamicsLab" / "Projects";
        std::error_code ec;
        lab::create_directories_long_safe(dir, ec);
        if (ec || !std::filesystem::exists(dir, ec)) {
            dir.clear();
        }
    }
    if (dir.empty()) {
        dir = lab::resolve_writable_state_dir({}, "projects");
        std::error_code ec;
        lab::create_directories_long_safe(dir, ec);
    }
    const std::string utf8 = dir.string();
    const int wlen = MultiByteToWideChar(CP_UTF8, 0, utf8.c_str(), -1, nullptr, 0);
    if (wlen <= 0) return {};
    std::wstring out(static_cast<std::size_t>(wlen), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, utf8.c_str(), -1, out.data(), wlen);
    return out;
}
} // namespace
#endif

std::string native_open_file_dialog(const char *filter_desc, const char *ext) {
#ifdef _WIN32
    wchar_t file_buf[MAX_PATH] = L"";
    wchar_t filter_w[128] = L"All Files (*.*)\0*.*\0";
    (void)filter_desc;
    (void)ext;
    const std::wstring init_dir_w = resolve_default_projects_dir_w();
    OPENFILENAMEW ofn{};
    ofn.lStructSize = sizeof(ofn);
    ofn.hwndOwner = project_dialog_owner();
    ofn.lpstrFilter = filter_w;
    ofn.lpstrFile = file_buf;
    ofn.nMaxFile = MAX_PATH;
    ofn.lpstrInitialDir = init_dir_w.empty() ? nullptr : init_dir_w.c_str();
    ofn.Flags = OFN_PATHMUSTEXIST | OFN_FILEMUSTEXIST | OFN_NOCHANGEDIR;
    if (GetOpenFileNameW(&ofn)) {
        int len = WideCharToMultiByte(CP_UTF8, 0, file_buf, -1, nullptr, 0, nullptr, nullptr);
        std::string out(len > 0 ? len - 1 : 0, '\0');
        WideCharToMultiByte(CP_UTF8, 0, file_buf, -1, out.data(), len, nullptr, nullptr);
        return out;
    }
#else
    (void)filter_desc;
    (void)ext;
#endif
    return {};
}

std::string native_save_file_dialog(const char *default_name, const char *filter_desc, const char *ext) {
#ifdef _WIN32
    wchar_t file_buf[MAX_PATH] = L"";
    MultiByteToWideChar(CP_UTF8, 0, default_name, -1, file_buf, MAX_PATH);
    wchar_t filter_w[128] = L"All Files (*.*)\0*.*\0";
    (void)filter_desc;
    (void)ext;
    const std::wstring init_dir_w = resolve_default_projects_dir_w();
    OPENFILENAMEW ofn{};
    ofn.lStructSize = sizeof(ofn);
    ofn.hwndOwner = project_dialog_owner();
    ofn.lpstrFilter = filter_w;
    ofn.lpstrFile = file_buf;
    ofn.nMaxFile = MAX_PATH;
    ofn.lpstrInitialDir = init_dir_w.empty() ? nullptr : init_dir_w.c_str();
    ofn.Flags = OFN_OVERWRITEPROMPT | OFN_NOCHANGEDIR;
    if (GetSaveFileNameW(&ofn)) {
        int len = WideCharToMultiByte(CP_UTF8, 0, file_buf, -1, nullptr, 0, nullptr, nullptr);
        std::string out(len > 0 ? len - 1 : 0, '\0');
        WideCharToMultiByte(CP_UTF8, 0, file_buf, -1, out.data(), len, nullptr, nullptr);
        return out;
    }
#else
    (void)default_name;
    (void)filter_desc;
    (void)ext;
#endif
    return {};
}

} // namespace aerolab
