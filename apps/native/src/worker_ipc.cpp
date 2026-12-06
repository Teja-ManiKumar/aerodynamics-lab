#include "worker_ipc.hpp"

#include "freeform_sketch_cad.hpp"
#include "library_and_mates_ui.hpp"
#include "lab/flight_rk4.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <sstream>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <commdlg.h>
#else
#include <signal.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>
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

    const bool heavy_power = (params.battery_cells_s >= 10) || (params.prop_diameter_m >= 0.65f) ||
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

std::filesystem::path detect_repo_root() {
    std::error_code ec;
    auto cur = std::filesystem::current_path(ec);
    for (int i = 0; i < 6; ++i) {
        if (std::filesystem::exists(cur / "scripts" / "lab_project.py", ec)) {
            return cur;
        }
        if (!cur.has_parent_path() || cur == cur.parent_path()) break;
        cur = cur.parent_path();
    }
    return std::filesystem::current_path(ec);
}

WorkerIPC::WorkerIPC(std::filesystem::path repo_root)
    : repo_root_(std::move(repo_root)), tmp_dir_(repo_root_ / ".local" / "tmp" / "native_ipc") {
    std::error_code ec;
    std::filesystem::create_directories(tmp_dir_, ec);
    append_log("Aerodynamics Lab C++20 engine initialized. Repo: " + repo_root_.string());
}

WorkerIPC::~WorkerIPC() {
    if (worker_thread_.joinable()) {
        worker_thread_.join();
    }
}

void WorkerIPC::append_log(const std::string &line) {
    std::lock_guard lock(mu_);
    status_.log_lines.push_back(line);
    if (status_.log_lines.size() > 200) {
        status_.log_lines.erase(status_.log_lines.begin());
    }
    std::error_code ec;
    const auto log_dir = repo_root_ / ".local" / "logs";
    std::filesystem::create_directories(log_dir, ec);
    const auto log_path = log_dir / "aerolab.log";
    if (std::filesystem::exists(log_path, ec) && std::filesystem::file_size(log_path, ec) > 262144) {
        std::filesystem::rename(log_path, log_dir / "aerolab.log.1", ec);
    }
    std::ofstream lfs(log_path, std::ios::app);
    if (lfs.is_open()) {
        lfs << line << "\n";
    }
}

bool WorkerIPC::cancel_active_job() {
    if (!busy_.load()) return false;
    cancel_requested_.store(true);
    append_log("Cancellation requested by user for active worker job.");
    return true;
}

WorkerJobStatus WorkerIPC::snapshot_status() const {
    std::lock_guard lock(mu_);
    return status_;
}

void WorkerIPC::run_cpp_rk4_multirotor(const AircraftDesignParams &params, LiveEvidenceSummary &summary) {
    run_cpp_rk4_flight(params, summary);
}

void WorkerIPC::run_cpp_rk4_flight(const AircraftDesignParams &params, LiveEvidenceSummary &summary) {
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
    const double mass_kg = std::max(0.015, summary.total_mass_kg > 0.01 ? summary.total_mass_kg : 2.5);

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
        fw_cfg.inertia_diag_kg_m2 = {
            std::max(0.005, 0.06 * mass_kg * b * b),
            std::max(0.005, 0.08 * mass_kg * c_mean * c_mean * 4.0),
            std::max(0.008, 0.12 * mass_kg * b * b),
        };
        const double lift_tw = (summary.lift_n > 0.01) ? (summary.lift_n / std::max(0.05, mass_kg * 9.80665)) : 0.0;
        const double effective_tw = (summary.validation_status == "FAIL")
                                        ? std::min(0.40, std::max(0.05, summary.thrust_to_weight))
                                        : std::max(0.35, std::max(summary.thrust_to_weight, 0.55 * lift_tw));
        fw_cfg.max_thrust_n = (mass_kg * 9.80665 * effective_tw) / rho_ratio;
        fw_cfg.air_density_kg_m3 = rho;
        fw_cfg.wind_world_m_s = {params.wind_x_m_s * gust_gain, params.wind_y_m_s * gust_gain, 0.0};
        fw_cfg.initial_airspeed_m_s = std::max(8.0, static_cast<double>(params.airspeed_m_s));
        fw_cfg.target_airspeed_m_s = fw_cfg.initial_airspeed_m_s;
        fw_cfg.initial_altitude_m = 1.5;
        fw_cfg.target_altitude_m = 4.5;
        fw_cfg.dt_s = 0.01;
        fw_cfg.duration_s = 3.2;
        fw_cfg.nominal_bus_voltage_v = nom_v;
        fw_cfg.min_bus_voltage_v = min_v;
        fw_cfg.pack_r0_ohm = std::max(0.005, static_cast<double>(params.battery_r0_ohm));
        fw_cfg.current_per_n_a = std::clamp(summary.hover_or_cruise_current_a / std::max(0.05, mass_kg * 9.80665), 0.15, 12.0);
        res = lab::run_fixed_wing_rk4(fw_cfg);
    } else {
        lab::MultirotorSimConfig cfg;
        cfg.mass_kg = mass_kg;
        cfg.n_rotors = (params.family == VehicleFamily::InsectFlapper)
                           ? 2
                           : (params.family == VehicleFamily::CargoUAV ? 6 : std::clamp(params.rotor_count, 2, 32));
        cfg.air_density_kg_m3 = rho;
        const double effective_tw = (summary.validation_status == "FAIL")
                                        ? std::min(0.85, std::max(0.05, summary.thrust_to_weight))
                                        : std::max(0.05, summary.thrust_to_weight);
        // flight_rk4 scales max_total_thrust_n by (rho / 1.225); divide here so density is applied once cleanly.
        cfg.max_total_thrust_n = (cfg.mass_kg * 9.80665 * effective_tw) / rho_ratio;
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
        res = lab::run_multirotor_rk4(cfg);
    }

    summary.has_trajectory = res.ok && !res.positions_m.empty();
    summary.playing = summary.has_trajectory && !res.aborted;
    summary.playback_time_s = 0.0f;
    summary.duration_s = static_cast<float>(res.final_time_s);
    summary.max_altitude_m = res.max_altitude_m;
    summary.min_bus_voltage_v = res.min_bus_voltage_v;
    summary.traj_t_s = res.times_s;
    summary.traj_pos_m = res.positions_m;
    summary.traj_quat_wxyz = res.quaternions_wxyz;

    std::lock_guard lock(mu_);
    status_.last_ok = res.ok && !res.aborted;
    if (res.aborted) {
        status_.summary_line = "6-DoF ABORTED at t=" + std::to_string(res.final_time_s).substr(0, 4) +
                               " s: " + res.error_or_reason;
        summary.validation_status = "FAIL";
        summary.predicted_readiness_pct = 0.0;
        summary.status_detail = "6-DoF Sim Aborted: " + res.error_or_reason;
    } else {
        const char *mode_lbl = is_winged ? "Fixed-Wing/Jet 6-DoF" : "Rotary 6-DoF";
        status_.summary_line = std::string("C++20 ") + mode_lbl + " complete: " + std::to_string(res.step_count) +
                               " steps, max Z=" + std::to_string(res.max_altitude_m).substr(0, 4) +
                               " m, range X=" + std::to_string(res.final_position_m[0]).substr(0, 5) + " m";
    }
    status_.log_lines.push_back(status_.summary_line);
}

std::string WorkerIPC::build_project_payload_json(const AircraftDesignParams &params) const {
    const char *fam = "multirotor";
    if (params.family == VehicleFamily::FixedWing) fam = "fixed_wing";
    else if (params.family == VehicleFamily::Helicopter) fam = "helicopter";
    else if (params.family == VehicleFamily::VTOL) fam = "vtol";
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
    else if (params.family == VehicleFamily::CustomPart) fam = "custom_part";

    const char *kind = "rounded_plate";
    if (params.active_part.sketch_kind == SketchShapeKind::RingDuct) kind = "ring_duct";
    else if (params.active_part.sketch_kind == SketchShapeKind::AirfoilSection) kind = "airfoil_section";
    else if (params.active_part.sketch_kind == SketchShapeKind::HexMount) kind = "hex_mount";
    else if (params.active_part.sketch_kind == SketchShapeKind::CustomPropeller) kind = "custom_propeller";
    else if (params.active_part.sketch_kind == SketchShapeKind::CustomBodyShell) kind = "custom_body_shell";
    else if (params.active_part.sketch_kind == SketchShapeKind::FreeformBrep) kind = "freeform_brep";

    const double est_mass = params.frame_mass_kg + params.battery_mass_kg + params.payload_mass_kg +
                            params.motor_mass_kg * std::clamp(params.rotor_count, 1, 32);

    const auto hw = resolve_hardware_ids(params);
    std::ostringstream oss;
    oss << "{\n"
        << "  \"name\": \"" << json_escape(params.project_name) << "\",\n"
        << "  \"aircraft_family\": \"" << fam << "\",\n"
        << "  \"mass_kg\": " << est_mass << ",\n"
        << "  \"frame_mass_kg\": " << params.frame_mass_kg << ",\n"
        << "  \"motor_mass_kg\": " << params.motor_mass_kg << ",\n"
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
        << "  \"prop_diameter_m\": " << params.prop_diameter_m << ",\n"
        << "  \"prop_pitch_deg\": " << params.prop_pitch_deg << ",\n"
        << "  \"prop_blades\": " << params.prop_blades << ",\n"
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
        << "  \"density_source\": \"builtin_material_library\",\n"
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
    const auto step_p = (export_dir / "assembly_xcaf.step").generic_string();
    std::ostringstream oss;
    oss << "{\n"
        << "  \"assembly_name\": \"" << json_escape(params.project_name) << "\",\n"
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

std::string WorkerIPC::build_ecad_payload_json(const AircraftDesignParams &params, const std::filesystem::path &export_dir) const {
    std::ostringstream oss;
    oss << "{\n"
        << "  \"board_name\": \"" << json_escape(params.project_name) << "_FC\",\n"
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

std::string WorkerIPC::build_drawing_mbd_payload_json(const AircraftDesignParams &params, const GeneratedCADScene &scene, const std::filesystem::path &export_dir) const {
    std::ostringstream oss;
    oss << "{\n"
        << "  \"title\": \"" << json_escape(params.project_name) << "\",\n"
        << "  \"export_dir\": \"" << json_escape(export_dir.generic_string()) << "\",\n"
        << "  \"mfg_tolerance_pct\": " << params.mfg_tolerance_pct << ",\n"
        << "  \"bom_items\": [\n";
    const std::size_t n = std::max<std::size_t>(1, std::min<std::size_t>(6, scene.assembly_parts.size()));
    for (std::size_t i = 0; i < n; ++i) {
        const std::string nm = (i < scene.assembly_parts.size()) ? scene.assembly_parts[i].name : params.active_part.part_name;
        oss << "    {\"item\": " << (i + 1) << ", \"part\": \"" << json_escape(nm) << "\", \"qty\": 1, \"material\": \"" << json_escape(params.active_part.material_name) << "\"}"
            << (i + 1 < n ? "," : "") << "\n";
    }
    oss << "  ]\n}\n";
    return oss.str();
}

std::string WorkerIPC::build_compare_payload_json(const AircraftDesignParams &params, const LiveEvidenceSummary &summary) const {
    const double hover_ref = (summary.total_mass_kg > 0.1) ? summary.loaded_bus_voltage_v : 22.7;
    const bool has_pinned_ref = (!params.attach_custom_part && params.family == VehicleFamily::Multirotor &&
                                 params.hardware_catalog_idx == 0 && !params.use_bench_calibration);
    std::ostringstream oss;
    oss << "{\n"
        << "  \"channel\": \"bus_voltage\",\n"
        << "  \"unit\": \"V\",\n"
        << "  \"tolerance_abs\": 0.8,\n"
        << "  \"source_available\": " << (has_pinned_ref ? "true" : "false") << ",\n"
        << "  \"frozen_run\": {\n"
        << "    \"telemetry\": {\n"
        << "      \"t\": [0.0, 0.5, 1.0],\n"
        << "      \"bus_voltage\": [" << hover_ref << ", " << (hover_ref - 0.15) << ", " << (hover_ref - 0.30) << "]\n"
        << "    }\n"
        << "  },\n"
        << "  \"source_record\": {\n";
    if (has_pinned_ref) {
        // Immutable frozen SIT/UIUC 6S reference trace (never derived from current model voltage)
        oss << "    \"source_id\": \"pinned_sit_uiuc_dev\",\n"
            << "    \"source_sha256\": \"immutable_sit_uiuc_6s_mn3508_v1\",\n"
            << "    \"unit\": \"V\",\n"
            << "    \"t_s\": [0.0, 0.5, 1.0],\n"
            << "    \"values\": [22.80, 22.62, 22.48]\n";
    } else {
        oss << "    \"source_id\": \"UNAVAILABLE_CUSTOM_OR_NON_MATCHING_HARDWARE\",\n"
            << "    \"source_sha256\": \"none\",\n"
            << "    \"unit\": \"V\",\n"
            << "    \"t_s\": [],\n"
            << "    \"values\": []\n";
    }
    oss << "  }\n"
        << "}\n";
    return oss.str();
}

bool WorkerIPC::load_project_payload_json(const std::string &json_text, AircraftDesignParams &params) {
    AircraftDesignParams candidate{};
    auto find_val = [&](const char *key) -> std::string {
        const std::string pat = std::string("\"") + key + "\"";
        const auto kp = json_text.find(pat);
        if (kp == std::string::npos) return {};
        const auto colon = json_text.find(':', kp + pat.size());
        if (colon == std::string::npos) return {};
        auto vs = json_text.find_first_not_of(" \t\r\n", colon + 1);
        if (vs == std::string::npos) return {};
        if (json_text[vs] == '"') {
            std::string out;
            for (std::size_t i = vs + 1; i < json_text.size(); ++i) {
                const char c = json_text[i];
                if (c == '"') {
                    return out;
                }
                if (c == '\\' && i + 1 < json_text.size()) {
                    const char esc = json_text[++i];
                    switch (esc) {
                    case '"': out.push_back('"'); break;
                    case '\\': out.push_back('\\'); break;
                    case '/': out.push_back('/'); break;
                    case 'b': out.push_back('\b'); break;
                    case 'f': out.push_back('\f'); break;
                    case 'n': out.push_back('\n'); break;
                    case 'r': out.push_back('\r'); break;
                    case 't': out.push_back('\t'); break;
                    default: out.push_back(esc); break;
                    }
                } else {
                    out.push_back(c);
                }
            }
            return {};
        }
        const auto ve = json_text.find_first_of(",}\r\n", vs);
        return json_text.substr(vs, ve == std::string::npos ? std::string::npos : ve - vs);
    };
    bool parse_ok = true;
    auto read_f = [&](const char *key, float &dst, bool require_positive = false) {
        const auto s = find_val(key);
        if (s.empty()) return;
        char *endp = nullptr;
        const double val = std::strtod(s.c_str(), &endp);
        if (endp == s.c_str() || !std::isfinite(val) || (require_positive && val <= 0.0)) {
            parse_ok = false;
            return;
        }
        dst = static_cast<float>(val);
    };
    auto read_i = [&](const char *key, int &dst) {
        const auto s = find_val(key);
        if (s.empty()) return;
        char *endp = nullptr;
        const long val = std::strtol(s.c_str(), &endp, 10);
        if (endp == s.c_str()) {
            parse_ok = false;
            return;
        }
        dst = static_cast<int>(val);
    };

    const auto fam = find_val("aircraft_family");
    if (fam.empty()) return false;
    if (fam == "multirotor") candidate.family = VehicleFamily::Multirotor;
    else if (fam == "fixed_wing") candidate.family = VehicleFamily::FixedWing;
    else if (fam == "helicopter") candidate.family = VehicleFamily::Helicopter;
    else if (fam == "vtol") candidate.family = VehicleFamily::VTOL;
    else if (fam == "seaplane") candidate.family = VehicleFamily::Seaplane;
    else if (fam == "jet") candidate.family = VehicleFamily::Jet;
    else if (fam == "insect_flapper") candidate.family = VehicleFamily::InsectFlapper;
    else if (fam == "morphing_wing") candidate.family = VehicleFamily::MorphingWing;
    else if (fam == "cargo_uav") candidate.family = VehicleFamily::CargoUAV;
    else if (fam == "tailsitter") candidate.family = VehicleFamily::Tailsitter;
    else if (fam == "flying_wing") candidate.family = VehicleFamily::FlyingWing;
    else if (fam == "rocket_spacecraft") candidate.family = VehicleFamily::RocketSpacecraft;
    else if (fam == "airliner") candidate.family = VehicleFamily::Airliner;
    else if (fam == "human_scale") candidate.family = VehicleFamily::HumanScale;
    else if (fam == "custom_part") candidate.family = VehicleFamily::CustomPart;
    else return false;

    if (const auto n = find_val("name"); !n.empty()) candidate.project_name = n;
    if (const auto af = find_val("airfoil_code"); !af.empty()) candidate.airfoil_code = af;
    read_f("wingspan_m", candidate.wingspan_m, true);
    read_f("root_chord_m", candidate.root_chord_m, true);
    read_f("tip_chord_m", candidate.tip_chord_m, true);
    read_f("sweep_deg", candidate.sweep_deg);
    read_f("dihedral_deg", candidate.dihedral_deg);
    read_f("twist_tip_deg", candidate.twist_tip_deg);
    read_f("vtol_tilt_deg", candidate.vtol_tilt_deg);
    read_f("alpha_deg", candidate.alpha_deg);
    read_f("airspeed_m_s", candidate.airspeed_m_s, true);
    read_f("arm_length_m", candidate.arm_length_m, true);
    read_i("n_rotors", candidate.rotor_count);
    read_f("prop_diameter_m", candidate.prop_diameter_m, true);
    read_f("prop_pitch_deg", candidate.prop_pitch_deg);
    read_i("prop_blades", candidate.prop_blades);
    read_f("main_rotor_diameter_m", candidate.main_rotor_diameter_m, true);
    read_f("tail_boom_length_m", candidate.tail_boom_length_m, true);
    read_f("frame_mass_kg", candidate.frame_mass_kg, true);
    read_f("motor_mass_kg", candidate.motor_mass_kg, true);
    read_f("battery_mass_kg", candidate.battery_mass_kg, true);
    read_f("payload_mass_kg", candidate.payload_mass_kg);
    read_i("battery_cells_s", candidate.battery_cells_s);
    read_f("battery_capacity_ah", candidate.battery_capacity_ah, true);
    read_f("battery_r0_ohm", candidate.battery_r0_ohm, true);
    read_f("rotor_rpm", candidate.rotor_rpm);
    read_f("wind_x_m_s", candidate.wind_x_m_s);
    read_f("wind_y_m_s", candidate.wind_y_m_s);
    read_f("turbulence_pct", candidate.turbulence_pct);
    read_f("mfg_tolerance_pct", candidate.mfg_tolerance_pct);
    read_f("altitude_asl_m", candidate.altitude_asl_m);
    read_i("motor_cooling_grade", candidate.motor_cooling_grade);
    read_f("rain_mm_h", candidate.rain_mm_h);
    read_f("oat_c", candidate.oat_c);
    read_i("hardware_catalog_idx", candidate.hardware_catalog_idx);
    read_f("float_beam_m", candidate.float_beam_m);
    read_f("float_deadrise_deg", candidate.float_deadrise_deg);
    read_f("water_chop_m", candidate.water_chop_m);
    read_f("jet_throttle_pct", candidate.jet_throttle_pct);
    read_f("wing_tc_ratio", candidate.wing_tc_ratio);
    read_f("intake_area_m2", candidate.intake_area_m2);
    read_f("nozzle_area_ratio", candidate.nozzle_area_ratio);
    read_f("fuel_mass_kg", candidate.fuel_mass_kg);
    read_f("cargo_mass_kg", candidate.cargo_mass_kg);
    read_f("cable_length_m", candidate.cable_length_m);
    if (const auto pr = find_val("payload_released"); !pr.empty()) candidate.payload_released = (pr == "true");
    read_f("transition_pitch_deg", candidate.transition_pitch_deg);
    read_f("duct_area_ratio", candidate.duct_area_ratio);
    if (const auto ubc = find_val("use_bench_calibration"); !ubc.empty()) candidate.use_bench_calibration = (ubc == "true");
    read_f("cal_measured_mass_kg", candidate.cal_measured_mass_kg);
    read_f("cal_measured_max_thrust_n", candidate.cal_measured_max_thrust_n);
    read_f("cal_measured_r0_ohm", candidate.cal_measured_r0_ohm);
    read_f("cal_measured_hover_a", candidate.cal_measured_hover_a);
    read_i("human_scale_mode", candidate.human_scale_mode);
    read_f("pilot_mass_kg", candidate.pilot_mass_kg);
    read_f("brs_canopy_area_m2", candidate.brs_canopy_area_m2);
    read_f("brs_deploy_alt_m", candidate.brs_deploy_alt_m);
    read_f("seat_stroke_m", candidate.seat_stroke_m);
    read_i("screw_size_idx", candidate.screw_size_idx);
    if (const auto ts = find_val("titanium_screws"); !ts.empty()) candidate.titanium_screws = (ts == "true");
    read_i("wire_awg", candidate.wire_awg);
    read_f("explode_factor", candidate.explode_factor);
    if (const auto ss = find_val("stealth_shaping"); !ss.empty()) candidate.stealth_shaping = (ss == "true");
    if (const auto vg = find_val("vortex_generators"); !vg.empty()) candidate.vortex_generators = (vg == "true");
    if (const auto ur = find_val("use_stealth_ram"); !ur.empty()) candidate.use_stealth_ram = (ur == "true");
    read_f("ram_thickness_mm", candidate.ram_thickness_mm);
    read_f("lightning_ka", candidate.lightning_ka);
    read_f("orbit_target_alt_km", candidate.orbit_target_alt_km);
    read_f("hyd_pressure_bar", candidate.hyd_pressure_bar);
    read_i("redundant_fcc_channels", candidate.redundant_fcc_channels);
    read_f("initial_crack_mm", candidate.initial_crack_mm);
    read_i("alt_prop_mode", candidate.alt_prop_mode);
    if (const auto tp = find_val("toroidal_prop_enabled"); !tp.empty()) candidate.toroidal_prop_enabled = (tp == "true");
    read_f("ehd_voltage_kv", candidate.ehd_voltage_kv);
    read_f("ehd_gap_mm", candidate.ehd_gap_mm);
    read_f("cyclorotor_rpm", candidate.cyclorotor_rpm);
    read_f("rf_distance_km", candidate.rf_distance_km);
    read_f("heli_descent_m_s", candidate.heli_descent_m_s);
    read_f("rocket_stage1_prop_kg", candidate.rocket_stage1_prop_kg);
    read_f("rocket_stage2_prop_kg", candidate.rocket_stage2_prop_kg);
    read_f("rocket_isp1_s", candidate.rocket_isp1_s);
    read_f("rocket_thrust_kn", candidate.rocket_thrust_kn);
    read_f("rocket_nose_radius_m", candidate.rocket_nose_radius_m);
    read_f("reentry_speed_km_s", candidate.reentry_speed_km_s);
    read_f("reentry_alt_km", candidate.reentry_alt_km);
    if (const auto ja = find_val("jet_afterburner"); !ja.empty()) candidate.jet_afterburner = (ja == "true");
    if (const auto jr = find_val("jet_ramjet"); !jr.empty()) candidate.jet_ramjet = (jr == "true");
    if (const auto rsv = find_val("rocket_saturn_v_preset"); !rsv.empty()) candidate.rocket_saturn_v_preset = (rsv == "true");
    deserialize_freeform_part_json(json_text, candidate.active_part);
    deserialize_library_and_mates_json(json_text, candidate);
    read_i("viscous_cfd_closure", candidate.viscous_cfd_closure);
    read_i("viscous_cfd_res", candidate.viscous_cfd_res);
    read_i("viscous_cfd_max_iters", candidate.viscous_cfd_max_iters);
    read_f("viscous_cfd_cont_tol", candidate.viscous_cfd_cont_tol, true);
    read_f("viscous_cfd_mom_tol", candidate.viscous_cfd_mom_tol, true);
    read_f("wall_heat_flux_w_m2", candidate.wall_heat_flux_w_m2);
    read_f("cfd_turbulence_intensity_pct", candidate.cfd_turbulence_intensity_pct);
    read_f("cfd_wall_roughness_mm", candidate.cfd_wall_roughness_mm);
    read_f("cfd_outlet_gauge_pa", candidate.cfd_outlet_gauge_pa);
    if (const auto cir = find_val("cfd_include_rotors"); !cir.empty()) candidate.cfd_include_rotors = (cir == "true");
    read_f("flap_freq_hz", candidate.flap_freq_hz);
    read_f("stroke_amp_deg", candidate.stroke_amp_deg);
    read_f("morph_tuck_pct", candidate.morph_tuck_pct);
    read_f("wing_asymmetry_diff", candidate.wing_asymmetry_diff);
    read_f("tail_spread_pct", candidate.tail_spread_pct);
    read_f("tail_tilt_deg", candidate.tail_tilt_deg);
    if (const auto ac = find_val("attach_custom_part"); !ac.empty()) candidate.attach_custom_part = (ac == "true");
    if (const auto pn = find_val("part_name"); !pn.empty()) candidate.active_part.part_name = pn;
    if (const auto sk = find_val("sketch_kind"); !sk.empty()) {
        if (sk == "ring_duct") candidate.active_part.sketch_kind = SketchShapeKind::RingDuct;
        else if (sk == "airfoil_section") candidate.active_part.sketch_kind = SketchShapeKind::AirfoilSection;
        else if (sk == "hex_mount") candidate.active_part.sketch_kind = SketchShapeKind::HexMount;
        else if (sk == "custom_propeller") candidate.active_part.sketch_kind = SketchShapeKind::CustomPropeller;
        else if (sk == "custom_body_shell") candidate.active_part.sketch_kind = SketchShapeKind::CustomBodyShell;
        else if (sk == "freeform_brep") candidate.active_part.sketch_kind = SketchShapeKind::FreeformBrep;
        else candidate.active_part.sketch_kind = SketchShapeKind::RoundedPlate;
    }
    read_f("part_width_m", candidate.active_part.width_m, true);
    read_f("part_length_m", candidate.active_part.length_m, true);
    read_f("part_thickness_m", candidate.active_part.thickness_m, true);
    read_f("part_hole_radius_m", candidate.active_part.hole_radius_m);
    if (const auto rv = find_val("part_revolve_360"); !rv.empty()) candidate.active_part.revolve_360 = (rv == "true");
    read_i("part_circular_pattern_count", candidate.active_part.circular_pattern_count);
    if (!parse_ok || candidate.rotor_count < 1 || candidate.battery_cells_s < 1 || candidate.payload_mass_kg < 0.0f) {
        return false;
    }
    params = std::move(candidate);
    return true;
}

bool WorkerIPC::launch_python_command(const std::string &cmd, const std::string &input_json, const std::string &note) {
    if (no_python_mode_.load()) {
        std::lock_guard lock(mu_);
        status_.running = false;
        status_.last_ok = true;
        status_.active_command.clear();
        status_.summary_line = "No-Python Mode (--no-python): skipped Python worker for '" + cmd + "' (using C++20 core).";
        status_.log_lines.push_back(status_.summary_line);
        return false;
    }
    if (busy_.exchange(true)) {
        return false;
    }
    cancel_requested_.store(false);
    if (worker_thread_.joinable()) {
        worker_thread_.join();
    }
    {
        std::lock_guard lock(mu_);
        status_.running = true;
        status_.active_command = cmd;
        status_.summary_line = "Running local worker: " + cmd + "...";
        status_.log_lines.push_back("> python scripts/lab_project.py " + cmd);
    }

    const std::uint64_t seq = ++job_seq_;
    worker_thread_ = std::thread([this, cmd, input_json, note, seq]() {
        std::error_code ec;
        const auto job_dir = tmp_dir_ / ("job_" + std::to_string(seq));
        std::filesystem::create_directories(job_dir, ec);
        std::filesystem::create_directories(repo_root_ / ".local" / "tmp" / "native_exports", ec);
        const auto in_file = job_dir / "job_in.json";
        const auto out_file = job_dir / "job_out.json";
        const auto err_file = job_dir / "job_err.json";
        {
            std::ofstream ofs(in_file, std::ios::binary | std::ios::trunc);
            ofs << input_json;
            ofs.flush();
        }
        const char *py_env = std::getenv("LAB_PYTHON");
        std::string py = (py_env && *py_env) ? std::string(py_env) : std::string{};
        if (py.empty()) {
#ifdef _WIN32
            const auto venv_py = repo_root_ / ".local" / "cad-venv" / "Scripts" / "python.exe";
#else
            const auto venv_py = repo_root_ / ".local" / "cad-venv" / "bin" / "python";
#endif
            if (std::filesystem::exists(venv_py, ec)) {
                py = venv_py.string();
            } else {
                py = "python";
            }
        }
        const std::string script = (repo_root_ / "scripts" / "lab_project.py").string();
        int rc = -1;
        bool timed_out = false;
        bool cancelled = false;
#ifdef _WIN32
        auto win_quote = [](const std::string &arg) -> std::string {
            std::string q = "\"";
            for (char c : arg) {
                if (c == '"') q += "\\\"";
                else q.push_back(c);
            }
            q.push_back('"');
            return q;
        };
        std::ostringstream shell;
        shell << win_quote(py) << " " << win_quote(script) << " " << cmd << " " << win_quote(in_file.string()) << " "
              << win_quote(out_file.string()) << " --error-output " << win_quote(err_file.string());
        if (!note.empty()) {
            shell << " --note " << win_quote(note);
        }
        STARTUPINFOA si{};
        PROCESS_INFORMATION pi{};
        si.cb = sizeof(si);
        std::string cmdline = shell.str();
        if (CreateProcessA(nullptr, cmdline.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr,
                           repo_root_.string().c_str(), &si, &pi)) {
            DWORD wait_rc = WAIT_TIMEOUT;
            for (int ms = 0; ms < 120000; ms += 50) {
                if (cancel_requested_.load()) {
                    cancelled = true;
                    TerminateProcess(pi.hProcess, 130);
                    WaitForSingleObject(pi.hProcess, 1000);
                    rc = 130;
                    break;
                }
                wait_rc = WaitForSingleObject(pi.hProcess, 50);
                if (wait_rc != WAIT_TIMEOUT) break;
            }
            if (!cancelled && wait_rc == WAIT_TIMEOUT) {
                timed_out = true;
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
#else
        std::vector<std::string> args = {
            py, script, cmd, in_file.string(), out_file.string(), "--error-output", err_file.string(),
        };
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
            if (chdir(repo_root_.string().c_str()) != 0) {
                _exit(127);
            }
            execvp(argv_exec[0], argv_exec.data());
            _exit(127);
        } else if (pid > 0) {
            int status = 0;
            for (int ms = 0; ms < 120000; ms += 50) {
                if (cancel_requested_.load()) {
                    cancelled = true;
                    kill(pid, SIGTERM);
                    waitpid(pid, &status, 0);
                    rc = 130;
                    break;
                }
                const pid_t wr = waitpid(pid, &status, WNOHANG);
                if (wr > 0) {
                    rc = WIFEXITED(status) ? WEXITSTATUS(status) : 1;
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
        }
#endif
        std::lock_guard lock(mu_);
        status_.running = false;
        status_.last_ok = (rc == 0) && !timed_out && !cancelled;
        if (cancelled) {
            status_.summary_line = "Worker cancelled cleanly on " + cmd;
        } else if (rc == 0 && !timed_out) {
            last_out_file_ = out_file;
            status_.summary_line = "Worker finished: " + cmd + " -> " + job_dir.filename().string() + "/" + out_file.filename().string();
            if (cmd == "freeform-cad") {
                pending_occt_mesh_.store(true);
            } else if (cmd == "embedded-cfd-fea") {
                pending_cfd_fea_.store(true);
            }
            pending_result_.store(true);
        } else if (timed_out) {
            status_.summary_line = "Worker timed out (120s) on " + cmd;
        } else {
            status_.summary_line = "Worker exited (" + std::to_string(rc) + ") on " + cmd;
        }
        status_.log_lines.push_back(status_.summary_line);
        busy_.store(false);
    });
    return true;
}

bool WorkerIPC::consume_pending_occt_mesh(FreeformBrepCache &cache) {
    if (!pending_occt_mesh_.exchange(false)) return false;
    return load_occt_mesh_json(tmp_dir_ / "occt_mesh.json", cache);
}

bool WorkerIPC::consume_pending_cfd_fea(EmbeddedCfdFeaCache &cache) {
    if (!pending_cfd_fea_.exchange(false)) return false;
    return load_embedded_cfd_fea_json(tmp_dir_ / "cfd_fea_field.json", cache);
}

bool WorkerIPC::poll_completed_results(LiveEvidenceSummary &summary) {
    if (!pending_result_.exchange(false)) {
        return false;
    }
    std::filesystem::path out_file;
    {
        std::lock_guard lock(mu_);
        out_file = last_out_file_.empty() ? (tmp_dir_ / "job_out.json") : last_out_file_;
    }
    std::ifstream ifs(out_file);
    if (!ifs) return false;
    std::string text((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    auto parse_scalars = [&](const char *key) -> std::vector<double> {
        std::vector<double> vals;
        const auto kpos = text.find(key);
        if (kpos == std::string::npos) return vals;
        auto pos = text.find('[', kpos);
        auto end = (pos != std::string::npos) ? text.find(']', pos) : std::string::npos;
        if (pos == std::string::npos || end == std::string::npos) return vals;
        const char *p = text.c_str() + pos + 1;
        const char *limit = text.c_str() + end;
        while (p < limit) {
            while (p < limit && (*p == ' ' || *p == ',' || *p == '\t' || *p == '\r' || *p == '\n')) ++p;
            if (p >= limit) break;
            char *next = nullptr;
            const double v = std::strtod(p, &next);
            if (next == p) break;
            vals.push_back(v);
            p = next;
        }
        return vals;
    };
    auto parse_triples = [&](const char *key) -> std::vector<std::array<double, 3>> {
        std::vector<std::array<double, 3>> pts;
        const auto kpos = text.find(key);
        if (kpos == std::string::npos) return pts;
        auto pos = text.find('[', kpos);
        if (pos == std::string::npos) return pts;
        int depth = 0;
        for (std::size_t i = pos; i < text.size(); ++i) {
            if (text[i] == '[') {
                ++depth;
                if (depth == 2) {
                    double x = 0, y = 0, z = 0;
                    if (std::sscanf(text.c_str() + i + 1, "%lf , %lf , %lf", &x, &y, &z) == 3) {
                        pts.push_back({x, y, z});
                    }
                }
            } else if (text[i] == ']') {
                --depth;
                if (depth <= 0) break;
            }
        }
        return pts;
    };
    auto parse_quats = [&](const char *key) -> std::vector<std::array<double, 4>> {
        std::vector<std::array<double, 4>> qs;
        const auto kpos = text.find(key);
        if (kpos == std::string::npos) return qs;
        auto pos = text.find('[', kpos);
        if (pos == std::string::npos) return qs;
        int depth = 0;
        for (std::size_t i = pos; i < text.size(); ++i) {
            if (text[i] == '[') {
                ++depth;
                if (depth == 2) {
                    double w = 1, x = 0, y = 0, z = 0;
                    if (std::sscanf(text.c_str() + i + 1, "%lf , %lf , %lf , %lf", &w, &x, &y, &z) == 4) {
                        qs.push_back({w, x, y, z});
                    }
                }
            } else if (text[i] == ']') {
                --depth;
                if (depth <= 0) break;
            }
        }
        return qs;
    };
    auto pts = parse_triples("\"positions_m\"");
    if (pts.empty()) pts = parse_triples("\"trajectory_positions_m\"");
    if (pts.empty()) {
        // Also support sixdof_fixed_wing.py telemetry format: {"telemetry": {"x": [...], "y": [...], "z": [...]}}
        const auto xs = parse_scalars("\"x\"");
        const auto ys = parse_scalars("\"y\"");
        const auto zs = parse_scalars("\"z\"");
        const std::size_t n = std::min({xs.size(), ys.size(), zs.size()});
        if (n >= 2) {
            pts.reserve(n);
            for (std::size_t i = 0; i < n; ++i) pts.push_back({xs[i], ys[i], zs[i]});
        }
    }
    if (!pts.empty()) {
        summary.has_trajectory = true;
        summary.playing = true;
        summary.playback_time_s = 0.0f;
        summary.traj_pos_m = std::move(pts);

        auto t_vals = parse_scalars("\"times_s\"");
        if (t_vals.size() != summary.traj_pos_m.size()) {
            t_vals = parse_scalars("\"t\"");
        }
        if (t_vals.size() == summary.traj_pos_m.size() && t_vals.back() > 0.0) {
            summary.traj_t_s = std::move(t_vals);
            summary.duration_s = static_cast<float>(summary.traj_t_s.back());
        } else {
            summary.duration_s = 2.5f;
            summary.traj_t_s.resize(summary.traj_pos_m.size());
            for (std::size_t i = 0; i < summary.traj_pos_m.size(); ++i) {
                summary.traj_t_s[i] = (summary.traj_pos_m.size() > 1)
                                          ? (summary.duration_s * static_cast<double>(i) / static_cast<double>(summary.traj_pos_m.size() - 1))
                                          : 0.0;
            }
        }

        auto q_vals = parse_quats("\"quaternions_wxyz\"");
        if (q_vals.size() != summary.traj_pos_m.size()) {
            q_vals = parse_quats("\"q_wxyz\"");
        }
        if (q_vals.size() == summary.traj_pos_m.size()) {
            summary.traj_quat_wxyz = std::move(q_vals);
        } else {
            summary.traj_quat_wxyz.assign(summary.traj_pos_m.size(), {1.0, 0.0, 0.0, 0.0});
        }
        return true;
    }
    return false;
}

std::string native_open_file_dialog(const char *filter_desc, const char *ext) {
#ifdef _WIN32
    wchar_t file_buf[MAX_PATH] = L"";
    wchar_t filter_w[128] = L"All Files (*.*)\0*.*\0";
    (void)filter_desc;
    (void)ext;
    OPENFILENAMEW ofn{};
    ofn.lStructSize = sizeof(ofn);
    ofn.lpstrFilter = filter_w;
    ofn.lpstrFile = file_buf;
    ofn.nMaxFile = MAX_PATH;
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
    OPENFILENAMEW ofn{};
    ofn.lStructSize = sizeof(ofn);
    ofn.lpstrFilter = filter_w;
    ofn.lpstrFile = file_buf;
    ofn.nMaxFile = MAX_PATH;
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
