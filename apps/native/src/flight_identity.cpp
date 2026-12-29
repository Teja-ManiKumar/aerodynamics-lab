#include "worker_ipc.hpp"
#include "lab/scientific_digest.hpp"
#include "lab/flight_rk4.hpp"
#include "flight_identity.hpp"
#include "lab/engineering_document.hpp"

#include <algorithm>

namespace aerolab {
using lab::ScientificDigest;
namespace {

void describe(ScientificDigest &d, const lab::InertiaTensor3 &tensor, const char *name) {
    d.field(name, tensor.to_matrix());
}

} // namespace

std::string flight_digest(const lab::MultirotorSimConfig &x) {
    ScientificDigest d("MultirotorSimConfig");
    d.field("mass_kg", x.mass_kg);
    d.field("inertia_diag_kg_m2", x.inertia_diag_kg_m2);
    d.field("n_rotors", x.n_rotors);
    d.field("max_total_thrust_n", x.max_total_thrust_n);
    d.field("cd_a_m2", x.cd_a_m2);
    d.field("air_density_kg_m3", x.air_density_kg_m3);
    d.field("wind_world_m_s", x.wind_world_m_s);
    d.field("initial_altitude_m", x.initial_altitude_m);
    d.field("target_altitude_m", x.target_altitude_m);
    d.field("dt_s", x.dt_s);
    d.field("duration_s", x.duration_s);
    d.field("min_bus_voltage_v", x.min_bus_voltage_v);
    d.field("nominal_bus_voltage_v", x.nominal_bus_voltage_v);
    d.field("pack_r0_ohm", x.pack_r0_ohm);
    d.field("current_per_n_a", x.current_per_n_a);
    return d.finish();
}

std::string flight_digest(const lab::FixedWingSimConfig &x) {
    ScientificDigest d("FixedWingSimConfig");
    d.field("mass_kg", x.mass_kg);
    if (x.inertia_tensor_kg_m2) {
        d.field("inertia_tensor_kg_m2", *x.inertia_tensor_kg_m2);
    } else {
        d.field("inertia_diag_kg_m2", x.inertia_diag_kg_m2);
    }
    d.field("wing_area_m2", x.wing_area_m2);
    d.field("wingspan_m", x.wingspan_m);
    d.field("mean_chord_m", x.mean_chord_m);
    d.field("aspect_ratio", x.aspect_ratio);
    d.field("span_efficiency", x.span_efficiency);
    d.field("cl0", x.cl0);
    d.field("cl_alpha", x.cl_alpha);
    d.field("cd0", x.cd0);
    d.field("cm0", x.cm0);
    d.field("cm_alpha", x.cm_alpha);
    d.field("cm_q", x.cm_q);
    d.field("cm_de", x.cm_de);
    d.field("alpha_stall_deg", x.alpha_stall_deg);
    d.field("max_thrust_n", x.max_thrust_n);
    d.field("air_density_kg_m3", x.air_density_kg_m3);
    d.field("wind_world_m_s", x.wind_world_m_s);
    d.field("initial_airspeed_m_s", x.initial_airspeed_m_s);
    d.field("target_airspeed_m_s", x.target_airspeed_m_s);
    d.field("initial_altitude_m", x.initial_altitude_m);
    d.field("target_altitude_m", x.target_altitude_m);
    d.field("dt_s", x.dt_s);
    d.field("duration_s", x.duration_s);
    d.field("min_bus_voltage_v", x.min_bus_voltage_v);
    d.field("nominal_bus_voltage_v", x.nominal_bus_voltage_v);
    d.field("pack_r0_ohm", x.pack_r0_ohm);
    d.field("current_per_n_a", x.current_per_n_a);
    return d.finish();
}

std::string flight_digest(const lab::CoupledMultirotorConfig &x) {
    ScientificDigest d("CoupledMultirotorConfig");
    d.field("mass_kg", x.mass_kg);
    d.field("inertia_tensor_kg_m2", x.inertia_tensor_kg_m2);
    d.field("rotors", x.rotors.size());
    for (const auto &rotor : x.rotors) {
        d.field("position_body_m", rotor.position_body_m);
        d.field("thrust_axis_body", rotor.thrust_axis_body);
        d.field("spin_direction", rotor.spin_direction);
        d.field("torque_per_thrust_nm_n", rotor.torque_per_thrust_nm_n);
        d.field("max_thrust_n", rotor.max_thrust_n);
    }
    d.field("rotor_thrust_cmds_n", x.rotor_thrust_cmds_n);
    d.field("closed_loop_altitude_hold", x.closed_loop_altitude_hold);
    d.field("target_altitude_m", x.target_altitude_m);
    d.field("cd_a_m2", x.cd_a_m2);
    d.field("air_density_kg_m3", x.air_density_kg_m3);
    d.field("wind_world_m_s", x.wind_world_m_s);
    d.field("initial_position_m", x.initial_position_m);
    d.field("initial_velocity_m_s", x.initial_velocity_m_s);
    d.field("initial_quaternion_wxyz", x.initial_quaternion_wxyz);
    d.field("initial_omega_body_rad_s", x.initial_omega_body_rad_s);
    d.field("enable_gravity", x.enable_gravity);
    d.field("battery_ocv_full_v", x.battery_ocv_full_v);
    d.field("battery_ocv_empty_v", x.battery_ocv_empty_v);
    d.field("battery_capacity_ah", x.battery_capacity_ah);
    d.field("battery_r0_ohm", x.battery_r0_ohm);
    d.field("min_bus_voltage_v", x.min_bus_voltage_v);
    d.field("ambient_temp_c", x.ambient_temp_c);
    d.field("pack_thermal_cap_j_k", x.pack_thermal_cap_j_k);
    d.field("pack_thermal_cond_w_k", x.pack_thermal_cond_w_k);
    d.field("max_pack_temp_c", x.max_pack_temp_c);
    d.field("rotor_current_per_n_a", x.rotor_current_per_n_a);
    d.field("dt_s", x.dt_s);
    d.field("duration_s", x.duration_s);
    d.field("initial_time_s", x.initial_time_s);
    d.field("initial_soc_fraction", x.initial_soc_fraction);
    d.field("initial_pack_temp_c", x.initial_pack_temp_c);
    d.field("initial_energy_consumed_j", x.initial_energy_consumed_j);
    d.field("inertia_provenance", x.inertia_provenance);
    return d.finish();
}

std::string flight_digest(const lab::RigidBodyDynamicsConfig &x) {
    ScientificDigest d("RigidBodyDynamicsConfig");
    const auto &m = x.mass_props;
    d.field("mass_kg", m.mass_kg);
    d.field("center_of_mass_m", m.center_of_mass_m);
    describe(d, m.inertia_about_cog, "inertia_about_cog");
    describe(d, m.inertia_about_origin, "inertia_about_origin");
    d.field("principal_moments_kg_m2", m.principal_moments_kg_m2);
    d.field("all_masses_known", m.all_masses_known);
    d.field("all_inertias_known", m.all_inertias_known);
    d.field("valid", m.valid);
    d.field("error", m.error);
    d.field("included", m.included_instance_count);
    d.field("suppressed", m.suppressed_instance_count);
    d.field("initial_cog_position_world_m", x.initial_cog_position_world_m);
    d.field("initial_vel_world_m_s", x.initial_vel_world_m_s);
    d.field("initial_quaternion_wxyz", x.initial_quaternion_wxyz);
    d.field("initial_omega_body_rad_s", x.initial_omega_body_rad_s);
    d.field("applied_loads", x.applied_loads.size());
    for (const auto &load : x.applied_loads) {
        d.field("force_n", load.force_n);
        d.field("pure_torque_nm", load.pure_torque_nm);
        d.field("application_point_m", load.application_point_m);
        d.field("point_is_relative_to_cog", load.point_is_relative_to_cog);
        d.field("frame", load.frame);
    }
    d.field("enable_gravity", x.enable_gravity);
    d.field("gravity_m_s2", x.gravity_m_s2);
    d.field("dt_s", x.dt_s);
    d.field("duration_s", x.duration_s);
    return d.finish();
}

std::string flight_digest(const lab::MultirotorSimStepResult &x) {
    ScientificDigest d("MultirotorSimStepResult");
    d.field("ok", x.ok);
    d.field("aborted", x.aborted);
    d.field("error_or_reason", x.error_or_reason);
    d.field("model_fidelity", x.model_fidelity);
    d.field("step_count", x.step_count);
    d.field("final_time_s", x.final_time_s);
    d.field("max_altitude_m", x.max_altitude_m);
    d.field("min_bus_voltage_v", x.min_bus_voltage_v);
    d.field("final_position_m", x.final_position_m);
    d.field("final_quaternion_wxyz", x.final_quaternion_wxyz);
    d.field("times_s", x.times_s);
    d.field("positions_m", x.positions_m);
    d.field("quaternions_wxyz", x.quaternions_wxyz);
    d.field("velocities_m_s", x.velocities_m_s);
    d.field("omegas_body_rad_s", x.omegas_body_rad_s);
    return d.finish();
}

std::string flight_digest(const lab::CoupledMultirotorResult &x) {
    ScientificDigest d("CoupledMultirotorResult");
    d.field("ok", x.ok);
    d.field("aborted", x.aborted);
    d.field("error_or_reason", x.error_or_reason);
    d.field("model_fidelity", x.model_fidelity);
    d.field("step_count", x.step_count);
    d.field("final_time_s", x.final_time_s);
    d.field("min_bus_voltage_v", x.min_bus_voltage_v);
    d.field("final_pack_temp_c", x.final_pack_temp_c);
    d.field("final_soc_pct", x.final_soc_pct);
    d.field("final_soc_fraction", x.final_soc_fraction);
    d.field("energy_consumed_j", x.energy_consumed_j);
    d.field("final_position_m", x.final_position_m);
    d.field("final_velocity_m_s", x.final_velocity_m_s);
    d.field("final_quaternion_wxyz", x.final_quaternion_wxyz);
    d.field("final_omega_body_rad_s", x.final_omega_body_rad_s);
    d.field("initial_angular_momentum_world_nms", x.initial_angular_momentum_world_nms);
    d.field("final_angular_momentum_world_nms", x.final_angular_momentum_world_nms);
    d.field("initial_rot_ke_j", x.initial_rot_ke_j);
    d.field("final_rot_ke_j", x.final_rot_ke_j);
    d.field("net_force_body_n", x.net_force_body_n);
    d.field("net_torque_body_nm", x.net_torque_body_nm);
    d.field("saturated", x.saturated);
    d.field("voltage_cutoff_triggered", x.voltage_cutoff_triggered);
    d.field("charge_exhausted", x.charge_exhausted);
    d.field("thermal_limit_exceeded", x.thermal_limit_exceeded);
    d.field("earliest_event_kind", x.earliest_event_kind);
    d.field("times_s", x.times_s);
    d.field("altitudes_m", x.altitudes_m);
    d.field("positions_m", x.positions_m);
    d.field("velocities_m_s", x.velocities_m_s);
    d.field("quaternions_wxyz", x.quaternions_wxyz);
    d.field("omegas_body_rad_s", x.omegas_body_rad_s);
    d.field("soc_fractions", x.soc_fractions);
    d.field("pack_temperatures_c", x.pack_temperatures_c);
    d.field("cumulative_energy_j", x.cumulative_energy_j);
    return d.finish();
}

std::string flight_digest(const lab::RigidBodyDynamicsResult &x) {
    ScientificDigest d("RigidBodyDynamicsResult");
    d.field("ok", x.ok);
    d.field("error_or_reason", x.error_or_reason);
    d.field("step_count", x.step_count);
    d.field("final_time_s", x.final_time_s);
    d.field("final_cog_position_world_m", x.final_cog_position_world_m);
    d.field("final_vel_world_m_s", x.final_vel_world_m_s);
    d.field("final_quaternion_wxyz", x.final_quaternion_wxyz);
    d.field("final_omega_body_rad_s", x.final_omega_body_rad_s);
    d.field("initial_linear_momentum_world_ns", x.initial_linear_momentum_world_ns);
    d.field("final_linear_momentum_world_ns", x.final_linear_momentum_world_ns);
    d.field("initial_angular_momentum_world_nms", x.initial_angular_momentum_world_nms);
    d.field("final_angular_momentum_world_nms", x.final_angular_momentum_world_nms);
    d.field("initial_kinetic_energy_j", x.initial_kinetic_energy_j);
    d.field("final_kinetic_energy_j", x.final_kinetic_energy_j);
    d.field("initial_potential_energy_j", x.initial_potential_energy_j);
    d.field("final_potential_energy_j", x.final_potential_energy_j);
    d.field("initial_total_mechanical_energy_j", x.initial_total_mechanical_energy_j);
    d.field("final_total_mechanical_energy_j", x.final_total_mechanical_energy_j);
    d.field("cumulative_external_work_j", x.cumulative_external_work_j);
    d.field("work_energy_balance_err_j", x.work_energy_balance_err_j);
    d.field("net_force_world_n", x.net_force_world_n);
    d.field("net_torque_about_cog_body_nm", x.net_torque_about_cog_body_nm);
    d.field("final_accel_world_m_s2", x.final_accel_world_m_s2);
    d.field("final_alpha_body_rad_s2", x.final_alpha_body_rad_s2);
    d.field("max_quat_norm_drift", x.max_quat_norm_drift);
    d.field("times_s", x.times_s);
    d.field("positions_m", x.positions_m);
    d.field("quaternions_wxyz", x.quaternions_wxyz);
    d.field("velocities_m_s", x.velocities_m_s);
    d.field("omegas_body_rad_s", x.omegas_body_rad_s);
    d.field("external_work_j", x.external_work_j);
    return d.finish();
}

bool load_flight_telemetry(const std::string &json, const std::string &input_sha256, LiveEvidenceSummary &summary) {
    const auto root = lab::json::parse(json);
    if (!root || !root->is_object()) return false;
    const auto *r = root->find("result");
    if (!r) r = &*root;
    const auto *tel = r->find("telemetry");
    if (!tel || !tel->is_object() || !r->find("status")) return false;
    const auto array = [&](const char *key) {
        const auto *field = tel->find(key);
        return field ? field->as_array() : nullptr;
    };
    const auto *t = array("t"), *q = array("q_wxyz");
    if (!t || t->empty() || !q || q->size() != t->size()) return false;
    LiveEvidenceSummary data;
    const auto *duplicate = r->find("times_s");
    if (duplicate && (!duplicate->as_array() || duplicate->as_array()->size() != t->size())) return false;
    for (std::size_t i = 0; i < t->size(); ++i) {
        double time, copy;
        if (!(*t)[i].try_double(time) || !std::isfinite(time) ||
            (i == 0 ? time != 0.0 : time <= data.traj_t_s.back())) return false;
        if (duplicate && (!duplicate->as_array()->at(i).try_double(copy) || copy != time)) return false;
        data.traj_t_s.push_back(time);
        const auto *quat = (*q)[i].as_array();
        if (!quat || quat->size() != 4) return false;
        std::array<double, 4> orientation{};
        double norm2 = 0.0;
        for (int k = 0; k < 4; ++k) {
            if (!(*quat)[k].try_double(orientation[k])) return false;
            norm2 += orientation[k]*orientation[k];
        }
        if (!std::isfinite(norm2) || std::abs(norm2 - 1.0) > 1e-6) return false;
        data.traj_quat_wxyz.push_back(orientation);
    }
    auto triples = [&](std::array<const char *, 3> keys, auto &out) {
        out.resize(t->size());
        for (int k = 0; k < 3; ++k) {
            const auto *column = array(keys[k]);
            if (!column || column->size() != t->size()) return false;
            for (std::size_t i = 0; i < t->size(); ++i)
                if (!column->at(i).try_double(out[i][k]) || !std::isfinite(out[i][k])) return false;
        }
        return true;
    };
    if (!triples({"x","y","z"}, data.traj_pos_m) || !triples({"vx","vy","vz"}, data.traj_vel_world_m_s)) return false;
    if (tel->find("omega_body_rad_s")) {
        const auto *rates = array("omega_body_rad_s");
        if (!rates || rates->size() != t->size()) return false;
        for (const auto &row : *rates) {
            const auto *items = row.as_array();
            if (!items || items->size() != 3) return false;
            std::array<double, 3> v{};
            for (int k = 0; k < 3; ++k)
                if (!items->at(k).try_double(v[k]) || !std::isfinite(v[k])) return false;
            data.traj_omega_body_rad_s.push_back(v);
        }
    }
    const auto status = r->find("status")->get_string();
    if (status != "completed" && status != "failed" && status != "inconclusive") return false;
    // The desktop worker reports the minimum of the same accepted voltage
    // samples. Fixed-wing playback has no bus measurement.
    const auto *minimum = r->find("min_bus_voltage_v");
    if (minimum || tel->find("v_bus_v")) {
        const auto *samples = array("v_bus_v");
        if (!samples || samples->size() != t->size()) return false;
        double lowest = std::numeric_limits<double>::infinity();
        for (const auto &sample : *samples) {
            double voltage;
            if (!sample.try_double(voltage)) return false;
            lowest = std::min(lowest, voltage);
        }
        double reported;
        if (minimum && (!minimum->try_double(reported) || reported != lowest)) return false;
        data.min_bus_voltage_v = lowest;
    }
    summary.clear_trajectory();
    summary.min_bus_voltage_v = data.min_bus_voltage_v;
    summary.traj_pos_m = std::move(data.traj_pos_m);
    summary.traj_t_s = std::move(data.traj_t_s);
    summary.traj_quat_wxyz = std::move(data.traj_quat_wxyz);
    summary.traj_vel_world_m_s = std::move(data.traj_vel_world_m_s);
    summary.traj_omega_body_rad_s = std::move(data.traj_omega_body_rad_s);
    summary.max_altitude_m = summary.traj_pos_m.front()[2];
    for (const auto &p : summary.traj_pos_m) summary.max_altitude_m = std::max(summary.max_altitude_m, p[2]);
    summary.has_trajectory = true;
    summary.playing = status == "completed" && t->size() > 1;
    summary.duration_s = static_cast<float>(summary.traj_t_s.back());
    summary.flight_input_sha256 = input_sha256;
    if (const auto *cfg = root->find("effective_config")) summary.flight_config_sha256 = lab::json::jcs_sha256_hex(*cfg);
    summary.flight_output_sha256 = lab::json::jcs_sha256_hex(*r);
    summary.flight_dynamics_model = root->find("model") ? root->find("model")->get_string() : "desktop_rk4";
    summary.flight_termination = status;
    summary.validation_status = status == "failed" ? "FAIL" : (status == "completed" ? "DEVELOPMENT" : "INCONCLUSIVE");
    summary.status_detail = "Python flight " + status;
    summary.trajectory_digest_version = 5;
    summary.result_sha256 = WorkerIPC::compute_trajectory_result_digest_v5(summary);
    return true;
}

std::string WorkerIPC::compute_trajectory_result_digest_v5(const LiveEvidenceSummary &x) {
    if (!x.has_trajectory || x.traj_t_s.empty()) return {};
    ScientificDigest d("flight_6dof_trajectory");
    d.field("support", "accepted_time_samples;world_position_m;world_velocity_m/s;body_omega_rad/s;active_Hamilton_wxyz");
    d.field("optional", "empty=unavailable;charge_fraction;pack_degC;cumulative_electrical_J;external_work_J");
    d.field("flight_dynamics_model", x.flight_dynamics_model);
    d.field("flight_input_sha256", x.flight_input_sha256);
    d.field("flight_config_sha256", x.flight_config_sha256);
    d.field("flight_mesh_sha256", x.flight_mesh_sha256);
    d.field("flight_output_sha256", x.flight_output_sha256);
    d.field("flight_termination", x.flight_termination);
    d.field("validation_status", x.validation_status);
    d.field("duration_s", x.duration_s);
    d.field("traj_t_s", x.traj_t_s);
    d.field("traj_pos_m", x.traj_pos_m);
    d.field("traj_quat_wxyz", x.traj_quat_wxyz);
    d.field("traj_vel_world_m_s", x.traj_vel_world_m_s);
    d.field("traj_omega_body_rad_s", x.traj_omega_body_rad_s);
    d.field("traj_soc_fraction", x.traj_soc_fraction);
    d.field("traj_pack_temperature_c", x.traj_pack_temperature_c);
    d.field("traj_electrical_energy_j", x.traj_electrical_energy_j);
    d.field("traj_external_work_j", x.traj_external_work_j);
    return d.finish();
}
} // namespace aerolab
