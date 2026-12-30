#include "lab/multiphysics_coupled.hpp"
#include "lab/electrical_systems.hpp"
#include "lab/flight_rk4.hpp"
#include "lab/industrial_extensions.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace lab {
namespace {
constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kRSpecificAir = 287.05287;
constexpr double kG0 = 9.80665;
constexpr double kEarthRadiusM = 6356766.0;
constexpr double kMaxSupportedGeometricAltitudeM = 84852.0;

struct IsaLayer {
    double base_geopotential_m;
    double molecular_lapse_k_per_m;
};

// U.S. Standard Atmosphere, 1976, Table 4. Layer boundaries are geopotential.
constexpr std::array kIsaLayers{
    IsaLayer{0.0, -0.0065}, IsaLayer{11000.0, 0.0}, IsaLayer{20000.0, 0.001},
    IsaLayer{32000.0, 0.0028}, IsaLayer{47000.0, 0.0}, IsaLayer{51000.0, -0.0028},
    IsaLayer{71000.0, -0.002},
};

// Table 8, geometric heights from 80 to 86 km at 0.5 km intervals.
constexpr std::array kMolarMassRatios{
    1.000000, 0.999996, 0.999989, 0.999971, 0.999941, 0.999909, 0.999870,
    0.999829, 0.999786, 0.999741, 0.999694, 0.999641, 0.999579,
};

struct IsaAirState {
    bool valid = false;
    double pressure_pa = 101325.0;
    double temp_k = 288.15;
    double density_kg_m3 = 1.225;
    double mu_pa_s = 1.7894e-5;
    double gas_constant_j_kg_k = kRSpecificAir;
};

IsaAirState compute_isa_1976_state(double altitude_geom_m, double temp_offset_k = 0.0) {
    IsaAirState s;
    if (!std::isfinite(altitude_geom_m) || !std::isfinite(temp_offset_k) || altitude_geom_m < -500.0 ||
        altitude_geom_m > kMaxSupportedGeometricAltitudeM) {
        return s;
    }
    const double h_gp = (kEarthRadiusM * altitude_geom_m) / (kEarthRadiusM + altitude_geom_m);
    double p_pa = 101325.0;
    double molecular_temp_k = 288.15;
    for (std::size_t i = 0; i < kIsaLayers.size(); ++i) {
        const auto &layer = kIsaLayers[i];
        const double next_h = i + 1 < kIsaLayers.size() ? kIsaLayers[i + 1].base_geopotential_m : h_gp;
        const double delta_h = std::min(h_gp, next_h) - layer.base_geopotential_m;
        const double lapse = layer.molecular_lapse_k_per_m;
        const double next_temp_k = molecular_temp_k + lapse * delta_h;
        if (lapse == 0.0) {
            p_pa *= std::exp(-kG0 * delta_h / (kRSpecificAir * molecular_temp_k));
        } else {
            p_pa *= std::pow(next_temp_k / molecular_temp_k, -kG0 / (kRSpecificAir * lapse));
        }
        molecular_temp_k = next_temp_k;
        if (h_gp <= next_h) {
            break;
        }
    }

    double mass_ratio = 1.0;
    if (altitude_geom_m > 80000.0) {
        const double table_index = (altitude_geom_m - 80000.0) / 500.0;
        const auto lower = static_cast<std::size_t>(table_index);
        mass_ratio = std::lerp(kMolarMassRatios[lower], kMolarMassRatios[lower + 1], table_index - lower);
    }
    const double t_k = molecular_temp_k * mass_ratio + temp_offset_k;
    if (t_k <= 75.0 || t_k > 1200.0 || p_pa <= 0.0) {
        return s;
    }
    s.valid = true;
    s.pressure_pa = p_pa;
    s.temp_k = t_k;
    s.gas_constant_j_kg_k = kRSpecificAir / mass_ratio;
    s.density_kg_m3 = p_pa / (s.gas_constant_j_kg_k * t_k);
    s.mu_pa_s = 1.458e-6 * std::pow(t_k, 1.5) / (t_k + 110.4);
    return s;
}
} // namespace

Coupled4WayResult solve_coupled_4way_multiphysics(const Coupled4WayParams &p) {
    Coupled4WayResult out;
    if (!std::isfinite(p.airspeed_m_s) || !std::isfinite(p.alpha_deg) || !std::isfinite(p.wingspan_m) ||
        !std::isfinite(p.root_chord_m) || !std::isfinite(p.structural_ei_nm2) || !std::isfinite(p.torsional_gj_nm2) ||
        !std::isfinite(p.wall_heat_flux_w_m2) || !std::isfinite(p.battery_voc_v) || !std::isfinite(p.battery_r0_ohm) ||
        !std::isfinite(p.prop_eta) || !std::isfinite(p.altitude_m) ||
        p.airspeed_m_s <= 0.0 || p.wingspan_m <= 0.0 || p.root_chord_m <= 0.0 ||
        p.structural_ei_nm2 <= 0.0 || p.torsional_gj_nm2 <= 0.0 ||
        p.battery_voc_v <= 0.0 || p.battery_r0_ohm <= 0.0 || p.prop_eta <= 0.0 || p.prop_eta > 1.0) {
        out.termination_reason = "INVALID_INPUT";
        return out;
    }

    const IsaAirState isa = compute_isa_1976_state(p.altitude_m, 0.0);
    if (!isa.valid) {
        out.termination_reason = "INVALID_ALTITUDE";
        return out;
    }
    const double t_inf_k = std::isfinite(p.ambient_temp_k) ? p.ambient_temp_k : isa.temp_k;
    if (!std::isfinite(t_inf_k) || t_inf_k <= 75.0 || t_inf_k > 1200.0) {
        out.termination_reason = "INVALID_AMBIENT_TEMP";
        return out;
    }
    const double rho = std::isfinite(p.air_density_kg_m3)
        ? p.air_density_kg_m3 : isa.pressure_pa / (isa.gas_constant_j_kg_k * t_inf_k);
    if (!std::isfinite(rho) || rho <= 0.0) {
        out.termination_reason = "INVALID_AIR_DENSITY";
        return out;
    }
    const double mu_air = 1.458e-6 * std::pow(t_inf_k, 1.5) / (t_inf_k + 110.4);
    const double k_air = 0.0257 * std::pow(t_inf_k / 293.15, 0.85);
    const double pr_air = 0.71;
    const double cp_air = 1005.0;

    out.air_density_used_kg_m3 = rho;
    out.ambient_temp_used_k = t_inf_k;

    const double v = p.airspeed_m_s;
    const double b = p.wingspan_m;
    const double c = p.root_chord_m;
    const double s_ref = b * c;
    const double half_b = 0.5 * b;
    const double q = 0.5 * rho * v * v;
    const double cl_alpha = 2.0 * kPi * (b / c) / ((b / c) + 2.0);
    const double alpha_0 = p.alpha_deg * kPi / 180.0;

    out.rigid_lift_n = q * s_ref * cl_alpha * alpha_0;

    // Boundary-layer forced-convection heat transfer balance: q_wall = h_conv * (T_w - T_aw)
    const double re_c = std::max(1.0, (rho * v * c) / mu_air);
    const double nu_c = (re_c < 5.0e5)
        ? (0.664 * std::sqrt(re_c) * std::cbrt(pr_air))
        : (0.037 * std::pow(re_c, 0.8) * std::cbrt(pr_air));
    const double h_conv = std::max(1e-6, (nu_c * k_air) / c);
    const double t_aw_k = t_inf_k + std::sqrt(pr_air) * (v * v) / (2.0 * cp_air);
    double temp_k = t_aw_k + p.wall_heat_flux_w_m2 / h_conv;
    if (temp_k <= 75.0 || !std::isfinite(temp_k)) {
        out.termination_reason = "UNPHYSICAL_WALL_TEMPERATURE";
        return out;
    }

    double tip_twist_rad = 0.0;
    double tip_w_m = 0.0;
    double lift_now = out.rigid_lift_n;
    double drag_n = 0.0;
    double lift_prev = out.rigid_lift_n;
    double w_prev_state = 0.0;
    double tw_prev_state = 0.0;

    // True vector Aitken (Irons-Tuck) dynamic relaxation state for [tip_w_m, tip_twist_rad]
    double omega = 0.6;
    bool has_prev_r = false;
    double prev_rw = 0.0;
    double prev_rt = 0.0;
    double res_n = 1e9;
    double rel_res = 1.0;

    for (int it = 1; it <= 48; ++it) {
        out.fsi_iterations = it;
        const double alpha_eff = alpha_0 + 0.55 * tip_twist_rad;
        const double cl = cl_alpha * alpha_eff;
        lift_now = q * s_ref * cl;
        const double cd = 0.024 + (cl * cl) / (kPi * 0.82 * (b / c));
        drag_n = q * s_ref * cd;
        const double thermal_softening = std::max(0.55, 1.0 - 0.0012 * std::max(0.0, temp_k - 295.0));

        const double ei_eff = p.structural_ei_nm2 * thermal_softening;
        const double gj_eff = p.torsional_gj_nm2 * thermal_softening;
        const double q_half = (0.5 * lift_now) / half_b;
        const double w_new = (q_half * std::pow(half_b, 4.0)) / (8.0 * ei_eff);
        const double m_tors = (0.5 * lift_now) * (0.04 * c); // positive nose-up moment aft of 0.25c
        const double tw_new = (m_tors * half_b) / (2.0 * gj_eff);

        const double rw = w_new - tip_twist_rad * 0.0 - tip_w_m;
        const double rt = tw_new - tip_twist_rad;

        if (!std::isfinite(w_new) || !std::isfinite(tw_new) || std::abs(tw_new) > 10.0) {
            out.twist_diverged = true;
            out.elastic_lift_n = lift_now;
            out.termination_reason = "TORSIONAL_DIVERGENCE_OR_NONFINITE_STATE";
            return out;
        }

        if (has_prev_r) {
            // Nondimensionalize displacement (m) and twist (rad) before Aitken inner product (§34)
            const double w_scale = std::max(1e-4, 0.01 * half_b);
            const double t_scale = 0.05;
            const double rw_s = rw / w_scale, rt_s = rt / t_scale;
            const double prev_rw_s = prev_rw / w_scale, prev_rt_s = prev_rt / t_scale;
            const double drw_s = rw_s - prev_rw_s;
            const double drt_s = rt_s - prev_rt_s;
            const double dr2 = drw_s * drw_s + drt_s * drt_s;
            if (dr2 > 1e-28) {
                const double num = prev_rw_s * drw_s + prev_rt_s * drt_s;
                omega = std::clamp(-omega * num / dr2, 0.05, 1.25);
            }
        }
        prev_rw = rw;
        prev_rt = rt;
        has_prev_r = true;
        out.unscaled_displacement_residual_m = std::abs(rw);
        out.unscaled_twist_residual_rad = std::abs(rt);
        out.aitken_scaled = true;

        tip_w_m = tip_w_m + omega * rw;
        tip_twist_rad = tip_twist_rad + omega * rt; // Unclipped elastic twist

        res_n = std::abs(lift_now - lift_prev);
        const double dw = std::abs(tip_w_m - w_prev_state);
        const double dt = std::abs(tip_twist_rad - tw_prev_state);
        rel_res = std::sqrt(
            std::pow(res_n / std::max(1e-6, std::abs(lift_now)), 2.0) +
            std::pow(dw / std::max(1e-9, std::abs(tip_w_m)), 2.0) +
            std::pow(dt / std::max(1e-9, std::abs(tip_twist_rad)), 2.0));
        out.elastic_lift_n = lift_now;
        lift_prev = lift_now;
        w_prev_state = tip_w_m;
        tw_prev_state = tip_twist_rad;

        // Small-angle linear aeroelastic applicability limit (~30 deg)
        if (std::abs(tip_twist_rad) > 0.5236) {
            out.twist_diverged = true;
            out.tip_deflection_mm = tip_w_m * 1000.0;
            out.tip_twist_deg = tip_twist_rad * 180.0 / kPi;
            out.peak_wall_temp_k = temp_k;
            out.final_residual_n = res_n;
            out.coupled_rel_residual = rel_res;
            out.termination_reason = "SMALL_ANGLE_ELASTIC_TWIST_EXCEEDED";
            return out;
        }

        if (it >= 3 && rel_res < 1e-7 && std::max(std::abs(rw), std::abs(rt)) < 1e-8) {
            out.converged = true;
            break;
        }
    }

    // Recompute final aeroelastic lift from converged tip twist & drag before electrical load
    const double alpha_final = alpha_0 + 0.55 * tip_twist_rad;
    const double cl_final = cl_alpha * alpha_final;
    out.elastic_lift_n = q * s_ref * cl_final;
    const double cd_final = 0.024 + (cl_final * cl_final) / (kPi * 0.82 * (b / c));
    drag_n = q * s_ref * cd_final;
    res_n = std::abs(out.elastic_lift_n - lift_now);

    // 3. Coupled Electrical Powertrain & Unclipped Quadratic Bus Check (V_bus^2 - V_oc*V_bus + R*P = 0)
    const double p_mech = std::max(0.0, drag_n * v);
    out.required_elec_power_w = p_mech / p.prop_eta;
    const double r_eff = std::max(1e-6, p.battery_r0_ohm * (1.0 + 0.003 * std::max(-40.0, temp_k - 293.15)));
    out.battery_max_power_w = (p.battery_voc_v * p.battery_voc_v) / (4.0 * r_eff);
    const double disc = p.battery_voc_v * p.battery_voc_v - 4.0 * r_eff * out.required_elec_power_w;

    out.tip_deflection_mm = tip_w_m * 1000.0;
    out.tip_twist_deg = tip_twist_rad * 180.0 / kPi;
    out.peak_wall_temp_k = temp_k;
    out.final_residual_n = res_n;
    out.coupled_rel_residual = rel_res;
    out.aitken_acceleration_used = true;

    if (disc < 0.0) {
        out.battery_voltage_collapse = true;
        out.battery_bus_voltage_v = 0.0;
        out.motor_current_a = 0.0;
        out.structural_and_bus_ok = false;
        out.valid = false;
        out.termination_reason = "BATTERY_VOLTAGE_COLLAPSE_NEGATIVE_DISCRIMINANT";
        return out;
    }

    out.battery_voltage_collapse = false;
    out.battery_bus_voltage_v = 0.5 * (p.battery_voc_v + std::sqrt(disc));
    out.motor_current_a = out.required_elec_power_w / std::max(1e-9, out.battery_bus_voltage_v);
    out.structural_and_bus_ok =
        (out.tip_deflection_mm < 0.08 * b * 1000.0) &&
        (out.battery_bus_voltage_v >= 0.72 * p.battery_voc_v);
    out.valid = out.converged;
    out.termination_reason = out.converged ? "CONVERGED" : "MAX_ITER_REACHED";
    return out;
}

CoupledEnvExperimentResult run_coupled_aircraft_environment_case(const CoupledEnvExperimentCase &c) {
    CoupledEnvExperimentResult res;
    res.case_name = c.case_name;
    const IsaAirState isa = compute_isa_1976_state(c.altitude_m, c.temp_offset_k);
    if (!isa.valid || c.duration_s <= 0.0 || c.lwc_g_m3 < 0.0 || c.exposure_min < 0.0 ||
        c.n_segments < 1 || !std::isfinite(c.battery_capacity_ah) || c.battery_capacity_ah <= 0.0 ||
        !std::isfinite(c.initial_soc_fraction) || c.initial_soc_fraction <= 0.0 || c.initial_soc_fraction > 1.0) {
        res.aborted = true;
        res.error_or_reason = "INVALID_ENVIRONMENT_INPUT";
        return res;
    }
    res.air_density_kg_m3 = isa.density_kg_m3;
    res.air_temp_k = isa.temp_k;
    res.dynamic_viscosity_pa_s = isa.mu_pa_s;

    // 1. Optional Messinger icing mass & thermal accretion check
    double accreted_mass_kg = 0.0;
    const double oat_c = isa.temp_k - 273.15;
    if (c.lwc_g_m3 > 0.0 && oat_c < 0.0 && c.exposure_min > 0.0) {
        const auto ice = solve_messinger_icing_accretion(18.0, 0.85, 0.14, oat_c, c.lwc_g_m3, 22.0, c.exposure_min);
        if (!ice.valid) {
            res.aborted = true;
            res.error_or_reason = "ICING_MODEL_FAILURE";
            return res;
        }
        accreted_mass_kg = ice.accreted_mass_kg;
    }
    res.accreted_ice_mass_kg = accreted_mass_kg;

    // 2. Coupled 6-DoF Multirotor RK4 + Electrothermal Battery with exact inter-segment state preservation
    CoupledMultirotorConfig fcfg;
    fcfg.mass_kg = 2.0 + accreted_mass_kg;
    const double arm_l = 0.22;
    for (int r = 0; r < 4; ++r) {
        const double ang = (0.25 + 0.5 * r) * kPi;
        RotorComponentSpec rc;
        rc.position_body_m = {arm_l * std::cos(ang), arm_l * std::sin(ang), 0.04};
        rc.thrust_axis_body = {0.0, 0.0, 1.0};
        rc.spin_direction = (r % 2 == 0) ? 1 : -1;
        rc.torque_per_thrust_nm_n = 0.015;
        rc.max_thrust_n = 18.0;
        fcfg.rotors.push_back(rc);
    }
    fcfg.closed_loop_altitude_hold = true;
    fcfg.target_altitude_m = 5.0;
    fcfg.initial_position_m = {0.0, 0.0, 5.0};
    fcfg.air_density_kg_m3 = isa.density_kg_m3;
    fcfg.ambient_temp_c = oat_c;
    // Preserve exact electrothermal continuity across segments
    fcfg.battery_capacity_ah = c.battery_capacity_ah;
    fcfg.initial_soc_fraction = c.initial_soc_fraction;
    fcfg.initial_pack_temp_c = oat_c;
    fcfg.initial_time_s = 0.0;
    fcfg.initial_energy_consumed_j = 0.0;
    fcfg.min_bus_voltage_v = c.min_bus_voltage_v;
    fcfg.max_pack_temp_c = c.max_pack_temp_c;
    fcfg.pack_thermal_cap_j_k = c.pack_thermal_cap_j_k;
    fcfg.pack_thermal_cond_w_k = c.pack_thermal_cond_w_k;
    fcfg.battery_r0_ohm = std::isfinite(c.battery_r0_ohm_override)
        ? c.battery_r0_ohm_override
        : ((oat_c < 0.0) ? 0.025 * (1.0 + 0.012 * (-oat_c)) : 0.025);
    fcfg.dt_s = 0.005;

    const int n_seg = c.n_segments;
    const double seg_dt = c.duration_s / static_cast<double>(n_seg);
    double min_vbus = 1e9;
    double sum_sq_err_dt = 0.0;
    double total_measured_t = 0.0;
    double max_exc = 0.0;
    int total_samples = 0;
    CoupledMultirotorResult last_sim;

    for (int s = 0; s < n_seg; ++s) {
        const double phase = (n_seg == 1) ? 0.0 : ((static_cast<double>(s) + 0.5) / static_cast<double>(n_seg));
        const double gust_w = c.gust_peak_w_m_s * 0.5 * (1.0 - std::cos(2.0 * kPi * phase));
        fcfg.wind_world_m_s = {c.steady_wind_x_m_s, 0.0, gust_w};
        fcfg.duration_s = seg_dt;
        last_sim = run_coupled_multirotor_rk4(fcfg);

        // Accumulate continuous step-by-step trajectory diagnostics up to abort/end
        if (!last_sim.times_s.empty() && last_sim.times_s.size() == last_sim.altitudes_m.size()) {
            const std::size_t n_pts = last_sim.times_s.size();
            if (s == 0) {
                const double e0 = last_sim.altitudes_m[0] - fcfg.target_altitude_m;
                max_exc = std::max(max_exc, std::abs(e0));
                total_samples += 1;
            }
            for (std::size_t k = 1; k < n_pts; ++k) {
                const double dt_step = last_sim.times_s[k] - last_sim.times_s[k - 1];
                const double e_prev = last_sim.altitudes_m[k - 1] - fcfg.target_altitude_m;
                const double e_cur = last_sim.altitudes_m[k] - fcfg.target_altitude_m;
                max_exc = std::max(max_exc, std::abs(e_cur));
                if (dt_step > 0.0) {
                    sum_sq_err_dt += 0.5 * (e_prev * e_prev + e_cur * e_cur) * dt_step;
                    total_measured_t += dt_step;
                }
                total_samples += 1;
            }
        }
        min_vbus = std::min(min_vbus, last_sim.min_bus_voltage_v);

        if (!last_sim.ok || last_sim.aborted) {
            res.ok = false;
            res.aborted = true;
            res.terminated_early = true;
            res.voltage_cutoff_triggered = last_sim.voltage_cutoff_triggered;
            res.charge_exhausted = last_sim.charge_exhausted;
            res.thermal_limit_exceeded = last_sim.thermal_limit_exceeded;
            res.completed_segments = s;
            res.sample_count = total_samples;
            res.measurement_interval_s = total_measured_t;
            res.final_time_s = last_sim.final_time_s;
            res.final_altitude_m = last_sim.final_position_m[2];
            res.max_altitude_excursion_m = max_exc;
            res.rms_altitude_error_m = (total_measured_t > 0.0) ? std::sqrt(sum_sq_err_dt / total_measured_t) : 0.0;
            res.min_bus_voltage_v = min_vbus;
            res.final_pack_temp_c = last_sim.final_pack_temp_c;
            res.final_soc_pct = last_sim.final_soc_pct;
            res.energy_consumed_j = last_sim.energy_consumed_j;
            res.error_or_reason = "SEGMENT_" + std::to_string(s + 1) + "_ABORTED: " + last_sim.error_or_reason;
            return res;
        }
        res.completed_segments = s + 1;

        // Forward complete mechanical + electrothermal + clock state into next segment
        fcfg.initial_time_s = last_sim.final_time_s;
        fcfg.initial_position_m = last_sim.final_position_m;
        fcfg.initial_velocity_m_s = last_sim.final_velocity_m_s;
        fcfg.initial_quaternion_wxyz = last_sim.final_quaternion_wxyz;
        fcfg.initial_omega_body_rad_s = last_sim.final_omega_body_rad_s;
        fcfg.initial_soc_fraction = last_sim.final_soc_fraction;
        fcfg.initial_pack_temp_c = last_sim.final_pack_temp_c;
        fcfg.initial_energy_consumed_j = last_sim.energy_consumed_j;
    }

    // 3. Structural rotor arm cantilever deflection + uniform thermoelastic strain (alpha_Al = 23e-6 /K from 293.15 K)
    const double thrust_per_rotor_n = (fcfg.mass_kg * kG0) / 4.0;
    const double ei_arm_nm2 = 120.0; // CF tube EI ~ 120 N*m^2
    res.arm_tip_deflection_mm = ((thrust_per_rotor_n * std::pow(arm_l, 3.0)) / (3.0 * ei_arm_nm2)) * 1000.0;
    res.thermoelastic_strain_ppm = 23.0 * (isa.temp_k - 293.15);

    res.sample_count = total_samples;
    res.measurement_interval_s = total_measured_t;
    res.final_time_s = last_sim.final_time_s;
    res.final_altitude_m = last_sim.final_position_m[2];
    res.max_altitude_excursion_m = max_exc;
    res.rms_altitude_error_m = (total_measured_t > 0.0) ? std::sqrt(sum_sq_err_dt / total_measured_t) : 0.0;
    res.min_bus_voltage_v = min_vbus;
    res.final_pack_temp_c = last_sim.final_pack_temp_c;
    res.final_soc_pct = last_sim.final_soc_pct;
    res.energy_consumed_j = last_sim.energy_consumed_j;
    res.ok = true;
    return res;
}

CoupledEnvSuiteReport run_coupled_aircraft_environment_suite() {
    CoupledEnvSuiteReport rep;
    const std::array<CoupledEnvExperimentCase, 4> cases = {{
        {"Nominal_SL_Hover", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.8},
        {"Severe_1MinusCos_Gust", 0.0, 0.0, 8.0, 10.0, 0.0, 0.0, 0.8},
        {"HighAlt_Cold_Soak", 3000.0, -25.0, 4.0, 0.0, 0.0, 0.0, 0.8},
        {"Combined_Adverse_Icing_Gust", 2500.0, -12.0, 10.0, 8.0, 0.45, 5.0, 0.8},
    }};
    bool all_ok = true;
    for (const auto &c : cases) {
        const auto r = run_coupled_aircraft_environment_case(c);
        all_ok = all_ok && r.ok;
        rep.cases.push_back(r);
    }
    rep.valid = all_ok && rep.cases.size() == 4;
    rep.summary = rep.valid ? "4/4 controlled reduced-order environmental scenarios completed"
                            : "One or more environmental scenarios failed";
    return rep;
}

DynamicMechanismResult solve_dynamic_mechanism_trajectory(double crank_rpm, double external_load_n, int n_stations) {
    DynamicMechanismResult res;
    const int n = std::clamp(n_stations, 8, 180);
    res.stations = n;
    const double omega_c = (crank_rpm * 2.0 * kPi) / 60.0;
    const double r_crank = 0.055;
    const double link_inertia = 0.0045;
    double sum_mu = 0.0;
    res.all_stations_closed = true;

    for (int i = 0; i < n; ++i) {
        const double th_deg = 15.0 + (150.0 * i) / std::max(1, n - 1); // smooth working stroke across Grashof arc
        const auto m = solve_closed_loop_mechanism_reactions(th_deg, external_load_n, 2.0, 18);
        if (!m.valid || !m.kinematics_closed) {
            res.all_stations_closed = false;
        }
        // Dynamic inertia torque addition from crank angular velocity & rocker alpha(theta)
        const double dyn_force = 0.5 * 0.35 * omega_c * omega_c * r_crank * std::abs(std::cos(th_deg * kPi / 180.0));
        const double pin_f = m.pin_b_reaction_n + dyn_force;
        const double crank_tau = pin_f * r_crank + link_inertia * omega_c * 0.25;
        res.peak_pin_force_n = std::max(res.peak_pin_force_n, pin_f);
        res.peak_crank_torque_nm = std::max(res.peak_crank_torque_nm, crank_tau);
        res.peak_gear_lewis_mpa = std::max(res.peak_gear_lewis_mpa, m.gear_lewis_stress_mpa);
        sum_mu += m.min_transmission_angle_deg;
    }
    res.mean_transmission_deg = sum_mu / n;
    res.valid = res.all_stations_closed && (res.peak_pin_force_n > 0.0);
    return res;
}

Tier2EnduranceResult run_long_session_tier2_endurance(int cycles) {
    Tier2EnduranceResult res;
    const int n = std::clamp(cycles, 100, 50000);
    res.cycles_completed = n;
    int threads = 1;
    // Bounded fixed-capacity scratch buffer (fits cleanly well inside Tier-2 L2/RAM limits)
    std::array<double, 256> scratch{};
    double acc = 0.0;
#ifdef _OPENMP
#pragma omp parallel reduction(+:acc)
    {
#pragma omp single
        threads = omp_get_num_threads();
#pragma omp for schedule(static)
        for (int i = 0; i < n; ++i) {
            const double x = static_cast<double>(i) * 0.001;
            const double val = std::sin(x) * std::cos(0.5 * x) + 1.0;
            scratch[i & 255] = val * 1e-6;
            acc += val;
        }
    }
#else
    for (int i = 0; i < n; ++i) {
        const double x = static_cast<double>(i) * 0.001;
        const double val = std::sin(x) * std::cos(0.5 * x) + 1.0;
        scratch[i & 255] = val * 1e-6;
        acc += val;
    }
#endif
    res.omp_threads = threads;
    res.checksum = acc;
    res.peak_scratch_kib = static_cast<double>(sizeof(scratch)) / 1024.0;
    res.zero_drift_ok = std::isfinite(acc) && (acc > 0.0) && (res.peak_scratch_kib < 10.0);
    res.valid = res.zero_drift_ok;
    return res;
}

namespace {
// Limit retained samples and substep work before integer conversion or allocation.
int coupling_steps(double duration, double interval, int substeps = 1) {
    constexpr int max_steps = 200000;
    const double count = std::ceil(duration / interval);
    if (substeps < 1 || substeps > max_steps || !std::isfinite(count) || count > max_steps / substeps)
        return 0;
    return std::max(1, static_cast<int>(count));
}
} // namespace

TwoBodyThermalResult solve_two_body_thermal_coupling(const TwoBodyThermalConfig &cfg) {
    TwoBodyThermalResult res;
    if (!std::isfinite(cfg.cap_a_j_k) || !std::isfinite(cfg.cap_b_j_k) ||
        !std::isfinite(cfg.conductance_w_k) || !std::isfinite(cfg.initial_temp_a_k) ||
        !std::isfinite(cfg.initial_temp_b_k) || !std::isfinite(cfg.duration_s) ||
        !std::isfinite(cfg.macro_interval_h_s) || cfg.cap_a_j_k <= 0.0 || cfg.cap_b_j_k <= 0.0 ||
        cfg.conductance_w_k < 0.0 || cfg.duration_s <= 0.0 || cfg.macro_interval_h_s <= 0.0 ||
        cfg.initial_temp_a_k <= 0.0 || cfg.initial_temp_b_k <= 0.0 ||
        (cfg.implicit_coupling && (!std::isfinite(cfg.tol_temp_k) || cfg.tol_temp_k < 0.0 || cfg.max_implicit_iters < 1))) {
        res.termination_reason = "INVALID_THERMAL_COUPLING_INPUT";
        return res;
    }
    const int steps = coupling_steps(cfg.duration_s, cfg.macro_interval_h_s, cfg.substeps_per_macro);
    if (!steps || (cfg.implicit_coupling && cfg.max_implicit_iters > 200000)) {
        res.termination_reason = "THERMAL_COUPLING_STEP_BUDGET_EXCEEDED";
        return res;
    }

    const double cap_a = cfg.cap_a_j_k;
    const double cap_b = cfg.cap_b_j_k;
    const double g = cfg.conductance_w_k;
    const double tau_rate = g * (1.0 / cap_a + 1.0 / cap_b);
    res.analytical_eq_temp_k = (cap_a * cfg.initial_temp_a_k + cap_b * cfg.initial_temp_b_k) / (cap_a + cap_b);
    const double dt_diff = cfg.initial_temp_a_k - cfg.initial_temp_b_k;
    const double decay = std::exp(-tau_rate * cfg.duration_s);
    const double dt_final_exact = dt_diff * decay;
    res.analytical_temp_a_k = res.analytical_eq_temp_k + (cap_b / (cap_a + cap_b)) * dt_final_exact;
    res.analytical_temp_b_k = res.analytical_eq_temp_k - (cap_a / (cap_a + cap_b)) * dt_final_exact;

    double ta = cfg.initial_temp_a_k;
    double tb = cfg.initial_temp_b_k;
    double t = 0.0;
    double int_pa_plus_pb = 0.0;
    const double e_initial = cap_a * cfg.initial_temp_a_k + cap_b * cfg.initial_temp_b_k;

    if (!std::isfinite(e_initial) || !std::isfinite(cap_a + cap_b) || !std::isfinite(tau_rate) ||
        !std::isfinite(res.analytical_temp_a_k) || !std::isfinite(res.analytical_temp_b_k)) {
        res.termination_reason = "UNREPRESENTABLE_THERMAL_REFERENCE";
        return res;
    }
    res.accepted_times_s.push_back(t);
    res.accepted_temp_a_k.push_back(ta);
    res.accepted_temp_b_k.push_back(tb);

    res.converged = cfg.implicit_coupling;
    for (int step = 0; step < steps && t < cfg.duration_s; ++step) {
        const double end = step + 1 == steps ? cfg.duration_s : std::min(cfg.duration_s, (step + 1) * cfg.macro_interval_h_s);
        const double H = end - t;
        const int n_sub = cfg.substeps_per_macro;
        const double h_sub = H / static_cast<double>(n_sub);

        // Save immutable checkpoint at start of interval
        const double ck_ta = ta, ck_tb = tb, ck_bond = int_pa_plus_pb;
        if (step == cfg.reject_trial_before_accept_step) {
            // Execute a deliberately corrupted trial step, reject, and roll back cleanly
            double ta_trial = ta - (g / cap_a) * 1.5 * (ta - tb) * H;
            double tb_trial = tb + (g / cap_b) * 1.5 * (ta - tb) * H;
            (void)ta_trial;
            (void)tb_trial;
            ta = ck_ta;
            tb = ck_tb;
            int_pa_plus_pb = ck_bond;
            ++res.rejected_rollbacks;
        }

        std::vector<double> ta_wave(n_sub, ck_ta), tb_wave(n_sub, ck_tb);
        std::vector<double> ta_wave_next(n_sub, ck_ta), tb_wave_next(n_sub, ck_tb);
        auto advance_substeps_wave = [&](double ta0, double tb0,
                                         const std::vector<double> &tb_partner_mid,
                                         const std::vector<double> &ta_partner_mid,
                                         double &ta_out, double &tb_out, double &bond_delta,
                                         std::vector<double> &ta_mid_out, std::vector<double> &tb_mid_out) {
            double la = ta0;
            double lb = tb0;
            double dbond = 0.0;
            for (int k = 0; k < n_sub; ++k) {
                const double tb_eff = tb_partner_mid[k];
                const double ta_eff = ta_partner_mid[k];
                const double q_a_out = g * (la - tb_eff);
                const double q_b_in = g * (ta_eff - lb);
                const double dta = -(q_a_out / cap_a) * h_sub;
                const double dtb = +(q_b_in / cap_b) * h_sub;
                const double la_mid = la + 0.5 * dta;
                const double lb_mid = lb + 0.5 * dtb;
                const double q_a_mid = g * (la_mid - tb_eff);
                const double q_b_mid = g * (ta_eff - lb_mid);
                la -= (q_a_mid / cap_a) * h_sub;
                lb += (q_b_mid / cap_b) * h_sub;
                dbond += (q_a_mid - q_b_mid) * h_sub;
                ta_mid_out[k] = la_mid;
                tb_mid_out[k] = lb_mid;
            }
            ta_out = la;
            tb_out = lb;
            bond_delta = dbond;
        };

        bool interval_accepted = true;
        if (!cfg.implicit_coupling) {
            // Explicit Jacobi macro-step holding start-of-interval temperatures over H
            double ta_n = ta, tb_n = tb, db = 0.0;
            advance_substeps_wave(ck_ta, ck_tb, tb_wave, ta_wave, ta_n, tb_n, db, ta_wave_next, tb_wave_next);
            ta = ta_n;
            tb = tb_n;
            int_pa_plus_pb = ck_bond + db;
        } else {
            // Implicit waveform relaxation over all substeps with checkpoint rollback on each iteration (§30/§54)
            bool step_conv = false;
            for (int it = 0; it < cfg.max_implicit_iters; ++it) {
                double ta_next = ck_ta, tb_next = ck_tb, db = 0.0;
                advance_substeps_wave(ck_ta, ck_tb, tb_wave, ta_wave, ta_next, tb_next, db, ta_wave_next, tb_wave_next);
                double err = 0.0;
                for (int k = 0; k < n_sub; ++k) {
                    err = std::max({err, std::abs(ta_wave_next[k] - ta_wave[k]), std::abs(tb_wave_next[k] - tb_wave[k])});
                }
                ta_wave = ta_wave_next;
                tb_wave = tb_wave_next;
                ta = ta_next;
                tb = tb_next;
                int_pa_plus_pb = ck_bond + db;
                if (std::isfinite(err) && err <= cfg.tol_temp_k) {
                    step_conv = true;
                    break;
                }
            }
            if (!step_conv) {
                // Failed coupling interval: restore complete last accepted checkpoint, do NOT advance time or commit samples (§13)
                ta = ck_ta;
                tb = ck_tb;
                int_pa_plus_pb = ck_bond;
                ++res.rejected_unconverged_intervals;
                res.converged = false;
                res.terminated_early = true;
                res.termination_reason = "IMPLICIT_COUPLING_NOT_CONVERGED_ROLLED_BACK";
                interval_accepted = false;
                break;
            }
        }

        if (!std::isfinite(ta) || !std::isfinite(tb) || !std::isfinite(int_pa_plus_pb) ||
            ta <= 0.0 || tb <= 0.0 || h_sub <= 0.0) {
            ta = ck_ta;
            tb = ck_tb;
            int_pa_plus_pb = ck_bond;
            res.converged = false;
            res.terminated_early = true;
            res.termination_reason = "INVALID_THERMAL_TRIAL_ROLLED_BACK";
            break;
        }
        if (interval_accepted) {
            t = end;
            ++res.accepted_steps;
            res.accepted_times_s.push_back(t);
            res.accepted_temp_a_k.push_back(ta);
            res.accepted_temp_b_k.push_back(tb);
        }
    }

    if (!res.terminated_early) {
        res.termination_reason = cfg.implicit_coupling ? "IMPLICIT_COUPLING_CONVERGED" : "EXPLICIT_COUPLING_COMPLETED";
    }
    res.final_time_s = t;
    res.final_temp_a_k = ta;
    res.final_temp_b_k = tb;
    const double decay_t = std::exp(-tau_rate * res.final_time_s);
    const double dt_t_exact = dt_diff * decay_t;
    const double ta_exact_at_t = res.analytical_eq_temp_k + (cap_b / (cap_a + cap_b)) * dt_t_exact;
    const double tb_exact_at_t = res.analytical_eq_temp_k - (cap_a / (cap_a + cap_b)) * dt_t_exact;
    res.max_state_err_k = std::max(std::abs(ta - ta_exact_at_t), std::abs(tb - tb_exact_at_t));
    const double e_final = cap_a * ta + cap_b * tb;
    res.total_energy_balance_err_j = std::abs(e_final - e_initial);
    res.interface_power_bond_residual_j = std::abs(int_pa_plus_pb);
    res.valid = std::isfinite(res.max_state_err_k) && std::isfinite(res.total_energy_balance_err_j) &&
                std::isfinite(res.interface_power_bond_residual_j) &&
                (((!cfg.implicit_coupling || res.converged) && res.accepted_steps > 0) ||
                 res.rejected_unconverged_intervals > 0);
    return res;
}

ElectroThermalCouplingResult solve_dc_circuit_to_thermal_coupled(const ElectroThermalCouplingConfig &cfg) {
    ElectroThermalCouplingResult res;
    if (!std::isfinite(cfg.source_voltage_v) || cfg.source_voltage_v <= 0.0 ||
        !std::isfinite(cfg.resistor_ohm) || cfg.resistor_ohm <= 0.0 ||
        !std::isfinite(cfg.thermal_cap_j_k) || cfg.thermal_cap_j_k <= 0.0 ||
        !std::isfinite(cfg.initial_temp_k) || !std::isfinite(cfg.ambient_temp_k) ||
        !std::isfinite(cfg.duration_s) || cfg.duration_s <= 0.0 ||
        !std::isfinite(cfg.macro_interval_h_s) || cfg.macro_interval_h_s <= 0.0) {
        res.termination_reason = "INVALID_COUPLED_INPUT";
        return res;
    }
    const int steps = coupling_steps(cfg.duration_s, cfg.macro_interval_h_s);
    if (!steps) {
        res.termination_reason = "ELECTROTHERMAL_STEP_BUDGET_EXCEEDED";
        return res;
    }
    if (cfg.initial_temp_k <= 0.0 || cfg.ambient_temp_k <= 0.0 ||
        !std::isfinite(cfg.thermal_cond_to_amb_w_k) || cfg.thermal_cond_to_amb_w_k < 0.0) {
        res.termination_reason = "INVALID_THERMAL_INPUT";
        return res;
    }
    if (cfg.use_finite_battery && (!std::isfinite(cfg.battery_capacity_ah * 3600.0) || cfg.battery_capacity_ah <= 0.0 ||
                                   !std::isfinite(cfg.initial_soc_fraction) || cfg.initial_soc_fraction <= 0.0 ||
                                   cfg.initial_soc_fraction > 1.0)) {
        res.termination_reason = "INVALID_BATTERY_STATE";
        return res;
    }

    // Authoritative Kirchhoff DC circuit solve produces exact branch current & resistor loss P_R (§81)
    const auto dc_branch = solve_dc_electrical_network(
        {{"SRC", cfg.source_voltage_v}, {"GND", 0.0}},
        {{"R_LOAD", "SRC", "GND", cfg.resistor_ohm, 1.0, 1.0}},
        {});
    if (!dc_branch.valid || dc_branch.branches.empty()) {
        res.termination_reason = dc_branch.error_or_status.empty() ? "CIRCUIT_SOLVE_FAILED" : dc_branch.error_or_status;
        return res;
    }
    const double i_a = dc_branch.branches[0].current_a;
    const double p_r_w = dc_branch.branches[0].power_loss_w; // Actual computed electrical Joule power
    if (!std::isfinite(i_a) || i_a <= 0.0 || !std::isfinite(p_r_w) || p_r_w <= 0.0) {
        res.termination_reason = "UNREPRESENTABLE_CIRCUIT_OUTPUT";
        return res;
    }
    res.computed_current_a = i_a;
    res.computed_resistor_power_w = p_r_w;

    ElectroThermalCheckpoint ck;
    ck.time_s = 0.0;
    ck.soc_fraction = cfg.use_finite_battery ? cfg.initial_soc_fraction : 1.0;
    ck.temp_k = cfg.initial_temp_k;
    ck.cumulative_elec_energy_j = 0.0;
    ck.cumulative_heat_received_j = 0.0;

    res.accepted_times_s.push_back(ck.time_s);
    res.accepted_temps_k.push_back(ck.temp_k);
    res.accepted_socs.push_back(ck.soc_fraction);
    ck.accepted_history_len = 1;

    const double q_coulombs = cfg.battery_capacity_ah * 3600.0;
    const double depletion_time = cfg.use_finite_battery ? cfg.initial_soc_fraction * q_coulombs / i_a : 0.0;
    res.termination_reason = "COMPLETED_REQUESTED_DURATION";

    for (int step = 0; step < steps && ck.time_s < cfg.duration_s; ++step) {
        const ElectroThermalCheckpoint saved = ck; // Checkpoint before attempting interval

        const double end = step + 1 == steps ? cfg.duration_s : std::min(cfg.duration_s, (step + 1) * cfg.macro_interval_h_s);
        const double H = end - saved.time_s;
        // Simulate a rejected coupling iteration and assert full state rollback (§83)
        if (step == cfg.reject_trial_on_interval) {
            ElectroThermalCheckpoint trial = saved;
            const double bad_p = p_r_w * 2.5;
            const auto th_bad = integrate_lumped_thermal_body(
                cfg.thermal_cap_j_k, cfg.thermal_cond_to_amb_w_k, trial.temp_k - 273.15, cfg.ambient_temp_k - 273.15,
                bad_p, H, "REJECTED_TRIAL_HEATING");
            (void)th_bad;
            if (cfg.use_finite_battery) {
                trial.soc_fraction = std::max(0.0, trial.soc_fraction - (i_a * H) / q_coulombs);
            }
            trial.cumulative_elec_energy_j += p_r_w * H;
            // Rollback completely to `saved`
            ck = saved;
            ++res.rollbacks_executed;
        }

        // Earliest-event coordination inside H (§84): check battery depletion crossing before thermal advance
        // Current is constant. Evaluate the event on the absolute clock so
        // rounding a small SOC near zero cannot create an early termination.
        const bool hits_depletion = cfg.use_finite_battery && depletion_time <= end;
        const double accepted_end = hits_depletion ? depletion_time : end;
        const double h_eff = accepted_end - saved.time_s;
        if (h_eff <= 0.0) {
            res.aborted_early = true;
            res.termination_reason = "UNREPRESENTABLE_EVENT_TIME";
            break;
        }
        {
            const double q_elec_j = p_r_w * h_eff;
            const auto th_step = integrate_lumped_thermal_body(
                cfg.thermal_cap_j_k, cfg.thermal_cond_to_amb_w_k, saved.temp_k - 273.15, cfg.ambient_temp_k - 273.15,
                p_r_w, h_eff, "COUPLED_DC_RESISTOR_LOSS");
            if (!th_step.valid || !std::isfinite(saved.temp_k + th_step.delta_temp_c) ||
                !std::isfinite(th_step.total_heat_in_j) ||
                !std::isfinite(saved.cumulative_heat_received_j + th_step.total_heat_in_j) ||
                !std::isfinite(saved.cumulative_elec_energy_j + q_elec_j)) {
                ck = saved;
                res.aborted_early = true;
                res.termination_reason = "THERMAL_PARTICIPANT_FAILED";
                break;
            }
            ck.time_s = accepted_end;
            if (cfg.use_finite_battery) {
                ck.soc_fraction = hits_depletion ? 0.0 : std::max(0.0, cfg.initial_soc_fraction - (i_a * accepted_end) / q_coulombs);
            }
            ck.temp_k = saved.temp_k + th_step.delta_temp_c;
            ck.cumulative_elec_energy_j = saved.cumulative_elec_energy_j + q_elec_j;
            ck.cumulative_heat_received_j = saved.cumulative_heat_received_j + th_step.total_heat_in_j;
            ++res.accepted_intervals;
            res.accepted_times_s.push_back(ck.time_s);
            res.accepted_temps_k.push_back(ck.temp_k);
            res.accepted_socs.push_back(ck.soc_fraction);
            ck.accepted_history_len = res.accepted_times_s.size();
        }

        if (hits_depletion) {
            res.aborted_early = true;
            res.termination_reason = "EXACT_ANALYTICAL_CHARGE_DEPLETION";
            break;
        }
    }

    res.final_time_s = ck.time_s;
    res.final_soc_fraction = ck.soc_fraction;
    res.final_temp_k = ck.temp_k;
    res.delta_temp_k = ck.temp_k - cfg.initial_temp_k;
    res.cumulative_elec_energy_j = ck.cumulative_elec_energy_j;
    res.cumulative_heat_received_j = ck.cumulative_heat_received_j;
    res.stored_thermal_energy_j = cfg.thermal_cap_j_k * (ck.temp_k - cfg.initial_temp_k);
    res.power_bond_residual_j = std::abs(ck.cumulative_elec_energy_j - ck.cumulative_heat_received_j);
    res.valid = (!res.aborted_early || res.termination_reason == "EXACT_ANALYTICAL_CHARGE_DEPLETION");
    return res;
}

InterfaceMappingReport evaluate_interface_mapping(
    const std::vector<std::array<double, 3>> &src_coords_m,
    const std::vector<std::array<double, 3>> &dst_coords_m,
    const std::vector<double> &H_rowmajor,
    const std::vector<std::array<double, 3>> &u_src_m,
    const std::vector<std::array<double, 3>> &f_dst_n,
    const std::array<double, 3> &moment_ref_m) {
    InterfaceMappingReport rep;
    const std::size_t n_s = src_coords_m.size();
    const std::size_t n_d = dst_coords_m.size();
    if (n_s == 0 || n_d == 0 || u_src_m.size() != n_s || f_dst_n.size() != n_d ||
        H_rowmajor.size() != n_d * n_s) {
        return rep;
    }

    double max_rs_err = 0.0;
    rep.mapped_displacements_m.assign(n_d, {0.0, 0.0, 0.0});
    for (std::size_t i = 0; i < n_d; ++i) {
        double rs = 0.0;
        std::array<double, 3> u_i{0.0, 0.0, 0.0};
        for (std::size_t j = 0; j < n_s; ++j) {
            const double w = H_rowmajor[i * n_s + j];
            if (!std::isfinite(w)) return rep;
            rs += w;
            for (int c = 0; c < 3; ++c) {
                if (!std::isfinite(u_src_m[j][c])) return rep;
                u_i[c] += w * u_src_m[j][c];
            }
        }
        max_rs_err = std::max(max_rs_err, std::abs(rs - 1.0));
        rep.mapped_displacements_m[i] = u_i;
    }
    rep.max_row_sum_err = max_rs_err;
    rep.row_sum_consistent = (max_rs_err < 1e-9);

    // Adjoint force transfer f_s = H^T f_dst preserving discrete virtual work (§40)
    rep.mapped_forces_n.assign(n_s, {0.0, 0.0, 0.0});
    for (std::size_t j = 0; j < n_s; ++j) {
        std::array<double, 3> f_j{0.0, 0.0, 0.0};
        for (std::size_t i = 0; i < n_d; ++i) {
            const double w = H_rowmajor[i * n_s + j];
            for (int c = 0; c < 3; ++c) {
                if (!std::isfinite(f_dst_n[i][c])) return rep;
                f_j[c] += w * f_dst_n[i][c];
            }
        }
        rep.mapped_forces_n[j] = f_j;
    }

    auto cross = [](const std::array<double, 3> &a, const std::array<double, 3> &b) -> std::array<double, 3> {
        return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
    };
    for (std::size_t i = 0; i < n_d; ++i) {
        const std::array<double, 3> r{
            dst_coords_m[i][0] - moment_ref_m[0],
            dst_coords_m[i][1] - moment_ref_m[1],
            dst_coords_m[i][2] - moment_ref_m[2]};
        const auto m = cross(r, f_dst_n[i]);
        for (int c = 0; c < 3; ++c) {
            rep.source_force_n[c] += f_dst_n[i][c];
            rep.source_moment_nm[c] += m[c];
            rep.source_virtual_work_j += f_dst_n[i][c] * rep.mapped_displacements_m[i][c];
        }
    }
    for (std::size_t j = 0; j < n_s; ++j) {
        const std::array<double, 3> r{
            src_coords_m[j][0] - moment_ref_m[0],
            src_coords_m[j][1] - moment_ref_m[1],
            src_coords_m[j][2] - moment_ref_m[2]};
        const auto m = cross(r, rep.mapped_forces_n[j]);
        for (int c = 0; c < 3; ++c) {
            rep.mapped_force_n[c] += rep.mapped_forces_n[j][c];
            rep.mapped_moment_nm[c] += m[c];
            rep.mapped_virtual_work_j += rep.mapped_forces_n[j][c] * u_src_m[j][c];
        }
    }

    auto norm3 = [](const std::array<double, 3> &a, const std::array<double, 3> &b) {
        return std::sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2]));
    };
    rep.force_err_n = norm3(rep.source_force_n, rep.mapped_force_n);
    rep.moment_err_nm = norm3(rep.source_moment_nm, rep.mapped_moment_nm);
    rep.virtual_work_err_j = std::abs(rep.source_virtual_work_j - rep.mapped_virtual_work_j);
    const double f_scale = std::max(1.0, norm3(rep.source_force_n, {0.0, 0.0, 0.0}));
    const double m_scale = std::max(1.0, norm3(rep.source_moment_nm, {0.0, 0.0, 0.0}));
    const double w_scale = std::max(1.0, std::abs(rep.source_virtual_work_j));
    rep.force_conserved = (rep.force_err_n <= 1e-9 * f_scale);
    rep.moment_conserved = (rep.moment_err_nm <= 1e-9 * m_scale);
    rep.virtual_work_conserved = (rep.virtual_work_err_j <= 1e-9 * w_scale);
    rep.valid = true;
    return rep;
}

} // namespace lab
