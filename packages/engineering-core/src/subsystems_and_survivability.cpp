#include "lab/subsystems_and_survivability.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace lab {
namespace {
constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kGravity = 9.80665;
} // namespace

AircraftSubsystemsResult evaluate_aircraft_subsystems(const AircraftSubsystemsParams &p) {
    AircraftSubsystemsResult out{};
    if (p.touchdown_mass_kg <= 0.1 || p.oleo_stroke_m <= 0.02 || p.hyd_pressure_bar <= 1.0) {
        return out;
    }
    const double p_pa = p.hyd_pressure_bar * 1.0e5;
    const double q_m3_s = p.hyd_flow_l_min / 60000.0;
    out.hyd_pump_power_kw = (p_pa * q_m3_s / 0.85) / 1000.0;
    const double act_force_n = p_pa * (p.actuator_area_cm2 * 1.0e-4);
    out.actuator_margin = (act_force_n * p.actuator_lever_m) / std::max(1.0, p.actuator_hinge_moment_nm);

    // ECS Ram/Vapor Cooling capacity minus avionics heat + Electro-thermal ice protection (18 kW/m2)
    const double ecs_cap_kw = 7.5 + 0.00018 * std::max(0.0, p.flight_alt_m);
    out.ecs_cooling_margin_kw = ecs_cap_kw - p.avionics_heat_kw;
    out.deicing_power_kw = std::max(0.0, p.icing_area_m2) * 16.5;

    // Fuel tank fundamental longitudinal slosh mode (Housner) + OBIGGS < 12% O2 + HV BMS check
    out.fuel_slosh_hz =
        (1.0 / (2.0 * kPi)) * std::sqrt((kPi * kGravity / std::max(0.1, p.tank_length_m)) * std::tanh(1.1));
    out.obiggs_inert_ok = (p.ullage_o2_pct <= 12.0);
    out.bms_balance_ok = (p.bms_max_cell_mv_delta <= 40.0);

    // Oleo-pneumatic gear stroke load factor & carbon-carbon brake energy
    out.oleo_load_factor_g = (p.sink_speed_m_s * p.sink_speed_m_s) / (2.0 * kGravity * p.oleo_stroke_m * 0.78);
    out.brake_energy_mj = (0.5 * p.touchdown_mass_kg * p.touchdown_speed_m_s * p.touchdown_speed_m_s) / 1.0e6;
    out.landing_stop_dist_m = (p.touchdown_speed_m_s * p.touchdown_speed_m_s) / (2.0 * 0.48 * kGravity);

    out.subsystems_ok = (out.actuator_margin >= 1.25) && (out.ecs_cooling_margin_kw >= 0.5) && out.obiggs_inert_ok &&
                        out.bms_balance_ok && (out.oleo_load_factor_g <= 3.5);
    out.valid = true;
    return out;
}

SignaturesEmcResult evaluate_signatures_and_emc(const SignaturesEmcParams &p) {
    SignaturesEmcResult out{};
    if (p.frontal_area_m2 <= 1e-4 || p.radar_freq_ghz <= 0.05) {
        return out;
    }
    double rcs = p.frontal_area_m2 * 1.8;
    if (p.faceted_shaping) rcs *= 0.08;
    if (p.s_duct_intake) rcs *= 0.25;
    if (p.internal_bay) rcs *= 0.35;
    // Aspect angle spike around broadside (90 deg) vs nose-on (0 deg)
    const double asp_rad = p.aspect_deg * (kPi / 180.0);
    rcs *= (0.4 + 2.2 * std::pow(std::sin(asp_rad), 4.0));
    // Quarter-wave / dielectric-magnetic RAM attenuation (dB)
    const double ram_db = std::min(22.0, p.ram_thickness_mm * 5.2 * std::sqrt(p.radar_freq_ghz / 10.0));
    rcs *= std::pow(10.0, -ram_db / 10.0);
    out.rcs_m2 = std::max(1e-5, rcs);
    out.rcs_dbsm = 10.0 * std::log10(out.rcs_m2);

    // Stefan-Boltzmann band-integrated IR plume + shielded nozzle reduction
    const double t_k = p.exhaust_temp_c + 273.15;
    const double emiss = p.ir_shielded_nozzle ? 0.32 : 0.90;
    out.ir_intensity_w_sr = (emiss * 5.67037e-8 * std::pow(t_k, 4.0) * p.nozzle_area_m2) / kPi;

    // Radar equation & EW Jamming Burn-Through range
    const double p_r_diff_db = p.radar_erp_dbw - p.jammer_erp_dbw;
    out.rwr_detect_km = 65.0 * std::pow(std::max(1e-4, out.rcs_m2) / 0.1, 0.25);
    out.burn_through_km = std::sqrt(std::max(0.01, std::pow(10.0, (p_r_diff_db - 22.0) / 10.0) * out.rcs_m2));
    out.chaff_endurance_s = static_cast<double>(std::max(0, p.chaff_flare_packs)) * 1.5;

    // SAE ARP5412 200kA Lightning action-integral foil Joule heating & HIRF induced harness voltage
    const double action_i2t = std::pow(p.lightning_ka / 200.0, 2.0) * 2.0e6;
    out.lightning_temp_rise_c = (action_i2t * 0.012) / std::max(25.0, p.emf_mesh_g_m2);
    out.hirf_induced_v = 120.0 * std::pow(10.0, -p.cable_shield_db / 20.0);
    out.lightning_emc_ok = (out.lightning_temp_rise_c <= 180.0) && (out.hirf_induced_v <= 5.0);
    out.valid = true;
    return out;
}

FaultTolHmiMroResult evaluate_ft_hmi_and_mro(const FaultTolHmiMroParams &p) {
    FaultTolHmiMroResult out{};
    if (p.frame_budget_ms <= 0.1 || p.lru_mtbf_hours <= 1.0) {
        return out;
    }
    if (p.voter_channels >= 3) {
        double vals[4] = {p.ch1_val, p.ch2_val, p.ch3_val, p.ch4_val};
        const int n = (p.voter_channels >= 4) ? 4 : 3;
        std::sort(vals, vals + n);
        const double med = (n == 3) ? vals[1] : 0.5 * (vals[1] + vals[2]);
        out.voted_output = med;
        out.faulted_channel_isolated =
            (std::abs(p.ch3_val - med) > p.fault_tol_threshold) && (std::abs(p.ch1_val - med) <= p.fault_tol_threshold);
    } else {
        out.voted_output = p.ch3_val; // Simplex passes the single faulted sensor straight through!
        out.faulted_channel_isolated = false;
    }

    const double total_exec = p.wcet_exec_ms + (p.aes256_gcm_c2 ? 0.6 : 0.0);
    out.wcet_margin_pct = ((p.frame_budget_ms - total_exec) / p.frame_budget_ms) * 100.0;
    out.deterministic_wcet_ok = (out.wcet_margin_pct >= 15.0) && (p.c2_latency_ms <= 50.0);
    out.raim_spoof_ok = (p.gnss_sats_visible >= 6);

    // Zero-zero ejection seat vertical height at tail fin station (~0.45s travel vs tail height)
    const double eject_h = p.eject_vel_m_s * 0.42 - 0.5 * kGravity * 0.42 * 0.42;
    out.ejection_tail_clear = (eject_h > p.fin_height_m * 0.85) && (p.seat_over_nose_fov_deg >= 11.0) && (p.gsuit_max_gz >= 7.5);

    // MRO Series/LRU MTBF, MTTR, Galvanic & PDM/PLM + Physical Acceptance Readiness Gate
    out.system_mtbf_hours = p.lru_mtbf_hours / static_cast<double>(std::max(1, p.series_lrus));
    out.mttr_minutes = p.lru_swap_min + 12.0;
    out.galvanic_corrosion_risk = p.cfrp_bare_al_contact;
    out.recyclability_pct = 74.0;
    // This calculation receives no artifact, platform results or custodian
    // receipts. Leave the release, parity and physical gates closed.
    out.scenario_plm_prerequisites_met = !p.plm_checked_out && p.plm_has_verification_digest;
    out.valid = true;
    return out;
}

} // namespace lab
