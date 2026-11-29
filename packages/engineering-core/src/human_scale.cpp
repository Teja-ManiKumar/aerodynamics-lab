#include "lab/human_scale.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace lab {
namespace {
constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kGravity = 9.80665;
} // namespace

HumanScaleResult evaluate_human_scale_flight(const HumanScaleParams &p) {
    HumanScaleResult out{};
    if (!std::isfinite(p.pilot_mass_kg) || p.pilot_mass_kg < 35.0 ||
        !std::isfinite(p.airframe_apparatus_mass_kg) || p.airframe_apparatus_mass_kg <= 5.0 ||
        !std::isfinite(p.air_density_kg_m3) || p.air_density_kg_m3 <= 0.05) {
        return out;
    }

    const double extra_mass = std::max(0.0, p.energy_propulsion_mass_kg) + std::max(0.0, p.brs_pack_mass_kg);
    out.total_mass_kg = p.pilot_mass_kg + p.airframe_apparatus_mass_kg + extra_mass;
    out.weight_n = out.total_mass_kg * kGravity;

    const double rho = p.air_density_kg_m3;
    const int nr = std::max(1, p.rotor_count);

    if (p.mode == 0) {
        // Human-scale powered eVTOL / multirotor: momentum induced power + N-1 / N-2 rotor-out margin
        const double r = std::max(0.15, p.rotor_diameter_m * 0.5);
        const double disk_area = static_cast<double>(nr) * kPi * r * r;
        const double eta_fm = 0.74;
        const double ideal_p = out.weight_n * std::sqrt(out.weight_n / std::max(0.05, 2.0 * rho * disk_area));
        out.hover_or_cruise_power_w = ideal_p / eta_fm + 450.0;
        out.nominal_tw = p.max_total_thrust_n / out.weight_n;
        out.n_minus_1_tw = (nr >= 2) ? (out.nominal_tw * static_cast<double>(nr - 1) / static_cast<double>(nr)) : 0.0;
        out.n_minus_2_tw = (nr >= 3) ? (out.nominal_tw * static_cast<double>(nr - 2) / static_cast<double>(nr)) : 0.0;
        out.n_minus_1_ok = (nr >= 4) && (out.n_minus_1_tw >= 1.08);
        out.human_power_feasible = true; // Powered electric bus (not muscle driven)
    } else if (p.mode == 1) {
        // Human-powered fixed-wing aircraft (MIT Daedalus / Gossamer Albatross momentum/glide power)
        const double v = std::max(2.0, p.cruise_speed_m_s);
        const double drag_n = out.weight_n / std::max(2.0, p.l_over_d);
        out.hover_or_cruise_power_w = (drag_n * v) / 0.85; // Drive chain + high-efficiency prop
        out.nominal_tw = out.weight_n / out.weight_n;
        out.n_minus_1_tw = 1.0; // Fixed-wing passive glide redundancy
        out.n_minus_2_tw = 1.0;
        out.n_minus_1_ok = (p.l_over_d >= 12.0);
        out.human_power_feasible = (out.hover_or_cruise_power_w <= p.human_muscle_cap_w);
    } else {
        // Mode 2: Human-scale flapping / bio-human hover study (evaluated cleanly, fails muscle cap honestly)
        const double b = std::max(1.0, p.wingspan_m);
        const double disk_area = kPi * (0.5 * b) * (0.5 * b);
        const double ideal_p = out.weight_n * std::sqrt(out.weight_n / std::max(0.05, 2.0 * rho * disk_area));
        out.hover_or_cruise_power_w = ideal_p / 0.62;
        out.nominal_tw = (p.human_muscle_cap_w / std::max(1.0, out.hover_or_cruise_power_w));
        out.n_minus_1_tw = 0.0;
        out.n_minus_2_tw = 0.0;
        out.n_minus_1_ok = false;
        out.human_power_feasible = (out.hover_or_cruise_power_w <= p.human_muscle_cap_w);
    }

    const double v_bus = std::max(24.0, p.battery_voltage_v);
    out.bus_current_a = out.hover_or_cruise_power_w / v_bus;
    const double usable_wh = v_bus * std::max(0.0, p.battery_capacity_ah) * 0.85;
    out.endurance_min = (p.mode == 0 && out.hover_or_cruise_power_w > 1.0)
                            ? (usable_wh / out.hover_or_cruise_power_w) * 60.0
                            : ((p.mode == 1 && out.human_power_feasible) ? 180.0 : 0.0);

    // Ballistic Recovery System (BRS) Parachute Sizing & Opening Shock (Knacke Manual)
    const double cd_s = std::max(0.5, p.brs_canopy_area_m2 * p.brs_cd);
    out.brs_sink_speed_m_s = std::sqrt((2.0 * out.weight_n) / (rho * cd_s));
    const double q_deploy = 0.5 * rho * p.deploy_speed_m_s * p.deploy_speed_m_s;
    constexpr double kOpeningFactorCx = 1.40;
    out.brs_opening_shock_g = (q_deploy * cd_s * kOpeningFactorCx) / std::max(1.0, out.weight_n);
    out.brs_min_deploy_alt_m = std::max(25.0, p.deploy_speed_m_s * 1.35 + 1.8 * out.brs_sink_speed_m_s);

    // Crashworthiness seat-stroke attenuation against NASA SP-3006 Eiband +Gz tolerance
    const double stroke = std::max(0.04, p.seat_stroke_m * std::clamp(p.seat_efficiency, 0.35, 0.95));
    out.seat_impact_gz = (out.brs_sink_speed_m_s * out.brs_sink_speed_m_s) / (2.0 * kGravity * stroke);

    out.brs_recovery_ok = (out.brs_sink_speed_m_s <= 6.5) && (p.deploy_altitude_m >= out.brs_min_deploy_alt_m);
    out.eiband_gz_ok = (out.seat_impact_gz <= p.max_occupant_gz) && (out.brs_opening_shock_g <= p.max_occupant_gz);

    out.all_modeled_gates_ok = out.n_minus_1_ok && out.brs_recovery_ok && out.eiband_gz_ok && out.human_power_feasible &&
                               (p.mode != 0 || out.nominal_tw >= 1.35);
    out.valid = true;
    return out;
}

} // namespace lab
