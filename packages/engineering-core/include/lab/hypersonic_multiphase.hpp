#pragma once

#include <string>
#include <vector>

namespace lab {

struct HypersonicRealGasParams {
    double mach = 12.0;
    double altitude_km = 48.0;
    double nose_radius_m = 0.18;
    double half_cone_deg = 12.0;
    double body_length_m = 3.2;
    double surface_emissivity = 0.85;
    double wall_catalytic_efficiency = 1.0; // 1.0=fully catalytic Fay-Riddell, 0.1=non-catalytic SiC TPS
};

struct HypersonicRealGasResult {
    bool valid = false;
    double gamma_eff = 1.4;
    double freestream_rho_kg_m3 = 0.0;
    double freestream_t_k = 250.0;
    double ideal_gas_stagnation_t_k = 0.0;
    double real_gas_stagnation_t_k = 0.0; // Park 2-T + equilibrium dissociation lowers peak T vs calorically perfect
    double stagnation_pressure_kpa = 0.0;
    double normal_shock_density_ratio = 6.0;
    double y_n2 = 0.767;
    double y_o2 = 0.233;
    double y_no = 0.0;
    double y_o_atom = 0.0;
    double y_n_atom = 0.0;
    double fay_riddell_conv_w_cm2 = 0.0;
    double tauber_sutton_rad_w_cm2 = 0.0;
    double total_stagnation_heat_w_cm2 = 0.0;
    double radiation_eq_wall_temp_k = 0.0;
    double mod_newtonian_cd_forebody = 0.0;
};

HypersonicRealGasResult evaluate_hypersonic_real_gas(const HypersonicRealGasParams &p);

struct VofPlaningParams {
    double hull_length_m = 1.45;
    double beam_m = 0.24;
    double deadrise_deg = 18.0;
    double trim_deg = 5.5;
    double speed_m_s = 14.0;
    double water_density_kg_m3 = 1025.0;
    int nx = 40;
    int nz = 16;
};

struct VofPlaningResult {
    bool valid = false;
    double froude_beam = 0.0;
    double savitsky_lift_n = 0.0;
    double vof_hydro_lift_n = 0.0;
    double vof_hydro_drag_n = 0.0;
    double lift_difference_pct_of_reference = 0.0; // Absolute difference from the local Savitsky-form estimate.
    double spray_root_wetting_m = 0.0;
    double wave_crest_m = 0.0;
    std::vector<double> free_surface_eta_m;
};

// Development screen with prescribed surface elevation and local load correlations.
VofPlaningResult solve_vof_seaplane_planing(const VofPlaningParams &p);

struct HygrothermalCreepParams {
    double fiber_stress_mpa = 220.0;
    double transverse_stress_mpa = 28.0;
    double temp_c = 135.0;
    double moisture_pct = 1.1; // absorbed equilibrium weight % moisture in CFRP matrix
    double exposure_hours = 2000.0;
};

struct HygrothermalCreepResult {
    bool valid = false;
    double hygro_swelling_strain_ue = 0.0;
    double thermal_mismatch_stress_mpa = 0.0;
    double wet_tg_margin_c = 0.0;
    double norton_creep_strain_ue = 0.0;
    double net_safety_factor = 1.0;
    bool durability_ok = true;
};

HygrothermalCreepResult evaluate_hygrothermal_creep(const HygrothermalCreepParams &p);

} // namespace lab
