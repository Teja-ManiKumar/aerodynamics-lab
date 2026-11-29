#pragma once

namespace lab {

struct HumanScaleParams {
    int mode = 0; // 0 = human_scale_evtol, 1 = human_powered_aircraft, 2 = human_bio_wing_study
    double pilot_mass_kg = 60.0;              // Explicitly occupant-only assumption (never total takeoff mass)
    double airframe_apparatus_mass_kg = 82.0; // Cockpit cage, harness, seat attenuator, booms
    double energy_propulsion_mass_kg = 48.0;  // Batteries / drive motors / wiring
    double brs_pack_mass_kg = 12.0;           // Ballistic parachute recovery canister
    int rotor_count = 8;                      // Redundant multirotor actuators
    double rotor_diameter_m = 1.65;
    double rotor_rpm = 1850.0;
    double wingspan_m = 28.0;                 // Used for winged HPA / bio-human study
    double wing_area_m2 = 24.0;
    double l_over_d = 32.0;                   // Daedalus-class glide ratio for HPA mode
    double cruise_speed_m_s = 7.2;
    double max_total_thrust_n = 4200.0;
    double battery_voltage_v = 400.0;
    double battery_capacity_ah = 45.0;
    double brs_canopy_area_m2 = 105.0;        // Knacke Parachute Recovery Systems manual sizing
    double brs_cd = 0.82;
    double deploy_altitude_m = 80.0;
    double deploy_speed_m_s = 16.0;
    double seat_stroke_m = 0.28;              // Energy-absorbing seat crush distance
    double seat_efficiency = 0.72;
    double max_occupant_gz = 15.0;            // NASA SP-3006 Eiband tolerance envelope
    double human_muscle_cap_w = 380.0;        // Continuous athletic human power cap
    double air_density_kg_m3 = 1.225;
};

struct HumanScaleResult {
    bool valid = false;
    double total_mass_kg = 0.0;
    double weight_n = 0.0;
    double nominal_tw = 0.0;
    double n_minus_1_tw = 0.0;
    double n_minus_2_tw = 0.0;
    double hover_or_cruise_power_w = 0.0;
    double bus_current_a = 0.0;
    double endurance_min = 0.0;
    double brs_sink_speed_m_s = 0.0;
    double brs_opening_shock_g = 0.0;
    double brs_min_deploy_alt_m = 0.0;
    double seat_impact_gz = 0.0;
    bool n_minus_1_ok = false;
    bool brs_recovery_ok = false;
    bool eiband_gz_ok = false;
    bool human_power_feasible = false;
    bool all_modeled_gates_ok = false;
};

HumanScaleResult evaluate_human_scale_flight(const HumanScaleParams &p);

} // namespace lab
