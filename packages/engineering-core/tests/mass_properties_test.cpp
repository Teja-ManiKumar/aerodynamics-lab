#include "lab/mass_properties.hpp"
#include "lab/flight_rk4.hpp"
#include "lab/bioinspired.hpp"
#include "lab/whole_aircraft.hpp"
#include "lab/multiphysics_and_rockets.hpp"
#include "lab/standard_library.hpp"
#include "lab/mechanical_mates.hpp"
#include "lab/human_scale.hpp"
#include "lab/flight_sciences_ext.hpp"
#include "lab/controls_and_systems.hpp"
#include "lab/subsystems_and_survivability.hpp"
#include "lab/viscous_3d_cfd.hpp"
#include "lab/nonlinear_fea.hpp"
#include "lab/spatial_bvh.hpp"
#include "lab/thermal_physics.hpp"
#include "lab/test_assert.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

int main() {
    const std::array<lab::MassPoint, 2> parts = {{{2.0, {1e9, 0.0, -1.0}},
                                               {1.0, {1e9 + 3.0, 0.0, 2.0}}}};
    const auto result = lab::combine_mass_points(parts);
    if (result.mass_kg != 3.0 || std::abs(result.center_of_mass_m[0] - (1e9 + 1.0)) > 1e-7
        || std::abs(result.center_of_mass_m[2]) > 1e-14) {
        std::cerr << "Mass combination disagrees with the analytical result\n";
        return 1;
    }
    for (const double mass : {0.0, -1.0, std::numeric_limits<double>::infinity()}) {
        const std::array<lab::MassPoint, 1> invalid = {{{mass, {0.0, 0.0, 0.0}}}};
        try {
            lab::combine_mass_points(invalid);
            return 2;
        } catch (const std::invalid_argument &) {
        }
    }
    try {
        lab::combine_mass_points({});
        return 3;
    } catch (const std::invalid_argument &) {
    }

    // P0A-020: datum transform and rotor clearance checks
    const double s = std::sqrt(0.5);
    const lab::Vector3 rotated = lab::transform_point_wxyz({1.0, 2.0, 3.0}, {s, 0.0, 0.0, s}, {0.5, 0.0, 0.0});
    if (std::abs(rotated[0] - 1.0) > 1e-12 || std::abs(rotated[1] - 2.5) > 1e-12 || std::abs(rotated[2] - 3.0) > 1e-12) {
        std::cerr << "Datum transform disagrees with 90 deg yaw analytic point\n";
        return 4;
    }
    const std::array<lab::RotorDisk, 2> clear_rotors = {{{{0.0, 0.0, 0.0}, 0.15}, {{0.35, 0.0, 0.0}, 0.15}}};
    const auto clear_res = lab::evaluate_rotor_pair_clearance(clear_rotors, 0.02);
    if (!clear_res.clear || std::abs(clear_res.minimum_tip_clearance_m - 0.05) > 1e-12) {
        std::cerr << "Clearance check disagrees with expected 0.05 m tip gap\n";
        return 5;
    }
    const std::array<lab::RotorDisk, 2> overlap_rotors = {{{{0.0, 0.0, 0.0}, 0.20}, {{0.30, 0.0, 0.0}, 0.20}}};
    const auto overlap_res = lab::evaluate_rotor_pair_clearance(overlap_rotors, 0.02);
    if (overlap_res.clear || std::abs(overlap_res.minimum_tip_clearance_m + 0.10) > 1e-12) {
        std::cerr << "Overlap clearance check disagrees with expected -0.10 m overlap\n";
        return 6;
    }

    std::cout << "Engineering mass-property and clearance checks passed\n";

    // Tier-0 / Mobile C++20 6-DoF RK4 verification: stationary hover, wind drag shift, propulsion abort
    lab::MultirotorSimConfig hover_cfg;
    hover_cfg.mass_kg = 2.0;
    hover_cfg.max_total_thrust_n = 72.0;
    hover_cfg.initial_altitude_m = 2.0;
    hover_cfg.target_altitude_m = 2.0;
    hover_cfg.duration_s = 0.2;
    const auto hover_res = lab::run_multirotor_rk4(hover_cfg);
    if (!hover_res.ok || hover_res.aborted || std::abs(hover_res.final_position_m[2] - 2.0) > 1e-9) {
        std::cerr << "C++20 RK4 stationary hover drifted beyond 1e-9 m\n";
        return 7;
    }
    lab::MultirotorSimConfig wind_cfg = hover_cfg;
    wind_cfg.wind_world_m_s = {5.0, 0.0, 0.0};
    const auto wind_res = lab::run_multirotor_rk4(wind_cfg);
    if (wind_res.final_position_m[0] <= 0.0) {
        std::cerr << "C++20 RK4 wind drag did not shift X position\n";
        return 8;
    }
    lab::MultirotorSimConfig over_cfg = hover_cfg;
    over_cfg.target_altitude_m = 50.0;
    const auto over_res = lab::run_multirotor_rk4(over_cfg);
    if (!over_res.aborted) {
        std::cerr << "C++20 RK4 over-thrust demand failed to abort cleanly\n";
        return 9;
    }
    std::cout << "C++20 6-DoF RK4 multirotor kernel checks passed\n";

    // The initial rate derivative must obey the full rigid-body angular
    // momentum equation even when a pure pitch moment drives coupled axes.
    {
        lab::FixedWingSimConfig cfg;
        cfg.target_altitude_m = cfg.initial_altitude_m;
        cfg.duration_s = cfg.dt_s = 1e-6;
        const std::array<double, 9> inertia{0.09, 0.015, 0.02, 0.015, 0.14, 0.01, 0.02, 0.01, 0.18};
        cfg.inertia_tensor_kg_m2 = inertia;
        const auto result = lab::run_fixed_wing_rk4(cfg);
        LAB_CHECK(result.ok && !result.aborted && result.omegas_body_rad_s.size() == 2);
        const auto &q0 = result.quaternions_wxyz.front();
        const double alpha = -2.0 * std::atan2(q0[2], q0[0]);
        const auto aero = lab::evaluate_fixed_wing_aero_frd(cfg,
            {cfg.initial_airspeed_m_s * std::cos(alpha), 0.0, -cfg.initial_airspeed_m_s * std::sin(alpha)},
            {0.0, 0.0, 0.0}, 0.0, 0.0, 0.0, 0.0);
        LAB_CHECK(aero.applicable);
        const auto &omega = result.omegas_body_rad_s.back();
        for (int axis = 0; axis < 3; ++axis) {
            const double angular_momentum_rate = (inertia[axis * 3] * omega[0] +
                inertia[axis * 3 + 1] * omega[1] + inertia[axis * 3 + 2] * omega[2]) / cfg.dt_s;
            LAB_CHECK(std::abs(angular_momentum_rate - aero.torque_body_nm[axis]) < 1e-5);
        }
        LAB_CHECK(std::abs(omega[0] / cfg.dt_s) > 0.01 && std::abs(omega[2] / cfg.dt_s) > 0.01);
        // Explicit malformed or physically impossible tensors must fail before integration.
        for (const auto &bad : {std::array<double, 9>{0.09, 0.1, 0, 0, 0.14, 0, 0, 0, 0.18},
                                std::array<double, 9>{0.09, 0, 0, 0, 0, 0, 0, 0, 0.18},
                                std::array<double, 9>{0.09, 0, 0, 0, 0.14, 0, 0, 0, 0.4}}) {
            cfg.inertia_tensor_kg_m2 = bad;
            bool refused = false;
            try { (void)lab::run_fixed_wing_rk4(cfg); }
            catch (const std::invalid_argument &) { refused = true; }
            LAB_CHECK(refused);
        }
    }

    // A uniform horizontal wind changes ground speed and displacement. The
    // initial airspeed, air-relative trajectory and attitude remain identical.
    {
        lab::FixedWingSimConfig calm_cfg;
        calm_cfg.duration_s = 0.2;
        const auto calm = lab::run_fixed_wing_rk4(calm_cfg);
        auto wind_cfg = calm_cfg;
        wind_cfg.wind_world_m_s = {-3.0, 4.0, 0.0};
        const auto wind = lab::run_fixed_wing_rk4(wind_cfg);
        LAB_CHECK(calm.ok && wind.ok && !calm.aborted && !wind.aborted);
        LAB_CHECK(calm.times_s == wind.times_s && calm.times_s.size() > 2);
        for (std::size_t i = 0; i < calm.times_s.size(); ++i) {
            for (int axis = 0; axis < 3; ++axis) {
                LAB_CHECK(std::abs(wind.velocities_m_s[i][axis] - calm.velocities_m_s[i][axis]
                                   - wind_cfg.wind_world_m_s[axis]) < 1e-10);
                LAB_CHECK(std::abs(wind.positions_m[i][axis] - calm.positions_m[i][axis]
                                   - wind_cfg.wind_world_m_s[axis] * calm.times_s[i]) < 1e-10);
                LAB_CHECK(std::abs(wind.omegas_body_rad_s[i][axis] - calm.omegas_body_rad_s[i][axis]) < 1e-10);
            }
            for (int component = 0; component < 4; ++component) {
                LAB_CHECK(std::abs(wind.quaternions_wxyz[i][component] - calm.quaternions_wxyz[i][component]) < 1e-10);
            }
        }
    }

    // Phase 1 C++20 bio-inspired strip BEMT convergence, morphing, flex aeroelastic, Savitsky, and 1S RK4 checks
    lab::FlappingParams fp16;
    fp16.n_strips = 16;
    const auto fres16 = lab::evaluate_flapping_strip_bemt(fp16);
    lab::FlappingParams fp64 = fp16;
    fp64.n_strips = 64;
    const auto fres64 = lab::evaluate_flapping_strip_bemt(fp64);
    if (!fres16.valid || !fres64.valid || fres16.hover_tw < 1.05 ||
        std::abs(fres16.mean_lift_n - fres64.mean_lift_n) / std::max(1e-6, fres64.mean_lift_n) > 0.02) {
        std::cerr << "Flapping strip BEMT hover or strip convergence check failed\n";
        return 10;
    }
    const auto mp = lab::evaluate_morphing_stability({});
    if (!mp.valid || mp.effective_span_m >= 1.15 || mp.yaw_damping_coeff <= 0.04) {
        std::cerr << "Morphing stability evaluation failed\n";
        return 11;
    }
    lab::FlexBeamParams flex_ok;
    const auto f_ok = lab::evaluate_compliant_flex_aeroelastic(flex_ok);
    lab::FlexBeamParams flex_fail = flex_ok;
    flex_fail.applied_cycles = 500000;
    const auto f_fail = lab::evaluate_compliant_flex_aeroelastic(flex_fail);
    if (!f_ok.structural_ok || f_fail.structural_ok) {
        std::cerr << "Compliant flex beam fatigue gate failed\n";
        return 12;
    }
    const auto sea = lab::evaluate_savitsky_seaplane({});
    if (!sea.valid || !sea.planing_or_buoyant_ok || sea.hydro_lift_n <= 0.0) {
        std::cerr << "Savitsky seaplane check failed\n";
        return 13;
    }
    lab::MultirotorSimConfig mav_1s;
    mav_1s.mass_kg = 0.032;
    mav_1s.n_rotors = 2;
    mav_1s.max_total_thrust_n = 0.50;
    mav_1s.nominal_bus_voltage_v = 3.85;
    mav_1s.min_bus_voltage_v = 3.20;
    mav_1s.pack_r0_ohm = 0.065;
    mav_1s.current_per_n_a = 8.0;
    mav_1s.duration_s = 0.4;
    const auto mav_res = lab::run_multirotor_rk4(mav_1s);
    if (!mav_res.ok || mav_res.aborted) {
        std::cerr << "1S micro-flapper 6-DoF RK4 trajectory aborted unexpectedly\n";
        return 14;
    }
    std::cout << "Phase 1 C++20 flapping, morphing, flex aeroelastic, Savitsky, and 1S RK4 checks passed\n";

    // Phase 3 & Creator Whole-Aircraft C++20 checks: coupled jet cycle, cargo slung load, tailsitter, flying wing, fasteners/AWG
    lab::CoupledJetParams jet_p;
    jet_p.mach = 1.25;
    const auto jet_r = lab::evaluate_coupled_jet_cycle(jet_p);
    if (!jet_r.valid || jet_r.inlet_recovery_eta >= 1.0 || jet_r.mach_cone_half_angle_deg >= 60.0) {
        std::cerr << "Coupled supersonic jet cycle failed MIL-E-5008B or Mach cone check\n";
        return 15;
    }
    const auto cargo_ok = lab::evaluate_cargo_slung_load({});
    lab::CargoSlungLoadParams cargo_heavy;
    cargo_heavy.cargo_mass_kg = 8.0;
    const auto cargo_fail = lab::evaluate_cargo_slung_load(cargo_heavy);
    if (!cargo_ok.valid || !cargo_ok.stable_ok || cargo_fail.stable_ok) {
        std::cerr << "Cargo slung-load pendulum check failed\n";
        return 16;
    }
    const auto ts_ok = lab::evaluate_creator_archetypes({});
    lab::CreatorArchetypeParams fw_unstable;
    fw_unstable.mode = 1;
    fw_unstable.sweep_deg = 2.0;
    const auto fw_fail = lab::evaluate_creator_archetypes(fw_unstable);
    if (!ts_ok.authority_ok || fw_fail.authority_ok) {
        std::cerr << "Creator tailsitter/flying-wing check failed\n";
        return 17;
    }
    const auto fh_ok = lab::evaluate_fastener_and_harness_safety({});
    lab::FastenerHarnessParams fh_thin_wire;
    fh_thin_wire.wire_awg = 22;
    fh_thin_wire.continuous_current_a = 40.0;
    const auto fh_bad = lab::evaluate_fastener_and_harness_safety(fh_thin_wire);
    lab::FastenerHarnessParams fh_derate;
    fh_derate.harness_bundle_conductors = 16;
    fh_derate.ambient_temp_c = 65.0;
    fh_derate.altitude_m = 4000.0;
    const auto fh_der = lab::evaluate_fastener_and_harness_safety(fh_derate);
    if (!fh_ok.bolt_ok || !fh_ok.wire_ok || fh_bad.wire_ok ||
        fh_ok.recommended_torque_nm <= 0.5 || fh_ok.bearing_fos < 1.25 ||
        fh_der.bundle_derating_factor >= 0.85 || fh_der.wire_ampacity_a >= fh_ok.wire_ampacity_a) {
        std::cerr << "ISO fastener preload/bearing or AWG bundle derating check failed\n";
        return 18;
    }
    std::cout << "Phase 3 & Creator whole-aircraft C++20 kernel checks passed\n";

    // Multiphysics gaps + Phase 4 Rockets & Hypersonics C++20 kernel checks
    lab::AeroacousticsParams ac_jet;
    ac_jet.is_jet = true;
    ac_jet.jet_mach = 1.38;
    const auto ac_r = lab::evaluate_aeroacoustics(ac_jet);
    if (!ac_r.valid || ac_r.sonic_boom_pa <= 0.0 || ac_r.total_spl_dba < 70.0) {
        std::cerr << "Aeroacoustics / sonic boom check failed\n";
        return 19;
    }

    lab::HelicopterHighSpeedParams h_vrs;
    h_vrs.horizontal_speed_m_s = 1.2;
    h_vrs.vertical_speed_m_s = -2.1; // v_z / v_h ~ -0.77 inside VRS band [-1.25, -0.35]
    const auto h_vrs_r = lab::evaluate_helicopter_highspeed(h_vrs);
    if (!h_vrs_r.valid || !h_vrs_r.vrs_entered || h_vrs_r.gyro_precession_torque_nm <= 0.0) {
        std::cerr << "Helicopter VRS / gyroscopic precession check failed\n";
        return 20;
    }

    lab::HydroCavitationParams cav_fast;
    cav_fast.prop_rpm = 16000.0;
    const auto cav_r = lab::evaluate_hydro_cavitation(cav_fast);
    if (!cav_r.valid || !cav_r.cavitating) {
        std::cerr << "Hydro cavitation check failed\n";
        return 21;
    }

    lab::RfStealthParams rf_plain, rf_stealth;
    rf_stealth.stealth_shaping = true;
    rf_stealth.sweep_deg = 42.0;
    const auto rf_p = lab::evaluate_rf_and_rcs(rf_plain);
    const auto rf_s = lab::evaluate_rf_and_rcs(rf_stealth);
    if (!rf_p.valid || !rf_p.link_ok || rf_s.rcs_dbsm >= rf_p.rcs_dbsm) {
        std::cerr << "RF telemetry & RCS stealth check failed\n";
        return 22;
    }

    const auto rocket_ok = lab::evaluate_rocket_and_hypersonics({});
    if (!rocket_ok.valid || !rocket_ok.orbit_capable || !rocket_ok.flight_ok ||
        rocket_ok.reentry_heat_flux_w_m2 <= 1e5 || rocket_ok.knudsen_number <= 0.0) {
        std::cerr << "Phase 4 rocket / Sutton-Graves hypersonics check failed\n";
        return 23;
    }

    // Saturn V 3-stage delta-V + wind-shear Max-Q abort + Airliner CRM cabin stress + Afterburner/X-15 skin thermal
    lab::RocketSpaceflightParams saturn;
    saturn.dry_mass_stage1_kg = 131000.0; saturn.prop_mass_stage1_kg = 2148000.0; saturn.isp_stage1_s = 285.0;
    saturn.dry_mass_stage2_kg = 36500.0;  saturn.prop_mass_stage2_kg = 443000.0;  saturn.isp_stage2_s = 421.0;
    saturn.dry_mass_stage3_kg = 13500.0;  saturn.prop_mass_stage3_kg = 109000.0;  saturn.isp_stage3_s = 421.0;
    saturn.payload_mass_kg = 46000.0;     saturn.liftoff_thrust_n = 34500000.0;
    const auto sat_res = lab::evaluate_rocket_and_hypersonics(saturn);
    const auto sat_traj = lab::compute_rocket_ascent_trajectory(saturn);
    if (!sat_res.valid || sat_res.net_delta_v_m_s < 10500.0 || sat_traj.size() < 10) {
        std::cerr << "Saturn V 3-stage Tsiolkovsky check failed\n";
        return 24;
    }

    const auto air_ok = lab::evaluate_airliner_pressurization({});
    if (!air_ok.valid || !air_ok.press_ok || !air_ok.crm_ld_ok || air_ok.cabin_delta_p_kpa < 40.0) {
        std::cerr << "Airliner pressurization / NASA CRM L/D check failed\n";
        return 25;
    }

    lab::CoupledJetParams ab_dry, ab_wet, x15_hot;
    ab_dry.mach = 1.4;
    ab_wet.mach = 1.4; ab_wet.afterburner_on = true;
    x15_hot.mach = 6.7; x15_hot.ramjet_mode = true; x15_hot.altitude_m = 20000.0; x15_hot.oat_c = -56.5;
    if (lab::evaluate_coupled_jet_cycle(ab_wet).nozzle_thrust_n <= lab::evaluate_coupled_jet_cycle(ab_dry).nozzle_thrust_n * 1.45 ||
        lab::evaluate_coupled_jet_cycle(x15_hot).skin_ok) {
        std::cerr << "Afterburner boost or Mach 6.7 aerodynamic skin heating check failed\n";
        return 26;
    }
    std::cout << "Multiphysics, Saturn V 3-Stage, Airliner CRM & Afterburner/X-15 checks passed\n";

    // Large Standard Part & Propulsion Library + Full Multi-Body Mechanical Mates checks
    const auto &cat = lab::standard_library_catalog();
    const auto &cats = lab::standard_library_categories();
    if (cat.size() < 75 || cats.size() < 8 || !lab::find_standard_part_by_id("bearing_608zz") ||
        !lab::find_standard_part_by_id("turbine_jetcat_p220rxi") ||
        lab::search_standard_library("Motors", "MN3508").empty()) {
        std::cerr << "Standard Part & Propulsion Library check failed\n";
        return 27;
    }

    std::vector<lab::RigidBodyNode> mb_bodies = {
        {"ground", "Chassis", 1.2, {0.10, 0.10, 0.04}, true, true},
        {"arm_l", "Left Tilt Arm", 0.35, {0.04, 0.04, 0.04}, false, true},
        {"arm_r", "Right Tilt Arm", 0.35, {0.04, 0.04, 0.04}, false, true},
        {"slider", "Rack Slider", 0.15, {0.03, 0.03, 0.02}, false, true},
        {"cam", "Ball Gimbal", 0.20, {0.03, 0.03, 0.03}, false, true},
    };
    std::vector<lab::MechanicalMateSpec> mb_mates = {
        {"hinge_l", lab::MateKind::Revolute, "ground", "arm_l", {0.0, 0.40, 0.0}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, 30.0, 0.0, 0.0, 90.0, true, 1.0, 0.02, "", 3350.0, false},
        {"gear_r", lab::MateKind::Gear, "ground", "arm_r", {0.0, -0.40, 0.0}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, 0.0, 0.0, -180.0, 180.0, true, -1.0, 0.02, "hinge_l", 3350.0, false},
        {"rack_z", lab::MateKind::RackPinion, "ground", "slider", {-0.25, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 0.0, 0.0, -0.5, 0.5, true, 1.0, 0.05, "hinge_l", 475.0, false},
        {"ball_c", lab::MateKind::Spherical, "slider", "cam", {0.0, 0.0, -0.10}, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 12.0, -8.0, -45.0, 45.0, true, 1.0, 0.02, "", 475.0, false},
    };
    const auto mb_sol = lab::solve_mechanical_mates(mb_bodies, mb_mates, false, 0.0, 1.0);
    if (!mb_sol.valid || mb_sol.active_mates != 4 || mb_sol.any_limit_violated || mb_sol.any_interference ||
        std::abs(mb_sol.body_poses[3].world_pos_m[2] - (0.05 * 3.141592653589793 / 6.0)) > 1e-4) {
        std::cerr << "Multi-Body Mechanical Mates FK/Gear/Rack check failed\n";
        return 28;
    }
    for (const std::array<double, 3> axis : {
             std::array<double, 3>{0.0, 0.0, 0.0},
             std::array<double, 3>{std::numeric_limits<double>::quiet_NaN(), 0.0, 1.0},
             std::array<double, 3>{std::numeric_limits<double>::infinity(), 0.0, 1.0}}) {
        auto invalid_mates = mb_mates;
        invalid_mates[0].axis_local = axis;
        const auto rejected = lab::solve_mechanical_mates(mb_bodies, invalid_mates);
        if (rejected.valid || !rejected.body_poses.empty() ||
            rejected.summary.find("axis_local") == std::string::npos) {
            std::cerr << "Mechanical mate accepted undefined axis_local\n";
            return 28;
        }
    }

    // 15-axis SAT OBB rotated bar interference check
    std::vector<lab::RigidBodyNode> sat_bodies = {
        {"root", "Root", 1.0, {0.02, 0.02, 0.02}, true, true, "Airframe"},
        {"bar_a", "Bar A", 0.2, {0.10, 0.015, 0.015}, false, true, "Wing", {0.92388, 0.0, 0.0, 0.38268}},
        {"bar_b", "Bar B", 0.2, {0.015, 0.10, 0.015}, false, true, "Wing"},
    };
    std::vector<lab::MechanicalMateSpec> sat_mates = {
        {"m_a", lab::MateKind::Revolute, "root", "bar_a", {0.0, 0.20, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 45.0},
        {"m_b", lab::MateKind::Rigid, "root", "bar_b", {0.02, 0.20, 0.0}},
    };
    const auto sat_sol = lab::solve_mechanical_mates(sat_bodies, sat_mates);
    if (!sat_sol.valid || !sat_sol.any_interference || sat_sol.interference_pairs.empty()) {
        std::cerr << "15-axis SAT OBB collision check failed\n";
        return 28;
    }

    // Closed-loop 4-bar / pushrod solver convergence check
    std::vector<lab::RigidBodyNode> loop_bodies = {
        {"base", "Base", 1.0, {0.04, 0.04, 0.04}, true, false},
        {"link1", "Crank", 0.2, {0.10, 0.02, 0.02}, false, false},
    };
    std::vector<lab::MechanicalMateSpec> loop_mates = {
        {"crank_j", lab::MateKind::Revolute, "base", "link1", {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, 5.0, 0.0, -180.0, 180.0, true, 1.0, 0.02, "", 1000.0, false},
    };
    lab::ClosedLoopTarget cl_target{"link1", {0.20, 0.0, 0.0}, {0.0, 0.0, -0.20}, "crank_j", true};
    const auto cl_sol = lab::solve_mechanical_mates(loop_bodies, loop_mates, false, 0.0, 1.0, &cl_target);
    if (!cl_sol.valid || cl_sol.max_loop_error_mm > 1.0) {
        std::cerr << "Closed-loop kinematics convergence check failed: err=" << cl_sol.max_loop_error_mm << "\n";
        return 29;
    }
    std::cout << "Standard Library & Multi-Body Mechanical Mates C++20 kernel checks passed\n";

    // Modal bending natural frequency & 1P/BPF harmonic resonance checks
    lab::ModalResonanceParams mr_safe;
    mr_safe.rotor_rpm = 4800.0; // 1P = 80 Hz, BPF(2B) = 160 Hz vs stiff short boom
    const auto res_safe = lab::evaluate_modal_resonance(mr_safe);
    lab::ModalResonanceParams mr_hit = mr_safe;
    mr_hit.rotor_rpm = res_safe.first_bending_hz * 60.0; // Tuning 1P right onto f1 natural mode
    const auto res_hit = lab::evaluate_modal_resonance(mr_hit);
    if (!res_safe.valid || res_safe.first_bending_hz <= 10.0 || !res_safe.resonance_safe || res_hit.resonance_safe) {
        std::cerr << "Modal resonance detection failed: f1=" << res_safe.first_bending_hz
                  << " safe=" << res_safe.resonance_safe << " hit_safe=" << res_hit.resonance_safe << "\n";
        return 30;
    }

    // Phase 2: Human-scale eVTOL, HPA Daedalus winged vs bio-human hover refusal, Knacke BRS & NASA Eiband +Gz checks
    lab::HumanScaleParams hs_evtol;
    hs_evtol.mode = 0; // 202 kg complete apparatus (60 kg pilot + 82 kg cage + 48 kg battery + 12 kg BRS)
    const auto hr_evtol = lab::evaluate_human_scale_flight(hs_evtol);
    if (!hr_evtol.valid || std::abs(hr_evtol.total_mass_kg - 202.0) > 1e-6 || !hr_evtol.all_modeled_gates_ok
        || hr_evtol.n_minus_1_tw < 1.08 || hr_evtol.brs_sink_speed_m_s > 6.5 || hr_evtol.seat_impact_gz > 15.0) {
        std::cerr << "Phase 2 human-scale eVTOL check failed: mass=" << hr_evtol.total_mass_kg
                  << " n1=" << hr_evtol.n_minus_1_tw << " sink=" << hr_evtol.brs_sink_speed_m_s
                  << " gz=" << hr_evtol.seat_impact_gz << "\n";
        return 31;
    }

    lab::HumanScaleParams hs_hpa = hs_evtol;
    hs_hpa.mode = 1; // Daedalus-class winged HPA: 60 kg athlete + 32 kg ultralight wing + 8 kg ballast/BRS = 100 kg
    hs_hpa.airframe_apparatus_mass_kg = 32.0;
    hs_hpa.energy_propulsion_mass_kg = 4.0;
    hs_hpa.brs_pack_mass_kg = 4.0;
    hs_hpa.l_over_d = 32.0;
    hs_hpa.cruise_speed_m_s = 7.2;
    const auto hr_hpa = lab::evaluate_human_scale_flight(hs_hpa);
    if (!hr_hpa.valid || !hr_hpa.human_power_feasible || hr_hpa.hover_or_cruise_power_w > 380.0) {
        std::cerr << "Phase 2 winged HPA check failed: power=" << hr_hpa.hover_or_cruise_power_w << "\n";
        return 32;
    }

    lab::HumanScaleParams hs_bio_hover = hs_hpa;
    hs_bio_hover.mode = 2; // Biological human flapping-hover impossibility
    hs_bio_hover.wingspan_m = 10.0;
    const auto hr_bio_hover = lab::evaluate_human_scale_flight(hs_bio_hover);
    if (!hr_bio_hover.valid || hr_bio_hover.human_power_feasible || hr_bio_hover.all_modeled_gates_ok
        || hr_bio_hover.hover_or_cruise_power_w < 3000.0) {
        std::cerr << "Phase 2 bio-human flapping hover refusal failed: power=" << hr_bio_hover.hover_or_cruise_power_w << "\n";
        return 33;
    }

    lab::HumanScaleParams hs_bad_brs = hs_evtol;
    hs_bad_brs.brs_canopy_area_m2 = 24.0; // Way too small -> sink speed > 6.5 m/s
    const auto hr_bad_brs = lab::evaluate_human_scale_flight(hs_bad_brs);
    if (hr_bad_brs.brs_recovery_ok || hr_bad_brs.all_modeled_gates_ok) {
        std::cerr << "Phase 2 undersized BRS gate failed to reject\n";
        return 34;
    }

    lab::HumanScaleParams hs_bad_seat = hs_evtol;
    hs_bad_seat.seat_stroke_m = 0.04; // Rigid seat impact exceeds 15G Eiband tolerance
    const auto hr_bad_seat = lab::evaluate_human_scale_flight(hs_bad_seat);
    if (hr_bad_seat.eiband_gz_ok || hr_bad_seat.all_modeled_gates_ok) {
        std::cerr << "Phase 2 Eiband +Gz gate failed to reject\n";
        return 35;
    }

    // Extended engineering suites: Orbital, RANS/Area-Rule, Cycles, Flutter/Fracture, Controls/LQR/Buses, Sizing/FTA, Subsystems/Stealth/EMC/MRO
    const auto orb = lab::evaluate_orbital_and_transfer({});
    if (!orb.valid || orb.hohmann_total_dv_m_s < 3500.0 || orb.bielliptic_total_dv_m_s <= 0.0) {
        std::cerr << "Orbital transfer check failed\n";
        return 36;
    }
    const auto rans = lab::evaluate_zhukovsky_and_rans_2d({});
    if (!rans.valid || !rans.converged || rans.rans_cl <= 0.1 || rans.rans_cd <= 0.005 || rans.cp_upper.size() != 32) {
        std::cerr << "2D RANS/Area-Rule check failed\n";
        return 37;
    }
    const auto cyc = lab::evaluate_advanced_propulsion_cycles({});
    if (!cyc.valid || !cyc.surge_safe || cyc.piston_otto_diesel_eta <= 0.2 || cyc.scramjet_isp_s <= 400.0 || cyc.pde_humphrey_eta <= 0.2) {
        std::cerr << "Advanced propulsion cycle check failed\n";
        return 38;
    }
    const auto flt = lab::evaluate_flutter_and_fracture({});
    lab::FlutterFractureParams flt_thin;
    flt_thin.skin_thickness_m = 0.0004;
    flt_thin.compressive_skin_mpa = 180.0;
    const auto flt_b = lab::evaluate_flutter_and_fracture(flt_thin);
    if (!flt.valid || flt.flutter_speed_m_s <= 20.0 || flt.cycles_to_critical <= 1000.0 || flt.shear_flow_n_m <= 100.0 ||
        flt.first_bending_hz <= 0.0 || flt.first_torsion_hz <= flt.first_bending_hz ||
        flt.buckling_load_factor <= 0.5 || !flt.buckling_safe || flt_b.buckling_safe ||
        flt.aeroelastic_lift_ratio <= 0.5 || flt.aileron_effectiveness <= 0.0) {
        std::cerr << "Flutter, Buckling, WingBox Modal & Paris fracture check failed\n";
        return 39;
    }
    const auto ctl = lab::evaluate_flight_dynamics_and_control({});
    if (!ctl.valid || !ctl.modes_stable || !ctl.lqr_converged || ctl.lqr_riccati_residual > 1e-10
        || ctl.lqr_k_theta <= 0.0 || ctl.bode_freq_rad_s.size() != 20
        || ctl.arinc429_bus_util_pct <= 0.0 || ctl.flying_qualities_level < 1 || ctl.flying_qualities_level > 2
        || ctl.tecs_crossover_hz <= 0.0 || ctl.l1_lookahead_m < 25.0
        || ctl.ekf15_pos_std_available || ctl.hil_mavlink_ready) {
        std::cerr << "Controls/LQR/Bode/Buses/GNC check failed\n";
        return 40;
    }
    lab::FlightDynamicsControlParams ctl_unstable_p;
    ctl_unstable_p.static_margin_frac = -0.15;
    const auto ctl_unstable = lab::evaluate_flight_dynamics_and_control(ctl_unstable_p);
    if (!ctl_unstable.valid || ctl_unstable.modes_stable || ctl_unstable.short_period_max_eig_real <= 0.0
        || ctl_unstable.flying_qualities_level != 0) {
        std::cerr << "Negative static margin must report unstable pitch modes cleanly\n";
        return 40;
    }
    const auto sz3 = lab::evaluate_carpet_sizing_and_safety({});
    lab::CarpetSizingSafetyParams sz_simplex; sz_simplex.redundant_channels = 1;
    const auto sz1 = lab::evaluate_carpet_sizing_and_safety(sz_simplex);
    if (!sz3.valid || !sz3.arp4761_1e9_ok || sz1.arp4761_1e9_ok || !sz3.design_assessment_only || sz3.sweep_ws_n_m2.size() != 16) {
        std::cerr << "Carpet sizing / ARP4761 1e-9 check failed\n";
        return 41;
    }
    lab::CarpetSizingSafetyParams sz_turb;
    sz_turb.turbine_mode = true;
    sz_turb.payload_mass_kg = 5.0;
    sz_turb.cruise_range_km = 250.0;
    const auto sz_jet = lab::evaluate_carpet_sizing_and_safety(sz_turb);
    if (!sz3.sizing_converged || sz3.converged_mtow_kg <= sz3.empty_weight_kg + sz3.energy_or_fuel_kg ||
        sz3.y_plus_1_cell_mm <= 0.0 || !sz_jet.sizing_converged || sz_jet.converged_mtow_kg <= 5.0 ||
        sz_jet.cruise_ld <= 5.0) {
        std::cerr << "Iterative MTOW closure / y+1 check failed\n";
        return 411;
    }
    const auto mfg = lab::evaluate_mfg_and_virtual_test({});
    lab::MfgVirtualTestParams mfg_bad_dfm;
    mfg_bad_dfm.min_internal_radius_mm = 1.0; // smaller than 3 mm tool radius
    mfg_bad_dfm.ply_angles_deg = {0.0, 0.0, 45.0, 90.0}; // unsymmetric
    const auto mfg_b = lab::evaluate_mfg_and_virtual_test(mfg_bad_dfm);
    if (!mfg.valid || !mfg.cure_ok || !mfg.vn_ok || mfg.cnc_scallop_ra_um <= 0.0 ||
        !mfg.laminate_symmetric || mfg.laminate_ex_gpa < 40.0 || mfg.laminate_fpf_rf < 1.5 ||
        mfg.cnc_mrr_cm3_min <= 0.0 || !mfg.dfm_ok || mfg_b.dfm_ok || mfg_b.laminate_symmetric) {
        std::cerr << "Manufacturing cure/V-n/CLT/DFM check failed\n";
        return 42;
    }
    for (const double transverse_mpa : {40.0, -170.0, -230.0}) {
        lab::MfgVirtualTestParams single_ply;
        single_ply.ply_angles_deg = {90.0};
        single_ply.laminate_inplane_nx_n_m = transverse_mpa * (0.15e-3 * 1e6);
        const auto result = lab::evaluate_mfg_and_virtual_test(single_ply);
        const double strength = transverse_mpa > 0.0 ? 62.0 : 240.0;
        if (!result.valid || std::abs(result.laminate_fpf_rf - strength / std::abs(transverse_mpa)) > 1e-12) {
            std::cerr << "Manufacturing Tsai-Wu load multiplier differs from uniaxial strength\n";
            return 421;
        }
    }
    lab::CompositePlySpec ply;
    ply.material = "T700_EPOXY_UD";
    ply.thickness_mm = 0.15;
    ply.angle_deg = 45.0;
    const double s11 = 1.0 / 135e9;
    const double s22 = 1.0 / 10e9;
    const double s12 = -0.30 / 135e9;
    const double s66 = 1.0 / 5.2e9;
    const double ex_45 = 4.0 / (s11 + s22 + 2.0 * s12 + s66);
    const double gxy_45 = 1.0 / (s11 + s22 - 2.0 * s12);
    const auto clt = lab::evaluate_clt_laminate({ply}, {}, {}, 0.0);
    if (!clt.valid || std::abs(clt.ex_eff_pa / ex_45 - 1.0) > 1e-12 ||
        std::abs(clt.gxy_eff_pa / gxy_45 - 1.0) > 1e-12) {
        std::cerr << "Native CLT off-axis moduli differ from rotated single-ply compliance\n";
        return 422;
    }
    ply.angle_deg = 0.0;
    const auto compression = lab::evaluate_clt_laminate(
        {ply}, {-s12 * 195e6, -s22 * 195e6, 0.0}, {}, 0.0);
    if (!compression.valid || compression.ply_checks.size() != 1 ||
        std::abs(compression.ply_checks[0].sigma2_mpa + 195.0) > 1e-10 ||
        std::abs(compression.ply_checks[0].hashin_fi - 1.0) > 1e-12) {
        std::cerr << "Native CLT Hashin index differs from unity at transverse compression strength\n";
        return 423;
    }
    const auto sub = lab::evaluate_aircraft_subsystems({});
    if (!sub.valid || !sub.subsystems_ok || sub.brake_energy_mj <= 0.0) {
        std::cerr << "Subsystems check failed\n";
        return 43;
    }
    const auto sig = lab::evaluate_signatures_and_emc({});
    lab::SignaturesEmcParams sig_bad_foil; sig_bad_foil.emf_mesh_g_m2 = 5.0;
    const auto sig_fail = lab::evaluate_signatures_and_emc(sig_bad_foil);
    if (!sig.valid || !sig.lightning_emc_ok || sig_fail.lightning_emc_ok || sig.rcs_m2 <= 0.0) {
        std::cerr << "Stealth & ARP5412 lightning/EMC check failed\n";
        return 44;
    }
    const auto mro_tmr = lab::evaluate_ft_hmi_and_mro({});
    // A local estimate has neither a cross-platform test receipt nor a
    // verified external signature, even when every caller flag is positive.
    lab::FaultTolHmiMroParams mro_asserted;
    mro_asserted.external_physical_signoff = true;
    mro_asserted.plm_has_verification_digest = true;
    const auto mro_claim = lab::evaluate_ft_hmi_and_mro(mro_asserted);
    if (!mro_claim.scenario_plm_prerequisites_met || mro_claim.offline_release_parity_ok || mro_claim.physical_acceptance_ready ||
        mro_claim.plm_release_gate_ok || lab::FaultTolHmiMroResult{}.offline_release_parity_ok) {
        std::cerr << "Unverified MRO claim: parity=" << mro_claim.offline_release_parity_ok
                  << " physical=" << mro_claim.physical_acceptance_ready
                  << " release=" << mro_claim.plm_release_gate_ok << "\n";
        return 45;
    }
    lab::FaultTolHmiMroParams mro_simp_p; mro_simp_p.voter_channels = 1; mro_simp_p.plm_checked_out = true;
    mro_simp_p.plm_has_verification_digest = true;
    const auto mro_simp = lab::evaluate_ft_hmi_and_mro(mro_simp_p);
    if (!mro_tmr.valid || !mro_tmr.faulted_channel_isolated || std::abs(mro_tmr.voted_output - 10.2) > 0.2 ||
        mro_simp.faulted_channel_isolated || mro_tmr.plm_release_gate_ok || mro_simp.plm_release_gate_ok ||
        mro_tmr.scenario_plm_prerequisites_met || mro_simp.scenario_plm_prerequisites_met ||
        mro_tmr.offline_release_parity_ok || mro_tmr.physical_acceptance_ready) {
        std::cerr << "TMR voter / HMI / MRO / PLM Release Gate check failed\n";
        return 45;
    }

    // Alternative Propulsion: Ion (EHD) + Sparkover Refusal, Cyclorotor Drum, Toroidal Tip-Loop Propellers
    lab::AltPropulsionParams ap_ion; ap_ion.mode = 1; ap_ion.ehd_voltage_kv = 32.0; ap_ion.ehd_gap_mm = 25.0;
    const auto r_ion = lab::evaluate_alternative_propulsion(ap_ion);
    lab::AltPropulsionParams ap_spark = ap_ion; ap_spark.ehd_voltage_kv = 80.0; ap_spark.ehd_gap_mm = 10.0; // 8 kV/mm > 2.2 breakdown!
    const auto r_spark = lab::evaluate_alternative_propulsion(ap_spark);
    lab::AltPropulsionParams ap_cyc; ap_cyc.mode = 2; ap_cyc.cyclorotor_rpm = 1800.0;
    const auto r_cyc = lab::evaluate_alternative_propulsion(ap_cyc);
    lab::AltPropulsionParams ap_tor; ap_tor.mode = 0; ap_tor.toroidal_prop = true;
    const auto no_point = lab::evaluate_alternative_propulsion(ap_tor);
    ap_tor.rotor_thrust_n = 25.0;
    ap_tor.required_hover_thrust_n = 26.0;
    ap_tor.air_density_kg_m3 = 1.0;
    const auto r_tor = lab::evaluate_alternative_propulsion(ap_tor);
    const double expected_power = 25.0 * std::sqrt(25.0 / (2.0 * 4.0 * std::acos(-1.0) * 0.175 * 0.175)) / 0.72;
    ap_cyc.cyclorotor_rpm = 0.0;
    const auto stopped = lab::evaluate_alternative_propulsion(ap_cyc);
    ap_tor.required_hover_thrust_n = 25.0;
    const auto meets_demand = lab::evaluate_alternative_propulsion(ap_tor);
    ap_tor.mode = 3;
    const auto unsupported = lab::evaluate_alternative_propulsion(ap_tor);
    if (no_point.valid || r_spark.valid || r_spark.hover_feasible || stopped.valid || unsupported.valid ||
        r_tor.hover_feasible || !meets_demand.valid || !meets_demand.hover_feasible || r_tor.thrust_n != 25.0 ||
        std::abs(r_tor.power_w - expected_power) > 1e-10) {
        std::cerr << "Alternative propulsion operating point or refusal failed\n";
        return 46;
    }
    if (!r_ion.valid || !r_ion.breakdown_safe || r_ion.thrust_n <= 0.5 || r_spark.breakdown_safe || r_spark.thrust_n > 0.0 ||
        !r_cyc.valid || r_cyc.thrust_n <= 5.0 || !r_tor.valid || r_tor.acoustic_delta_dba >= 0.0 || r_tor.toroidal_ki_factor >= 1.0) {
        std::cerr << "Alternative propulsion (Ion/Cyclorotor/Toroidal) check failed\n";
        return 46;
    }

    lab::ActiveFlowInventionParams afcp_on;
    const auto afc_on = lab::evaluate_active_flow_and_invention(afcp_on);
    lab::ActiveFlowInventionParams afcp_off = afcp_on;
    afcp_off.bleed_frac_pct = 0.0;
    const auto afc_off = lab::evaluate_active_flow_and_invention(afcp_off);
    if (!afc_on.valid || !afc_on.afc_authority_ok || afc_on.c_mu <= 0.0 || afc_on.delta_cl_afc <= 0.1 ||
        afc_on.flapless_rcs_delta_dbsm >= 0.0 || afc_on.control_rank_6dof != 6 || afc_off.afc_authority_ok) {
        std::cerr << "DARPA X-65 Active Flow Control & Universal Inventor C++20 check failed\n";
        return 47;
    }

    // Full 3D Viscous FVM Navier-Stokes (RANS k-omega SST + DDES-LES + CHT) Verification
    {
        std::vector<std::array<float, 3>> wv;
        std::vector<std::uint32_t> wi;
        lab::build_verification_wing_mesh(1.5, 0.28, 0.16, 12.0, 0.12, wv, wi);

        lab::ViscousCfdConfig cfd_a0;
        cfd_a0.nx = 26; cfd_a0.ny = 16; cfd_a0.nz = 14;
        cfd_a0.max_outer_iters = 36;
        cfd_a0.airspeed_m_s = 32.0;
        cfd_a0.alpha_deg = 0.0;
        cfd_a0.chord_ref_m = 0.22;
        cfd_a0.ref_area_m2 = 0.33;
        const auto r_a0 = lab::solve_viscous_3d_cfd(wv, wi, cfd_a0);

        lab::ViscousCfdConfig cfd_a6 = cfd_a0;
        cfd_a6.alpha_deg = 6.0;
        const auto r_a6 = lab::solve_viscous_3d_cfd(wv, wi, cfd_a6);

        if (!r_a0.valid || !r_a6.valid || r_a6.cl <= r_a0.cl || r_a6.cd_friction <= 0.0 ||
            r_a6.cd_pressure <= 0.0 || r_a6.mean_y_plus <= 0.0 || r_a6.streamlines_3d.empty() ||
            r_a6.slice_cells.empty() || r_a6.tri_cp.size() != wi.size() / 3) {
            std::cerr << "3D Viscous FVM RANS SST wing check failed (cl0=" << r_a0.cl << ", cl6=" << r_a6.cl
                      << ", cdf=" << r_a6.cd_friction << ", cdp=" << r_a6.cd_pressure << ")\n";
            return 48;
        }

        lab::ViscousCfdConfig cfd_trans = cfd_a6;
        cfd_trans.airspeed_m_s = 290.0; // Mach ~0.85 transonic
        cfd_trans.enable_cht_thermal = true;
        cfd_trans.thermal_bc = lab::ViscousThermalBc::PrescribedHeatFlux;
        cfd_trans.wall_heat_flux_w_m2 = 1200.0;
        const auto r_tr = lab::solve_viscous_3d_cfd(wv, wi, cfd_trans);
        if (!r_tr.valid || r_tr.cd_wave <= 0.0 || r_tr.peak_local_mach < 0.80 || r_tr.max_wall_temp_k <= cfd_trans.temperature_k) {
            std::cerr << "3D Transonic + CHT thermal check failed\n";
            return 49;
        }

        std::vector<std::array<float, 3>> cv;
        std::vector<std::uint32_t> ci;
        lab::build_verification_cylinder_mesh(0.08, 0.60, cv, ci);
        lab::ViscousCfdConfig cfd_des;
        cfd_des.closure = lab::ViscousClosureMode::DDES_SST;
        cfd_des.nx = 24; cfd_des.ny = 14; cfd_des.nz = 14;
        cfd_des.max_outer_iters = 24;
        cfd_des.transient_steps = 6;
        cfd_des.airspeed_m_s = 24.0;
        cfd_des.chord_ref_m = 0.16;
        cfd_des.ref_area_m2 = 0.096;
        const auto r_des = lab::solve_viscous_3d_cfd(cv, ci, cfd_des);
        if (!r_des.valid || r_des.strouhal_estimate <= 0.01 || r_des.cd_total <= 0.05) {
            std::cerr << "3D DDES cylinder shedding check failed (valid=" << r_des.valid
                      << ", term=" << r_des.termination_reason
                      << ", st=" << r_des.strouhal_estimate
                      << ", cd=" << r_des.cd_total
                      << ", cdp=" << r_des.cd_pressure
                      << ", cdf=" << r_des.cd_friction
                      << ", solid=" << r_des.solid_cells
                      << ", wfaces=" << r_des.wall_face_count << ")\n";
            return 50;
        }
    }

    // Nonlinear Structural FEA (Total Lagrangian, J2 Plasticity, Progressive Composite CDM, Explicit Bird-Strike Contact)
    {
        std::vector<std::array<float, 3>> wv;
        std::vector<std::uint32_t> wi;
        lab::build_verification_wing_mesh(1.5, 0.28, 0.16, 12.0, 0.12, wv, wi);

        lab::NonlinearFeaConfig comp_cfg;
        comp_cfg.mode = lab::NonlinearFeaMode::ProgressiveCompositeCDM;
        comp_cfg.nx = 5; comp_cfg.ny = 10; comp_cfg.nz = 2;
        comp_cfg.aero_lift_n = 280.0;
        comp_cfg.load_factor_g = 6.0;
        const auto r_comp = lab::solve_nonlinear_fea_and_composites(wv, wi, comp_cfg);
        if (!r_comp.valid || !r_comp.converged || r_comp.max_disp_mm <= 0.0 ||
            r_comp.ply_report.size() != 8 || r_comp.eff_ex_gpa < 35.0 ||
            r_comp.fpf_observed || r_comp.fpf_status != "FIRST_PLY_FAILURE_NOT_OBSERVED_WITHIN_TESTED_RANGE" ||
            std::isfinite(r_comp.fpf_load_factor) || std::isfinite(r_comp.lpf_ultimate_factor) ||
            r_comp.interlaminar_shear_available || std::isfinite(r_comp.peak_interlaminar_tau_mpa)) {
            std::cerr << "Progressive Composite CDM FEA check failed (valid=" << r_comp.valid
                      << ", conv=" << r_comp.converged << ", res=" << r_comp.newton_final_residual
                      << ", disp=" << r_comp.max_disp_mm << ", ex=" << r_comp.eff_ex_gpa
                      << ", fpf_obs=" << r_comp.fpf_observed << ", fpf_status=" << r_comp.fpf_status << ")\n";
            return 51;
        }

        // High-load composite check where actual ply failure IS observed
        lab::NonlinearFeaConfig comp_hi = comp_cfg;
        comp_hi.plies = {{"EGLASS_EPOXY_UD", 90.0, 0.25}, {"EGLASS_EPOXY_UD", 0.0, 0.25}};
        comp_hi.aero_lift_n = 800000.0;
        const auto r_comp_hi = lab::solve_nonlinear_fea_and_composites(wv, wi, comp_hi);
        const int checked_steps = std::clamp(comp_hi.load_steps, 1, 32);
        const double failure_tick = r_comp_hi.fpf_load_factor * checked_steps;
        if (!r_comp_hi.valid || !r_comp_hi.converged || !r_comp_hi.fpf_observed ||
            !std::isfinite(r_comp_hi.fpf_load_factor) ||
            std::abs(failure_tick - std::round(failure_tick)) > 1e-12 ||
            (r_comp_hi.lpf_observed && r_comp_hi.lpf_ultimate_factor < r_comp_hi.fpf_load_factor)) {
            std::cerr << "High-load Composite FPF check failed (conv=" << r_comp_hi.converged
                      << ", fpf_obs=" << r_comp_hi.fpf_observed << ", fpf=" << r_comp_hi.fpf_load_factor << ")\n";
            return 51;
        }

        lab::NonlinearFeaConfig j2_cfg = comp_cfg;
        j2_cfg.mode = lab::NonlinearFeaMode::J2ElastoPlastic;
        j2_cfg.youngs_modulus_pa = 69.0e9;
        j2_cfg.yield_strength_mpa = 2.0; // low yield threshold to exercise J2 radial return path
        j2_cfg.aero_lift_n = 9000.0;
        const auto r_j2 = lab::solve_nonlinear_fea_and_composites(wv, wi, j2_cfg);
        if (!r_j2.valid || r_j2.peak_eq_plastic_strain <= 0.0 || r_j2.peak_von_mises_mpa <= 0.0) {
            std::cerr << "J2 Elasto-Plastic FEA check failed (valid=" << r_j2.valid
                      << ", conv=" << r_j2.converged << ", res=" << r_j2.newton_final_residual
                      << ", reason=" << r_j2.termination_reason
                      << ", vm=" << r_j2.peak_von_mises_mpa
                      << ", ep=" << r_j2.peak_eq_plastic_strain << ")\n";
            return 52;
        }

        lab::NonlinearFeaConfig imp_cfg = comp_cfg;
        imp_cfg.mode = lab::NonlinearFeaMode::ExplicitBirdStrikeContact;
        imp_cfg.impact_velocity_m_s = 65.0;
        imp_cfg.impactor_mass_kg = 0.80;
        imp_cfg.explicit_steps = 45;
        const auto r_imp = lab::solve_nonlinear_fea_and_composites(wv, wi, imp_cfg);
        if (!r_imp.valid || r_imp.peak_contact_force_n <= 0.0 || r_imp.peak_impact_accel_g <= 0.0) {
            std::cerr << "Explicit Bird-Strike Contact FEA check failed\n";
            return 53;
        }
        const double reaction = r_imp.peak_impact_accel_g * 9.80665 * imp_cfg.impactor_mass_kg;
        if (std::abs(reaction - r_imp.peak_contact_force_n) > 1e-10 * r_imp.peak_contact_force_n) {
            std::cerr << "Impactor reaction " << reaction << " N differs from total contact force "
                      << r_imp.peak_contact_force_n << " N\n";
            return 53;
        }
        imp_cfg.impactor_mass_kg = 0.0;
        const auto invalid_impact = lab::solve_nonlinear_fea_and_composites(wv, wi, imp_cfg);
        if (invalid_impact.valid || invalid_impact.termination_reason != "INVALID_IMPACTOR_MASS") {
            std::cerr << "Zero impactor mass must be refused\n";
            return 53;
        }
    }

    // Large-Assembly Spatial BVH (2,000 parts) + Class-A Gordon Continuity & Discrete Curvature
    {
        std::vector<lab::AabbItem> items;
        items.reserve(2000);
        for (int i = 0; i < 2000; ++i) {
            const float x = static_cast<float>(i) * 0.05f;
            const float xmax = (i == 0) ? 0.08f : (x + 0.02f); // intentionally overlap item 0 & 1
            items.push_back({i, {x, -0.01f, -0.01f}, {xmax, 0.01f, 0.01f}});
        }
        lab::SpatialBVH bvh;
        bvh.build(std::move(items));
        const auto pairs = bvh.find_all_overlapping_pairs();
        if (bvh.item_count() != 2000 || bvh.node_count() < 100 || pairs.size() != 1 ||
            pairs[0].first != 0 || pairs[0].second != 1) {
            std::cerr << "SpatialBVH 2000-part broadphase check failed (pairs=" << pairs.size() << ")\n";
            return 54;
        }

        const auto gordon = lab::build_class_a_gordon_patch(1.2, 0.45, 0.14, 0.25, 16, 12);
        if (!gordon.valid || !gordon.g2_class_a_ok || gordon.points.size() != 192 || gordon.tri_indices.empty()) {
            std::cerr << "Class-A Gordon continuity check failed (gap_mm=" << gordon.max_g0_gap_mm
                      << ", kink_deg=" << gordon.max_g1_kink_deg << ")\n";
            return 55;
        }
    }

    // F1 Section E: Analytical 0.2x0.1x0.05m box, 90-deg Z rotation, parallel-axis, suppression & unknown-mass fail-closed
    {
        const auto single = lab::make_rectangular_solid_mass_object(
            "unit_box", 0.200, 0.100, 0.050, 1000.0, {0.100, 0.050, 0.025}, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0, 0.0});
        const std::array<lab::MassObjectInput, 1> single_arr = {{single}};
        const auto single_res = lab::combine_mass_objects(single_arr);
        if (!single_res.valid || std::abs(single_res.mass_kg - 1.0) > 1e-12 ||
            std::abs(single_res.center_of_mass_m[0] - 0.100) > 1e-12 ||
            std::abs(single_res.center_of_mass_m[1] - 0.050) > 1e-12 ||
            std::abs(single_res.center_of_mass_m[2] - 0.025) > 1e-12 ||
            std::abs(single_res.inertia_about_cog.xx - (1.0 / 960.0)) > 1e-12 ||
            std::abs(single_res.inertia_about_cog.yy - (17.0 / 4800.0)) > 1e-12 ||
            std::abs(single_res.inertia_about_cog.zz - (1.0 / 240.0)) > 1e-12) {
            std::cerr << "F1 single solid analytical mass/inertia check failed\n";
            return 56;
        }

        const double h = std::sqrt(0.5);
        const auto b1 = lab::make_rectangular_solid_mass_object(
            "b1", 0.200, 0.100, 0.050, 1000.0, {0.0, 0.0, 0.0}, {0.30, 0.0, 0.0}, {1.0, 0.0, 0.0, 0.0});
        const auto b2 = lab::make_rectangular_solid_mass_object(
            "b2", 0.200, 0.100, 0.050, 1000.0, {0.0, 0.0, 0.0}, {-0.30, 0.40, 0.0}, {h, 0.0, 0.0, h});
        auto b_sup = b1;
        b_sup.id = "suppressed";
        b_sup.mass_kg = 500.0;
        b_sup.suppressed = true;
        auto b_vis_off = b1;
        b_vis_off.id = "visible_false_passive";
        b_vis_off.mass_kg = 0.0;
        b_vis_off.inertia_about_own_cog = {};
        b_vis_off.visible = false;
        const std::array<lab::MassObjectInput, 4> comb_arr = {{b1, b2, b_sup, b_vis_off}};
        const auto comb_res = lab::combine_mass_objects(comb_arr);
        // Expected parallel axis: cog=(0, 0.2, 0), d1=(0.3,-0.2,0), d2=(-0.3,0.2,0)
        // d^2=0.13: shifted Ixx = I1_xx + I1_yy + 2*(0.04) ; shifted Iyy = I1_yy + I1_xx + 2*(0.09)
        const double exp_ixx = (1.0 / 960.0) + (17.0 / 4800.0) + 2.0 * 0.04;
        const double exp_iyy = (17.0 / 4800.0) + (1.0 / 960.0) + 2.0 * 0.09;
        const double exp_ixy = -2.0 * (0.3 * (-0.2));
        if (!comb_res.valid || comb_res.included_instance_count != 3 || comb_res.suppressed_instance_count != 1 ||
            std::abs(comb_res.mass_kg - 2.0) > 1e-12 ||
            std::abs(comb_res.center_of_mass_m[0]) > 1e-12 ||
            std::abs(comb_res.center_of_mass_m[1] - 0.20) > 1e-12 ||
            std::abs(comb_res.inertia_about_cog.xx - exp_ixx) > 1e-12 ||
            std::abs(comb_res.inertia_about_cog.yy - exp_iyy) > 1e-12 ||
            std::abs(comb_res.inertia_about_cog.xy - exp_ixy) > 1e-12) {
            std::cerr << "F1 rotated two-instance + suppressed/visibility mass/inertia check failed\n";
            return 57;
        }

        auto unk = b1;
        unk.mass_known = false;
        const std::array<lab::MassObjectInput, 1> unk_arr = {{unk}};
        if (lab::combine_mass_objects(unk_arr).valid) {
            std::cerr << "F1 unknown mass failed to reject cleanly\n";
            return 58;
        }
        auto bad_tri = b1;
        bad_tri.inertia_about_own_cog = {0.5, 0.5, 5.0, 0.0, 0.0, 0.0};
        const std::array<lab::MassObjectInput, 1> bad_arr = {{bad_tri}};
        if (lab::combine_mass_objects(bad_arr).valid) {
            std::cerr << "F1 triangle inequality violation failed to reject cleanly\n";
            return 59;
        }
    }

    // F2 Section E/F: Rigid-body full-tensor RK4, constrained multibody KKT, & mechanical mates invariants
    {
        constexpr double kPi = 3.14159265358979323846;
        // 1. Force through CoG -> exact linear motion, zero rotation
        auto obj = lab::make_rectangular_solid_mass_object("rb", 0.4, 0.2, 0.1, 250.0); // m = 2.0 kg
        const std::array<lab::MassObjectInput, 1> arr = {{obj}};
        const auto mp = lab::combine_mass_objects(arr);
        lab::RigidBodyDynamicsConfig rcfg;
        rcfg.mass_props = mp;
        rcfg.dt_s = 0.002;
        rcfg.duration_s = 0.5;
        rcfg.applied_loads = {{
            {6.0, 0.0, 0.0},
            {0.0, 0.0, 0.0},
            {0.0, 0.0, 0.0},
            true,
            lab::ForceFrame::World
        }};
        const auto rlin = lab::integrate_rigid_body_rk4(rcfg);
        if (!rlin.ok ||
            std::abs(rlin.final_cog_position_world_m[0] - (0.5 * 3.0 * 0.25)) > 1e-10 ||
            std::abs(rlin.final_vel_world_m_s[0] - 1.5) > 1e-10 ||
            std::abs(rlin.final_omega_body_rad_s[2]) > 1e-12 ||
            rlin.work_energy_balance_err_j > 1e-9) {
            std::cerr << "F2 CoG-line force rigid-body fixture failed\n";
            return 60;
        }

        // 2. Offset force r_P=(0, 0.25, 0) body-relative, F_W=(10, 0, 0) -> pure spin & work-energy match
        lab::RigidBodyDynamicsConfig roff = rcfg;
        roff.applied_loads = {{
            {10.0, 0.0, 0.0},
            {0.0, 0.0, 0.0},
            {0.0, 0.25, 0.0},
            true,
            lab::ForceFrame::World
        }};
        const auto res_off = lab::integrate_rigid_body_rk4(roff);
        if (!res_off.ok ||
            std::abs(res_off.final_vel_world_m_s[0] - 2.5) > 1e-10 ||
            std::abs(res_off.final_omega_body_rad_s[2]) < 1.0 ||
            res_off.work_energy_balance_err_j > 1e-6 ||
            res_off.max_quat_norm_drift > 1e-6) {
            std::cerr << "F2 offset force rigid-body fixture failed (werr=" << res_off.work_energy_balance_err_j << ")\n";
            return 61;
        }

        // 3. Asymmetric off-diagonal inertia tensor (rotated 35 deg around (1,1,0)) torque-free Poinsot tumble
        const double th = 35.0 * kPi / 180.0;
        const double inv_r2 = 1.0 / std::sqrt(2.0);
        const lab::QuaternionWxyz q_rot{
            std::cos(0.5 * th), inv_r2 * std::sin(0.5 * th), inv_r2 * std::sin(0.5 * th), 0.0};
        auto mp_skew = mp;
        mp_skew.inertia_about_cog = lab::rotate_inertia_tensor_wxyz({0.03, 0.05, 0.07, 0.0, 0.0, 0.0}, q_rot);
        if (std::abs(mp_skew.inertia_about_cog.xy) < 1e-4 && std::abs(mp_skew.inertia_about_cog.xz) < 1e-4) {
            std::cerr << "F2 off-diagonal inertia test setup failed\n";
            return 62;
        }
        lab::RigidBodyDynamicsConfig rfree;
        rfree.mass_props = mp_skew;
        rfree.initial_omega_body_rad_s = {0.6, 3.8, 0.9};
        rfree.dt_s = 0.001;
        rfree.duration_s = 1.5;
        const auto rtumble = lab::integrate_rigid_body_rk4(rfree);
        const double h_err = std::sqrt(
            std::pow(rtumble.final_angular_momentum_world_nms[0] - rtumble.initial_angular_momentum_world_nms[0], 2) +
            std::pow(rtumble.final_angular_momentum_world_nms[1] - rtumble.initial_angular_momentum_world_nms[1], 2) +
            std::pow(rtumble.final_angular_momentum_world_nms[2] - rtumble.initial_angular_momentum_world_nms[2], 2));
        if (!rtumble.ok || h_err > 1e-7 ||
            std::abs(rtumble.final_kinetic_energy_j - rtumble.initial_kinetic_energy_j) > 1e-7) {
            std::cerr << "F2 torque-free asymmetric 3x3 tensor conservation failed (h_err=" << h_err << ")\n";
            return 63;
        }

        // Refuse missing mass
        auto bad_rb = rcfg;
        bad_rb.mass_props.all_masses_known = false;
        if (lab::integrate_rigid_body_rk4(bad_rb).ok) {
            std::cerr << "F2 rigid-body solver failed to reject unknown mass\n";
            return 64;
        }

        // 4. Constrained multibody KKT pendulum at bottom (0, -L) moving with vx=3.0 m/s
        const double m_p = 2.0, L = 1.0, g = 9.80665, v0 = 3.0;
        lab::ConstrainedMultibodyStepInput mb;
        mb.n_dof = 2;
        mb.n_constraints = 1;
        mb.mass_matrix_rowmajor = {m_p, 0.0, 0.0, m_p};
        mb.jacobian_rowmajor = {0.0, -2.0 * L};
        mb.generalized_forces = {0.0, -m_p * g};
        mb.jdot_times_v = {2.0 * v0 * v0}; // Jdot*v = 2*(vx^2 + vy^2)
        mb.current_vel = {v0, 0.0};
        const auto kkt_res = lab::solve_constrained_multibody_step(mb);
        const double T_exact = m_p * g + m_p * v0 * v0 / L;
        const double T_kkt = -2.0 * L * kkt_res.lambda[0];
        if (!kkt_res.ok || std::abs(T_kkt - T_exact) > 1e-10 ||
            std::abs(kkt_res.qddot[1] - (v0 * v0 / L)) > 1e-10 ||
            kkt_res.max_kkt_residual > 1e-11 ||
            kkt_res.max_accel_constraint_residual > 1e-11 ||
            std::abs(kkt_res.constraint_virtual_power_w) > 1e-12) {
            std::cerr << "F2 KKT pendulum tension fixture failed\n";
            return 65;
        }

        auto mb_sing = mb;
        mb_sing.n_constraints = 2;
        mb_sing.jacobian_rowmajor = {0.0, 1.0, 0.0, 2.0};
        mb_sing.jdot_times_v = {0.0, 0.0};
        const auto kkt_sing = lab::solve_constrained_multibody_step(mb_sing);
        if (kkt_sing.ok || !kkt_sing.redundant_or_singular_constraints) {
            std::cerr << "F2 KKT redundant constraint detection failed\n";
            return 66;
        }

        // 5. Mechanical mates: unconstrained body = 6 DoF, scale invariance (0.001x, 1x, 1000x), honest kinematic status
        lab::RigidBodyNode b_free; b_free.id = "free1"; b_free.grounded = false;
        const auto sol_free = lab::solve_mechanical_mates({b_free}, {});
        if (sol_free.independent_dof != 6 || sol_free.disconnected_free_dof != 6 || sol_free.mechanism_dof != 0) {
            std::cerr << "F2 unconstrained body DoF check failed (got " << sol_free.independent_dof << ")\n";
            return 67;
        }
        lab::RigidBodyNode b_gnd; b_gnd.id = "gnd"; b_gnd.grounded = true;
        if (lab::solve_mechanical_mates({b_gnd}, {}).independent_dof != 0) {
            std::cerr << "F2 grounded body DoF check failed\n";
            return 68;
        }
        for (double s : {1e-3, 1.0, 1e3}) {
            lab::RigidBodyNode base; base.id = "base"; base.grounded = true; base.half_extents_m = {0.1*s, 0.1*s, 0.05*s};
            lab::RigidBodyNode link1; link1.id = "link1"; link1.grounded = false; link1.half_extents_m = {0.2*s, 0.05*s, 0.02*s};
            lab::MechanicalMateSpec rev;
            rev.id = "m_rev"; rev.kind = lab::MateKind::Revolute;
            rev.parent_body = "base"; rev.child_body = "link1";
            rev.anchor_parent_m = {0.5 * s, 0.0, 0.0};
            rev.anchor_child_m = {-0.25 * s, 0.0, 0.0};
            const auto ms = lab::solve_mechanical_mates({base, link1, b_free}, {rev});
            if (ms.mechanism_dof != 1 || ms.disconnected_free_dof != 6 || ms.independent_dof != 7 ||
                ms.mate_states.empty() || ms.mate_states[0].reaction_loads_available ||
                ms.mate_states[0].reaction_model_status != "UNAVAILABLE_KINEMATIC_ONLY" ||
                !std::isnan(ms.mate_states[0].reaction_force_n)) {
                std::cerr << "F2 scaled mate invariance / reaction status failed at scale " << s << "\n";
                return 69;
            }
        }
    }

    return 0;
}
