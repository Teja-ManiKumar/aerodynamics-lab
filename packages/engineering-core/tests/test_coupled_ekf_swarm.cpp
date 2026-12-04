#include "lab/controls_and_systems.hpp"
#include "lab/multiphysics_coupled.hpp"

#include <cmath>
#include <cstdio>

#define CHECK(cond) do { if (!(cond)) { std::fprintf(stderr, "CHECK FAILED: %s (line %d)\n", #cond, __LINE__); return 1; } } while (0)

int main() {
    // 1. 15-State Error-State EKF + Bias Convergence + GPS Outage Recovery
    const auto ekf = lab::run_es_ekf15_sensor_fusion(6.0, 0.005, 2.5, 4.0);
    std::printf("ES_EKF15 steps=%d gps_rmse=%.3fm ekf_rmse=%.3fm post_outage=%.3fm |ba|=%.3f\n",
                ekf.steps, ekf.raw_gps_rmse_m, ekf.esekf_pos_rmse_m, ekf.post_outage_err_m, ekf.est_accel_bias_norm_m_s2);
    CHECK(ekf.valid && ekf.converged);

    // 2. Binary MAVLink v2 (0xFD) Serializer & X.25 CRC-16 Validator + Bit-Flip Rejection
    auto frame = lab::encode_mavlink_v2_frame(17, 1, 1, 30, {0x10, 0x20, 0x30, 0x40, 0x55});
    CHECK(lab::verify_mavlink_v2_crc(frame));
    frame[8] ^= 0x04;
    CHECK(!lab::verify_mavlink_v2_crc(frame));

    // 3. 8-Drone 3D Reciprocal Velocity-Obstacle Crossing Swarm
    const auto sw = lab::simulate_multi_uav_swarm_3d(8, 22.0, 1.6);
    std::printf("SWARM3D n=%d min_sep=%.2fm goal_err=%.2fm collision_free=%d\n",
                sw.num_agents, sw.min_interagent_sep_m, sw.max_goal_error_m, sw.collision_free ? 1 : 0);
    CHECK(sw.valid && sw.collision_free);

    // 4. 4-Way Coupled Aero-Structural-Thermal-Propulsion Solver
    lab::Coupled4WayParams cp;
    cp.airspeed_m_s = 34.0; cp.alpha_deg = 4.5; cp.wall_heat_flux_w_m2 = 850.0;
    const auto cr = lab::solve_coupled_4way_multiphysics(cp);
    std::printf("COUPLED_4WAY iters=%d rigidL=%.1fN elasticL=%.1fN tipW=%.2fmm twist=%.2fdeg Vbus=%.2fV res=%.2e\n",
                cr.fsi_iterations, cr.rigid_lift_n, cr.elastic_lift_n, cr.tip_deflection_mm,
                cr.tip_twist_deg, cr.battery_bus_voltage_v, cr.final_residual_n);
    CHECK(cr.valid && cr.converged && cr.structural_and_bus_ok);
    CHECK(cr.elastic_lift_n > cr.rigid_lift_n);

    // 5. Dynamic Closed-Loop Mechanism Trajectory Sweep (36 crank angles)
    const auto dyn = lab::solve_dynamic_mechanism_trajectory(220.0, 420.0, 36);
    std::printf("DYN_MECH stations=%d closed=%d peak_pin=%.1fN crank_tau=%.2fNm lewis=%.1fMPa\n",
                dyn.stations, dyn.all_stations_closed ? 1 : 0, dyn.peak_pin_force_n, dyn.peak_crank_torque_nm, dyn.peak_gear_lewis_mpa);
    CHECK(dyn.valid && dyn.all_stations_closed);

    // 6. Tier-2 Bounded-Memory & 10,000-Cycle OpenMP Endurance Check
    const auto endu = lab::run_long_session_tier2_endurance(10000);
    std::printf("TIER2_ENDURANCE cycles=%d omp=%d scratch=%.2fKiB checksum=%.2f\n",
                endu.cycles_completed, endu.omp_threads, endu.peak_scratch_kib, endu.checksum);
    CHECK(endu.valid && endu.zero_drift_ok);

    return 0;
}
