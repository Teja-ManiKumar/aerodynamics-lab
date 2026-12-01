#include "lab/flight_rk4.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace lab {
namespace {

constexpr double kGravity = 9.80665;
constexpr double kPi = 3.14159265358979323846;
using State = std::array<double, 13>; // r_w(3), v_w(3), q_bw(4 wxyz), omega_b(3)

std::array<double, 3> rotate_vector(const std::array<double, 4> &q, const std::array<double, 3> &v) {
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    const double tx = 2.0 * (y * v[2] - z * v[1]);
    const double ty = 2.0 * (z * v[0] - x * v[2]);
    const double tz = 2.0 * (x * v[1] - y * v[0]);
    return {
        v[0] + w * tx + (y * tz - z * ty),
        v[1] + w * ty + (z * tx - x * tz),
        v[2] + w * tz + (x * ty - y * tx),
    };
}

std::array<double, 3> rotate_vector_inv(const std::array<double, 4> &q, const std::array<double, 3> &v) {
    return rotate_vector({q[0], -q[1], -q[2], -q[3]}, v);
}

std::array<double, 4> normalize_quat(const std::array<double, 4> &q) {
    const double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (!std::isfinite(n) || n <= 1e-12) {
        return {1.0, 0.0, 0.0, 0.0};
    }
    return {q[0] / n, q[1] / n, q[2] / n, q[3] / n};
}

void quat_to_euler_zyx(const std::array<double, 4> &q, double &roll, double &pitch, double &yaw) {
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    const double sinr = 2.0 * (w * x + y * z);
    const double cosr = 1.0 - 2.0 * (x * x + y * y);
    roll = std::atan2(sinr, cosr);
    const double sinp = std::clamp(2.0 * (w * y - z * x), -1.0, 1.0);
    pitch = std::asin(sinp);
    const double siny = 2.0 * (w * z + x * y);
    const double cosy = 1.0 - 2.0 * (y * y + z * z);
    yaw = std::atan2(siny, cosy);
}

State compute_derivs(const State &s, const MultirotorSimConfig &cfg, double total_thrust_n) {
    const std::array<double, 3> vel = {s[3], s[4], s[5]};
    const std::array<double, 4> q = normalize_quat({s[6], s[7], s[8], s[9]});
    const std::array<double, 3> omega = {s[10], s[11], s[12]};

    const std::array<double, 3> thrust_world = rotate_vector(q, {0.0, 0.0, total_thrust_n});
    const double rx = vel[0] - cfg.wind_world_m_s[0];
    const double ry = vel[1] - cfg.wind_world_m_s[1];
    const double rz = vel[2] - cfg.wind_world_m_s[2];
    const double speed = std::sqrt(rx * rx + ry * ry + rz * rz);
    const double drag_factor = -0.5 * cfg.air_density_kg_m3 * cfg.cd_a_m2 * speed;

    const double ax = (thrust_world[0] + drag_factor * rx) / cfg.mass_kg;
    const double ay = (thrust_world[1] + drag_factor * ry) / cfg.mass_kg;
    const double az = (thrust_world[2] + drag_factor * rz) / cfg.mass_kg - kGravity;

    const double qw = q[0], qx = q[1], qy = q[2], qz = q[3];
    const double ox = omega[0], oy = omega[1], oz = omega[2];
    const double dqw = 0.5 * (-qx * ox - qy * oy - qz * oz);
    const double dqx = 0.5 * (qw * ox + qy * oz - qz * oy);
    const double dqy = 0.5 * (qw * oy - qx * oz + qz * ox);
    const double dqz = 0.5 * (qw * oz + qx * oy - qy * ox);

    // Rigid body Euler rotational dynamics (tau = 0 symmetric attitude hold)
    const double Ix = cfg.inertia_diag_kg_m2[0];
    const double Iy = cfg.inertia_diag_kg_m2[1];
    const double Iz = cfg.inertia_diag_kg_m2[2];
    const double dox = -(Iz - Iy) * oy * oz / Ix;
    const double doy = -(Ix - Iz) * oz * ox / Iy;
    const double doz = -(Iy - Ix) * ox * oy / Iz;

    return {vel[0], vel[1], vel[2], ax, ay, az, dqw, dqx, dqy, dqz, dox, doy, doz};
}

State rk4_step(const State &x, const MultirotorSimConfig &cfg, double total_thrust_n, double dt) {
    const State k1 = compute_derivs(x, cfg, total_thrust_n);
    State x2{};
    for (std::size_t i = 0; i < 13; ++i) x2[i] = x[i] + 0.5 * dt * k1[i];
    const State k2 = compute_derivs(x2, cfg, total_thrust_n);
    State x3{};
    for (std::size_t i = 0; i < 13; ++i) x3[i] = x[i] + 0.5 * dt * k2[i];
    const State k3 = compute_derivs(x3, cfg, total_thrust_n);
    State x4{};
    for (std::size_t i = 0; i < 13; ++i) x4[i] = x[i] + dt * k3[i];
    const State k4 = compute_derivs(x4, cfg, total_thrust_n);

    State out{};
    for (std::size_t i = 0; i < 13; ++i) {
        out[i] = x[i] + (dt / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
    }
    const auto q = normalize_quat({out[6], out[7], out[8], out[9]});
    out[6] = q[0];
    out[7] = q[1];
    out[8] = q[2];
    out[9] = q[3];
    return out;
}

} // namespace

MultirotorSimStepResult run_multirotor_rk4(const MultirotorSimConfig &cfg) {
    if (!std::isfinite(cfg.mass_kg) || cfg.mass_kg <= 0.0 || cfg.n_rotors < 2
        || !std::isfinite(cfg.max_total_thrust_n) || cfg.max_total_thrust_n <= 0.0
        || !std::isfinite(cfg.dt_s) || cfg.dt_s <= 0.0 || !std::isfinite(cfg.duration_s) || cfg.duration_s <= 0.0
        || !std::isfinite(cfg.air_density_kg_m3) || cfg.air_density_kg_m3 <= 0.0) {
        throw std::invalid_argument("Invalid physical parameters for C++20 RK4 multirotor simulation");
    }
    for (double i_axis : cfg.inertia_diag_kg_m2) {
        if (!std::isfinite(i_axis) || i_axis <= 0.0) {
            throw std::invalid_argument("Inertia diagonal terms must be finite and positive");
        }
    }

    const int steps = std::max(1, static_cast<int>(std::ceil(cfg.duration_s / cfg.dt_s - 1e-12)));
    if (steps > 50000) {
        throw std::invalid_argument("Requested RK4 steps exceed 50000 step mobile/desktop safety cap");
    }

    MultirotorSimStepResult res;
    res.ok = true;
    State s = {0.0, 0.0, cfg.initial_altitude_m, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    res.times_s.push_back(0.0);
    res.positions_m.push_back({s[0], s[1], s[2]});
    res.quaternions_wxyz.push_back({s[6], s[7], s[8], s[9]});
    res.max_altitude_m = s[2];
    res.min_bus_voltage_v = cfg.nominal_bus_voltage_v;

    const double rho_scale = cfg.air_density_kg_m3 / 1.225;
    const double max_thrust_scaled = cfg.max_total_thrust_n * rho_scale;
    const double kp_z = 0.85 * cfg.mass_kg;
    const double kd_z = 1.80 * cfg.mass_kg;
    double t = 0.0;

    for (int idx = 0; idx < steps; ++idx) {
        const double h = std::min(cfg.dt_s, cfg.duration_s - t);
        const double total_thrust_cmd = std::max(
            0.0, cfg.mass_kg * kGravity + kp_z * (cfg.target_altitude_m - s[2]) - kd_z * s[5]);
        if (total_thrust_cmd > max_thrust_scaled) {
            res.aborted = true;
            res.error_or_reason = "Propulsion thrust demand exceeds density-scaled max thrust";
            break;
        }
        const double est_current_a = total_thrust_cmd * std::max(0.1, cfg.current_per_n_a);
        const double sag_rate = 0.0006 * cfg.nominal_bus_voltage_v;
        const double v_bus = std::max(0.0, cfg.nominal_bus_voltage_v - cfg.pack_r0_ohm * est_current_a - sag_rate * idx * h);
        if (v_bus < cfg.min_bus_voltage_v) {
            res.aborted = true;
            res.error_or_reason = "Battery bus voltage dropped below cutoff threshold";
            break;
        }
        res.min_bus_voltage_v = std::min(res.min_bus_voltage_v, v_bus);
        s = rk4_step(s, cfg, total_thrust_cmd, h);
        t += h;
        res.step_count += 1;
        res.final_time_s = t;
        res.max_altitude_m = std::max(res.max_altitude_m, s[2]);
        res.times_s.push_back(t);
        res.positions_m.push_back({s[0], s[1], s[2]});
        res.quaternions_wxyz.push_back({s[6], s[7], s[8], s[9]});
    }
    res.final_position_m = {s[0], s[1], s[2]};
    res.final_quaternion_wxyz = {s[6], s[7], s[8], s[9]};
    return res;
}

namespace {

State compute_fixed_wing_derivs(const State &s, const FixedWingSimConfig &cfg,
                                double thrust_n, double de_rad, double da_rad, double dr_rad) {
    const std::array<double, 3> v_w = {s[3], s[4], s[5]};
    const std::array<double, 4> q = normalize_quat({s[6], s[7], s[8], s[9]});
    const std::array<double, 3> om = {s[10], s[11], s[12]};

    const std::array<double, 3> v_rel_w = {
        v_w[0] - cfg.wind_world_m_s[0],
        v_w[1] - cfg.wind_world_m_s[1],
        v_w[2] - cfg.wind_world_m_s[2],
    };
    const std::array<double, 3> v_b = rotate_vector_inv(q, v_rel_w);

    // Z-up body (+x fwd, +y left, +z up) -> FRD aerodynamic axes (+x fwd, +y right, +z down)
    const double u = v_b[0];
    const double v_frd = -v_b[1];
    const double w_frd = -v_b[2];
    const double p = om[0];
    const double q_frd = -om[1];
    const double r_frd = -om[2];

    const double airspeed = std::sqrt(u * u + v_frd * v_frd + w_frd * w_frd);
    const double v_safe = std::max(1.0, airspeed);
    const double alpha = std::atan2(w_frd, std::max(0.5, u));
    const double beta = std::asin(std::clamp(v_frd / v_safe, -0.99, 0.99));
    const double stall_rad = cfg.alpha_stall_deg * (kPi / 180.0);
    const double alpha_eff = std::clamp(alpha, -stall_rad, stall_rad);

    const double qbar = 0.5 * cfg.air_density_kg_m3 * airspeed * airspeed;
    const double S = cfg.wing_area_m2;
    const double b = cfg.wingspan_m;
    const double c = cfg.mean_chord_m;
    const double inv_2v = 1.0 / (2.0 * v_safe);

    const double cl = cfg.cl0 + cfg.cl_alpha * alpha_eff + 3.8 * (q_frd * c * inv_2v) + 0.42 * de_rad;
    const double k_ind = 1.0 / (kPi * std::max(1.2, cfg.aspect_ratio) * std::clamp(cfg.span_efficiency, 0.4, 1.0));
    const double post_stall = std::max(0.0, std::abs(alpha) - stall_rad);
    const double cd = cfg.cd0 + k_ind * cl * cl + 1.8 * post_stall * post_stall;
    const double cy = -0.35 * beta + 0.14 * dr_rad;

    const double c_roll = -0.08 * beta - 0.45 * (p * b * inv_2v) + 0.12 * (r_frd * b * inv_2v) + 0.22 * da_rad;
    const double c_pitch = cfg.cm0 + cfg.cm_alpha * alpha_eff + cfg.cm_q * (q_frd * c * inv_2v) + cfg.cm_de * de_rad;
    const double c_yaw = 0.10 * beta - 0.05 * (p * b * inv_2v) - 0.14 * (r_frd * b * inv_2v) - 0.09 * dr_rad;

    const double lift = qbar * S * cl;
    const double drag = qbar * S * cd;
    const double side_frd = qbar * S * cy;
    const double ca = std::cos(alpha), sa = std::sin(alpha);

    const std::array<double, 3> f_b = {
        thrust_n - drag * ca + lift * sa,
        -side_frd,
        drag * sa + lift * ca,
    };
    const std::array<double, 3> f_w = rotate_vector(q, f_b);
    const double ax = f_w[0] / cfg.mass_kg;
    const double ay = f_w[1] / cfg.mass_kg;
    const double az = f_w[2] / cfg.mass_kg - kGravity;

    const double mx_b = qbar * S * b * c_roll;
    const double my_b = -(qbar * S * c * c_pitch);
    const double mz_b = -(qbar * S * b * c_yaw);

    const double qw = q[0], qx = q[1], qy = q[2], qz = q[3];
    const double ox = om[0], oy = om[1], oz = om[2];
    const double dqw = 0.5 * (-qx * ox - qy * oy - qz * oz);
    const double dqx = 0.5 * (qw * ox + qy * oz - qz * oy);
    const double dqy = 0.5 * (qw * oy - qx * oz + qz * ox);
    const double dqz = 0.5 * (qw * oz + qx * oy - qy * ox);

    const double Ix = cfg.inertia_diag_kg_m2[0];
    const double Iy = cfg.inertia_diag_kg_m2[1];
    const double Iz = cfg.inertia_diag_kg_m2[2];
    const double dox = (mx_b - (Iz - Iy) * oy * oz) / Ix;
    const double doy = (my_b - (Ix - Iz) * oz * ox) / Iy;
    const double doz = (mz_b - (Iy - Ix) * ox * oy) / Iz;

    return {v_w[0], v_w[1], v_w[2], ax, ay, az, dqw, dqx, dqy, dqz, dox, doy, doz};
}

State rk4_fixed_wing_step(const State &x, const FixedWingSimConfig &cfg,
                          double thrust_n, double de_rad, double da_rad, double dr_rad, double dt) {
    const State k1 = compute_fixed_wing_derivs(x, cfg, thrust_n, de_rad, da_rad, dr_rad);
    State x2{};
    for (std::size_t i = 0; i < 13; ++i) x2[i] = x[i] + 0.5 * dt * k1[i];
    const State k2 = compute_fixed_wing_derivs(x2, cfg, thrust_n, de_rad, da_rad, dr_rad);
    State x3{};
    for (std::size_t i = 0; i < 13; ++i) x3[i] = x[i] + 0.5 * dt * k2[i];
    const State k3 = compute_fixed_wing_derivs(x3, cfg, thrust_n, de_rad, da_rad, dr_rad);
    State x4{};
    for (std::size_t i = 0; i < 13; ++i) x4[i] = x[i] + dt * k3[i];
    const State k4 = compute_fixed_wing_derivs(x4, cfg, thrust_n, de_rad, da_rad, dr_rad);

    State out{};
    for (std::size_t i = 0; i < 13; ++i) {
        out[i] = x[i] + (dt / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
    }
    const auto q = normalize_quat({out[6], out[7], out[8], out[9]});
    out[6] = q[0];
    out[7] = q[1];
    out[8] = q[2];
    out[9] = q[3];
    return out;
}

} // namespace

MultirotorSimStepResult run_fixed_wing_rk4(const FixedWingSimConfig &cfg) {
    if (!std::isfinite(cfg.mass_kg) || cfg.mass_kg <= 0.0
        || !std::isfinite(cfg.wing_area_m2) || cfg.wing_area_m2 <= 0.0
        || !std::isfinite(cfg.wingspan_m) || cfg.wingspan_m <= 0.0
        || !std::isfinite(cfg.mean_chord_m) || cfg.mean_chord_m <= 0.0
        || !std::isfinite(cfg.max_thrust_n) || cfg.max_thrust_n <= 0.0
        || !std::isfinite(cfg.dt_s) || cfg.dt_s <= 0.0
        || !std::isfinite(cfg.duration_s) || cfg.duration_s <= 0.0
        || !std::isfinite(cfg.air_density_kg_m3) || cfg.air_density_kg_m3 <= 0.0
        || !std::isfinite(cfg.initial_airspeed_m_s) || cfg.initial_airspeed_m_s < 1.0) {
        throw std::invalid_argument("Invalid physical parameters for C++20 RK4 fixed-wing simulation");
    }
    for (double i_axis : cfg.inertia_diag_kg_m2) {
        if (!std::isfinite(i_axis) || i_axis <= 0.0) {
            throw std::invalid_argument("Inertia diagonal terms must be finite and positive");
        }
    }

    const int steps = std::max(1, static_cast<int>(std::ceil(cfg.duration_s / cfg.dt_s - 1e-12)));
    if (steps > 50000) {
        throw std::invalid_argument("Requested RK4 steps exceed 50000 step desktop safety cap");
    }

    // Initialize in trimmed level attitude (nose-up by initial alpha trim) with +X forward velocity
    const double weight_n = cfg.mass_kg * kGravity;
    const double q0 = 0.5 * cfg.air_density_kg_m3 * cfg.initial_airspeed_m_s * cfg.initial_airspeed_m_s;
    const double cl_trim0 = weight_n / std::max(1e-6, q0 * cfg.wing_area_m2);
    const double alpha_trim0 = std::clamp((cl_trim0 - cfg.cl0) / std::max(0.5, cfg.cl_alpha), -0.15, 0.22);
    const double half_th = 0.5 * (-alpha_trim0); // Z-up pitch up around +Y is negative Y rotation: theta = -pitch_euler_y
    // Around world +Y (left wing): rotating nose (+X) up toward +Z corresponds to negative rotation around +Y.
    State s = {
        0.0, 0.0, cfg.initial_altitude_m,
        cfg.initial_airspeed_m_s, 0.0, 0.0,
        std::cos(half_th), 0.0, std::sin(half_th), 0.0,
        0.0, 0.0, 0.0,
    };

    MultirotorSimStepResult res;
    res.ok = true;
    res.times_s.push_back(0.0);
    res.positions_m.push_back({s[0], s[1], s[2]});
    res.quaternions_wxyz.push_back({s[6], s[7], s[8], s[9]});
    res.max_altitude_m = s[2];
    res.min_bus_voltage_v = cfg.nominal_bus_voltage_v;

    const double rho_scale = cfg.air_density_kg_m3 / 1.225;
    const double max_thrust_scaled = cfg.max_thrust_n * rho_scale;
    double t = 0.0;

    for (int idx = 0; idx < steps; ++idx) {
        const double h = std::min(cfg.dt_s, cfg.duration_s - t);
        const std::array<double, 4> q = normalize_quat({s[6], s[7], s[8], s[9]});
        double roll = 0.0, pitch_y = 0.0, yaw = 0.0;
        quat_to_euler_zyx(q, roll, pitch_y, yaw);
        // With Z-up (+X fwd, +Y left, +Z up), nose-up pitch theta_aero = -pitch_y
        const double theta_aero = -pitch_y;
        const std::array<double, 3> v_rel_w = {
            s[3] - cfg.wind_world_m_s[0],
            s[4] - cfg.wind_world_m_s[1],
            s[5] - cfg.wind_world_m_s[2],
        };
        const double v_air = std::sqrt(v_rel_w[0] * v_rel_w[0] + v_rel_w[1] * v_rel_w[1] + v_rel_w[2] * v_rel_w[2]);
        const std::array<double, 3> v_b = rotate_vector_inv(q, v_rel_w);
        const double alpha_deg = std::atan2(-v_b[2], std::max(0.5, v_b[0])) * (180.0 / kPi);
        if (std::abs(alpha_deg) > cfg.alpha_stall_deg + 3.0) {
            res.aborted = true;
            res.error_or_reason = "Fixed-wing aerodynamic stall exceeded alpha_stall";
            break;
        }
        if (s[2] < 0.0) {
            res.aborted = true;
            res.error_or_reason = "Fixed-wing terrain impact (altitude < 0 m)";
            break;
        }

        // Closed-loop climb/altitude pitch autopilot + autothrottle
        const double alt_err = cfg.target_altitude_m - s[2];
        const double gamma_cmd = std::clamp(0.14 * alt_err - 0.06 * s[5], -0.22, 0.24);
        const double qbar = 0.5 * cfg.air_density_kg_m3 * std::max(16.0, v_air * v_air);
        const double cl_req = weight_n / std::max(1e-6, qbar * cfg.wing_area_m2);
        const double alpha_cmd = std::clamp((cl_req - cfg.cl0) / std::max(0.5, cfg.cl_alpha), -0.15, 0.24);
        const double theta_cmd = std::clamp(gamma_cmd + alpha_cmd, -0.35, 0.42);
        // Pitch rate nose-up in FRD is q_frd = -s[11]
        const double q_frd = -s[11];
        const double de_rad = std::clamp(-1.8 * (theta_cmd - theta_aero) + 0.35 * q_frd, -0.45, 0.45);
        const double da_rad = std::clamp(-0.6 * roll - 0.15 * s[10], -0.35, 0.35);
        const double dr_rad = std::clamp(0.5 * yaw + 0.15 * (-s[12]), -0.35, 0.35);

        const double k_ind = 1.0 / (kPi * std::max(1.2, cfg.aspect_ratio) * std::clamp(cfg.span_efficiency, 0.4, 1.0));
        const double drag_est = qbar * cfg.wing_area_m2 * (cfg.cd0 + k_ind * cl_req * cl_req);
        const double thrust_req = std::max(
            0.0, drag_est + weight_n * std::sin(gamma_cmd) + 1.8 * cfg.mass_kg * (cfg.target_airspeed_m_s - v_air));
        if (thrust_req > max_thrust_scaled * 1.25 && v_air < cfg.target_airspeed_m_s * 0.65) {
            res.aborted = true;
            res.error_or_reason = "Propulsion thrust demand exceeds density-scaled max thrust";
            break;
        }
        const double thrust_cmd = std::min(max_thrust_scaled, thrust_req);

        const double est_current_a = thrust_cmd * std::max(0.1, cfg.current_per_n_a);
        const double sag_rate = 0.0006 * cfg.nominal_bus_voltage_v;
        const double v_bus = std::max(0.0, cfg.nominal_bus_voltage_v - cfg.pack_r0_ohm * est_current_a - sag_rate * idx * h);
        if (v_bus < cfg.min_bus_voltage_v) {
            res.aborted = true;
            res.error_or_reason = "Battery bus voltage dropped below cutoff threshold";
            break;
        }
        res.min_bus_voltage_v = std::min(res.min_bus_voltage_v, v_bus);

        s = rk4_fixed_wing_step(s, cfg, thrust_cmd, de_rad, da_rad, dr_rad, h);
        t += h;
        res.step_count += 1;
        res.final_time_s = t;
        res.max_altitude_m = std::max(res.max_altitude_m, s[2]);
        res.times_s.push_back(t);
        res.positions_m.push_back({s[0], s[1], s[2]});
        res.quaternions_wxyz.push_back({s[6], s[7], s[8], s[9]});
    }
    res.final_position_m = {s[0], s[1], s[2]};
    res.final_quaternion_wxyz = {s[6], s[7], s[8], s[9]};
    return res;
}

} // namespace lab
