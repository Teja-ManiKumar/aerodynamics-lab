#include "lab/flight_rk4.hpp"
#include "lab/units_and_sparse.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace lab {
namespace {

constexpr double kGravity = 9.80665;
constexpr double kElevatorRateFeedbackS = 0.35;
constexpr double kPi = 3.14159265358979323846;
using State = std::array<double, 13>; // r_w(3), v_w(3), q_bw(4 wxyz), omega_b(3)

template<class Result, class StateVector>
void record_motion(Result &res, double time, const StateVector &s) {
    res.times_s.push_back(time);
    res.positions_m.push_back({s[0], s[1], s[2]});
    res.velocities_m_s.push_back({s[3], s[4], s[5]});
    res.quaternions_wxyz.push_back({s[6], s[7], s[8], s[9]});
    res.omegas_body_rad_s.push_back({s[10], s[11], s[12]});
}

int step_count_or_overflow(double duration, double dt, int limit) {
    if (duration == 0.0) return 0;
    const double count = std::ceil(duration / dt - 1e-12);
    if (!std::isfinite(count) || count > limit) return limit + 1;
    return std::max(1, static_cast<int>(count));
}

bool all_finite(const double *p, std::size_t n) {
    for (std::size_t i = 0; i < n; ++i) {
        if (!std::isfinite(p[i])) return false;
    }
    return true;
}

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

// Strict quaternion normalization: rejects nonfinite or near-zero quaternions instead of substituting identity.
std::array<double, 4> normalize_quat_checked(const std::array<double, 4> &q, const char *ctx) {
    if (!all_finite(q.data(), 4)) {
        throw std::invalid_argument(std::string("Non-finite quaternion in ") + ctx);
    }
    const double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (!std::isfinite(n) || n <= 1e-12) {
        throw std::invalid_argument(std::string("Zero-norm quaternion in ") + ctx);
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

std::array<double, 3> mat3_mul_vec(const std::array<double, 9> &m, const std::array<double, 3> &v) {
    return {
        m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
        m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
        m[6] * v[0] + m[7] * v[1] + m[8] * v[2],
    };
}

std::array<double, 3> cross3(const std::array<double, 3> &a, const std::array<double, 3> &b) {
    return {
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    };
}

// Solve 3x3 symmetric linear system A x = b via direct cofactor inverse; throws if singular or non-SPD.
bool check_and_invert_spd_3x3(const std::array<double, 9> &a, std::array<double, 9> &inv_out) {
    if (!all_finite(a.data(), 9)) return false;
    // Symmetry check
    if (std::abs(a[1] - a[3]) > 1e-12 || std::abs(a[2] - a[6]) > 1e-12 || std::abs(a[5] - a[7]) > 1e-12) {
        return false;
    }
    // Sylvester principal minors > 0 check for positive definiteness
    const double m1 = a[0];
    const double m2 = a[0] * a[4] - a[1] * a[3];
    const double c00 = a[4] * a[8] - a[5] * a[7];
    const double c01 = a[5] * a[6] - a[3] * a[8];
    const double c02 = a[3] * a[7] - a[4] * a[6];
    const double det = a[0] * c00 + a[1] * c01 + a[2] * c02;
    if (!(m1 > 0.0 && m2 > 0.0 && det > 0.0)) {
        return false;
    }
    const double inv_det = 1.0 / det;
    inv_out[0] = c00 * inv_det;
    inv_out[1] = (a[2] * a[7] - a[1] * a[8]) * inv_det;
    inv_out[2] = (a[1] * a[5] - a[2] * a[4]) * inv_det;
    inv_out[3] = c01 * inv_det;
    inv_out[4] = (a[0] * a[8] - a[2] * a[6]) * inv_det;
    inv_out[5] = (a[2] * a[3] - a[0] * a[5]) * inv_det;
    inv_out[6] = c02 * inv_det;
    inv_out[7] = (a[1] * a[6] - a[0] * a[7]) * inv_det;
    inv_out[8] = (a[0] * a[4] - a[1] * a[3]) * inv_det;
    return all_finite(inv_out.data(), 9);
}

State compute_derivs(const State &s, const MultirotorSimConfig &cfg, double total_thrust_n) {
    if (!all_finite(s.data(), 13)) {
        throw std::runtime_error("Non-finite flight state in multirotor RK4 derivative");
    }
    const std::array<double, 3> vel = {s[3], s[4], s[5]};
    const std::array<double, 4> q = normalize_quat_checked({s[6], s[7], s[8], s[9]}, "multirotor_derivs");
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
    if (!all_finite(out.data(), 13)) {
        throw std::runtime_error("Non-finite integrated state in multirotor RK4");
    }
    const auto q = normalize_quat_checked({out[6], out[7], out[8], out[9]}, "multirotor_rk4_step");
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
        || !std::isfinite(cfg.air_density_kg_m3) || cfg.air_density_kg_m3 <= 0.0
        || !std::isfinite(cfg.cd_a_m2) || cfg.cd_a_m2 < 0.0
        || !std::isfinite(cfg.current_per_n_a) || cfg.current_per_n_a < 0.0
        || !std::isfinite(cfg.pack_r0_ohm) || cfg.pack_r0_ohm < 0.0
        || !std::isfinite(cfg.nominal_bus_voltage_v) || cfg.nominal_bus_voltage_v <= 0.0
        || !std::isfinite(cfg.min_bus_voltage_v) || cfg.min_bus_voltage_v < 0.0
        || !std::isfinite(cfg.initial_altitude_m) || !std::isfinite(cfg.target_altitude_m)
        || !all_finite(cfg.wind_world_m_s.data(), 3)) {
        throw std::invalid_argument("Invalid physical parameters for C++20 RK4 multirotor simulation");
    }
    for (double i_axis : cfg.inertia_diag_kg_m2) {
        if (!std::isfinite(i_axis) || i_axis <= 0.0) {
            throw std::invalid_argument("Inertia diagonal terms must be finite and positive");
        }
    }

    const int steps = step_count_or_overflow(cfg.duration_s, cfg.dt_s, 50000);
    if (steps > 50000) {
        throw std::invalid_argument("Requested RK4 steps exceed 50000 step mobile/desktop safety cap");
    }

    MultirotorSimStepResult res;
    res.ok = true;
    res.model_fidelity = "SYNTHETIC_SCREENING_FIXED_CURRENT_AND_LINEAR_VOLTAGE_RAMP";
    State s = {0.0, 0.0, cfg.initial_altitude_m, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    record_motion(res, 0.0, s);
    res.max_altitude_m = s[2];
    res.min_bus_voltage_v = cfg.nominal_bus_voltage_v;

    const double rho_scale = cfg.air_density_kg_m3 / 1.225;
    const double max_thrust_scaled = cfg.max_total_thrust_n * rho_scale;
    const double kp_z = 0.85 * cfg.mass_kg;
    const double kd_z = 1.80 * cfg.mass_kg;
    double t = 0.0;

    for (int idx = 0; idx < steps; ++idx) {
        const double remaining = cfg.duration_s - t;
        if (remaining <= 1e-14) break;
        const double h = std::min(cfg.dt_s, remaining);
        const double total_thrust_cmd = std::max(
            0.0, cfg.mass_kg * kGravity + kp_z * (cfg.target_altitude_m - s[2]) - kd_z * s[5]);
        if (total_thrust_cmd > max_thrust_scaled) {
            res.aborted = true;
            res.error_or_reason = "Propulsion thrust demand exceeds density-scaled max thrust";
            break;
        }
        const double est_current_a = total_thrust_cmd * cfg.current_per_n_a;
        const double sag_rate = 0.0006 * cfg.nominal_bus_voltage_v;
        const double v_bus = std::max(0.0, cfg.nominal_bus_voltage_v - cfg.pack_r0_ohm * est_current_a - sag_rate * t);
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
        record_motion(res, t, s);
    }
    res.final_position_m = {s[0], s[1], s[2]};
    res.final_quaternion_wxyz = {s[6], s[7], s[8], s[9]};
    return res;
}

FixedWingAeroEval evaluate_fixed_wing_aero_frd(
    const FixedWingSimConfig &cfg,
    const std::array<double, 3> &vel_body_m_s,
    const std::array<double, 3> &omega_body_rad_s,
    double de_rad,
    double da_rad,
    double dr_rad,
    double thrust_n) {
    FixedWingAeroEval out;
    if (!all_finite(vel_body_m_s.data(), 3) || !all_finite(omega_body_rad_s.data(), 3)
        || !std::isfinite(de_rad) || !std::isfinite(da_rad) || !std::isfinite(dr_rad) || !std::isfinite(thrust_n)) {
        out.applicable = false;
        out.applicability_reason = "Non-finite aerodynamic velocity, rates, or controls";
        return out;
    }

    // Z-up body (+x fwd, +y left, +z up) -> FRD aerodynamic axes (+x fwd, +y right, +z down)
    const double u = vel_body_m_s[0];
    const double v_frd = -vel_body_m_s[1];
    const double w_frd = -vel_body_m_s[2];
    const double p = omega_body_rad_s[0];
    const double q_frd = -omega_body_rad_s[1];
    const double r_frd = -omega_body_rad_s[2];

    const double airspeed = std::sqrt(u * u + v_frd * v_frd + w_frd * w_frd);
    out.airspeed_m_s = airspeed;
    out.u_frd_m_s = u;
    if (airspeed < 2.0) {
        out.applicable = false;
        out.applicability_reason = "Near-zero airspeed (< 2.0 m/s) outside fixed-wing derivative envelope";
        return out;
    }
    if (u <= 0.0) {
        out.applicable = false;
        out.applicability_reason = "Reversed axial flow (u <= 0 m/s) outside fixed-wing derivative envelope";
        return out;
    }

    const double alpha = std::atan2(w_frd, u);
    const double beta = std::asin(std::clamp(v_frd / airspeed, -1.0, 1.0));
    out.alpha_rad = alpha;
    out.beta_rad = beta;
    const double stall_rad = cfg.alpha_stall_deg * (kPi / 180.0);
    const double alpha_eff = std::clamp(alpha, -stall_rad, stall_rad);

    const double qbar = 0.5 * cfg.air_density_kg_m3 * airspeed * airspeed;
    const double S = cfg.wing_area_m2;
    const double b = cfg.wingspan_m;
    const double c = cfg.mean_chord_m;
    const double inv_2v = 1.0 / (2.0 * airspeed);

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

    out.cl = cl;
    out.cd = cd;
    out.force_body_n = {
        thrust_n - drag * ca + lift * sa,
        -side_frd,
        drag * sa + lift * ca,
    };
    out.torque_body_nm = {
        qbar * S * b * c_roll,
        -(qbar * S * c * c_pitch),
        -(qbar * S * b * c_yaw),
    };
    out.applicable = true;
    return out;
}

namespace {

State compute_fixed_wing_derivs(const State &s, const FixedWingSimConfig &cfg,
                                const std::array<double, 9> &inv_inertia,
                                double thrust_n, double de_rad, double da_rad, double dr_rad) {
    if (!all_finite(s.data(), 13)) {
        throw std::runtime_error("Non-finite flight state in fixed-wing RK4 derivative");
    }
    const std::array<double, 3> v_w = {s[3], s[4], s[5]};
    const std::array<double, 4> q = normalize_quat_checked({s[6], s[7], s[8], s[9]}, "fixed_wing_derivs");
    const std::array<double, 3> om = {s[10], s[11], s[12]};

    const std::array<double, 3> v_rel_w = {
        v_w[0] - cfg.wind_world_m_s[0],
        v_w[1] - cfg.wind_world_m_s[1],
        v_w[2] - cfg.wind_world_m_s[2],
    };
    const std::array<double, 3> v_b = rotate_vector_inv(q, v_rel_w);
    const auto aero = evaluate_fixed_wing_aero_frd(cfg, v_b, om, de_rad, da_rad, dr_rad, thrust_n);
    if (!aero.applicable) {
        throw std::runtime_error(aero.applicability_reason);
    }

    const std::array<double, 3> f_w = rotate_vector(q, aero.force_body_n);
    const double ax = f_w[0] / cfg.mass_kg;
    const double ay = f_w[1] / cfg.mass_kg;
    const double az = f_w[2] / cfg.mass_kg - kGravity;

    const double qw = q[0], qx = q[1], qy = q[2], qz = q[3];
    const double ox = om[0], oy = om[1], oz = om[2];
    const double dqw = 0.5 * (-qx * ox - qy * oy - qz * oz);
    const double dqx = 0.5 * (qw * ox + qy * oz - qz * oy);
    const double dqy = 0.5 * (qw * oy - qx * oz + qz * ox);
    const double dqz = 0.5 * (qw * oz + qx * oy - qy * ox);

    std::array<double, 3> domega{};
    if (cfg.inertia_tensor_kg_m2) {
        const auto gyroscopic = cross3(om, mat3_mul_vec(*cfg.inertia_tensor_kg_m2, om));
        domega = mat3_mul_vec(inv_inertia, {
            aero.torque_body_nm[0] - gyroscopic[0],
            aero.torque_body_nm[1] - gyroscopic[1],
            aero.torque_body_nm[2] - gyroscopic[2],
        });
    } else {
        const double Ix = cfg.inertia_diag_kg_m2[0];
        const double Iy = cfg.inertia_diag_kg_m2[1];
        const double Iz = cfg.inertia_diag_kg_m2[2];
        domega = {
            (aero.torque_body_nm[0] - (Iz - Iy) * oy * oz) / Ix,
            (aero.torque_body_nm[1] - (Ix - Iz) * oz * ox) / Iy,
            (aero.torque_body_nm[2] - (Iy - Ix) * ox * oy) / Iz,
        };
    }

    return {v_w[0], v_w[1], v_w[2], ax, ay, az, dqw, dqx, dqy, dqz, domega[0], domega[1], domega[2]};
}

State rk4_fixed_wing_step(const State &x, const FixedWingSimConfig &cfg,
                          const std::array<double, 9> &inv_inertia,
                          double thrust_n, double de_rad, double da_rad, double dr_rad, double dt) {
    const State k1 = compute_fixed_wing_derivs(x, cfg, inv_inertia, thrust_n, de_rad, da_rad, dr_rad);
    State x2{};
    for (std::size_t i = 0; i < 13; ++i) x2[i] = x[i] + 0.5 * dt * k1[i];
    const State k2 = compute_fixed_wing_derivs(x2, cfg, inv_inertia, thrust_n, de_rad, da_rad, dr_rad);
    State x3{};
    for (std::size_t i = 0; i < 13; ++i) x3[i] = x[i] + 0.5 * dt * k2[i];
    const State k3 = compute_fixed_wing_derivs(x3, cfg, inv_inertia, thrust_n, de_rad, da_rad, dr_rad);
    State x4{};
    for (std::size_t i = 0; i < 13; ++i) x4[i] = x[i] + dt * k3[i];
    const State k4 = compute_fixed_wing_derivs(x4, cfg, inv_inertia, thrust_n, de_rad, da_rad, dr_rad);

    State out{};
    for (std::size_t i = 0; i < 13; ++i) {
        out[i] = x[i] + (dt / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
    }
    if (!all_finite(out.data(), 13)) {
        throw std::runtime_error("Non-finite integrated state in fixed-wing RK4");
    }
    const auto q = normalize_quat_checked({out[6], out[7], out[8], out[9]}, "fixed_wing_rk4_step");
    out[6] = q[0];
    out[7] = q[1];
    out[8] = q[2];
    out[9] = q[3];
    return out;
}

} // namespace

double fixed_wing_screening_step_s(const FixedWingSimConfig &cfg) {
    double inverse_pitch_inertia;
    if (cfg.inertia_tensor_kg_m2) {
        std::array<double, 9> inverse{};
        if (!check_and_invert_spd_3x3(*cfg.inertia_tensor_kg_m2, inverse))
            throw std::invalid_argument("Invalid fixed-wing inertia tensor");
        inverse_pitch_inertia = inverse[4];
    } else {
        inverse_pitch_inertia = 1.0 / cfg.inertia_diag_kg_m2[1];
    }
    const double v = cfg.initial_airspeed_m_s;
    const double c = cfg.mean_chord_m;
    // The elevator is held throughout each RK4 step. Sample at least once per
    // damping time constant, including the controller's pitch-rate feedback.
    const double rate = 0.5 * cfg.air_density_kg_m3 * cfg.wing_area_m2 * c * inverse_pitch_inertia *
        (std::abs(cfg.cm_de) * kElevatorRateFeedbackS * v * v + std::abs(cfg.cm_q) * c * v * 0.5);
    if (!std::isfinite(rate) || rate < 0.0)
        throw std::invalid_argument("Invalid fixed-wing pitch response");
    return cfg.dt_s / std::max(1.0, std::ceil(rate * cfg.dt_s));
}

MultirotorSimStepResult run_fixed_wing_rk4(const FixedWingSimConfig &cfg) {
    if (!std::isfinite(cfg.mass_kg) || cfg.mass_kg <= 0.0
        || !std::isfinite(cfg.wing_area_m2) || cfg.wing_area_m2 <= 0.0
        || !std::isfinite(cfg.wingspan_m) || cfg.wingspan_m <= 0.0
        || !std::isfinite(cfg.mean_chord_m) || cfg.mean_chord_m <= 0.0
        || !std::isfinite(cfg.max_thrust_n) || cfg.max_thrust_n <= 0.0
        || !std::isfinite(cfg.dt_s) || cfg.dt_s <= 0.0
        || !std::isfinite(cfg.duration_s) || cfg.duration_s <= 0.0
        || !std::isfinite(cfg.air_density_kg_m3) || cfg.air_density_kg_m3 <= 0.0
        || !std::isfinite(cfg.initial_airspeed_m_s) || cfg.initial_airspeed_m_s < 2.0
        || !std::isfinite(cfg.current_per_n_a) || cfg.current_per_n_a < 0.0
        || !std::isfinite(cfg.pack_r0_ohm) || cfg.pack_r0_ohm < 0.0
        || !all_finite(cfg.wind_world_m_s.data(), 3)) {
        throw std::invalid_argument("Invalid physical parameters for C++20 RK4 fixed-wing simulation");
    }
    std::array<double, 9> inv_inertia{};
    if (cfg.inertia_tensor_kg_m2) {
        const auto &I = *cfg.inertia_tensor_kg_m2;
        if (!check_and_invert_spd_3x3(I, inv_inertia) ||
            !validate_inertia_tensor_about_cog({I[0], I[4], I[8], I[1], I[2], I[5]})) {
            throw std::invalid_argument("Fixed-wing inertia tensor must be symmetric, positive definite and physically admissible");
        }
    } else {
        for (double i_axis : cfg.inertia_diag_kg_m2) {
            if (!std::isfinite(i_axis) || i_axis <= 0.0) {
                throw std::invalid_argument("Inertia diagonal terms must be finite and positive");
            }
        }
    }

    const int steps = step_count_or_overflow(cfg.duration_s, cfg.dt_s, 50000);
    if (steps > 50000) {
        throw std::invalid_argument("Requested RK4 steps exceed 50000 step desktop safety cap");
    }

    const double weight_n = cfg.mass_kg * kGravity;
    const double q0 = 0.5 * cfg.air_density_kg_m3 * cfg.initial_airspeed_m_s * cfg.initial_airspeed_m_s;
    const double cl_trim0 = weight_n / std::max(1e-6, q0 * cfg.wing_area_m2);
    const double alpha_trim0 = std::clamp((cl_trim0 - cfg.cl0) / std::max(0.5, cfg.cl_alpha), -0.15, 0.22);
    const double half_th = 0.5 * (-alpha_trim0);
    // The configured airspeed is relative to the air mass. The integrated velocity is ground-relative.
    State s = {
        0.0, 0.0, cfg.initial_altitude_m,
        cfg.initial_airspeed_m_s + cfg.wind_world_m_s[0], cfg.wind_world_m_s[1], cfg.wind_world_m_s[2],
        std::cos(half_th), 0.0, std::sin(half_th), 0.0,
        0.0, 0.0, 0.0,
    };

    MultirotorSimStepResult res;
    res.ok = true;
    res.model_fidelity = "SYNTHETIC_SCREENING_FIXED_WING_6DOF_LINEAR_VOLTAGE_RAMP";
    record_motion(res, 0.0, s);
    res.max_altitude_m = s[2];
    res.min_bus_voltage_v = cfg.nominal_bus_voltage_v;

    const double rho_scale = cfg.air_density_kg_m3 / 1.225;
    const double max_thrust_scaled = cfg.max_thrust_n * rho_scale;
    double t = 0.0;

    for (int idx = 0; idx < steps; ++idx) {
        const double remaining = cfg.duration_s - t;
        if (remaining <= 1e-14) break;
        const double h = std::min(cfg.dt_s, remaining);
        const std::array<double, 4> q = normalize_quat_checked({s[6], s[7], s[8], s[9]}, "fixed_wing_loop");
        double roll = 0.0, pitch_y = 0.0, yaw = 0.0;
        quat_to_euler_zyx(q, roll, pitch_y, yaw);
        const double theta_aero = -pitch_y;
        const std::array<double, 3> v_rel_w = {
            s[3] - cfg.wind_world_m_s[0],
            s[4] - cfg.wind_world_m_s[1],
            s[5] - cfg.wind_world_m_s[2],
        };
        const double v_air = std::sqrt(v_rel_w[0] * v_rel_w[0] + v_rel_w[1] * v_rel_w[1] + v_rel_w[2] * v_rel_w[2]);
        const std::array<double, 3> v_b = rotate_vector_inv(q, v_rel_w);
        if (v_air < 2.0 || v_b[0] <= 0.0) {
            res.aborted = true;
            res.error_or_reason = "Fixed-wing aerodynamic model inapplicable: reversed or near-zero axial flow";
            break;
        }
        const double alpha_deg = std::atan2(-v_b[2], v_b[0]) * (180.0 / kPi);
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

        const double alt_err = cfg.target_altitude_m - s[2];
        const double gamma_cmd = std::clamp(0.14 * alt_err - 0.06 * s[5], -0.22, 0.24);
        const double qbar = 0.5 * cfg.air_density_kg_m3 * std::max(4.0, v_air * v_air);
        const double cl_req = weight_n / std::max(1e-6, qbar * cfg.wing_area_m2);
        const double alpha_cmd = std::clamp((cl_req - cfg.cl0) / std::max(0.5, cfg.cl_alpha), -0.15, 0.24);
        const double theta_cmd = std::clamp(gamma_cmd + alpha_cmd, -0.35, 0.42);
        const double q_frd = -s[11];
        const double de_rad = std::clamp(-1.8 * (theta_cmd - theta_aero) + kElevatorRateFeedbackS * q_frd, -0.45, 0.45);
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

        const double est_current_a = thrust_cmd * cfg.current_per_n_a;
        const double sag_rate = 0.0006 * cfg.nominal_bus_voltage_v;
        const double v_bus = std::max(0.0, cfg.nominal_bus_voltage_v - cfg.pack_r0_ohm * est_current_a - sag_rate * t);
        if (v_bus < cfg.min_bus_voltage_v) {
            res.aborted = true;
            res.error_or_reason = "Battery bus voltage dropped below cutoff threshold";
            break;
        }
        res.min_bus_voltage_v = std::min(res.min_bus_voltage_v, v_bus);

        s = rk4_fixed_wing_step(s, cfg, inv_inertia, thrust_cmd, de_rad, da_rad, dr_rad, h);
        t += h;
        res.step_count += 1;
        res.final_time_s = t;
        res.max_altitude_m = std::max(res.max_altitude_m, s[2]);
        record_motion(res, t, s);
    }
    res.final_position_m = {s[0], s[1], s[2]};
    res.final_quaternion_wxyz = {s[6], s[7], s[8], s[9]};
    return res;
}

CoupledMultirotorResult run_coupled_multirotor_rk4(const CoupledMultirotorConfig &cfg) {
    CoupledMultirotorResult out;
    std::array<double, 9> inv_inertia{};
    if (!std::isfinite(cfg.mass_kg) || cfg.mass_kg <= 0.0
        || !check_and_invert_spd_3x3(cfg.inertia_tensor_kg_m2, inv_inertia)
        || !std::isfinite(cfg.dt_s) || cfg.dt_s <= 0.0
        || !std::isfinite(cfg.duration_s) || cfg.duration_s <= 0.0
        || !std::isfinite(cfg.air_density_kg_m3) || cfg.air_density_kg_m3 <= 0.0
        || !std::isfinite(cfg.cd_a_m2) || cfg.cd_a_m2 < 0.0
        || !std::isfinite(cfg.battery_capacity_ah) || cfg.battery_capacity_ah <= 0.0
        || !std::isfinite(cfg.battery_r0_ohm) || cfg.battery_r0_ohm < 0.0
        || !std::isfinite(cfg.battery_ocv_empty_v) || !std::isfinite(cfg.battery_ocv_full_v)
        || cfg.battery_ocv_full_v < cfg.battery_ocv_empty_v
        || !std::isfinite(cfg.pack_thermal_cap_j_k) || cfg.pack_thermal_cap_j_k <= 0.0
        || !std::isfinite(cfg.pack_thermal_cond_w_k) || cfg.pack_thermal_cond_w_k < 0.0
        || !std::isfinite(cfg.ambient_temp_c) || !std::isfinite(cfg.max_pack_temp_c)
        || !std::isfinite(cfg.min_bus_voltage_v) || cfg.min_bus_voltage_v < 0.0
        || !std::isfinite(cfg.rotor_current_per_n_a) || cfg.rotor_current_per_n_a < 0.0
        || !std::isfinite(cfg.initial_time_s) || cfg.initial_time_s < 0.0
        || !std::isfinite(cfg.initial_soc_fraction) || cfg.initial_soc_fraction <= 0.0 || cfg.initial_soc_fraction > 1.0
        || !std::isfinite(cfg.initial_energy_consumed_j) || cfg.initial_energy_consumed_j < 0.0
        || !all_finite(cfg.initial_position_m.data(), 3)
        || !all_finite(cfg.initial_velocity_m_s.data(), 3)
        || !all_finite(cfg.initial_omega_body_rad_s.data(), 3)
        || !all_finite(cfg.wind_world_m_s.data(), 3)) {
        out.aborted = true;
        out.error_or_reason = "Invalid mass, inertia tensor, electro-thermal parameters, or initial state";
        return out;
    }

    std::array<double, 4> q0{};
    try {
        q0 = normalize_quat_checked(cfg.initial_quaternion_wxyz, "coupled_multirotor_init");
    } catch (const std::exception &ex) {
        out.aborted = true;
        out.error_or_reason = ex.what();
        return out;
    }

    if (!cfg.closed_loop_altitude_hold && cfg.rotor_thrust_cmds_n.size() != cfg.rotors.size()) {
        out.aborted = true;
        out.error_or_reason = "Open-loop coupled flight requires rotor_thrust_cmds_n matching rotors count";
        return out;
    }
    for (const auto &r : cfg.rotors) {
        const double dnorm = std::sqrt(
            r.thrust_axis_body[0] * r.thrust_axis_body[0]
            + r.thrust_axis_body[1] * r.thrust_axis_body[1]
            + r.thrust_axis_body[2] * r.thrust_axis_body[2]);
        if (!all_finite(r.position_body_m.data(), 3) || !all_finite(r.thrust_axis_body.data(), 3)
            || dnorm <= 1e-12 || (r.spin_direction != 1 && r.spin_direction != -1)
            || !std::isfinite(r.max_thrust_n) || r.max_thrust_n < 0.0
            || !std::isfinite(r.torque_per_thrust_nm_n) || r.torque_per_thrust_nm_n < 0.0) {
            out.aborted = true;
            out.error_or_reason = "Invalid rotor geometry or sign specification";
            return out;
        }
    }

    const int steps = step_count_or_overflow(cfg.duration_s, cfg.dt_s, 50000);
    if (steps > 50000) {
        out.aborted = true;
        out.error_or_reason = "Step budget exceeds 50000 steps";
        return out;
    }

    State s = {
        cfg.initial_position_m[0], cfg.initial_position_m[1], cfg.initial_position_m[2],
        cfg.initial_velocity_m_s[0], cfg.initial_velocity_m_s[1], cfg.initial_velocity_m_s[2],
        q0[0], q0[1], q0[2], q0[3],
        cfg.initial_omega_body_rad_s[0], cfg.initial_omega_body_rad_s[1], cfg.initial_omega_body_rad_s[2],
    };

    const auto eval_wrench = [&](const State &st, const std::vector<double> &thrusts,
                                 std::array<double, 3> &f_body, std::array<double, 3> &tau_body) {
        f_body = {0.0, 0.0, 0.0};
        tau_body = {0.0, 0.0, 0.0};
        for (std::size_t i = 0; i < cfg.rotors.size(); ++i) {
            const auto &r = cfg.rotors[i];
            const double ti = thrusts[i];
            const double dn = std::sqrt(
                r.thrust_axis_body[0] * r.thrust_axis_body[0]
                + r.thrust_axis_body[1] * r.thrust_axis_body[1]
                + r.thrust_axis_body[2] * r.thrust_axis_body[2]);
            const std::array<double, 3> d_unit = {
                r.thrust_axis_body[0] / dn, r.thrust_axis_body[1] / dn, r.thrust_axis_body[2] / dn
            };
            const std::array<double, 3> fi = {ti * d_unit[0], ti * d_unit[1], ti * d_unit[2]};
            const auto m_arm = cross3(r.position_body_m, fi);
            const double q_react = -static_cast<double>(r.spin_direction) * r.torque_per_thrust_nm_n * ti;
            for (int k = 0; k < 3; ++k) {
                f_body[k] += fi[k];
                tau_body[k] += m_arm[k] + q_react * d_unit[k];
            }
        }
        if (cfg.cd_a_m2 > 0.0) {
            const std::array<double, 4> q = normalize_quat_checked({st[6], st[7], st[8], st[9]}, "coupled_drag");
            const double rx = st[3] - cfg.wind_world_m_s[0];
            const double ry = st[4] - cfg.wind_world_m_s[1];
            const double rz = st[5] - cfg.wind_world_m_s[2];
            const double spd = std::sqrt(rx * rx + ry * ry + rz * rz);
            const double df = -0.5 * cfg.air_density_kg_m3 * cfg.cd_a_m2 * spd;
            const auto f_drag_b = rotate_vector_inv(q, {df * rx, df * ry, df * rz});
            for (int k = 0; k < 3; ++k) f_body[k] += f_drag_b[k];
        }
    };

    const auto derivs = [&](const State &st, const std::vector<double> &thrusts) -> State {
        if (!all_finite(st.data(), 13)) throw std::runtime_error("Non-finite state in coupled multirotor");
        const std::array<double, 4> q = normalize_quat_checked({st[6], st[7], st[8], st[9]}, "coupled_derivs");
        std::array<double, 3> f_b{}, tau_b{};
        eval_wrench(st, thrusts, f_b, tau_b);
        const auto f_w = rotate_vector(q, f_b);
        const double ax = f_w[0] / cfg.mass_kg;
        const double ay = f_w[1] / cfg.mass_kg;
        const double az = f_w[2] / cfg.mass_kg - (cfg.enable_gravity ? kGravity : 0.0);

        const double qw = q[0], qx = q[1], qy = q[2], qz = q[3];
        const double ox = st[10], oy = st[11], oz = st[12];
        const double dqw = 0.5 * (-qx * ox - qy * oy - qz * oz);
        const double dqx = 0.5 * (qw * ox + qy * oz - qz * oy);
        const double dqy = 0.5 * (qw * oy - qx * oz + qz * ox);
        const double dqz = 0.5 * (qw * oz + qx * oy - qy * ox);

        const std::array<double, 3> om = {ox, oy, oz};
        const auto Iw = mat3_mul_vec(cfg.inertia_tensor_kg_m2, om);
        const auto cor = cross3(om, Iw);
        const std::array<double, 3> rhs = {tau_b[0] - cor[0], tau_b[1] - cor[1], tau_b[2] - cor[2]};
        const auto dom = mat3_mul_vec(inv_inertia, rhs);
        return {st[3], st[4], st[5], ax, ay, az, dqw, dqx, dqy, dqz, dom[0], dom[1], dom[2]};
    };

    const auto L_init_b = mat3_mul_vec(cfg.inertia_tensor_kg_m2, cfg.initial_omega_body_rad_s);
    out.initial_angular_momentum_world_nms = rotate_vector(q0, L_init_b);
    out.initial_rot_ke_j = 0.5 * (
        cfg.initial_omega_body_rad_s[0] * L_init_b[0]
        + cfg.initial_omega_body_rad_s[1] * L_init_b[1]
        + cfg.initial_omega_body_rad_s[2] * L_init_b[2]);

    double soc = cfg.initial_soc_fraction;
    double temp_c = std::isfinite(cfg.initial_pack_temp_c) ? cfg.initial_pack_temp_c : cfg.ambient_temp_c;
    if (!std::isfinite(temp_c) || temp_c > cfg.max_pack_temp_c) {
        out.ok = false;
        out.aborted = true;
        out.thermal_limit_exceeded = std::isfinite(temp_c) && (temp_c > cfg.max_pack_temp_c);
        out.error_or_reason = "Initial battery pack temperature invalid or already exceeds thermal limit";
        return out;
    }
    double t_seg = 0.0;
    double t = cfg.initial_time_s;
    out.final_time_s = t;
    out.energy_consumed_j = cfg.initial_energy_consumed_j;
    const double init_ocv = cfg.battery_ocv_empty_v + (cfg.battery_ocv_full_v - cfg.battery_ocv_empty_v) * soc;
    out.min_bus_voltage_v = init_ocv;
    out.ok = true;
    record_motion(out, t, s);
    out.altitudes_m.push_back(s[2]);
    out.soc_fractions.push_back(soc);
    out.pack_temperatures_c.push_back(temp_c);
    out.cumulative_energy_j.push_back(out.energy_consumed_j);

    std::vector<double> last_thrusts(cfg.rotors.size(), 0.0);
    for (int idx = 0; idx < steps; ++idx) {
        const double rem = cfg.duration_s - t_seg;
        if (rem <= 1e-14) break;
        const double h = std::min(cfg.dt_s, rem);

        std::vector<double> cmds(cfg.rotors.size(), 0.0);
        if (!cfg.rotors.empty()) {
            if (cfg.closed_loop_altitude_hold) {
                const double kp_z = 2.0 * cfg.mass_kg;
                const double kd_z = 2.8 * cfg.mass_kg;
                const double total_req = std::max(
                    0.0, (cfg.enable_gravity ? cfg.mass_kg * kGravity : 0.0)
                             + kp_z * (cfg.target_altitude_m - s[2]) - kd_z * s[5]);
                const double per_r = total_req / static_cast<double>(cfg.rotors.size());
                for (std::size_t r = 0; r < cfg.rotors.size(); ++r) {
                    if (per_r > cfg.rotors[r].max_thrust_n) {
                        out.saturated = true;
                        cmds[r] = cfg.rotors[r].max_thrust_n;
                    } else {
                        cmds[r] = per_r;
                    }
                }
            } else {
                for (std::size_t r = 0; r < cfg.rotors.size(); ++r) {
                    const double req = cfg.rotor_thrust_cmds_n[r];
                    if (!std::isfinite(req) || req < 0.0) {
                        out.ok = false;
                        out.aborted = true;
                        out.error_or_reason = "Rotor thrust command must be finite and >= 0";
                        return out;
                    }
                    if (req > cfg.rotors[r].max_thrust_n) {
                        out.saturated = true;
                        cmds[r] = cfg.rotors[r].max_thrust_n;
                    } else {
                        cmds[r] = req;
                    }
                }
            }
        }
        double total_t = 0.0;
        for (double ti : cmds) total_t += ti;
        const double i_pack = total_t * cfg.rotor_current_per_n_a;
        const double ocv = cfg.battery_ocv_empty_v + (cfg.battery_ocv_full_v - cfg.battery_ocv_empty_v) * soc;
        const double v_bus = ocv - i_pack * cfg.battery_r0_ohm;
        if (v_bus < cfg.min_bus_voltage_v) {
            out.ok = false;
            out.aborted = true;
            out.voltage_cutoff_triggered = true;
            out.earliest_event_kind = "VOLTAGE_CUTOFF";
            out.error_or_reason = "Coupled battery bus voltage dropped below cutoff";
            break;
        }
        out.min_bus_voltage_v = std::min(out.min_bus_voltage_v, v_bus);
        const double q_coulombs = cfg.battery_capacity_ah * 3600.0;
        const double soc_rate = (i_pack > 0.0) ? (i_pack / q_coulombs) : 0.0;
        const double ocv_span = cfg.battery_ocv_full_v - cfg.battery_ocv_empty_v;

        // Detect exact earliest physical limit crossing within [0, h]: voltage cutoff, thermal exceedance, or charge depletion
        const double h_dep = soc_rate > 0.0 ? soc / soc_rate : std::numeric_limits<double>::infinity();

        double h_vcut = h + 1.0;
        if (soc_rate > 0.0 && ocv_span > 1e-12) {
            const double soc_end = soc - soc_rate * h;
            const double v_end = cfg.battery_ocv_empty_v + ocv_span * soc_end - i_pack * cfg.battery_r0_ohm;
            if (v_end < cfg.min_bus_voltage_v) {
                h_vcut = std::max(0.0, std::min(h, (v_bus - cfg.min_bus_voltage_v) / (ocv_span * soc_rate)));
            }
        }

        const double p_heat = i_pack * i_pack * cfg.battery_r0_ohm;
        double h_therm = h + 1.0;
        {
            const double dtemp_dt = (p_heat - cfg.pack_thermal_cond_w_k * (temp_c - cfg.ambient_temp_c)) / cfg.pack_thermal_cap_j_k;
            if (dtemp_dt > 1e-15 && (temp_c + dtemp_dt * h) > cfg.max_pack_temp_c) {
                h_therm = std::max(0.0, std::min(h, (cfg.max_pack_temp_c - temp_c) / dtemp_dt));
            }
        }

        const double h_step = std::min({h, h_dep, h_vcut, h_therm});
        const bool vcut_first = (h_vcut <= h) && (h_vcut <= h_dep) && (h_vcut <= h_therm);
        const bool therm_first = !vcut_first && (h_therm <= h) && (h_therm <= h_dep);
        const bool dep_first = !vcut_first && !therm_first && (h_dep <= h);

        if (h_step > 1e-15) {
            last_thrusts = cmds;
            const State k1 = derivs(s, cmds);
            State x2{};
            for (std::size_t i = 0; i < 13; ++i) x2[i] = s[i] + 0.5 * h_step * k1[i];
            const State k2 = derivs(x2, cmds);
            State x3{};
            for (std::size_t i = 0; i < 13; ++i) x3[i] = s[i] + 0.5 * h_step * k2[i];
            const State k3 = derivs(x3, cmds);
            State x4{};
            for (std::size_t i = 0; i < 13; ++i) x4[i] = s[i] + h_step * k3[i];
            const State k4 = derivs(x4, cmds);
            for (std::size_t i = 0; i < 13; ++i) {
                s[i] = s[i] + (h_step / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
            }
            const auto qn = normalize_quat_checked({s[6], s[7], s[8], s[9]}, "coupled_step");
            s[6] = qn[0]; s[7] = qn[1]; s[8] = qn[2]; s[9] = qn[3];
            const double dsoc_actual = soc_rate * h_step;
            const double ocv_mid = ocv - 0.5 * ocv_span * dsoc_actual;
            const double v_mid = ocv_mid - i_pack * cfg.battery_r0_ohm;
            out.min_bus_voltage_v = std::min(out.min_bus_voltage_v, (cfg.battery_ocv_empty_v + ocv_span * std::max(0.0, soc - dsoc_actual) - i_pack * cfg.battery_r0_ohm));
            soc = dep_first ? 0.0 : std::max(0.0, soc - dsoc_actual);
            temp_c += ((p_heat - cfg.pack_thermal_cond_w_k * (temp_c - cfg.ambient_temp_c)) / cfg.pack_thermal_cap_j_k) * h_step;
            if (therm_first) {
                temp_c = std::max(temp_c, cfg.max_pack_temp_c);
            }
            out.energy_consumed_j += v_mid * i_pack * h_step;
            t_seg += h_step;
            t = cfg.initial_time_s + t_seg;
            out.step_count += 1;
            out.final_time_s = t;
            record_motion(out, t, s);
            out.altitudes_m.push_back(s[2]);
            out.soc_fractions.push_back(soc);
            out.pack_temperatures_c.push_back(temp_c);
            out.cumulative_energy_j.push_back(out.energy_consumed_j);
        }
        if (vcut_first) {
            out.ok = false;
            out.aborted = true;
            out.voltage_cutoff_triggered = true;
            out.earliest_event_kind = "VOLTAGE_CUTOFF";
            out.error_or_reason = "Coupled battery bus voltage crossed below cutoff";
            break;
        }
        if (therm_first || temp_c > cfg.max_pack_temp_c) {
            out.ok = false;
            out.aborted = true;
            out.thermal_limit_exceeded = true;
            out.earliest_event_kind = "THERMAL_LIMIT";
            out.error_or_reason = "Battery thermal limit exceeded";
            break;
        }
        if (dep_first || (soc <= 0.0 && i_pack > 0.0)) {
            out.ok = false;
            out.aborted = true;
            out.charge_exhausted = true;
            out.earliest_event_kind = "CHARGE_EXHAUSTION";
            out.error_or_reason = "Battery usable charge exhausted";
            break;
        }
    }

    std::array<double, 3> fb{}, tb{};
    eval_wrench(s, last_thrusts, fb, tb);
    out.net_force_body_n = fb;
    out.net_torque_body_nm = tb;
    out.final_position_m = {s[0], s[1], s[2]};
    out.final_velocity_m_s = {s[3], s[4], s[5]};
    out.final_quaternion_wxyz = {s[6], s[7], s[8], s[9]};
    out.final_omega_body_rad_s = {s[10], s[11], s[12]};
    out.final_pack_temp_c = temp_c;
    out.final_soc_fraction = soc;
    out.final_soc_pct = soc * 100.0;
    const auto L_fin_b = mat3_mul_vec(cfg.inertia_tensor_kg_m2, out.final_omega_body_rad_s);
    out.final_angular_momentum_world_nms = rotate_vector(out.final_quaternion_wxyz, L_fin_b);
    out.final_rot_ke_j = 0.5 * (
        out.final_omega_body_rad_s[0] * L_fin_b[0]
        + out.final_omega_body_rad_s[1] * L_fin_b[1]
        + out.final_omega_body_rad_s[2] * L_fin_b[2]);
    return out;
}

RigidBodyDynamicsResult integrate_rigid_body_rk4(const RigidBodyDynamicsConfig &cfg) {
    RigidBodyDynamicsResult res;
    if (!cfg.mass_props.valid || !cfg.mass_props.all_masses_known || !cfg.mass_props.all_inertias_known
        || !std::isfinite(cfg.mass_props.mass_kg) || cfg.mass_props.mass_kg <= 0.0) {
        res.error_or_reason = "MISSING_OR_INVALID_MASS_PROPERTIES";
        return res;
    }
    std::string inertia_reason;
    if (!validate_inertia_tensor_about_cog(cfg.mass_props.inertia_about_cog, nullptr, &inertia_reason)) {
        res.error_or_reason = inertia_reason.empty() ? "INVALID_INERTIA_TENSOR" : inertia_reason;
        return res;
    }
    if (!all_finite(cfg.initial_cog_position_world_m.data(), 3)
        || !all_finite(cfg.initial_vel_world_m_s.data(), 3)
        || !all_finite(cfg.initial_omega_body_rad_s.data(), 3)
        || !std::isfinite(cfg.dt_s) || cfg.dt_s <= 0.0
        || !std::isfinite(cfg.duration_s) || cfg.duration_s < 0.0
        || !std::isfinite(cfg.gravity_m_s2) || cfg.gravity_m_s2 < 0.0) {
        res.error_or_reason = "INVALID_OR_NONFINITE_RIGID_BODY_CONFIG";
        return res;
    }
    for (const auto &ld : cfg.applied_loads) {
        if (!all_finite(ld.force_n.data(), 3) || !all_finite(ld.pure_torque_nm.data(), 3)
            || !all_finite(ld.application_point_m.data(), 3)) {
            res.error_or_reason = "NONFINITE_APPLIED_LOAD";
            return res;
        }
    }
    std::array<double, 4> q0{};
    try {
        q0 = normalize_quat_checked(cfg.initial_quaternion_wxyz, "integrate_rigid_body_rk4");
    } catch (const std::exception &ex) {
        res.error_or_reason = ex.what();
        return res;
    }

    const double mass = cfg.mass_props.mass_kg;
    const Matrix3 I_mat = cfg.mass_props.inertia_about_cog.to_matrix();
    std::vector<double> I_flat(9, 0.0);
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) I_flat[static_cast<std::size_t>(r * 3 + c)] = I_mat[r][c];
    }

    auto cross3 = [](const std::array<double, 3> &a, const std::array<double, 3> &b) -> std::array<double, 3> {
        return {
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        };
    };

    auto mat3_vec = [&](const Matrix3 &M, const std::array<double, 3> &v) -> std::array<double, 3> {
        return {
            M[0][0] * v[0] + M[0][1] * v[1] + M[0][2] * v[2],
            M[1][0] * v[0] + M[1][1] * v[1] + M[1][2] * v[2],
            M[2][0] * v[0] + M[2][1] * v[1] + M[2][2] * v[2],
        };
    };

    // State vector: r_w(3), v_w(3), q_wxyz(4), omega_b(3), W_ext(1)
    using RbState = std::array<double, 14>;
    auto eval_wrench = [&](const std::array<double, 3> &x_c,
                           const std::array<double, 4> &q_raw,
                           std::array<double, 3> &f_nongrav_w,
                           std::array<double, 3> &f_total_w,
                           std::array<double, 3> &tau_b) {
        const double qn = std::sqrt(q_raw[0]*q_raw[0] + q_raw[1]*q_raw[1] + q_raw[2]*q_raw[2] + q_raw[3]*q_raw[3]);
        const std::array<double, 4> q = (qn > 1e-12)
            ? std::array<double, 4>{q_raw[0]/qn, q_raw[1]/qn, q_raw[2]/qn, q_raw[3]/qn}
            : std::array<double, 4>{1.0, 0.0, 0.0, 0.0};
        f_nongrav_w = {0.0, 0.0, 0.0};
        tau_b = {0.0, 0.0, 0.0};
        for (const auto &ld : cfg.applied_loads) {
            if (ld.frame == ForceFrame::World) {
                const auto &f_w = ld.force_n;
                const std::array<double, 3> r_w = ld.point_is_relative_to_cog
                    ? rotate_vector(q, ld.application_point_m)
                    : std::array<double, 3>{
                        ld.application_point_m[0] - x_c[0],
                        ld.application_point_m[1] - x_c[1],
                        ld.application_point_m[2] - x_c[2]};
                const auto r_x_f = cross3(r_w, f_w);
                const std::array<double, 3> tau_w{
                    r_x_f[0] + ld.pure_torque_nm[0],
                    r_x_f[1] + ld.pure_torque_nm[1],
                    r_x_f[2] + ld.pure_torque_nm[2]};
                const auto tau_loc = rotate_vector_inv(q, tau_w);
                for (int c = 0; c < 3; ++c) {
                    f_nongrav_w[c] += f_w[c];
                    tau_b[c] += tau_loc[c];
                }
            } else {
                const auto &f_b = ld.force_n;
                const std::array<double, 3> r_b = ld.point_is_relative_to_cog
                    ? ld.application_point_m
                    : std::array<double, 3>{
                        ld.application_point_m[0] - cfg.mass_props.center_of_mass_m[0],
                        ld.application_point_m[1] - cfg.mass_props.center_of_mass_m[1],
                        ld.application_point_m[2] - cfg.mass_props.center_of_mass_m[2]};
                const auto r_x_f = cross3(r_b, f_b);
                const auto f_w = rotate_vector(q, f_b);
                for (int c = 0; c < 3; ++c) {
                    f_nongrav_w[c] += f_w[c];
                    tau_b[c] += r_x_f[c] + ld.pure_torque_nm[c];
                }
            }
        }
        f_total_w = f_nongrav_w;
        if (cfg.enable_gravity) {
            f_total_w[2] -= mass * cfg.gravity_m_s2;
        }
    };

    auto eval_derivs = [&](const RbState &st, bool &ok_flag) -> RbState {
        std::array<double, 3> f_ng_w{}, f_tot_w{}, tau_b{};
        const std::array<double, 3> x_c{st[0], st[1], st[2]};
        const std::array<double, 3> v_w{st[3], st[4], st[5]};
        const std::array<double, 4> q{st[6], st[7], st[8], st[9]};
        const std::array<double, 3> om{st[10], st[11], st[12]};
        eval_wrench(x_c, q, f_ng_w, f_tot_w, tau_b);

        const auto Iw = mat3_vec(I_mat, om);
        const auto w_x_Iw = cross3(om, Iw);
        std::vector<double> rhs{
            tau_b[0] - w_x_Iw[0],
            tau_b[1] - w_x_Iw[1],
            tau_b[2] - w_x_Iw[2],
        };
        std::vector<double> alpha;
        std::string why;
        if (!solve_dense_linear_checked(3, I_flat, rhs, alpha, nullptr, &why) || alpha.size() != 3) {
            ok_flag = false;
            return {};
        }

        const double qw = q[0], qx = q[1], qy = q[2], qz = q[3];
        const double ox = om[0], oy = om[1], oz = om[2];
        const double qnorm = std::sqrt(qw*qw + qx*qx + qy*qy + qz*qz);
        const double inv_qn = (qnorm > 1e-12) ? (1.0 / qnorm) : 1.0;
        const double nqw = qw * inv_qn, nqx = qx * inv_qn, nqy = qy * inv_qn, nqz = qz * inv_qn;
        const double dqw = 0.5 * (-nqx * ox - nqy * oy - nqz * oz);
        const double dqx = 0.5 * (nqw * ox + nqy * oz - nqz * oy);
        const double dqy = 0.5 * (nqw * oy - nqx * oz + nqz * ox);
        const double dqz = 0.5 * (nqw * oz + nqx * oy - nqy * ox);

        const double p_ext =
            f_ng_w[0] * v_w[0] + f_ng_w[1] * v_w[1] + f_ng_w[2] * v_w[2]
            + tau_b[0] * om[0] + tau_b[1] * om[1] + tau_b[2] * om[2];

        return {
            v_w[0], v_w[1], v_w[2],
            f_tot_w[0] / mass, f_tot_w[1] / mass, f_tot_w[2] / mass,
            dqw, dqx, dqy, dqz,
            alpha[0], alpha[1], alpha[2],
            p_ext
        };
    };

    RbState s{
        cfg.initial_cog_position_world_m[0], cfg.initial_cog_position_world_m[1], cfg.initial_cog_position_world_m[2],
        cfg.initial_vel_world_m_s[0], cfg.initial_vel_world_m_s[1], cfg.initial_vel_world_m_s[2],
        q0[0], q0[1], q0[2], q0[3],
        cfg.initial_omega_body_rad_s[0], cfg.initial_omega_body_rad_s[1], cfg.initial_omega_body_rad_s[2],
        0.0
    };

    const auto L0_b = mat3_vec(I_mat, cfg.initial_omega_body_rad_s);
    res.initial_linear_momentum_world_ns = {
        mass * cfg.initial_vel_world_m_s[0],
        mass * cfg.initial_vel_world_m_s[1],
        mass * cfg.initial_vel_world_m_s[2]};
    res.initial_angular_momentum_world_nms = rotate_vector(q0, L0_b);
    const double v0_sq = cfg.initial_vel_world_m_s[0]*cfg.initial_vel_world_m_s[0]
                       + cfg.initial_vel_world_m_s[1]*cfg.initial_vel_world_m_s[1]
                       + cfg.initial_vel_world_m_s[2]*cfg.initial_vel_world_m_s[2];
    const double rot_ke0 = 0.5 * (
        cfg.initial_omega_body_rad_s[0] * L0_b[0]
        + cfg.initial_omega_body_rad_s[1] * L0_b[1]
        + cfg.initial_omega_body_rad_s[2] * L0_b[2]);
    res.initial_kinetic_energy_j = 0.5 * mass * v0_sq + rot_ke0;
    res.initial_potential_energy_j = cfg.enable_gravity ? (mass * cfg.gravity_m_s2 * cfg.initial_cog_position_world_m[2]) : 0.0;
    res.initial_total_mechanical_energy_j = res.initial_kinetic_energy_j + res.initial_potential_energy_j;

    const int n_steps = step_count_or_overflow(cfg.duration_s, cfg.dt_s, 200000);
    if (n_steps > 200000) {
        res.error_or_reason = "REQUESTED_STEPS_EXCEED_200000_LIMIT";
        return res;
    }

    double t = 0.0;
    record_motion(res, t, s);
    res.external_work_j.push_back(s[13]);
    for (int step = 0; step < n_steps; ++step) {
        const double h = std::min(cfg.dt_s, std::max(0.0, cfg.duration_s - t));
        if (h <= 0.0) break;
        bool deriv_ok = true;
        const RbState k1 = eval_derivs(s, deriv_ok);
        if (!deriv_ok) { res.error_or_reason = "SINGULAR_INERTIA_SOLVE"; return res; }
        RbState s2{}; for (std::size_t i = 0; i < 14; ++i) s2[i] = s[i] + 0.5 * h * k1[i];
        const RbState k2 = eval_derivs(s2, deriv_ok);
        if (!deriv_ok) { res.error_or_reason = "SINGULAR_INERTIA_SOLVE"; return res; }
        RbState s3{}; for (std::size_t i = 0; i < 14; ++i) s3[i] = s[i] + 0.5 * h * k2[i];
        const RbState k3 = eval_derivs(s3, deriv_ok);
        if (!deriv_ok) { res.error_or_reason = "SINGULAR_INERTIA_SOLVE"; return res; }
        RbState s4{}; for (std::size_t i = 0; i < 14; ++i) s4[i] = s[i] + h * k3[i];
        const RbState k4 = eval_derivs(s4, deriv_ok);
        if (!deriv_ok) { res.error_or_reason = "SINGULAR_INERTIA_SOLVE"; return res; }

        for (std::size_t i = 0; i < 14; ++i) {
            s[i] += (h / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
        }
        if (!all_finite(s.data(), 14)) {
            res.error_or_reason = "NONFINITE_RIGID_BODY_STATE";
            return res;
        }
        const double qnorm = std::sqrt(s[6]*s[6] + s[7]*s[7] + s[8]*s[8] + s[9]*s[9]);
        if (!std::isfinite(qnorm) || qnorm <= 1e-12) {
            res.error_or_reason = "ZERO_NORM_QUATERNION";
            return res;
        }
        res.max_quat_norm_drift = std::max(res.max_quat_norm_drift, std::abs(qnorm - 1.0));
        s[6] /= qnorm; s[7] /= qnorm; s[8] /= qnorm; s[9] /= qnorm;
        t += h;
        res.step_count += 1;
        record_motion(res, t, s);
        res.external_work_j.push_back(s[13]);
    }

    res.ok = true;
    res.error_or_reason = "INTEGRATED_SUCCESSFULLY";
    res.final_time_s = t;
    res.final_cog_position_world_m = {s[0], s[1], s[2]};
    res.final_vel_world_m_s = {s[3], s[4], s[5]};
    res.final_quaternion_wxyz = {s[6], s[7], s[8], s[9]};
    res.final_omega_body_rad_s = {s[10], s[11], s[12]};
    res.cumulative_external_work_j = s[13];

    bool final_ok = true;
    const RbState d_fin = eval_derivs(s, final_ok);
    std::array<double, 3> f_ng{}, f_tot{}, tau_fin{};
    eval_wrench(res.final_cog_position_world_m, res.final_quaternion_wxyz, f_ng, f_tot, tau_fin);
    res.net_force_world_n = f_tot;
    res.net_torque_about_cog_body_nm = tau_fin;
    if (final_ok) {
        res.final_accel_world_m_s2 = {d_fin[3], d_fin[4], d_fin[5]};
        res.final_alpha_body_rad_s2 = {d_fin[10], d_fin[11], d_fin[12]};
    }

    const auto L_fin_b = mat3_vec(I_mat, res.final_omega_body_rad_s);
    res.final_linear_momentum_world_ns = {
        mass * res.final_vel_world_m_s[0],
        mass * res.final_vel_world_m_s[1],
        mass * res.final_vel_world_m_s[2]};
    res.final_angular_momentum_world_nms = rotate_vector(res.final_quaternion_wxyz, L_fin_b);
    const double vf_sq = res.final_vel_world_m_s[0]*res.final_vel_world_m_s[0]
                       + res.final_vel_world_m_s[1]*res.final_vel_world_m_s[1]
                       + res.final_vel_world_m_s[2]*res.final_vel_world_m_s[2];
    const double rot_kef = 0.5 * (
        res.final_omega_body_rad_s[0] * L_fin_b[0]
        + res.final_omega_body_rad_s[1] * L_fin_b[1]
        + res.final_omega_body_rad_s[2] * L_fin_b[2]);
    res.final_kinetic_energy_j = 0.5 * mass * vf_sq + rot_kef;
    res.final_potential_energy_j = cfg.enable_gravity ? (mass * cfg.gravity_m_s2 * res.final_cog_position_world_m[2]) : 0.0;
    res.final_total_mechanical_energy_j = res.final_kinetic_energy_j + res.final_potential_energy_j;
    res.work_energy_balance_err_j = std::abs(
        (res.final_total_mechanical_energy_j - res.initial_total_mechanical_energy_j) - res.cumulative_external_work_j);
    return res;
}

ConstrainedMultibodyStepResult solve_constrained_multibody_step(const ConstrainedMultibodyStepInput &in) {
    ConstrainedMultibodyStepResult out;
    if (in.n_dof <= 0 || in.n_constraints < 0
        || static_cast<int>(in.mass_matrix_rowmajor.size()) != in.n_dof * in.n_dof
        || static_cast<int>(in.jacobian_rowmajor.size()) != in.n_constraints * in.n_dof
        || static_cast<int>(in.generalized_forces.size()) != in.n_dof) {
        out.error_or_status = "INVALID_MULTIBODY_DIMENSIONS";
        return out;
    }
    if (!in.jdot_times_v.empty() && static_cast<int>(in.jdot_times_v.size()) != in.n_constraints) {
        out.error_or_status = "INVALID_JDOT_V_SIZE";
        return out;
    }
    if (!in.constraint_g.empty() && static_cast<int>(in.constraint_g.size()) != in.n_constraints) {
        out.error_or_status = "INVALID_CONSTRAINT_G_SIZE";
        return out;
    }
    if (!in.current_vel.empty() && static_cast<int>(in.current_vel.size()) != in.n_dof) {
        out.error_or_status = "INVALID_VELOCITY_SIZE";
        return out;
    }
    for (double v : in.mass_matrix_rowmajor) if (!std::isfinite(v)) { out.error_or_status = "NONFINITE_MASS_MATRIX"; return out; }
    for (double v : in.jacobian_rowmajor) if (!std::isfinite(v)) { out.error_or_status = "NONFINITE_JACOBIAN"; return out; }
    for (double v : in.generalized_forces) if (!std::isfinite(v)) { out.error_or_status = "NONFINITE_FORCES"; return out; }
    for (double v : in.jdot_times_v) if (!std::isfinite(v)) { out.error_or_status = "NONFINITE_JDOT_V"; return out; }
    for (double v : in.constraint_g) if (!std::isfinite(v)) { out.error_or_status = "NONFINITE_CONSTRAINT_G"; return out; }
    for (double v : in.current_vel) if (!std::isfinite(v)) { out.error_or_status = "NONFINITE_VELOCITY"; return out; }

    // Validate symmetry and positive diagonal of generalized mass matrix M
    double m_scale = 0.0;
    for (int i = 0; i < in.n_dof; ++i) {
        const double diag = in.mass_matrix_rowmajor[static_cast<std::size_t>(i * in.n_dof + i)];
        if (diag <= 0.0) {
            out.error_or_status = "NONPOSITIVE_MASS_MATRIX_DIAGONAL";
            return out;
        }
        m_scale = std::max(m_scale, diag);
    }
    for (int i = 0; i < in.n_dof; ++i) {
        for (int j = i + 1; j < in.n_dof; ++j) {
            const double a = in.mass_matrix_rowmajor[static_cast<std::size_t>(i * in.n_dof + j)];
            const double b = in.mass_matrix_rowmajor[static_cast<std::size_t>(j * in.n_dof + i)];
            if (std::abs(a - b) > 1e-10 * m_scale) {
                out.error_or_status = "NONSYMMETRIC_MASS_MATRIX";
                return out;
            }
        }
    }

    const int n = in.n_dof;
    const int m = in.n_constraints;
    if (m > 0) {
        const auto qr = compute_column_pivoted_qr_rank_nullspace(m, n, in.jacobian_rowmajor, 1e-11);
        out.constraint_rank = qr.rank;
        if (!qr.valid || qr.rank < m) {
            out.redundant_or_singular_constraints = true;
            out.error_or_status = (qr.rank < m) ? "REDUNDANT_OR_SINGULAR_CONSTRAINTS" : "JACOBIAN_RANK_CHECK_FAILED";
            return out;
        }
    }

    const int dim = n + m;
    std::vector<double> kkt(static_cast<std::size_t>(dim * dim), 0.0);
    std::vector<double> rhs(static_cast<std::size_t>(dim), 0.0);
    std::vector<double> rhs_c(static_cast<std::size_t>(m), 0.0);
    for (int i = 0; i < n; ++i) {
        rhs[static_cast<std::size_t>(i)] = in.generalized_forces[static_cast<std::size_t>(i)];
        for (int j = 0; j < n; ++j) {
            kkt[static_cast<std::size_t>(i * dim + j)] = in.mass_matrix_rowmajor[static_cast<std::size_t>(i * n + j)];
        }
    }
    for (int ci = 0; ci < m; ++ci) {
        double jv = 0.0;
        for (int j = 0; j < n; ++j) {
            const double J_ij = in.jacobian_rowmajor[static_cast<std::size_t>(ci * n + j)];
            kkt[static_cast<std::size_t>(j * dim + (n + ci))] = -J_ij; // -J^T block
            kkt[static_cast<std::size_t>((n + ci) * dim + j)] = J_ij;  // J block
            if (!in.current_vel.empty()) jv += J_ij * in.current_vel[static_cast<std::size_t>(j)];
        }
        out.max_constraint_vel_norm_inf = std::max(out.max_constraint_vel_norm_inf, std::abs(jv));
        const double jd_v = in.jdot_times_v.empty() ? 0.0 : in.jdot_times_v[static_cast<std::size_t>(ci)];
        const double g_val = in.constraint_g.empty() ? 0.0 : in.constraint_g[static_cast<std::size_t>(ci)];
        const double target = -(jd_v + in.baumgarte_kd * jv + in.baumgarte_kp * g_val);
        rhs_c[static_cast<std::size_t>(ci)] = target;
        rhs[static_cast<std::size_t>(n + ci)] = target;
    }

    if (dim <= 48) {
        const auto cond = estimate_dense_condition_inf(dim, kkt);
        if (cond.valid) out.kkt_condition_inf = cond.cond_inf;
    }

    std::vector<double> sol;
    std::string why;
    if (!solve_dense_linear_checked(dim, kkt, rhs, sol, nullptr, &why) || static_cast<int>(sol.size()) != dim) {
        out.redundant_or_singular_constraints = true;
        out.error_or_status = why.empty() ? "SINGULAR_KKT_SYSTEM" : why;
        return out;
    }

    out.qddot.assign(sol.begin(), sol.begin() + n);
    out.lambda.assign(sol.begin() + n, sol.end());

    // Recompute actual residuals from first principles (no solver-reported trust alone)
    for (int i = 0; i < n; ++i) {
        double lhs = 0.0;
        for (int j = 0; j < n; ++j) lhs += in.mass_matrix_rowmajor[static_cast<std::size_t>(i * n + j)] * out.qddot[static_cast<std::size_t>(j)];
        for (int ci = 0; ci < m; ++ci) lhs -= in.jacobian_rowmajor[static_cast<std::size_t>(ci * n + i)] * out.lambda[static_cast<std::size_t>(ci)];
        out.max_kkt_residual = std::max(out.max_kkt_residual, std::abs(lhs - in.generalized_forces[static_cast<std::size_t>(i)]));
    }
    for (int ci = 0; ci < m; ++ci) {
        double jqdd = 0.0;
        double jv = 0.0;
        for (int j = 0; j < n; ++j) {
            const double J_ij = in.jacobian_rowmajor[static_cast<std::size_t>(ci * n + j)];
            jqdd += J_ij * out.qddot[static_cast<std::size_t>(j)];
            if (!in.current_vel.empty()) jv += J_ij * in.current_vel[static_cast<std::size_t>(j)];
        }
        out.max_accel_constraint_residual = std::max(out.max_accel_constraint_residual, std::abs(jqdd - rhs_c[static_cast<std::size_t>(ci)]));
        out.constraint_virtual_power_w += out.lambda[static_cast<std::size_t>(ci)] * jv;
    }

    for (const auto &fc : in.friction_checks) {
        if (fc.normal_multiplier_index < 0 || fc.normal_multiplier_index >= m || fc.mu_static < 0.0) {
            out.contact_static_sticking.push_back(false);
            out.contact_slip_exceeded.push_back(true);
            continue;
        }
        const double lam_n = out.lambda[static_cast<std::size_t>(fc.normal_multiplier_index)];
        double tan2 = 0.0;
        for (int ti : fc.tangential_multiplier_indices) {
            if (ti >= 0 && ti < m) {
                const double lt = out.lambda[static_cast<std::size_t>(ti)];
                tan2 += lt * lt;
            }
        }
        const double lam_t = std::sqrt(tan2);
        const bool stick = (lam_n > 0.0) && (lam_t <= fc.mu_static * lam_n + 1e-12);
        out.contact_static_sticking.push_back(stick);
        out.contact_slip_exceeded.push_back(!stick);
    }

    out.ok = true;
    out.error_or_status = "SOLVED_CONSTRAINED_MULTIBODY_KKT";
    return out;
}

} // namespace lab
