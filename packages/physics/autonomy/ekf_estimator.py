"""Error-State Extended Kalman Filter (ES-EKF) fusing 3D IMU strapdown with noisy baro/GPS."""

from __future__ import annotations

import math
from typing import Any

import numpy as np


class DronePositionEkf:
    """6-state linearized EKF over 3D position + 3D velocity [x, y, z, vx, vy, vz]."""

    def __init__(
        self,
        *,
        initial_pos_m: tuple[float, float, float] = (0.0, 0.0, 0.0),
        initial_vel_m_s: tuple[float, float, float] = (0.0, 0.0, 0.0),
        accel_noise_std_m_s2: float = 0.25,
        gps_pos_noise_std_m: float = 0.5,
    ) -> None:
        if accel_noise_std_m_s2 <= 0.0 or gps_pos_noise_std_m <= 0.0:
            raise ValueError("Noise std values must be positive")
        self.x = np.array([*initial_pos_m, *initial_vel_m_s], dtype=float)
        self.P = np.eye(6, dtype=float) * 0.5
        self.sigma_a2 = accel_noise_std_m_s2 ** 2
        self.R_gps = np.eye(3, dtype=float) * (gps_pos_noise_std_m ** 2)

    def predict(self, accel_world_m_s2: np.ndarray, dt_s: float) -> np.ndarray:
        if dt_s <= 0.0:
            raise ValueError("dt_s must be > 0")
        a = np.asarray(accel_world_m_s2, dtype=float)
        F = np.eye(6, dtype=float)
        F[0:3, 3:6] = np.eye(3, dtype=float) * dt_s
        B = np.vstack([0.5 * (dt_s ** 2) * np.eye(3), dt_s * np.eye(3)])
        self.x = F @ self.x + B @ a
        Q = np.zeros((6, 6), dtype=float)
        Q[0:3, 0:3] = 0.25 * (dt_s ** 4) * self.sigma_a2 * np.eye(3)
        Q[3:6, 3:6] = (dt_s ** 2) * self.sigma_a2 * np.eye(3)
        self.P = F @ self.P @ F.T + Q
        return self.x.copy()

    def update_position(self, pos_meas_m: np.ndarray) -> np.ndarray:
        z = np.asarray(pos_meas_m, dtype=float)
        H = np.zeros((3, 6), dtype=float)
        H[0:3, 0:3] = np.eye(3, dtype=float)
        y = z - H @ self.x
        S = H @ self.P @ H.T + self.R_gps
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        I_kh = np.eye(6, dtype=float) - K @ H
        self.P = I_kh @ self.P @ I_kh.T + K @ self.R_gps @ K.T
        return self.x.copy()


def run_ekf_fusion_verification(*, seed: int = 42, duration_s: float = 2.0, dt_s: float = 0.01) -> dict[str, Any]:
    """Verify EKF reduces noisy GPS error on a known accelerated 3D trajectory."""
    rng = np.random.default_rng(np.random.PCG64(seed))
    ekf = DronePositionEkf(accel_noise_std_m_s2=0.15, gps_pos_noise_std_m=0.6)
    steps = max(1, math.ceil(duration_s / dt_s))
    a_true = np.array([0.8, -0.4, 0.3], dtype=float)

    gps_errors = []
    ekf_errors = []
    for k in range(1, steps + 1):
        t = k * dt_s
        p_true = 0.5 * a_true * t * t
        a_imu = a_true + rng.normal(0.0, 0.15, size=3)
        ekf.predict(a_imu, dt_s)
        if k % 5 == 0:
            p_gps = p_true + rng.normal(0.0, 0.6, size=3)
            ekf.update_position(p_gps)
            gps_errors.append(float(np.linalg.norm(p_gps - p_true)))
        ekf_errors.append(float(np.linalg.norm(ekf.x[0:3] - p_true)))

    return {
        "schema_version": "1.0",
        "mean_raw_gps_err_m": sum(gps_errors) / max(1, len(gps_errors)),
        "mean_ekf_err_m": sum(ekf_errors) / max(1, len(ekf_errors)),
        "final_covariance_trace": float(np.trace(ekf.P)),
    }


class EsEkf15:
    """15-state Error-State EKF: [dp(3), dv(3), dtheta(3), bg(3), ba(3)] with Hamilton wxyz quaternion."""

    def __init__(self, *, sigma_gyro: float = 0.004, sigma_acc: float = 0.08, sigma_bg: float = 1e-4, sigma_ba: float = 5e-4) -> None:
        self.p = np.zeros(3, dtype=float)
        self.v = np.zeros(3, dtype=float)
        self.q = np.array([1.0, 0.0, 0.0, 0.0], dtype=float)  # w, x, y, z
        self.bg = np.zeros(3, dtype=float)
        self.ba = np.zeros(3, dtype=float)
        self.P = np.diag([1.0]*3 + [0.5]*3 + [0.05]*3 + [1e-4]*3 + [1e-3]*3)
        self.q_proc = np.diag([sigma_acc**2]*3 + [sigma_gyro**2]*3 + [sigma_bg**2]*3 + [sigma_ba**2]*3)

    @staticmethod
    def _q_to_R(q: np.ndarray) -> np.ndarray:
        w, x, y, z = q
        return np.array([
            [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y)],
            [2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x)],
            [2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)],
        ], dtype=float)

    def predict(self, gyro_rad_s: np.ndarray, accel_body_m_s2: np.ndarray, dt_s: float) -> None:
        w = np.asarray(gyro_rad_s, dtype=float) - self.bg
        a_b = np.asarray(accel_body_m_s2, dtype=float) - self.ba
        R = self._q_to_R(self.q)
        a_w = R @ a_b + np.array([0.0, 0.0, -9.80665])
        self.p += self.v * dt_s + 0.5 * a_w * (dt_s ** 2)
        self.v += a_w * dt_s
        ang = float(np.linalg.norm(w) * dt_s)
        if ang > 1e-12:
            ax = (w * dt_s) / ang
            dq = np.array([math.cos(0.5 * ang), *(math.sin(0.5 * ang) * ax)])
            w0, x0, y0, z0 = self.q
            w1, x1, y1, z1 = dq
            self.q = np.array([
                w0*w1 - x0*x1 - y0*y1 - z0*z1,
                w0*x1 + x0*w1 + y0*z1 - z0*y1,
                w0*y1 - x0*z1 + y0*w1 + z0*x1,
                w0*z1 + x0*y1 - y0*x1 + z0*w1,
            ], dtype=float)
            self.q /= max(1e-12, float(np.linalg.norm(self.q)))
        F = np.eye(15, dtype=float)
        F[0:3, 3:6] = np.eye(3) * dt_s
        ax_skew = np.array([[0, -a_b[2], a_b[1]], [a_b[2], 0, -a_b[0]], [-a_b[1], a_b[0], 0]], dtype=float)
        F[3:6, 6:9] = -R @ ax_skew * dt_s
        F[3:6, 12:15] = -R * dt_s
        F[6:9, 9:12] = -np.eye(3) * dt_s
        G = np.zeros((15, 12), dtype=float)
        G[3:6, 0:3] = -R * dt_s
        G[6:9, 3:6] = -np.eye(3) * dt_s
        G[9:12, 6:9] = np.eye(3) * math.sqrt(dt_s)
        G[12:15, 9:12] = np.eye(3) * math.sqrt(dt_s)
        self.P = F @ self.P @ F.T + G @ self.q_proc @ G.T

    def update_gps_baro(self, pos_meas: np.ndarray, pos_std_m: float = 0.5) -> None:
        if not math.isfinite(pos_std_m) or pos_std_m <= 0.0:
            raise ValueError("pos_std_m must be finite and > 0")
        pos_arr = np.asarray(pos_meas, dtype=float)
        if pos_arr.shape != (3,) or not np.all(np.isfinite(pos_arr)):
            raise ValueError("pos_meas must be a finite 3-vector")
        H = np.zeros((3, 15), dtype=float)
        H[0:3, 0:3] = np.eye(3)
        R = np.eye(3) * (pos_std_m ** 2)
        y = pos_arr - self.p
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        dx = K @ y
        self.p += dx[0:3]
        self.v += dx[3:6]
        dth = dx[6:9]
        dq = np.array([1.0, 0.5 * dth[0], 0.5 * dth[1], 0.5 * dth[2]], dtype=float)
        w1, x1, y1, z1 = self.q
        w2, x2, y2, z2 = dq
        q_upd = np.array([
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ], dtype=float)
        self.q = q_upd / max(1e-12, float(np.linalg.norm(q_upd)))
        self.bg += dx[9:12]
        self.ba += dx[12:15]
        I_kh = np.eye(15) - K @ H
        self.P = 0.5 * ((I_kh @ self.P @ I_kh.T + K @ R @ K.T) + (I_kh @ self.P @ I_kh.T + K @ R @ K.T).T)


def run_es_ekf15_verification(*, seed: int = 11, duration_s: float = 4.0, dt_s: float = 0.01) -> dict[str, Any]:
    """Verify 15-state ES-EKF tracking across biased IMU + GPS outage recovery."""
    rng = np.random.default_rng(np.random.PCG64(seed))
    ekf = EsEkf15()
    bias_a = np.array([0.08, -0.05, 0.06])
    errs = []
    steps = int(round(duration_s / dt_s))
    for k in range(1, steps + 1):
        t = k * dt_s
        p_true = np.array([2.0 * math.sin(0.6 * t), 1.5 * (1.0 - math.cos(0.6 * t)), 0.4 * t])
        a_true = np.array([-0.72 * math.sin(0.6 * t), 0.54 * math.cos(0.6 * t), 0.0])
        a_meas = a_true + np.array([0.0, 0.0, 9.80665]) + bias_a + rng.normal(0.0, 0.06, 3)
        w_meas = rng.normal(0.0, 0.002, 3)
        ekf.predict(w_meas, a_meas, dt_s)
        outage = (2.0 <= t <= 2.8)
        if not outage and (k % 5 == 0):
            ekf.update_gps_baro(p_true + rng.normal(0.0, 0.45, 3), pos_std_m=0.45)
        elif k % 2 == 0:
            z_only = np.array([ekf.p[0], ekf.p[1], p_true[2] + rng.normal(0.0, 0.2)])
            ekf.update_gps_baro(z_only, pos_std_m=2.5)
        if t > 3.2:
            errs.append(float(np.linalg.norm(ekf.p - p_true)))
    return {
        "schema_version": "1.0",
        "states": 15,
        "post_outage_mean_err_m": round(sum(errs) / max(1, len(errs)), 4),
        "estimated_accel_bias": [round(float(v), 4) for v in ekf.ba],
    }
