"""Core quaternion Mahony fusion, neutral calibration, yaw high-pass, and 29-joint spine FK."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

# 29 anatomical spine joints from Coccyx (0) to Occiput/Skull base (28)
SPINE_JOINT_NAMES: List[str] = [
    "Coccyx",
    "S3", "S2", "S1",
    "L5", "L4", "L3", "L2", "L1",
    "T12", "T11", "T10", "T9", "T8", "T7", "T6", "T5", "T4", "T3", "T2", "T1",
    "C7", "C6", "C5", "C4", "C3", "C2", "C1",
    "Occiput",
]

# Relative anatomical spacing weights for the 28 segments connecting the 29 joints
_SEGMENT_WEIGHTS = np.array([
    0.7, 0.8, 0.9,              # Coccyx -> S3 -> S2 -> S1
    1.2, 1.35, 1.35, 1.35, 1.3, # S1 -> L5..L1
    1.25, 1.2, 1.15, 1.1, 1.05, 1.0, 0.98, 0.95, 0.92, 0.9, 0.88, 0.85,  # L1 -> T12..T1
    0.82, 0.78, 0.76, 0.75, 0.74, 0.72, 0.70, 0.75,  # T1 -> C7..C1 -> Occiput
], dtype=np.float64)
_SEGMENT_WEIGHTS /= np.sum(_SEGMENT_WEIGHTS)

# Sensor anchor indices in the 29-joint chain:
#   MPU1 @ L5 (joint 4), MPU2 @ T7 (joint 14), MPU3 @ C7 (joint 21)
ANCHOR_MPU1 = 4
ANCHOR_MPU2 = 14
ANCHOR_MPU3 = 21


def quat_normalize(q: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(q))
    if n < 1e-12:
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
    return q / n


def quat_conj(q: np.ndarray) -> np.ndarray:
    return np.array([q[0], -q[1], -q[2], -q[3]], dtype=np.float64)


def quat_mult(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ], dtype=np.float64)


def quat_to_rotmat(q: np.ndarray) -> np.ndarray:
    w, x, y, z = quat_normalize(q)
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
        [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
        [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
    ], dtype=np.float64)


def rotmat_to_quat(R: np.ndarray) -> np.ndarray:
    tr = float(np.trace(R))
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return quat_normalize(np.array([w, x, y, z], dtype=np.float64))


def quat_slerp(q0: np.ndarray, q1: np.ndarray, t: float) -> np.ndarray:
    q0 = quat_normalize(q0)
    q1 = quat_normalize(q1)
    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        q1 = -q1
        dot = -dot
    if dot > 0.9995:
        return quat_normalize(q0 + t * (q1 - q0))
    theta_0 = math.acos(min(1.0, max(-1.0, dot)))
    sin_0 = math.sin(theta_0)
    theta = theta_0 * t
    s0 = math.cos(theta) - dot * math.sin(theta) / sin_0
    s1 = math.sin(theta) / sin_0
    return quat_normalize(s0 * q0 + s1 * q1)


def wrap_pi(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def quat_from_y_angle(yaw_rad: float) -> np.ndarray:
    half = 0.5 * yaw_rad
    return np.array([math.cos(half), 0.0, math.sin(half), 0.0], dtype=np.float64)


def decompose_swing_twist_y(q: np.ndarray) -> Tuple[np.ndarray, float]:
    """Decompose q = q_swing * q_twist_y where q_twist_y rotates around +Y (up)."""
    q = quat_normalize(q)
    w, _, y, _ = q
    norm_tw = math.hypot(w, y)
    if norm_tw < 1e-12:
        q_twist = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
    else:
        q_twist = np.array([w / norm_tw, 0.0, y / norm_tw, 0.0], dtype=np.float64)
    if q_twist[0] < 0.0:
        q_twist = -q_twist
    yaw = 2.0 * math.atan2(q_twist[2], q_twist[0])
    q_swing = quat_normalize(quat_mult(q, quat_conj(q_twist)))
    return q_swing, wrap_pi(yaw)


def extract_spine_angles_deg(q: np.ndarray) -> Tuple[float, float, float]:
    """Extract (flexion_deg, lateral_deg, twist_deg) in body frame (+Y up, +Z back, +X right).

    Positive flexion = bending forward (-Z direction).
    Positive lateral = bending right (+X direction).
    Positive twist   = rotating left/CCW around +Y.
    """
    R = quat_to_rotmat(q)
    up_world = R[:, 1]  # where local +Y points in calibrated frame
    flexion = math.degrees(math.atan2(-up_world[2], max(1e-6, math.hypot(up_world[0], up_world[1]))))
    lateral = math.degrees(math.atan2(up_world[0], max(1e-6, up_world[1])))
    _, twist_rad = decompose_swing_twist_y(q)
    twist = math.degrees(twist_rad)
    return flexion, lateral, twist


@dataclass
class MahonyFilter:
    """Quaternion Mahony AHRS filter with body-up = +Y gravity alignment."""

    kp: float = 2.5
    ki: float = 0.05
    q: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64))
    integral_err: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    initialized: bool = False

    def reset(self) -> None:
        self.q = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        self.integral_err[:] = 0.0
        self.initialized = False

    def init_from_accel(self, accel_g: np.ndarray) -> None:
        n = float(np.linalg.norm(accel_g))
        if n < 0.2:
            return
        a = accel_g / n  # points toward world +Y in body frame
        target = np.array([0.0, 1.0, 0.0], dtype=np.float64)
        cross = np.cross(a, target)
        dot = float(np.clip(np.dot(a, target), -1.0, 1.0))
        if dot < -0.9999:
            self.q = np.array([0.0, 1.0, 0.0, 0.0], dtype=np.float64)
        else:
            s = math.sqrt((1.0 + dot) * 2.0)
            self.q = quat_normalize(np.array([0.5 * s, cross[0] / s, cross[1] / s, cross[2] / s], dtype=np.float64))
        self.integral_err[:] = 0.0
        self.initialized = True

    def update(self, accel_g: np.ndarray, gyro_rads: np.ndarray, dt: float) -> np.ndarray:
        if not self.initialized:
            self.init_from_accel(accel_g)
            if not self.initialized:
                return self.q

        omega = gyro_rads.astype(np.float64, copy=True)
        a_norm_val = float(np.linalg.norm(accel_g))
        if 0.3 < a_norm_val < 2.5:
            a_norm = accel_g / a_norm_val
            R = quat_to_rotmat(self.q)
            g_est_body = R[1, :]  # R^T @ [0, 1, 0]
            err = np.cross(a_norm, g_est_body)
            if self.ki > 0.0:
                self.integral_err += self.ki * err * dt
            omega += self.kp * err + self.integral_err

        q_dot = 0.5 * quat_mult(self.q, np.array([0.0, omega[0], omega[1], omega[2]], dtype=np.float64))
        self.q = quat_normalize(self.q + q_dot * dt)
        return self.q


class SpineKinematicsPipeline:
    """3-MPU Mahony fusion, adaptive gyro ZUPT, neutral calibration, slouch monitor, and 29-joint spine FK."""

    def __init__(
        self,
        height_m: float = 1.75,
        yaw_tau_s: float = 15.0,
        kp: float = 2.5,
        ki: float = 0.05,
        mounting_matrices: Optional[Sequence[np.ndarray]] = None,
        slouch_angle_on_deg: float = 20.0,
        slouch_angle_off_deg: float = 15.0,
        slouch_hold_s: float = 10.0,
    ) -> None:
        self.height_m = float(height_m)
        self.yaw_tau_s = float(yaw_tau_s)
        self.filters = [MahonyFilter(kp=kp, ki=ki) for _ in range(3)]
        if mounting_matrices is None:
            self.mounting = [np.eye(3, dtype=np.float64) for _ in range(3)]
        else:
            self.mounting = [np.asarray(m, dtype=np.float64) for m in mounting_matrices]

        self.q_cal: List[Optional[np.ndarray]] = [None, None, None]
        self.yaw_prev = [0.0, 0.0, 0.0]
        self.yaw_hp = [0.0, 0.0, 0.0]
        self.neutral_positions = self._fk([np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)] * 3)
        self.online_mask = 0

        # Online gyro zero-rate bias estimator & smoothed standstill ZUPT
        self._gyro_bias_dps = [np.zeros(3, dtype=np.float64) for _ in range(3)]
        self._bias_samples = [0, 0, 0]
        self._accel_lp: List[Optional[np.ndarray]] = [None, None, None]
        self._gyro_lp: List[Optional[np.ndarray]] = [None, None, None]
        self._still_time = [0.0, 0.0, 0.0]
        self._is_still = [False, False, False]

        # 10-second continuous slouch monitor for haptic coin motor feedback
        self.slouch_angle_on_deg = float(slouch_angle_on_deg)
        self.slouch_angle_off_deg = float(slouch_angle_off_deg)
        self.slouch_hold_s = float(slouch_hold_s)
        self._slouch_latched = False
        self._slouch_elapsed_s = 0.0
        self._upright_clear_s = 0.0
        self._haptic_active = False

    def set_height(self, height_m: float) -> None:
        self.height_m = float(np.clip(height_m, 1.0, 2.3))
        self.neutral_positions = self._fk([np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)] * 3)

    def calibrate(self) -> None:
        for i in range(3):
            if self.filters[i].initialized:
                self.q_cal[i] = self.filters[i].q.copy()
                self.yaw_prev[i] = 0.0
                self.yaw_hp[i] = 0.0
        self._slouch_latched = False
        self._slouch_elapsed_s = 0.0
        self._upright_clear_s = 0.0
        self._haptic_active = False

    def reset_yaw(self) -> None:
        self.yaw_hp = [0.0, 0.0, 0.0]

    def _apply_bias_and_zupt(
        self,
        idx: int,
        accel_g: np.ndarray,
        gyro_dps: np.ndarray,
        dt: float,
    ) -> np.ndarray:
        """Smoothed stationary gyro bias estimator (+/-25 dps) + soft ZUPT immune to single-sample noise."""
        a_norm = float(np.linalg.norm(accel_g))
        accel_1g = abs(a_norm - 1.0) < 0.10

        a_lp = self._accel_lp[idx]
        g_lp = self._gyro_lp[idx]
        if a_lp is None or g_lp is None:
            self._accel_lp[idx] = accel_g.copy()
            self._gyro_lp[idx] = gyro_dps.copy()
            if accel_1g and float(np.linalg.norm(gyro_dps)) < 25.0:
                self._gyro_bias_dps[idx] = gyro_dps.copy()
                self._bias_samples[idx] = 1
                self._is_still[idx] = True
                return np.zeros(3, dtype=np.float64)
            self._is_still[idx] = False
            return gyro_dps - self._gyro_bias_dps[idx]

        # Exponential smoothing (tau ~ 0.16 s) rejects raw sensor jitter while tracking real motion quickly
        beta = min(1.0, dt / 0.16)
        a_lp = (1.0 - beta) * a_lp + beta * accel_g
        g_lp = (1.0 - beta) * g_lp + beta * gyro_dps
        self._accel_lp[idx] = a_lp
        self._gyro_lp[idx] = g_lp

        da = float(np.linalg.norm(accel_g - a_lp))
        dg = float(np.linalg.norm(gyro_dps - g_lp))
        g_corr = gyro_dps - self._gyro_bias_dps[idx]
        g_corr_lp = g_lp - self._gyro_bias_dps[idx]
        g_corr_norm = float(np.linalg.norm(g_corr_lp))
        accel_steady = accel_1g and (da < 0.045)

        if self._bias_samples[idx] < 25:
            sample_still = accel_steady and (dg < 3.0) and (float(np.linalg.norm(g_lp)) < 25.0)
        else:
            sample_still = accel_steady and (dg < 3.0) and (g_corr_norm < 2.0)

        if sample_still:
            self._still_time[idx] = min(2.0, self._still_time[idx] + dt)
            if self._bias_samples[idx] < 25:
                n = self._bias_samples[idx] + 1
                self._gyro_bias_dps[idx] += (gyro_dps - self._gyro_bias_dps[idx]) / float(n)
                self._bias_samples[idx] = n
                self._is_still[idx] = True
                self.filters[idx].integral_err *= max(0.0, 1.0 - 3.0 * dt)
                return np.zeros(3, dtype=np.float64)
            if self._still_time[idx] >= 0.30:
                alpha_b = min(0.20, dt / 2.0)
                self._gyro_bias_dps[idx] = (1.0 - alpha_b) * self._gyro_bias_dps[idx] + alpha_b * gyro_dps
                self._is_still[idx] = True
                self.filters[idx].integral_err *= max(0.0, 1.0 - 3.0 * dt)
                return np.zeros(3, dtype=np.float64)
        else:
            # Decay still_time gradually on brief spikes instead of hard zeroing unless clear motion
            if g_corr_norm >= 3.0 or da >= 0.06:
                self._still_time[idx] = 0.0
            else:
                self._still_time[idx] = max(0.0, self._still_time[idx] - 2.0 * dt)
            self._is_still[idx] = False

        # Smooth soft deadband suppresses sub-1.2 dps jitter without stiction when starting motion
        raw_corr_norm = float(np.linalg.norm(g_corr))
        if raw_corr_norm < 1.2:
            return np.zeros(3, dtype=np.float64)
        if raw_corr_norm < 2.4:
            scale = (raw_corr_norm - 1.2) / 1.2
            return g_corr * scale
        return g_corr

    def _segment_lengths_m(self) -> np.ndarray:
        total_spine_m = 0.42 * self.height_m
        return _SEGMENT_WEIGHTS * total_spine_m

    def _fk(self, q_sensors: Sequence[np.ndarray]) -> np.ndarray:
        """Compute 29 3D joint positions (shape 29x3, meters) via SLERP interpolation."""
        q0, q1, q2 = q_sensors[0], q_sensors[1], q_sensors[2]
        q_joints: List[np.ndarray] = []

        for j in range(len(SPINE_JOINT_NAMES)):
            if j <= ANCHOR_MPU1:
                q_joints.append(q0)
            elif j <= ANCHOR_MPU2:
                t = (j - ANCHOR_MPU1) / float(ANCHOR_MPU2 - ANCHOR_MPU1)
                q_joints.append(quat_slerp(q0, q1, t))
            elif j <= ANCHOR_MPU3:
                t = (j - ANCHOR_MPU2) / float(ANCHOR_MPU3 - ANCHOR_MPU2)
                q_joints.append(quat_slerp(q1, q2, t))
            else:
                # Extrapolate cervical chain smoothly from C7 to Occiput
                t = (j - ANCHOR_MPU3) / float(len(SPINE_JOINT_NAMES) - 1 - ANCHOR_MPU3)
                q_cerv_delta = quat_mult(quat_conj(q1), q2)
                q_extrap = quat_mult(q2, quat_slerp(np.array([1.0, 0.0, 0.0, 0.0]), q_cerv_delta, 0.30 * t))
                q_joints.append(q_extrap)

        seg_lens = self._segment_lengths_m()
        positions = np.zeros((len(SPINE_JOINT_NAMES), 3), dtype=np.float64)
        for j in range(1, len(SPINE_JOINT_NAMES)):
            R = quat_to_rotmat(q_joints[j])
            positions[j] = positions[j - 1] + R[:, 1] * seg_lens[j - 1]
        return positions

    def step(
        self,
        accels_g: Sequence[Optional[np.ndarray]],
        gyros_dps: Sequence[Optional[np.ndarray]],
        dt: float,
        online_mask: int = 7,
    ) -> Dict[str, object]:
        dt = float(np.clip(dt, 1e-4, 0.2))
        self.online_mask = int(online_mask)

        for i in range(3):
            if (online_mask & (1 << i)) and accels_g[i] is not None and gyros_dps[i] is not None:
                a_raw = np.asarray(accels_g[i], dtype=np.float64)
                g_corr_dps = self._apply_bias_and_zupt(i, a_raw, np.asarray(gyros_dps[i], dtype=np.float64), dt)
                a_body = self.mounting[i] @ a_raw
                g_body = self.mounting[i] @ (g_corr_dps * (math.pi / 180.0))
                self.filters[i].update(a_body, g_body, dt)
            else:
                self._is_still[i] = False

        # Resolve missing sensors independently by falling back to nearest online neighbor
        raw_qs: List[np.ndarray] = []
        for i in range(3):
            if self.filters[i].initialized:
                raw_qs.append(self.filters[i].q)
            else:
                raw_qs.append(np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64))

        # Apply neutral calibration
        rel_qs: List[np.ndarray] = []
        for i in range(3):
            if self.q_cal[i] is not None:
                rel_qs.append(quat_normalize(quat_mult(quat_conj(self.q_cal[i]), raw_qs[i])))
            else:
                rel_qs.append(raw_qs[i])

        # Fallback propagation when a subset of sensors is online
        online_flags = [bool(online_mask & (1 << i)) and self.filters[i].initialized for i in range(3)]
        if any(online_flags):
            if not online_flags[0]:
                rel_qs[0] = rel_qs[1] if online_flags[1] else rel_qs[2]
            if not online_flags[1]:
                rel_qs[1] = quat_slerp(rel_qs[0], rel_qs[2], 0.5) if online_flags[2] else rel_qs[0]
            if not online_flags[2]:
                rel_qs[2] = rel_qs[1]

        # Swing-twist decomposition + high-pass filter on twist relative to lower sensor (MPU1)
        swings: List[np.ndarray] = []
        yaws: List[float] = []
        for i in range(3):
            sw, yw = decompose_swing_twist_y(rel_qs[i])
            swings.append(sw)
            yaws.append(yw)

        alpha = self.yaw_tau_s / (self.yaw_tau_s + dt) if self.yaw_tau_s > 0.0 else 1.0
        filtered_qs: List[np.ndarray] = []
        base_yaw = yaws[0]
        for i in range(3):
            rel_yaw = 0.0 if i == 0 else wrap_pi(yaws[i] - base_yaw)
            dy = wrap_pi(rel_yaw - self.yaw_prev[i])
            self.yaw_hp[i] = wrap_pi(alpha * (self.yaw_hp[i] + dy))
            self.yaw_prev[i] = rel_yaw
            filtered_qs.append(quat_normalize(quat_mult(swings[i], quat_from_y_angle(self.yaw_hp[i]))))

        positions_m = self._fk(filtered_qs)
        neutral_m = self.neutral_positions
        dev_cm = np.linalg.norm(positions_m - neutral_m, axis=1) * 100.0

        sensor_angles = [extract_spine_angles_deg(filtered_qs[i]) for i in range(3)]
        # Overall spine bend = upper thoracic/cervical relative to pelvis or global C7
        overall_flex, overall_lat, overall_twist = extract_spine_angles_deg(
            quat_mult(quat_conj(filtered_qs[0]), filtered_qs[2])
        )
        # Include pelvic flexion/lateral for global trunk lean
        pelvic_flex, pelvic_lat, _ = sensor_angles[0]
        global_flex = sensor_angles[2][0]
        global_lat = sensor_angles[2][1]

        is_calibrated = any(online_flags) and all(
            q is not None or not online_flags[i] for i, q in enumerate(self.q_cal)
        )
        # True singularity-free 3D tilt angle away from calibrated +Y across all online MPUs
        slouch_angle_deg = max(
            (
                math.degrees(math.acos(min(1.0, max(-1.0, float(quat_to_rotmat(filtered_qs[i])[1, 1])))))
                for i in range(3)
                if online_flags[i]
            ),
            default=0.0,
        )

        if not any(online_flags):
            pass  # Hold timer state across brief full-bus I2C drops instead of resetting
        elif not is_calibrated:
            self._slouch_latched = False
            self._slouch_elapsed_s = 0.0
            self._upright_clear_s = 0.0
            self._haptic_active = False
        else:
            if not self._slouch_latched:
                if slouch_angle_deg >= self.slouch_angle_on_deg:
                    self._slouch_latched = True
                    self._upright_clear_s = 0.0
            else:
                if slouch_angle_deg < self.slouch_angle_off_deg:
                    self._upright_clear_s += dt
                    if self._upright_clear_s >= 1.2:
                        self._slouch_latched = False
                        self._slouch_elapsed_s = 0.0
                        self._upright_clear_s = 0.0
                        self._haptic_active = False
                else:
                    self._upright_clear_s = 0.0

            if self._slouch_latched:
                self._slouch_elapsed_s += dt
                if self._slouch_elapsed_s >= self.slouch_hold_s:
                    self._haptic_active = True
            else:
                self._slouch_elapsed_s = 0.0
                self._haptic_active = False

        return {
            "joint_names": SPINE_JOINT_NAMES,
            "joint_count": len(SPINE_JOINT_NAMES),
            "positions_cm": (positions_m * 100.0).round(3).tolist(),
            "deviation_cm": dev_cm.round(3).tolist(),
            "max_deviation_cm": round(float(np.max(dev_cm)), 2),
            "online_mask": int(online_mask),
            "online": online_flags,
            "calibrated": is_calibrated,
            "sensors": [
                {
                    "name": f"MPU{i + 1}",
                    "online": online_flags[i],
                    "still": self._is_still[i],
                    "quat": filtered_qs[i].round(5).tolist(),
                    "flexion_deg": round(sensor_angles[i][0], 2),
                    "lateral_deg": round(sensor_angles[i][1], 2),
                    "twist_deg": round(sensor_angles[i][2], 2),
                }
                for i in range(3)
            ],
            "metrics": {
                "flexion_deg": round(global_flex, 2),
                "lateral_deg": round(global_lat, 2),
                "relative_flexion_deg": round(overall_flex, 2),
                "relative_lateral_deg": round(overall_lat, 2),
                "pelvic_flexion_deg": round(pelvic_flex, 2),
                "pelvic_lateral_deg": round(pelvic_lat, 2),
                "twist_deg": round(overall_twist, 2),
            },
            "slouch": {
                "slouching": self._slouch_latched,
                "haptic_active": self._haptic_active,
                "elapsed_s": round(self._slouch_elapsed_s, 2),
                "hold_s": self.slouch_hold_s,
                "threshold_deg": self.slouch_angle_on_deg,
                "angle_deg": round(slouch_angle_deg, 2),
            },
        }
