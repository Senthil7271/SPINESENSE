"""Simulated-data accuracy test for 3-MPU Mahony fusion, calibration, and 29-joint spine FK."""

from __future__ import annotations

import math
from typing import List

import numpy as np

from core import (
    SPINE_JOINT_NAMES,
    SpineKinematicsPipeline,
    quat_from_y_angle,
    quat_mult,
    quat_to_rotmat,
    rotmat_to_quat,
)


def make_mounting_rot(deg_x: float, deg_y: float, deg_z: float) -> np.ndarray:
    rx, ry, rz = map(math.radians, (deg_x, deg_y, deg_z))
    Rx = np.array([[1, 0, 0], [0, math.cos(rx), -math.sin(rx)], [0, math.sin(rx), math.cos(rx)]])
    Ry = np.array([[math.cos(ry), 0, math.sin(ry)], [0, 1, 0], [-math.sin(ry), 0, math.cos(ry)]])
    Rz = np.array([[math.cos(rz), -math.sin(rz), 0], [math.sin(rz), math.cos(rz), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def euler_body_quat(flex_deg: float, lat_deg: float, twist_deg: float) -> np.ndarray:
    fx = math.radians(-flex_deg) * 0.5
    lz = math.radians(-lat_deg) * 0.5
    qx = np.array([math.cos(fx), math.sin(fx), 0.0, 0.0])
    qz = np.array([math.cos(lz), 0.0, 0.0, math.sin(lz)])
    qy = quat_from_y_angle(math.radians(twist_deg))
    return quat_mult(quat_mult(qy, qx), qz)


def run_test() -> None:
    rng = np.random.default_rng(42)
    dt = 0.02  # 50 Hz matching BGK-RA6E2 firmware
    total_s = 70.0
    steps = int(total_s / dt)

    # Simulate tilted mounting + gyro bias + accel offset + sensor noise
    mount_true = [
        make_mounting_rot(4.0, -3.0, 2.0),
        make_mounting_rot(-3.0, 5.0, -4.0),
        make_mounting_rot(2.5, -4.0, 3.0),
    ]
    gyro_bias_dps = [
        np.array([0.35, -0.45, 0.25]),
        np.array([-0.40, 0.50, -0.30]),
        np.array([0.30, -0.35, 0.40]),
    ]
    accel_offset_g = [
        np.array([0.008, -0.006, 0.005]),
        np.array([-0.006, 0.007, -0.005]),
        np.array([0.005, -0.005, 0.007]),
    ]

    pipeline = SpineKinematicsPipeline(height_m=1.75, yaw_tau_s=15.0)
    assert len(SPINE_JOINT_NAMES) == 29, f"Expected 29 joints, got {len(SPINE_JOINT_NAMES)}"

    flex_errs: List[float] = []
    lat_errs: List[float] = []
    twist_errs: List[float] = []
    neutral_devs: List[float] = []

    prev_qs = [euler_body_quat(0.0, 0.0, 0.0)] * 3
    calibrated = False

    for k in range(steps):
        t = k * dt
        # First 4 s: neutral posture (calibrate at t=3.5 s)
        if t < 5.0:
            f, l, tw = 0.0, 0.0, 0.0
        elif t < 25.0:
            f = 30.0 * math.sin((t - 5.0) / 20.0 * 2.0 * math.pi)
            l, tw = 0.0, 0.0
        elif t < 45.0:
            f = 0.0
            l = 22.0 * math.sin((t - 25.0) / 20.0 * 2.0 * math.pi)
            tw = 0.0
        elif t < 60.0:
            f, l = 0.0, 0.0
            tw = 25.0 * math.sin((t - 45.0) / 15.0 * 2.0 * math.pi)
        else:
            f, l, tw = 0.0, 0.0, 0.0

        qs_true = [
            euler_body_quat(0.25 * f, 0.25 * l, 0.1 * tw),
            euler_body_quat(0.65 * f, 0.65 * l, 0.55 * tw),
            euler_body_quat(1.00 * f, 1.00 * l, 1.00 * tw),
        ]

        accels = []
        gyros = []
        for i in range(3):
            R_body = quat_to_rotmat(qs_true[i])
            a_body = R_body[1, :]
            dq = quat_mult(np.array([prev_qs[i][0], -prev_qs[i][1], -prev_qs[i][2], -prev_qs[i][3]]), qs_true[i])
            if dq[0] < 0.0:
                dq = -dq
            ang = 2.0 * math.acos(min(1.0, max(-1.0, float(dq[0]))))
            omega_dps = (dq[1:] / math.sin(0.5 * ang)) * (ang / dt) * (180.0 / math.pi) if ang > 1e-8 and k > 0 else np.zeros(3)

            # Express in tilted chip frame + add bias/offset/noise
            a_chip = mount_true[i].T @ a_body + accel_offset_g[i] + rng.normal(0.0, 0.004, size=3)
            g_chip = mount_true[i].T @ omega_dps + gyro_bias_dps[i] + rng.normal(0.0, 0.08, size=3)
            accels.append(a_chip)
            gyros.append(g_chip)

        prev_qs = qs_true
        out = pipeline.step(accels, gyros, dt, online_mask=7)

        if not calibrated and t >= 3.5:
            pipeline.calibrate()
            calibrated = True
            continue

        if calibrated:
            m = out["metrics"]
            assert out["joint_count"] == 29
            assert len(out["positions_cm"]) == 29
            flex_errs.append(m["flexion_deg"] - f)
            lat_errs.append(m["lateral_deg"] - l)
            # True relative twist between MPU3 and MPU1
            twist_errs.append(m["twist_deg"] - 0.9 * tw)
            if t >= 64.0:
                neutral_devs.append(out["max_deviation_cm"])

    rmse_flex = math.sqrt(float(np.mean(np.square(flex_errs))))
    rmse_lat = math.sqrt(float(np.mean(np.square(lat_errs))))
    rmse_twist = math.sqrt(float(np.mean(np.square(twist_errs))))
    max_neutral = max(neutral_devs) if neutral_devs else 0.0

    print(f"29-joint pipeline RMSE over {total_s:.0f}s:")
    print(f"  Flexion RMSE : {rmse_flex:.2f} deg")
    print(f"  Lateral RMSE : {rmse_lat:.2f} deg")
    print(f"  Twist RMSE   : {rmse_twist:.2f} deg")
    print(f"  Neutral dev  : {max_neutral:.3f} cm")

    assert rmse_flex < 1.5, f"Flexion RMSE too high: {rmse_flex}"
    assert rmse_lat < 1.5, f"Lateral RMSE too high: {rmse_lat}"
    assert rmse_twist < 4.0, f"Twist RMSE too high: {rmse_twist}"

    # Hard stationary-desk drift regression test:
    # Chips sitting flat (+Z up, 90 deg from body +Y) with large raw factory gyro biases
    # must stay completely steady (zero continuous bending) after neutral calibration.
    pipe_still = SpineKinematicsPipeline(height_m=1.75, yaw_tau_s=15.0)
    flat_accel = np.array([0.0, 0.0, 1.0])
    big_biases = [
        np.array([6.5, -4.8, 5.2]),
        np.array([-5.1, 7.2, -3.9]),
        np.array([4.3, -6.1, 8.4]),
    ]
    for k in range(1100):  # 22 s at 50 Hz
        accels_s = [flat_accel + rng.normal(0.0, 0.004, size=3) for _ in range(3)]
        gyros_s = [big_biases[i] + rng.normal(0.0, 0.08, size=3) for i in range(3)]
        out_s = pipe_still.step(accels_s, gyros_s, dt, online_mask=7)
        if k == 50:
            pipe_still.calibrate()
        elif k > 50:
            assert out_s["max_deviation_cm"] < 0.25, f"Stationary spine drifted: {out_s['max_deviation_cm']} cm"

    # 10-second continuous slouch -> haptic_active trigger + recovery test
    pipe_slouch = SpineKinematicsPipeline(height_m=1.75, slouch_angle_on_deg=20.0, slouch_angle_off_deg=15.0, slouch_hold_s=10.0)
    q_up = euler_body_quat(0.0, 0.0, 0.0)
    a_up = quat_to_rotmat(q_up)[1, :]
    for _ in range(30):
        pipe_slouch.step([a_up] * 3, [np.zeros(3)] * 3, dt, online_mask=7)
    pipe_slouch.calibrate()

    q_slouch = euler_body_quat(28.0, 0.0, 0.0)
    a_slouch = quat_to_rotmat(q_slouch)[1, :]
    for step_idx in range(600):  # 12.0 s (Mahony settles across 20 deg in ~0.5 s with zero gyro, then 10 s hold)
        out_sl = pipe_slouch.step([a_slouch] * 3, [np.zeros(3)] * 3, dt, online_mask=7)
        if step_idx < 490:
            assert not out_sl["slouch"]["haptic_active"], "Haptic fired before 10s!"
    assert out_sl["slouch"]["haptic_active"], f"Haptic did not fire after >10s slouch! {out_sl['slouch']}"

    for _ in range(90):  # 1.8 s upright (Mahony settles <15 deg + 1.2s clear hold) clears haptic
        out_rec = pipe_slouch.step([a_up] * 3, [np.zeros(3)] * 3, dt, online_mask=7)
    assert not out_rec["slouch"]["haptic_active"], "Haptic stayed ON after returning upright!"

    # Per-sensor slouch check: tilting ONLY bottom (MPU1), ONLY middle (MPU2), or ONLY top (MPU3) >= 20 deg starts timer
    for single_idx in range(3):
        pipe_one = SpineKinematicsPipeline(height_m=1.75, slouch_angle_on_deg=20.0, slouch_angle_off_deg=15.0, slouch_hold_s=10.0)
        for _ in range(30):
            pipe_one.step([a_up] * 3, [np.zeros(3)] * 3, dt, online_mask=7)
        pipe_one.calibrate()
        acc_list = [a_slouch if j == single_idx else a_up for j in range(3)]
        for _ in range(80):  # 1.6 s -> well into slouch timer
            out_one = pipe_one.step(acc_list, [np.zeros(3)] * 3, dt, online_mask=7)
        assert out_one["slouch"]["slouching"] and out_one["slouch"]["elapsed_s"] > 0.5, (
            f"MPU{single_idx + 1} did not start slouch timer: {out_one['slouch']}"
        )

    print("PASS: All 29-joint, stationary-ZUPT, and per-MPU 10s-slouch checks passed!")


if __name__ == "__main__":
    run_test()
