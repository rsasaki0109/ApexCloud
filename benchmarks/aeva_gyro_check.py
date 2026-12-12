#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Check how well the Aeva's built-in gyro predicts the rotation between scans.

Inputs: a manifest of run_registration_variants.py (path, 12 numbers of
T_world_sensor, timestamp in microseconds) and the sequence's imu/aeva_imu.csv
(time in microseconds, wx, wy, wz in rad/s, ax, ay, az). The IMU-to-Aeva
calibration of the sequence (calib/T_imu_aeva.txt) has an identity rotation, so
the rates are used in the sensor frame as they are; a non-identity calibration
is rejected via --rotation-check.

For each pair of consecutive scans the gyro rate is integrated (midpoint
rule, 50 steps, linear interpolation of the 100 Hz samples) after removing a
bias, and compared with the ground-truth relative rotation. Three biases:
- none;
- static: the mean rate over the first --static-seconds of the recording
  (the vehicle stands still there; no ground truth involved);
- oracle: the mean per-pair error over the sequence divided by the pair
  interval (uses the ground truth; a lower bound, not usable online).
Prints per-axis RMS of the per-pair rotation error and the rotation error
of the integrated rotation over the whole sequence. Needs numpy only.
"""
import argparse
import numpy as np


def exp_so3(v):
    angle = np.linalg.norm(v)
    if angle < 1e-15:
        return np.eye(3)
    k = v / angle
    kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(angle) * kx + (1 - np.cos(angle)) * kx @ kx


def log_so3(r):
    angle = np.arccos(np.clip((np.trace(r) - 1) / 2, -1, 1))
    if angle < 1e-12:
        return np.zeros(3)
    if np.pi - angle < 1e-6:
        raise SystemExit('rotation near pi; not expected between consecutive scans')
    return angle / (2 * np.sin(angle)) * np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('manifest')
    parser.add_argument('imu_csv')
    parser.add_argument('--static-seconds', type=float, default=4.0)
    parser.add_argument('--rotation-check', default='', help='T_imu_aeva.txt; its rotation must be the identity')
    args = parser.parse_args()
    if not args.static_seconds > 0:
        raise SystemExit('--static-seconds must be positive')
    if args.rotation_check:
        calib = np.loadtxt(args.rotation_check)
        if calib.shape != (4, 4) or not np.allclose(calib[:3, :3], np.eye(3), atol=1e-9):
            raise SystemExit('the IMU-to-Aeva rotation is not the identity; rotate the rates first')
    imu = np.loadtxt(args.imu_csv, delimiter=',', skiprows=1)
    if imu.ndim != 2 or imu.shape[1] < 4 or not np.all(np.isfinite(imu[:, :4])):
        raise SystemExit('IMU CSV needs finite time, wx, wy, wz columns')
    t, w = imu[:, 0] * 1e-6, imu[:, 1:4]
    if not np.all(np.diff(t) > 0):
        raise SystemExit('IMU times must increase')
    rows = [line.split() for line in open(args.manifest) if line.strip()]
    if len(rows) < 2:
        raise SystemExit('need at least two scans')
    stamps = np.array([float(r[13]) * 1e-6 for r in rows])
    if stamps[0] < t[0] or stamps[-1] > t[-1]:
        raise SystemExit('the IMU does not cover the scans')
    poses = []
    for r in rows:
        m = np.eye(4)
        m[:3, :4] = np.array(r[1:13], float).reshape(3, 4)
        poses.append(m)
    truth = [(np.linalg.inv(poses[k - 1]) @ poses[k])[:3, :3] for k in range(1, len(rows))]

    def integrate(t0, t1, bias):
        grid = np.linspace(t0, t1, 51)
        r = np.eye(3)
        for a, b in zip(grid[:-1], grid[1:]):
            mid = 0.5 * (a + b)
            rate = np.array([np.interp(mid, t, w[:, i]) for i in range(3)]) - bias
            r = r @ exp_so3(rate * (b - a))
        return r

    def evaluate(bias):
        errors, total, total_truth = [], np.eye(3), np.eye(3)
        for k in range(1, len(rows)):
            gyro = integrate(stamps[k - 1], stamps[k], bias)
            errors.append(log_so3(truth[k - 1].T @ gyro))
            total, total_truth = total @ gyro, total_truth @ truth[k - 1]
        return np.array(errors), log_so3(total_truth.T @ total)

    static = w[t < t[0] + args.static_seconds].mean(0)
    errors, _ = evaluate(np.zeros(3))
    oracle = errors.mean(0) / np.mean(np.diff(stamps))
    print(f'# scans={len(rows)}; IMU starts {stamps[0] - t[0]:.1f} s before the first scan; '
          f'static window {args.static_seconds} s')
    print('bias,bias_x,bias_y,bias_z,rms_x_rad,rms_y_rad,rms_z_rad,total_x_rad,total_y_rad,total_z_rad,total_angle_rad')
    for name, bias in (('none', np.zeros(3)), ('static', static), ('oracle', oracle)):
        e, total = evaluate(bias)
        rms = np.sqrt((e ** 2).mean(0))
        if not np.all(np.isfinite(rms)) or not np.all(np.isfinite(total)):
            raise SystemExit('nonfinite result')
        print(f'{name},{bias[0]:.6f},{bias[1]:.6f},{bias[2]:.6f},{rms[0]:.6f},{rms[1]:.6f},{rms[2]:.6f},'
              f'{total[0]:.6f},{total[1]:.6f},{total[2]:.6f},{np.linalg.norm(total):.6f}')


if __name__ == '__main__':
    main()
