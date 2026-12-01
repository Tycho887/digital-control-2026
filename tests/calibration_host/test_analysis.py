#!/usr/bin/env python3
"""Synthetic checks for src/scripts/analysis/analyze_calibration.py.

Run with the repository Python (numpy is required):

    python3 tests/calibration_host/test_analysis.py

The tests build calibration rows directly, so no robot or serial port is
needed. They verify the axis search, the noise estimates and the step metrics
against known inputs.
"""

import contextlib
import importlib.util
import io
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
ANALYZER = ROOT / "src" / "scripts" / "analysis" / "analyze_calibration.py"

GEAR = 9.6
WHEEL_RADIUS = 0.0315
WHEEL_BASE = 0.14
N_COLUMNS = 41  # 40 capture columns plus the sequence phase


def load_analyzer():
    spec = importlib.util.spec_from_file_location("analyze_calibration", ANALYZER)
    module = importlib.util.module_from_spec(spec)
    sys.dont_write_bytecode = True
    spec.loader.exec_module(module)
    return module


def quiet(fn, *args, **kwargs):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*args, **kwargs)


def blank(n):
    return np.zeros((n, N_COLUMNS))


def run_mag_checks(module):
    n = 2000
    t = np.linspace(0.0, 10.0, n)
    theta = 2.0 * np.pi * np.clip((t - 1.0) / 8.0, 0.0, 1.0)
    yaw_rate = np.gradient(theta, t)

    data = blank(n)
    data[:, 0] = t
    data[:, 1] = 1
    data[:, 2] = 0x9F  # accel/gyro/mag fresh+valid+available, AS5 valid
    data[:, 12] = -np.rad2deg(yaw_rate) + 0.05  # gyro X, deg/s
    data[:, 13] = 0.0
    data[:, 14] = 0.0
    data[:, 15] = -1.0  # X is down/vertical
    data[:, 16] = 0.0
    data[:, 17] = 0.0
    data[:, 18] = 20.0
    data[:, 19] = 30.0 * np.sin(theta)
    data[:, 20] = -30.0 * np.cos(theta)
    data[:, 21:23] = 0.0
    data[:, 23:25] = 0.0
    data[:, 25] = 0.010
    data[:, 26] = np.arctan2(data[:, 19], -data[:, 20])
    data[:, 26] += np.random.default_rng(3).normal(0.0, 0.005, n)
    data[:, 36:40] = 1.0

    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "cal.log"
        with open(path, "w") as f:
            f.write("% CAL mag\n")
            f.write("% synthetic\n")
            np.savetxt(f, data, fmt="%.9g", delimiter=" ")
        loaded, mode = module.load_cal(path)
        assert mode == "mag"
        assert loaded.shape == (n, N_COLUMNS)

    result = quiet(module.analyze_mag, t, data)
    assert result["gravity_axis"] == 0, result["gravity_axis"]
    assert result["vertical_axis"] == 0, result["vertical_axis"]
    assert abs(result["firmware_slope"] - 1.0) < 0.1, result["firmware_slope"]
    assert result["firmware_ok"], result
    # A synthetic field can be fit by more than one atan2 pair; the pair that
    # wins differs only by a constant heading offset, which the fit absorbs.
    assert abs(abs(result["best"]["slope"]) - 1.0) < 0.1, result["best"]
    assert result["best"]["rmse"] < 0.01, result["best"]


def run_noise_checks(module):
    n = 3000
    rng = np.random.default_rng(5)
    data = blank(n)
    data[:, 0] = np.arange(n) * 0.001
    data[:, 1] = 2
    flags = np.full(n, 0x01 | 0x02 | 0x20, dtype=np.int64)  # accel, gyro, AS5 valid
    flags[::10] |= 0x04 | 0x08 | 0x10  # mag fresh/valid/available
    flags[::10] |= 0x40               # AS5 velocity fresh
    data[:, 2] = flags

    data[:, 12] = rng.normal(0.0, 0.17, n)         # gyro X, deg/s
    data[:, 15] = rng.normal(0.0, 0.02, n)
    data[:, 16] = rng.normal(0.0, 0.02, n)
    data[:, 17] = rng.normal(0.0, 0.12 / 9.80665, n)

    sigma_angle = np.deg2rad(0.068)
    data[:, 21] = rng.normal(0.0, sigma_angle, n)
    data[:, 22] = rng.normal(0.0, sigma_angle, n)
    sigma_v = np.sqrt(2.0) * WHEEL_RADIUS * sigma_angle / (GEAR * 0.010)
    data[:, 23] = rng.normal(0.0, sigma_v, n)
    data[:, 24] = rng.normal(0.0, sigma_v, n)
    data[:, 25] = 0.010
    data[:, 26] = rng.normal(0.0, 0.01, n)

    kf_mask = np.full(n, 0x03, dtype=np.int64)  # gyro + wheel v
    kf_mask[::10] |= 0x04  # wheel omega
    data[:, 3] = kf_mask
    data[:, 32] = rng.normal(0.0, 1.0, n)  # gyro innovation
    data[:, 33] = rng.normal(0.0, 1.0, n)  # wheel v innovation
    data[:, 34] = rng.normal(0.0, 1.0, n)  # wheel omega innovation
    data[:, 35] = 0.0                       # reserved innovation slot
    data[:, 36:40] = 1.0

    result = quiet(module.analyze_noise, data[:, 0], data)
    checks = result["checks"]
    for name in ("gyro yaw (deg/s)", "accel forward (m/s^2)",
                 "AS5X47 angle (rad)", "wheel v (m/s)",
                 "wheel omega (rad/s)", "mag heading (rad)"):
        ratio = checks[name]["ratio"]
        assert 0.5 <= ratio <= 2.0, (name, ratio)
    for row in result["nis"]:
        assert 0.7 <= row["mean"] <= 1.3, row


def run_track_checks(module):
    n = 3000
    t = np.arange(n) / 500.0
    speeds = [0.0, 0.05, 0.10, 0.15, 0.0, -0.05, -0.10, -0.15, 0.0]
    durations = [0.3, 0.8, 0.8, 0.8, 0.5, 0.8, 0.8, 0.8, 0.4]
    sp = np.zeros(n)
    edge = 0.0
    for speed, duration in zip(speeds, durations):
        i0 = int(round(edge * 500.0))
        edge += duration
        i1 = min(n, int(round(edge * 500.0)))
        sp[i0:i1] = speed * GEAR / WHEEL_RADIUS
    # First-order motor response, tau = 80 ms.
    y = np.zeros(n)
    dt = 1.0 / 500.0
    tau = 0.08
    for k in range(1, n):
        y[k] = y[k - 1] + dt / tau * (sp[k] - y[k - 1])

    data = blank(n)
    data[:, 0] = t
    data[:, 1] = 3
    data[:, 2] = 0x9F
    data[:, 4] = sp
    data[:, 5] = sp
    data[:, 6] = y
    data[:, 7] = y
    data[:, 8] = np.clip(0.02 * (sp - y), -3.0, 3.0)
    data[:, 9] = np.clip(0.02 * (sp - y), -3.0, 3.0)
    data[:, 10] = y
    data[:, 11] = y
    data[:, 25] = 0.010
    data[:, 23] = y * WHEEL_RADIUS / GEAR
    data[:, 24] = y * WHEEL_RADIUS / GEAR
    data[:, 27] = y * WHEEL_RADIUS / GEAR  # KF v
    data[:, 36:40] = 1.0

    result = quiet(module.analyze_track, t, data)
    steps = [m for m in result["steps"] if m["signal"] == "feedback"]
    assert len(steps) >= 6, len(steps)
    summary = result["summary"]["feedback"]
    assert 0.10 <= summary["median_rise"] <= 0.30, summary
    assert summary["median_abs_ss_error"] < 0.5, summary
    assert summary["mean_saturation"] == 0.0, summary
    # The independent AS5X47 and KF signals are identical in this fixture.
    assert result["summary"]["as5x47"]["n"] == len(steps)


def run_upside_checks(module):
    n = 3000
    t = np.arange(n) * 0.002
    phase = np.full(n, 10)
    phase[t >= 0.5] = 11
    phase[t >= 3.0] = 12
    phase[t >= 5.5] = 2

    data = blank(n)
    data[:, 0] = t
    data[:, 1] = 4
    data[:, 40] = phase
    # accel/gyro fresh, AS5 valid+fresh, KF healthy; no magnetometer bits.
    data[:, 2] = 0x01 | 0x02 | 0x20 | 0x40 | 0x80
    kf_mask = np.full(n, 0x01, dtype=np.int64)
    kf_mask[::5] |= 0x06 | 0x20  # wheel v/omega from the encoder fallback
    data[:, 3] = kf_mask

    fb_l = np.where(phase == 11, 60.0, 0.0)
    fb_r = np.where(phase == 11, 60.0, np.where(phase == 12, 11.8, 0.0))
    data[:, 6] = fb_l
    data[:, 7] = fb_r
    v_ref = 0.5 * (fb_l + fb_r) * WHEEL_RADIUS / GEAR
    om_ref = (fb_r - fb_l) / WHEEL_BASE * WHEEL_RADIUS / GEAR

    # First-order estimator response to the wheel reference.
    v = np.zeros(n)
    om = np.zeros(n)
    tau_v, tau_om = 0.050, 0.080
    for k in range(1, n):
        dt = t[k] - t[k - 1]
        v[k] = v[k - 1] + dt / tau_v * (v_ref[k] - v[k - 1])
        om[k] = om[k - 1] + dt / tau_om * (om_ref[k] - om[k - 1])
    data[:, 27] = v
    data[:, 28] = om
    data[:, 29] = np.cumsum(om) * 0.002
    data[:, 30] = np.linspace(0.0, 0.02, n)
    data[:, 31] = -om
    data[:, 26] = np.nan  # no magnetometer heading

    rng = np.random.default_rng(11)
    data[:, 12] = rng.normal(0.0, 0.17, n)            # gyro yaw, deg/s
    data[:, 13] = rng.normal(0.0, 0.2, n)
    data[:, 14] = rng.normal(0.0, 0.1, n)
    data[:, 15] = rng.normal(0.0, 0.02, n)
    data[:, 16] = rng.normal(0.0, 0.02, n)
    data[:, 17] = rng.normal(0.0, 0.12 / 9.80665, n)  # forward = -Z

    result = quiet(module.analyze_upside, t, data)
    assert result["sensor"]["as5_dead"], result["sensor"]
    assert result["sensor"]["mag_valid"] == 0, result["sensor"]
    assert result["sensor"]["fallback_share"][11] > 0.9, result["sensor"]
    reference = result["tracking"]["reference"]
    assert reference.startswith("encoder"), reference
    tau = result["tracking"]["tau"]
    assert abs(tau - tau_v) < 0.015, (tau, tau_v)
    assert 0.95 < result["tracking"]["v_ratio"] < 1.05, result["tracking"]
    assert 0.95 < result["tracking"]["omega_ratio"] < 1.05, result["tracking"]
    assert result["noise"][11]["trimmed"], result["noise"]
    assert 0.8 < result["noise"][11]["gyro_ratio"] < 1.2, result["noise"]
    assert 0.8 < result["noise"][11]["accel_ratio"] < 1.2, result["noise"]

    # A live AS5X47 changes the reference source.
    live = data.copy()
    live[:, 21] = np.arange(n) * 0.001
    live[:, 22] = live[:, 21]
    live[:, 23] = fb_l * WHEEL_RADIUS / GEAR
    live[:, 24] = fb_r * WHEEL_RADIUS / GEAR
    live_result = quiet(module.analyze_upside, t, live)
    assert not live_result["sensor"]["as5_dead"], live_result["sensor"]
    assert live_result["tracking"]["reference"] == "AS5X47 velocity", \
        live_result["tracking"]


def run_status_checks(module):
    n = 100
    data = np.zeros((n, 45))
    data[:, 0] = np.arange(n) * 0.001
    data[:, 2] = 0x01 | 0x02 | (1 << 8) | (1 << 9) | (1 << 10)
    data[:, 41] = 0x0008  # ST1 = 0x08 (overflow), ST2 = 0x00
    data[:, 42] = 1000
    data[:, 43] = np.arange(n)
    data[:, 44] = -np.arange(n)

    status = module.capture_status(data)
    assert status["imu_dt_us"]["median"] == 1000, status
    assert status["imu_dt_us"]["min"] == 1000, status
    assert status["imu_dt_us"]["max"] == 1000, status
    assert status["mag"]["attempt"] == n, status
    assert status["mag"]["drdy"] == n, status
    assert status["mag"]["overflow"] == n, status
    assert status["mag"]["valid"] == 0, status
    assert status["encoder"]["left_last"] == n - 1, status
    assert status["encoder"]["right_last"] == -(n - 1), status
    assert status["encoder"]["left_changes"] == n - 1, status
    assert module.capture_status(data[:, :41]) == {}


def main():
    module = load_analyzer()
    run_mag_checks(module)
    run_noise_checks(module)
    run_track_checks(module)
    run_upside_checks(module)
    run_status_checks(module)
    print("PASS: calibration analyzer synthetic checks")
    return 0


if __name__ == "__main__":
    sys.exit(main())
