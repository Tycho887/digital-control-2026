"""Identify the body-rate plant, rank LQR designs by simulated T + E, and export gains."""
import argparse
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile

import numpy as np
from scipy import linalg, optimize, signal

from lqr_data import estimated_course_score, read_capture
import matplotlib.pyplot as plt

DT = 0.01
ROOT = Path(__file__).resolve().parents[2]
MAX_DELAY = 8  # trial 0..80 ms in full controller periods
COMMAND_SCALES = np.array([.30, .85])  # m/s, rad/s
# At 100 Hz this makes a sinusoidal command change cost as much as effort
# at about 2 Hz. The steady-state trim and the unconstrained actuator law remain linear.
MOVE_WEIGHT = 64.


@dataclass
class Plant:
    tau: np.ndarray
    delay: np.ndarray     # one input transport delay per output, in DT periods
    dc: np.ndarray        # DC gain from [vCmd, omegaCmd] to [v, omega]


def samples(c):
    # Independent experiments always start with their own measured initial state.
    t = np.arange(c.t[0], c.t[-1], DT)
    u = c.u[np.searchsorted(c.t, t, side="right") - 1]
    y = np.column_stack([np.interp(t, c.t, channel) for channel in c.y.T])
    return u, y


def response_basis(u, tau, delay):
    pole = np.exp(-DT / tau)
    # A command from tick k first affects y at tick k+delay+1.
    delayed = np.pad(u, ((delay+1, 0), (0, 0)))[:len(u)]
    return signal.lfilter([1-pole], [1, -pole], delayed, axis=0)


def fit_row(runs, row, coupled):
    columns = [0, 1] if coupled else [row]
    best = None
    us = [u[:, columns] for u, y in runs]
    ys = [y[:, row] for u, y in runs]

    def solve(tau, delay):
        basis = np.vstack([response_basis(u, tau, delay) for u in us])
        target = np.concatenate([y - y[0]*np.exp(-DT*np.arange(len(y))/tau) for y in ys])
        gain = np.linalg.lstsq(basis, target, rcond=None)[0]
        return np.mean((target - basis @ gain)**2), gain

    for delay in range(MAX_DELAY + 1):
        fit = optimize.minimize_scalar(lambda tau: solve(tau, delay)[0],
                                       method="bounded", bounds=(.012, 1.5))
        mse, gain = solve(fit.x, delay)
        if best is None or mse < best[0]:
            dc = np.zeros(2)
            dc[columns] = gain
            best = mse, fit.x, delay, dc
    return best[1:]


def predict(plant, run):
    u, y = run
    output = []
    for row in range(2):
        tau = plant.tau[row]
        basis = response_basis(u, tau, plant.delay[row])
        output.append(basis @ plant.dc[row] + y[0,row]*np.exp(-DT*np.arange(len(y))/tau))
    return np.column_stack(output)


def fit_plant(runs, coupled):
    rows = [fit_row(runs, i, coupled[i]) for i in range(2)]
    return Plant(*(np.array(values) for values in zip(*rows)))


def identify(runs):
    # Choose cross terms using whole *training* runs; final validation stays independent.
    losses = []
    for cross in [False, True]:
        residuals = []
        for index, test in enumerate(runs):
            train = runs[:index] + runs[index+1:]
            residuals.append(predict(fit_plant(train, [cross]*2), test) - test[1])
        losses.append(np.sqrt(np.mean(np.vstack(residuals)**2, axis=0)))
    coupled = losses[1] < .95 * losses[0]
    return fit_plant(runs, coupled), np.array(losses)


def matrices(plant, history_ticks=0):
    # Exact ZOH of each first-order channel and integral of its yaw during the hold.
    n = 3 + 2 * max(history_ticks, max(plant.delay))
    A, B = np.zeros((n,n)), np.zeros((n,2))
    A[2,2] = 1
    for i, (tau, delay, gain) in enumerate(zip(plant.tau, plant.delay, plant.dc)):
        decay = -np.expm1(-DT/tau)
        A[i,i] = 1-decay
        dest = B if delay == 0 else A[:, 3+2*(delay-1):3+2*delay]
        dest[i] = decay*gain
        if i == 1:
            A[2,1] = tau*decay
            dest[2] = (DT-tau*decay)*gain
    if n > 3:
        B[3:5] = np.eye(2)
        A[5:,3:-2] = np.eye(n-5)
    return A, B


def design(plant, weights, move_weight=MOVE_WEIGHT):
    A, B = matrices(plant, history_ticks=int(move_weight > 0))
    # Errors in m/s, rad/s, rad; command cost normalized to the route envelope.
    Q = np.diag(np.r_[weights, np.zeros(len(A)-3)])
    R = np.diag(1 / COMMAND_SCALES**2)
    S = move_weight * R
    N = np.zeros_like(B)
    if move_weight > 0:
        # (u[k] - u[k-1])' S (u[k] - u[k-1]); history starts at state 3.
        Q[3:5, 3:5] += S
        N[3:5] = -S
    P = linalg.solve_discrete_are(A, B, Q, R+S, s=N)
    K = linalg.solve(R+S+B.T@P@B, B.T@P@A+N.T)
    K[abs(K) < 1e-12] = 0  # remove numerical noise on decoupled channels
    trim = np.linalg.inv(plant.dc)
    F = trim.copy()
    for j in range(3, len(A), 2):
        F += K[:,j:j+2] @ trim
    poles = np.linalg.eigvals(A - B @ K.astype(np.float32))
    if max(abs(poles)) >= 1:
        raise ValueError("unstable single-precision feedback")
    return K, F, max(abs(poles))


def band_gain(K, frequencies):
    """Largest normalized rate-to-command gain at fixed references.

    A sinusoidal physical yaw rate also displaces heading by omega/(j*2*pi*f).
    Use the command history recursion at the actual 100 Hz update period.
    """
    gains = []
    for hz in frequencies:
        omega = 2*np.pi*hz
        history = np.eye(2, dtype=complex)
        for lag, start in enumerate(range(3, K.shape[1], 2), 1):
            history += K[:, start:start+2] * np.exp(-1j*omega*DT*lag)
        states = np.array([[1, 0], [0, 1], [0, 1/(1j*omega)]])
        response = np.linalg.solve(history, K[:, :3] @ states)
        normalized = response * COMMAND_SCALES[None, :] / COMMAND_SCALES[:, None]
        gains.append(linalg.svdvals(normalized)[0])
    return max(gains)


def delay_stress_radius(plant, K):
    """Check the same float controller with 0..40 ms of extra input transport delay."""
    radii = []
    for lag in range(5):
        delayed = Plant(plant.tau, plant.delay + lag, plant.dc)
        A, B = matrices(delayed, history_ticks=(K.shape[1]-3)//2)
        padded = np.pad(K.astype(np.float32), ((0, 0), (0, len(A)-K.shape[1])))
        radii.append(max(abs(np.linalg.eigvals(A - B @ padded))))
    return max(radii)


def header(K, F, namespace="lqr"):
    def matrix(values):
        def row(vals):
            return "{" + ", ".join(f"{v:.9e}f" for v in vals) + "}"
        return "{\n    " + ",\n    ".join(map(row, values)) + "}"
    version = hashlib.sha256(np.asarray([*K.flat,*F.flat,DT], "<f4").tobytes()).hexdigest()[:10]
    return f"""// Generated by design_route_lqr.py; [v, omega, heading, past commands ...].
#pragma once
namespace {namespace} {{
constexpr char version[] = "lqr-{version}";
constexpr unsigned periodUs = 10000;
constexpr unsigned states = {K.shape[1]};
constexpr float feedback[2][states] = {matrix(K)};
constexpr float feedforward[2][2] = {matrix(F)};
}}
"""


def build_simulator(tmp, coefficients):
    (tmp / "lqr_gains.h").write_text(coefficients)
    binary = tmp / "route"
    subprocess.run(["c++", "-std=c++17", "-O2", "-I", str(tmp), "-I", str(ROOT/"src/src"),
                    str(ROOT/"src/scripts/simulate_route_lqr.cpp"), "-o", str(binary)], check=True)
    return binary


def simulate(binary, plant, K, F):
    args = [*plant.tau, *plant.delay, *plant.dc.flat]
    output = subprocess.check_output([binary, *map(str, args)], text=True,
                                     input=" ".join(map(str, [*K.flat, *F.flat])))
    return json.loads(output)


def check_capture(c):
    q = c.quality()
    if q["max_gap_ms"] > 1.6*q["sample_ms"] or q["excitation_condition"] > 15:
        raise ValueError(f"{c.path}: gaps or inadequate independent excitation: {q}")
    if "% WARNING: " in c.header or q["wheel_clip_pct"] > 2:
        raise ValueError(f"{c.path}: truncated or clipped capture: {q}")
    if c.identification:
        if (not np.array_equal(np.unique(c.phase), np.arange(10,22))
            or not 17.97 < c.t[-1] < 18.04 or abs(q["sample_ms"] - 10) > 1):
            raise ValueError(f"{c.path}: incomplete 18 s, 100 Hz identification sequence")
    elif "% Trajectory result completed" not in c.header:
        raise ValueError(f"{c.path}: incomplete route")


def main():
    from optimize_smooth_route import evaluate, exit_bearing, make_path

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--train", type=Path, nargs="+", required=True)
    parser.add_argument("--validate", type=Path, required=True)
    parser.add_argument("--outdir", type=Path, required=True)
    parser.add_argument("--exit", choices=["parallel", "right-angle"], default="parallel",
                        help="course marking used to rank gains on the moving-turn route")
    parser.add_argument("--header", type=Path, help="write the selected header here (default: outdir/lqr_gains.h)")
    args = parser.parse_args()
    paths = [*args.train, args.validate]
    if len({p.resolve() for p in paths}) != len(paths):
        parser.error("use separate training and validation captures")
    captures = [read_capture(path) for path in paths]
    for c in captures:
        check_capture(c)
    fingerprints = {hashlib.sha256(np.column_stack((c.t, c.u, c.y)).tobytes()).digest() for c in captures}
    if len(fingerprints) != len(captures):
        parser.error("duplicate capture or retransmission across training/validation")
    *runs, test = [samples(c) for c in captures]
    if len(runs) >= 2:
        plant, cv = identify(runs)
    else:
        plant, cv = fit_plant(runs, [False, False]), None
    prediction = predict(plant, test)
    rmse = np.sqrt(np.mean((prediction-test[1])**2, axis=0))
    identity = np.sqrt(np.mean((test[0]-test[1])**2, axis=0))
    if np.any(np.diag(plant.dc) <= 0) or np.linalg.cond(plant.dc) > 20:
        raise ValueError(f"ill-conditioned or wrong-sign plant: {plant.dc}")
    print("G_ij(s) = dc_ij * exp(-delay_i*s)/(1+tau_i*s)")
    print("DC gain", plant.dc, "tau (s)", plant.tau, "delay (s)", DT*plant.delay)
    if cv is not None:
        print("Training cross-validation RMSE, diagonal then coupled:", cv)
    print("Held-out free-run RMS [m/s, rad/s]", rmse, "instantaneous-command baseline", identity)
    if np.any(rmse >= identity):
        raise ValueError("held-out predictions must improve on instantaneous commands for both rates")
    args.outdir.mkdir(parents=True, exist_ok=True)
    fig, axes = plt.subplots(2, 1, figsize=(10, 5), sharex=True, layout="constrained")
    t = DT*np.arange(len(prediction))
    for i, ax in enumerate(axes):
        ax.plot(t, test[1][:, i], label="Fused", lw=1)
        ax.plot(t, prediction[:, i], label="Whole-run prediction", lw=1)
        ax.set_ylabel(("Speed (m/s)", "Yaw rate (rad/s)")[i])
        ax.grid(alpha=.25)
    axes[0].legend()
    axes[-1].set_xlabel("Time (s)")
    fig.suptitle(f"Held-out capture: {captures[-1].label}")
    fig.savefig(args.outdir / "validation.png", dpi=140)
    plt.close(fig)
    model = dict(tau_s=plant.tau.tolist(), delay_ticks=plant.delay.tolist(), dc=plant.dc.tolist())
    # Rank gains on the moving-turn course, then refine its geometry in the route optimizer.
    trim_m = .20
    path = make_path((trim_m, trim_m), exit_bearing(args.exit), .85, 2.5)
    frequencies = np.arange(10., 50.1, .5)  # covers the observed ~14 Hz peak up to control Nyquist
    trials = []
    with tempfile.TemporaryDirectory() as work:
        binary = None
        for speed in [10, 25, 100]:
            for yaw in [2, 12]:
                for heading in [30, 200, 1000, 1/np.deg2rad(1)**2]:  # include the 1 degree pivot tolerance
                    weights = [speed, yaw, heading]
                    K, F, _ = design(plant, weights)
                    if binary is None:
                        binary = build_simulator(Path(work), header(K, F))
                    metrics = evaluate(binary, dict(model, K=K, feedforward=F), path, "smooth")
                    trials.append(dict(Q=weights, band_gain=band_gain(K, frequencies),
                                       delay_stress_radius=delay_stress_radius(plant, K), **metrics))
        eligible = [row for row in trials if row["completed"] and row["band_gain"] <= 1
                    and row["delay_stress_radius"] < 1]
        if not eligible:
            raise ValueError("no completed smooth-route design passed the gain and delay checks")
        best = min(eligible, key=lambda row: row["score"])
        weights = best["Q"]
        K, F, pole = design(plant, weights)
        coefficients = header(K, F)
        pivot = simulate(binary, plant, K, F)
    A, B = matrices(plant, history_ticks=1)
    result = dict(training=[p.name for p in args.train], validation=args.validate.name,
                  dt_s=DT, **model,
                  cross_validation_rmse=cv.tolist() if cv is not None else None, validation_rmse=rmse.tolist(),
                  instantaneous_rmse=identity.tolist(), selected_Q=weights, simulated_pid=pivot["pid"],
                  simulated_pivot_lqr=pivot["lqr"], move_weight_relative_to_R=MOVE_WEIGHT,
                  gain_search=dict(exit_geometry=args.exit, corner_trim_m=trim_m,
                                   band_hz=[frequencies[0], frequencies[-1]], band_step_hz=.5,
                                   maximum_band_gain=1, extra_delay_ticks=[0,1,2,3,4], selected=best),
                  A=A.tolist(), B=B.tolist(), K=K.tolist(), feedforward=F.tolist(),
                  R=(1/COMMAND_SCALES**2).tolist(), spectral_radius=pole,
                  measured_odometry_scores={c.label: estimated_course_score(c) for c in captures
                                            if not c.identification},
                  candidates=trials)
    (args.outdir / "design.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    (args.header or args.outdir / "lqr_gains.h").write_text(coefficients)
    print("Simulated pivot PID", pivot["pid"], "\nSelected moving-turn LQR", best)


if __name__ == "__main__":
    main()
