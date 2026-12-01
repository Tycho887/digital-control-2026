"""Inspect Lecture 10 format-4 runs and the wheel-PI-only 'cal lqrid' experiment."""
import argparse
from dataclasses import dataclass
from pathlib import Path
import re

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


@dataclass
class Capture:
    path: Path
    header: str
    t: np.ndarray
    phase: np.ndarray
    u: np.ndarray           # command delivered to the wheel PIs, [m/s, rad/s]
    y: np.ndarray           # fused [v, omega]
    saturation: np.ndarray  # wheel voltage limit, left/right
    rows: np.ndarray
    identification: bool
    label: str

    @property
    def dt(self):
        return np.median(np.diff(self.t))

    def quality(self):
        # Normalize the two columns before testing independence across units.
        scale = np.std(self.u, axis=0)
        cond = np.inf if min(scale) < 1e-6 else np.linalg.cond((self.u - self.u.mean(0)) / scale)
        return dict(sample_ms=1000 * self.dt, max_gap_ms=1000 * np.max(np.diff(self.t)),
                    excitation_condition=cond, wheel_clip_pct=100 * self.saturation.any(axis=1).mean())


def read_capture(path):
    name, sep, number = str(path).rpartition("#")
    index = int(number) - 1 if sep and number.isdecimal() else None
    path = Path(name if index is not None else path)
    raw = path.read_text(errors="replace")
    starts = [m.start() for m in re.finditer(r"^% (?:Basebot log for |CAL (?!stream ))", raw, re.M)]
    if not starts:
        raise ValueError(f"{path}: missing buffered capture header")
    index = len(starts)-1 if index is None else index
    if not 0 <= index < len(starts):
        raise ValueError(f"{path}: capture index must be in 1..{len(starts)}")
    label = path.stem if len(starts) == 1 else f"{path.stem}_run{index+1}"
    ends = starts[1:] + [len(raw)]
    block = raw[starts[index]:ends[index]]
    ident = block.startswith("% CAL lqrid")
    if not ident and "% Trajectory Lecture 10" not in block and "% Floor envelope " not in block:
        raise ValueError(f"{path}: expected a Lecture 10 route or cal lqrid")
    footer = re.search(r"^% sent (\d+) (?:log|cal) lines", block, re.M)
    if not footer:
        raise ValueError(f"{path}: missing transfer footer")
    block = block[:footer.start()]
    header = "\n".join(line for line in block.splitlines() if line.startswith("%"))
    rows = np.array([list(map(float, line.split())) for line in block.splitlines()
                     if re.match(r"^\s*[-+]?\d", line)])
    if len(rows) != int(footer[1]) or rows.ndim != 2 or len(rows) < 3:
        raise ValueError(f"{path}: incomplete capture rows")
    if ident:
        if rows.shape[1] != 57 or not np.all(rows[:, 1] == 7):
            raise ValueError(f"{path}: unexpected lqrid layout")
        t, phase, u, y, flags = rows[:, 56]*1e-6, rows[:, 40], rows[:, [55, 47]], rows[:, 27:29], rows[:, 54]
    else:
        if rows.shape[1] < 65 or "% log format 4" not in header:
            raise ValueError(f"{path}: expected format 4 with unwrapped heading")
        t, phase, u, y, flags = rows[:, 16]*1e-6, rows[:, 1], rows[:, 39:41], rows[:, 26:28], rows[:, 56]
    if not np.all(np.isfinite(np.column_stack((t, phase, u, y, flags)))) or np.any(np.diff(t) <= 0):
        raise ValueError(f"{path}: nonfinite motion data or nonmonotonic capture timestamps")
    saturated = (flags.astype(int)[:, None] & np.array([32, 64])) != 0
    return Capture(path, header, t, phase.astype(int), u, y, saturated, rows, ident, label)


def pivot_metrics(c, phase):
    # Time from scheduled end of the pivot to the observed phase handoff.
    matches = np.flatnonzero(c.phase == phase)
    start, last = matches[0], matches[-1]
    if last+1 == len(c.t):
        return None
    angle, _, _, signed_peak, _ = header_numbers(c, "% Pivot and arc angles")
    shape = re.search(r"^% Pivot rise, fall, commanded duration \(s\) (.+)$", c.header, re.M)
    duration = float(shape[1].split()[2]) if shape else angle / signed_peak
    target = angle
    if phase == 23:
        target = header_numbers(c, "% Exit length")[1]
        if "% Exit pivot angle" in c.header:
            duration = header_numbers(c, "% Exit pivot angle")[1]
    peak = np.maximum(0, target - c.rows[matches, 63]).max()
    return np.rad2deg(peak), max(0, c.t[last+1] - c.t[start] - duration)


def header_numbers(c, prefix):
    line = next(line for line in c.header.splitlines() if line.startswith(prefix))
    return [float(value) for value in line.rsplit(")", 1)[1].split()]


def estimated_course_score(c):
    """Use the firmware full-rate score when available; reconstruct older full routes."""
    if "% Trajectory result completed exit straight" not in c.header:
        return None
    for line in c.header.splitlines():
        if line.startswith("% Estimated route T(s) E(cm) T+E"):
            return tuple(map(float, line.split()[-3:]))
    # Pose is stored in absolute heading axes, with the origin reset at run start.
    angle = c.rows[0, 34] - c.rows[0, 63]
    x, y = c.rows[:, 10:12].T
    x, y = np.cos(angle)*x + np.sin(angle)*y, -np.sin(angle)*x + np.cos(angle)*y
    error_cm = marking_error_cm(c, x, y)
    # Old format has no finish timestamp. Last row precedes finish by < 1 log period.
    time_s = c.t[-1]
    return time_s, error_cm, time_s + error_cm


def wheel_travel(c):
    match = re.search(r"gear ([\d.]+), wheel radius ([\d.]+) m, wheel base [\d.]+ m, PPR (\d+)", c.header)
    gear, radius, ppr = map(float, match.groups())
    counts = c.rows[:, 5:7]
    return (counts-counts[0]) * (2*np.pi*radius/(gear*ppr))


def marking_error_cm(c, x, y):
    entry, radius, gap, _ = header_numbers(c, "% Entry, radius")
    exit_length, exit_bearing, _ = header_numbers(c, "% Exit length")
    half_gap = gap/2
    offset = np.sqrt(radius**2 - half_gap**2)
    dx, dy = x-entry-offset, y-half_gap
    entry_error = np.hypot(x-np.clip(x, 0, entry), y)
    ex, ey = x-entry, y-gap
    ux, uy = np.cos(exit_bearing), np.sin(exit_bearing)
    along = np.clip(ex*ux + ey*uy, 0, exit_length)
    exit_error = np.hypot(ex-along*ux, ey-along*uy)
    arc_error = abs(np.hypot(dx, dy) - radius)
    arc_error[(dx < 0) & (abs(dy)*offset < -dx*half_gap)] = np.inf
    return 100*np.min([entry_error, exit_error, arc_error], axis=0).max()


def steady_cruise(c, phase):
    # Use the middle of each straight, excluding acceleration, braking and phase handoffs.
    leg = np.flatnonzero(c.phase == phase)
    if len(leg) == 0:
        return np.array([], dtype=int)
    idx = leg[(c.t[leg] >= c.t[leg[0]]+1) & (c.t[leg] <= c.t[leg[-1]]-1)]
    if (len(idx) < 8 or np.any(np.diff(idx) != 1) or c.rows[idx,2].min() <= 0 or
            np.ptp(c.rows[idx,2]) > .001 or np.max(abs(c.rows[idx,31])) > .001):
        return np.array([], dtype=int)
    return idx


def straight_diagnostics(c, entry, exit_leg):
    idx = exit_leg
    residual = c.y[idx] - c.rows[idx][:, [2,31]]
    rms = np.mean(residual**2, axis=0)**.5
    print(f"  Steady exit {c.t[idx[0]]:.3f}–{c.t[idx[-1]]:.3f} s:"
          f" speed RMS error {rms[0]:.4f} m/s, yaw-rate RMS error {rms[1]:.3f} rad/s")
    dt = np.median(np.diff(c.t[idx]))
    if np.max(np.diff(c.t[idx])) < 1.1 * dt:
        windowed = (residual-residual.mean(0)) * np.hanning(len(idx))[:,None]
        spectrum = abs(np.fft.rfft(windowed, axis=0))
        hz = np.fft.rfftfreq(len(idx), dt)[1+np.argmax(spectrum[1:], axis=0)]
        print(f"    Sampled spectral peaks: speed {hz[0]:.2f} Hz, yaw {hz[1]:.2f} Hz"
              f" (Nyquist {0.5/dt:.1f} Hz)")
    if len(entry):
        def bearing(leg):
            dx, dy = c.rows[leg[-1],10:12] - c.rows[leg[0],10:12]
            return np.arctan2(dy, dx)
        angle = bearing(idx) - bearing(entry)
        target = header_numbers(c, "% Exit length")[1]
        print(f"    Odometry straight separation {np.rad2deg(np.arccos(np.cos(angle))):.2f} deg,"
              f" target {np.rad2deg(target):.2f} deg, final heading {np.rad2deg(c.rows[-1,63]):.2f} deg")


def inspect(c, outdir, floor_error=None):
    print(c.label, " ".join(f"{k}={v:.4g}" for k, v in c.quality().items()))
    ref = c.u if c.identification else c.rows[:, [2, 31]]
    t = c.t - c.t[0]
    exit_leg = steady_cruise(c, 24) if not c.identification else []
    zoom_exit = len(exit_leg) > 0 and 26 in c.phase
    panels = 4 if zoom_exit else 3
    fig, axes = plt.subplots(panels, 1, figsize=(11, 2.7*panels), layout="constrained")
    for j, unit in enumerate(("speed (m/s)", "yaw rate (rad/s)")):
        axes[j].plot(t, c.u[:, j], color="0.7", label="Wheel-loop command")
        axes[j].plot(t, ref[:, j], "--", label="Reference")
        axes[j].plot(t, c.y[:, j], label="Fused")
        axes[j].set_ylabel(unit)
    if c.identification:
        print(f"  Captured phases {np.unique(c.phase)}, elapsed {t[-1]:.3f} s")
        for name, mask, channel, unit in [
            ("Yaw during straight commands", (abs(c.u[:,0]) > .01) & (abs(c.u[:,1]) < .01), 1, "rad/s"),
            ("Speed during pivots", (abs(c.u[:,0]) < .01) & (abs(c.u[:,1]) > .1), 0, "m/s"),
        ]:
            if mask.any():
                print(f"  {name}: RMS {np.mean(c.y[mask,channel]**2)**.5:.4f} {unit}")
        axes[2].plot(t, c.rows[:, 8:10], label=["Left", "Right"])
        axes[2].set_ylabel("Wheel PI output (V)")
    else:
        print(next(s for s in c.header.splitlines() if s.startswith("% Trajectory result")))
        print(f"  Last capture {t[-1]:.3f} s; final speed {c.y[-1,0]:.3f} m/s")
        if (score := estimated_course_score(c)) is not None:
            print("  Estimated full route T %.3f s + E %.2f cm = %.2f" % score)
            wheel_s = wheel_travel(c).mean(axis=1)
            mid_heading = .5*(c.rows[1:,63]+c.rows[:-1,63])
            wheel_x, wheel_y = np.cumsum(np.diff(wheel_s)*[np.cos(mid_heading),np.sin(mid_heading)],axis=1)
            wheel_e = marking_error_cm(c,np.r_[0,wheel_x],np.r_[0,wheel_y])
            print(f"  Travel: encoders {wheel_s[-1]:.3f} m, fused {c.rows[-1,13]:.3f} m;"
                  f" encoder + logged heading peak error {wheel_e:.2f} cm")
            if floor_error is not None:
                print(f"  Floor score {score[0]:.3f} s + {floor_error:.2f} cm = {score[0]+floor_error:.2f}")
        for phase in dict.fromkeys(c.phase):
            idx = np.where(c.phase == phase)[0]
            e = c.y[idx] - ref[idx]
            peak = np.argmax(abs(e[:, 1]))
            # Clockwise pivots and the CCW arc have known directions, including deceleration.
            direction = {21: -1, 22: 1, 23: -1}.get(phase)
            over = max(0, max(direction * e[:, 1])) if direction else np.nan
            print(f"  phase {phase:2d} starts {t[idx[0]]:6.3f}s  speed RMS {np.mean(e[:,0]**2)**.5:.3f} m/s"
                  f"  peak |yaw error| {abs(e[peak,1]):.3f} at {t[idx[peak]]:.3f}s"
                  f"  directional excess {over:.3f} rad/s")
            if phase in (25, 26):
                print(f"    moving turn minimum speed: measured {c.y[idx,0].min():.3f} m/s,"
                      f" reference {ref[idx,0].min():.3f} m/s")
            if phase in (21, 23) and (metrics := pivot_metrics(c, phase)) is not None:
                print(f"    target overshoot {metrics[0]:.2f} deg, post-profile handoff {metrics[1]:.3f} s (±1 sample)")
        hold = np.where(c.phase == 2)[0]
        if len(hold):
            print(f"  Final stop command {t[hold[0]]:.3f} s")
        arc = np.where(c.phase == 22)[0]
        if len(exit_leg):
            straight_diagnostics(c, steady_cruise(c, 20), exit_leg)
        if zoom_exit:
            window = exit_leg[t[exit_leg] <= t[exit_leg[0]]+.60]
            for i, unit in enumerate(("Speed (m/s)", "Yaw rate (rad/s)")):
                ax = axes[2+i]
                ax.plot(t[window], ref[window, i], "--", label="Course reference")
                ax.plot(t[window], c.y[window, i], ".-", label="Fused")
                ax.set_ylabel(unit)
            axes[2].set_title("First 0.60 s of the steady exit window")
            axes[3].plot(t[window], c.rows[window,50], alpha=.7, label="Gyro")
        elif len(arc):
            peak = arc[np.argmax(abs(ref[arc, 1] - c.y[arc, 1]))]
            window = (abs(t - t[peak]) <= 0.75)
            axes[2].plot(t[window], ref[window, 1], "--", label="Course reference")
            axes[2].plot(t[window], c.y[window, 1], label="Fused")
            axes[2].plot(t[window], c.u[window, 1], color="0.6", label="Wheel-loop command")
            axes[2].set_ylabel("Arc peak error (rad/s)")
    for ax in axes:
        ax.legend(loc="upper right", ncol=3, fontsize=8)
        ax.grid(alpha=.25)
        ax.set_xlabel("Capture time (s)")
    fig.suptitle(c.label)
    outdir.mkdir(exist_ok=True, parents=True)
    fig.savefig(outdir / (c.label + "_lqr.png"), dpi=140)
    plt.close(fig)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("logs", type=Path, nargs="+")
    p.add_argument("--outdir", type=Path, required=True)
    p.add_argument("--floor-error-cm", type=float, help="independent peak centerline deviation of one full route")
    args = p.parse_args()
    if args.floor_error_cm is not None and (len(args.logs) != 1 or
            not np.isfinite(args.floor_error_cm) or args.floor_error_cm < 0):
        p.error("use a single completed full route and a finite, nonnegative floor measurement")
    for path in args.logs:
        capture = read_capture(path)
        if args.floor_error_cm is not None and estimated_course_score(capture) is None:
            p.error("a physical score requires a completed full route")
        inspect(capture, args.outdir, args.floor_error_cm)
