"""Search model-based Lecture 10 trials for lowest T + E, with and without a 10 s target."""
import argparse
from dataclasses import dataclass, replace
from itertools import product
import json
from pathlib import Path
import tempfile

import numpy as np

from ..trajectory.simulation import build_simulator, evaluate
from ..trajectory.design_route_lqr import header as gain_header
from ..trajectory.plot import plot_result
from ..trajectory.route import (ROOT, Limits, PathData, cpp_header, exit_bearing,
                                   make_path, path_version, verify_profile)


# Assumed reference limits for simulation. Floor measurements use the separate
# --envelope workflow in optimize_smooth_route.py.
STRAIGHTS = (.60, .85)
ARCS = (.40, .45, .50, .55, .60, .65)
RAMPS = ((.80, .80), (1.25, 1.0), (1.50, 1.25))
TURN_LIMITS = ((1.10, 4.0), (1.55, 6.0), (2.0, 8.0))
LATERAL = 1.0
TARGET_S = 10.0


@dataclass
class Trial:
    path: PathData
    trims: tuple
    yaw: float
    yaw_accel: float
    result: dict

    def summary(self):
        limits = self.path.limits
        return dict(**self.result, path_version=path_version(self.path), trims_m=self.trims,
                    straight_cap_mps=limits.speed, arc_cap_mps=limits.arc,
                    accel_cap_mps2=limits.accel, brake_cap_mps2=limits.brake,
                    yaw_cap_rad_s=self.yaw, yaw_accel_cap_rad_s2=self.yaw_accel,
                    lateral_cap_mps2=limits.lateral if np.isfinite(limits.lateral) else None,
                    reference_peaks=verify_profile(self.path, self.yaw, self.yaw_accel),
                    knots=len(self.path.knots))


def search(simulate, min_turn_speed):
    visited = set()
    # Retain the best corner geometry for each set of limits and each objective.
    balanced, sprint = {}, {}
    completed = moving = 0

    def try_trims(settings, entries, exits):
        nonlocal completed, moving
        for entry, exit_trim in product(entries, exits):
            trims = (round(float(entry), 4), round(float(exit_trim), 4))
            if min(trims) < .025 or max(trims) > .35 or (settings, trims) in visited:
                continue
            visited.add((settings, trims))
            trial = simulate(trims, *settings)
            if not trial.result["completed"]:
                continue
            completed += 1
            if trial.result["min_blend_speed_mps"] < min_turn_speed:
                continue
            moving += 1
            for winners, deadline in ((balanced, np.inf), (sprint, TARGET_S)):
                if trial.result["T_s"] <= deadline and (
                    settings not in winners or trial.result["score"] < winners[settings].result["score"]
                ):
                    winners[settings] = trial

    coarse = (.04, .10, .18, .26, .34)
    for speed, arc, (accel, brake), (yaw, alpha) in product(STRAIGHTS, ARCS, RAMPS, TURN_LIMITS):
        if arc <= speed:
            try_trims((Limits(speed, arc, accel, brake, LATERAL), yaw, alpha), coarse, coarse)

    for delta in (.025, .008):
        centers = []
        for winners in (balanced, sprint):
            ranked = sorted(winners.items(), key=lambda item: item[1].result["score"])
            centers.extend((settings, trial.trims) for settings, trial in ranked[:3])
        for settings, (entry, exit_trim) in centers:
            offsets = np.arange(-2, 3) * delta
            try_trims(settings, entry + offsets, exit_trim + offsets)

    if not balanced or not sprint:
        raise ValueError(f"No complete course met the turn speed and {TARGET_S:g} s simulation target")
    return (min(balanced.values(), key=lambda trial: trial.result["score"]),
            min(sprint.values(), key=lambda trial: trial.result["score"]), len(visited), completed, moving)


def balanced_late_arc(bearing):
    """Retain the floor-tested balanced corners and speed up the later circular segment."""
    trims = (.268, .100)
    yaw, alpha = 2., 8.
    limits = Limits(speed=.85, arc=.45, accel=1.50, brake=1.25, lateral=LATERAL)
    path = make_path(trims, bearing, yaw, alpha, limits)
    cruise, ramp = .55, .50
    arc_start, arc_end = path.joins[1:3].astype(float)
    start, end = arc_start + 1., arc_end - .10
    # With linear interpolation of v² in distance, dq/ds = 2*a on each ramp.
    ramp_length = (cruise**2 - limits.arc**2) / (2*ramp)
    stations = [start, start + ramp_length, end - ramp_length, end]
    if stations[1] >= stations[2]:
        raise ValueError("Circular segment is too short for the balanced ramps")
    original = path.knots.astype(float)
    distances = np.union1d(original[:, 0], stations)
    knots = np.column_stack([distances, *[np.interp(distances, original[:, 0], column)
                                          for column in original[:, 1:].T]])
    inside = (distances >= start) & (distances <= end)
    if not np.allclose(knots[inside, 3], limits.arc**2):
        raise ValueError("Late-circle ramps overlap an existing speed transition")
    knots[inside, 3] = np.interp(distances[inside], stations,
                                 [limits.arc**2, cruise**2, cruise**2, limits.arc**2])
    path = replace(path, knots=knots.astype(np.float32), limits=replace(limits, arc=cruise))
    return path, trims, yaw, alpha


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--design", type=Path, default=ROOT/"src/lqr_results/design.json")
    parser.add_argument("--outdir", type=Path, required=True)
    parser.add_argument("--header", type=Path, help="firmware output (default: outdir/aggressive_route_table.h)")
    args = parser.parse_args()
    output_header = args.header or args.outdir/"aggressive_route_table.h"
    if output_header.name in ("smooth_route_table.h", "floor_route_table.h"):
        parser.error("use a distinct header for the model-based trials")
    model = json.loads(args.design.read_text())
    gains = gain_header(np.array(model["K"]), np.array(model["feedforward"]))
    reference = json.loads((ROOT/"src/lqr_results/smooth/result.json").read_text())
    bearing = exit_bearing(reference["exit_geometry"])
    with tempfile.TemporaryDirectory() as directory:
        tmp = Path(directory)
        binary = build_simulator(tmp, gains)

        def simulate(trims, limits, yaw, alpha):
            path = make_path(trims, bearing, yaw, alpha, limits)
            return Trial(path, trims, yaw, alpha, evaluate(binary, model, path, "smooth"))

        trims = (reference["entry_trim_m"], reference["exit_trim_m"])
        turning = (reference["max_yaw_rad_s"], reference["max_yaw_accel_rad_s2"])
        baseline = simulate(trims, Limits(), *turning)
        if path_version(baseline.path) != reference["path_version"]:
            raise ValueError("Reconstructed baseline differs from the recorded baseline table")
        accel_only = simulate(trims, replace(baseline.path.limits, accel=1.25, brake=1.25), *turning)
        min_turn_speed = baseline.result["min_blend_speed_mps"]
        uniform, sprint, count, completed, moving = search(simulate, min_turn_speed)
        path, trims, yaw, alpha = balanced_late_arc(bearing)
        balanced = Trial(path, trims, yaw, alpha, evaluate(binary, model, path, "smooth"))
        if not balanced.result["completed"] or balanced.result["min_blend_speed_mps"] < min_turn_speed:
            raise ValueError("Late-circle balanced trial failed the course or minimum turn speed")
        trials = dict(baseline=baseline, acceleration_only=accel_only, uniform_balanced=uniform,
                      balanced=balanced, sprint=sprint)
        report = dict(source="closed-loop simulation with assumed trial limits", target_s=TARGET_S,
                      gain_version=gains.split('version[] = "')[1].split('"')[0],
                      exit_geometry=reference["exit_geometry"], min_blend_speed_required_mps=min_turn_speed,
                      candidates=count, completed_candidates=completed, meeting_turn_speed=moving,
                      **{name: trial.summary() for name, trial in trials.items()})
        traces = []
        for trial, label, color in ((baseline, "Baseline", "#575757"), (balanced, "Balanced (late circle)", "#186e80"),
                                    (sprint, "Lowest T + E within 10 s", "#a86020")):
            trace = tmp/"trace.txt"
            evaluate(binary, model, trial.path, "smooth", trace)
            traces.append((np.loadtxt(trace), label, color))
        args.outdir.mkdir(parents=True, exist_ok=True)
        plot_result(args.outdir, baseline.path, traces)

    output_header.write_text("// Model-based trials generated by optimize_aggressive_route.py.\n" +
                             cpp_header(balanced.path, "lecture10::balanced") +
                             cpp_header(sprint.path, "lecture10::sprint"))
    (args.outdir/"result.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
