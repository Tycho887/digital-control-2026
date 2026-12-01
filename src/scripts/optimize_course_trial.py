"""Select circle ramps by simulated T + E on the floor-tested Lecture 10 marking."""
import argparse
from dataclasses import replace
import json
from pathlib import Path
import tempfile

import numpy as np

from design_route_lqr import build_simulator
from optimize_aggressive_route import balanced_late_arc
from optimize_smooth_route import ROOT, RADIUS, cpp_header, evaluate, exit_bearing, path_version, verify_profile


def circle_profile(balanced, target, accel, brake):
    """Fastest squared-speed envelope between the fixed balanced junction speeds."""
    s, heading, curvature, squared = balanced.knots.T.astype(float)
    start, end = balanced.joins[1:3].astype(float)
    entry, exit_speed_sq = np.interp([start, end], s, squared)
    cruise_start = start + (target**2 - entry) / (2 * accel)
    cruise_end = end - (target**2 - exit_speed_sq) / (2 * brake)
    if not start < cruise_start < cruise_end < end:
        return None
    arc_s = np.array([start, cruise_start, cruise_end, end])
    arc = np.column_stack((arc_s, np.interp(arc_s, s, heading),
                           np.full(4, 1 / RADIUS), [entry, target**2, target**2, exit_speed_sq]))
    knots = np.vstack((balanced.knots[s < start], arc, balanced.knots[s > end])).astype(np.float32)
    limits = replace(balanced.limits, arc=target, lateral=max(balanced.limits.lateral, target**2 / RADIUS))
    return replace(balanced, knots=knots, limits=limits)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--target", type=float, default=.95, help="circle cruise speed in m/s")
    parser.add_argument("--outdir", type=Path, required=True)
    parser.add_argument("--header", type=Path, required=True)
    args = parser.parse_args()
    balanced, _, yaw, alpha = balanced_late_arc(exit_bearing("parallel"))
    model = json.loads((ROOT / "src/lqr_results/design.json").read_text())
    with tempfile.TemporaryDirectory() as directory:
        binary = build_simulator(Path(directory), (ROOT / "src/src/lqr_gains.h").read_text())
        baseline = evaluate(binary, model, balanced, "smooth")
        best = None
        for accel in (.30, .40, .50):
            for brake in (.50, .65, .80):
                path = circle_profile(balanced, args.target, accel, brake)
                if path is None:
                    continue
                verify_profile(path, max(yaw, args.target / RADIUS), alpha)
                result = evaluate(binary, model, path, "smooth")
                if (result["completed"] and result["min_blend_speed_mps"] > 0
                        and result["wheel_clip_pct"] == 0 and result["arc_target_ref_s"] > 0
                        and (best is None or result["score"] < best[0]["score"])):
                    best = result, path, accel, brake
    if best is None:
        parser.error("no completed moving-turn candidate reached the requested cruise without clipping")
    result, path, accel, brake = best
    report = dict(source="closed-loop simulation", circle_target_mps=args.target,
                  circle_accel_mps2=accel, circle_brake_mps2=brake, path_version=path_version(path),
                  baseline_version=path_version(balanced), balanced=baseline, candidate=result)
    args.outdir.mkdir(parents=True, exist_ok=True)
    (args.outdir / "result.json").write_text(json.dumps(report, indent=2) + "\n")
    args.header.write_text(cpp_header(path, "lecture10::courseTrial"))
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
