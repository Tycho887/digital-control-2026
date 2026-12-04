"""Select circle ramps by simulated T + E on the floor-tested Lecture 10 marking."""
import argparse
import json
from pathlib import Path
import tempfile


from ..trajectory.simulation import build_simulator, evaluate
from .optimize_aggressive_route import balanced_late_arc
from ..trajectory.route import ROOT, RADIUS, circle_profile, cpp_header, exit_bearing, path_version, verify_profile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--target", type=float, default=.95, help="circle cruise speed in m/s")
    parser.add_argument("--outdir", type=Path, required=True)
    parser.add_argument("--header", type=Path, required=True)
    args = parser.parse_args()
    balanced, _, yaw, alpha = balanced_late_arc(exit_bearing("parallel"))
    model = json.loads((ROOT / "src/lqr_results/design.json").read_text())
    with tempfile.TemporaryDirectory() as directory:
        binary = build_simulator(Path(directory), (ROOT / "src/firmware/lqr_gains.h").read_text())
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
