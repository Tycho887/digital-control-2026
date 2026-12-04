"""Simulate the deployed Lecture 10 route or search its exit blend for the lowest T + E."""
import argparse
import json
from pathlib import Path
import re
import tempfile

from trajectory.course import BRAKE_ANTICIPATION_MS, EXIT_BLEND_M, EXIT_PREVIEW_MS, course_path
from trajectory.route import ROOT, cpp_header, path_version
from trajectory.simulation import build_simulator, evaluate


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    baseline = commands.add_parser("baseline", help="simulate the deployed 10 cm exit blend")
    baseline.add_argument("--outdir", type=Path, help="also save the route table and JSON report")
    optimize = commands.add_parser("optimize", help="compare 7.5, 10 and 12.5 cm exit blends")
    optimize.add_argument("--outdir", type=Path, required=True, help="directory for the best table and report")
    args = parser.parse_args()

    firmware = ROOT / "src/firmware"
    model = json.loads((ROOT / "src/lqr_results/design.json").read_text())
    # circleTrim uses the embedded balanced280 feedback and the local +x yaw correction.
    gains = (firmware / "balanced280_gains.h").read_text()
    controller_id = re.search(r'version\[\] = "([^"]+)"', gains).group(1)
    blends = [EXIT_BLEND_M] if args.command == "baseline" else [0.075, EXIT_BLEND_M, 0.125]
    guidance = (BRAKE_ANTICIPATION_MS, EXIT_PREVIEW_MS)
    trials = []
    best = None
    with tempfile.TemporaryDirectory() as work:
        simulator = build_simulator(Path(work), (firmware / "lqr_gains.h").read_text())
        for blend_m in blends:
            path = course_path(blend_m)
            metrics = evaluate(simulator, model, path, "circleTrim", guidance=guidance)
            trial = dict(exit_blend_m=blend_m, route_id=path_version(path), **metrics)
            trials.append(trial)
            # Keep moving through both blends and stay within the wheel voltage limit.
            if not metrics["completed"] or metrics["wheel_clip_pct"] or metrics["min_blend_speed_mps"] <= 0:
                continue
            if best is None or trial["score"] < best["score"]:
                best, best_path = trial, path

    if best is None:
        parser.exit(1, "No completed, unclipped moving-turn route in this search.\n")
    report = dict(source="closed-loop simulation", controller_id=controller_id, mode="cal route trim",
                  brake_anticipation_ms=BRAKE_ANTICIPATION_MS, exit_preview_ms=EXIT_PREVIEW_MS,
                  selected=best, candidates=trials)
    output = json.dumps(report, indent=2, allow_nan=False)
    print(f"Closed-loop simulation | cal route trim | {controller_id} | "
          f"exit preview {EXIT_PREVIEW_MS} ms | brake anticipation {BRAKE_ANTICIPATION_MS} ms")
    print("Blend (cm)   T (s)   Peak E (cm)   T + E   Endpoint (cm)   Route")
    for trial in trials:
        if not trial["completed"]:
            print(f"{100 * trial['exit_blend_m']:10.1f}   did not finish: {trial['route_id']}")
            continue
        print(f"{100 * trial['exit_blend_m']:10.1f} {trial['T_s']:7.3f} {trial['E_cm']:13.3f} "
              f"{trial['score']:7.3f} {trial['endpoint_error_cm']:15.3f}   {trial['route_id']}")
    print(f"Selected {best['route_id']} with simulated T + E of {best['score']:.4f}.")
    if args.outdir is not None:
        args.outdir.mkdir(parents=True, exist_ok=True)
        (args.outdir / "circle_cruise_route_table.h").write_text(cpp_header(best_path, "lecture10::circleCruise"))
        (args.outdir / "preview_route_table.h").write_text(cpp_header(best_path, "lecture10::preview"))
        (args.outdir / "result.json").write_text(output + "\n")
        print(f"Wrote result.json, circle_cruise_route_table.h and preview_route_table.h to {args.outdir}")


if __name__ == "__main__":
    main()
