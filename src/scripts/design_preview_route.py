"""Generate the shared 80/120 ms steering-preview route and simulate both modes."""
import json
from pathlib import Path
import tempfile

from design_route_lqr import build_simulator
from optimize_course_trial import circle_profile
from optimize_smooth_route import ROOT, Limits, cpp_header, evaluate, exit_bearing, make_path, path_version, verify_profile


def main():
    limits = Limits(speed=1., arc=.45, accel=1.50, brake=1.25, lateral=1.)
    base = make_path((.12, .10), exit_bearing("parallel"), 2., 8., limits)
    path = circle_profile(base, .80, .50, .80)
    verify_profile(path, 2., 8.)
    model = json.loads((ROOT / "src/lqr_results/design.json").read_text())
    report = {"source": "closed-loop simulation", "path_version": path_version(path)}
    with tempfile.TemporaryDirectory() as work:
        binary = build_simulator(Path(work), (ROOT / "src/src/lqr_gains.h").read_text())
        for mode in ("preview80", "preview120"):
            result = evaluate(binary, model, path, mode)
            if not result["completed"] or result["wheel_clip_pct"] or result["min_blend_speed_mps"] <= 0:
                raise ValueError(f"{mode} failed the moving-turn simulation")
            report[mode] = result
    (ROOT / "src/src/preview_route_table.h").write_text(cpp_header(path, "lecture10::preview"))
    directory = ROOT / "src/lqr_results/preview"
    directory.mkdir(exist_ok=True)
    output = json.dumps(report, indent=2, allow_nan=False)
    (directory / "result.json").write_text(output + "\n")
    print(output)


if __name__ == "__main__":
    main()
