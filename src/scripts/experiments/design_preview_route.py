"""Generate the shared 80/120 ms steering-preview route and simulate both modes."""
import json
from pathlib import Path
import tempfile

from ..trajectory.simulation import build_simulator, evaluate
from ..trajectory.course import course_path
from ..trajectory.route import ROOT, cpp_header, path_version


def main():
    path = course_path()
    model = json.loads((ROOT / "src/lqr_results/design.json").read_text())
    report = {"source": "closed-loop simulation", "path_version": path_version(path)}
    with tempfile.TemporaryDirectory() as work:
        binary = build_simulator(Path(work), (ROOT / "src/firmware/lqr_gains.h").read_text())
        for mode in ("preview80", "preview120"):
            result = evaluate(binary, model, path, mode)
            if not result["completed"] or result["wheel_clip_pct"] or result["min_blend_speed_mps"] <= 0:
                raise ValueError(f"{mode} failed the moving-turn simulation")
            report[mode] = result
    (ROOT / "src/firmware/preview_route_table.h").write_text(cpp_header(path, "lecture10::preview"))
    directory = ROOT / "src/lqr_results/preview"
    directory.mkdir(exist_ok=True)
    output = json.dumps(report, indent=2, allow_nan=False)
    (directory / "result.json").write_text(output + "\n")
    print(output)


if __name__ == "__main__":
    main()
