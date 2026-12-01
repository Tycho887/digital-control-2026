"""Sweep stopping anticipation and exit steering with the measured v9 wheel PI baseline."""
from dataclasses import replace
import json
from pathlib import Path
import tempfile

import numpy as np

from design_route_lqr import build_simulator
from optimize_course_trial import circle_profile
from optimize_smooth_route import ROOT, Limits, cpp_header, evaluate, exit_bearing, make_path, path_version, verify_profile


def route(trim):
    limits = Limits(speed=1., arc=.45, accel=1.50, brake=1.25, lateral=1.)
    base = make_path((.12, trim), exit_bearing("parallel"), 2., 8., limits)
    return circle_profile(base, .80, .50, .80)


def faster_straights(path):
    # Entry launch uses the time ramp. Replace only the exit straight's spatial ramp.
    accel = 1.75
    s, heading, curvature, q = path.knots.T.astype(float)
    start, end = float(path.joins[-1]), s[-1]
    q0 = np.interp(start, s, q)
    vmax2 = path.limits.speed**2
    stations = [start, start+(vmax2-q0)/(2*accel), end-vmax2/(2*path.limits.brake), end]
    if min(np.diff(stations)) <= 0:
        raise ValueError("Exit straight has insufficient cruise distance")
    straight = np.column_stack((stations, [path.bearing]*4, np.zeros(4), [q0,vmax2,vmax2,0]))
    return replace(path, knots=np.vstack((path.knots[s < start], straight)).astype(np.float32),
                   limits=replace(path.limits, accel=accel))


def main():
    model = json.loads((ROOT/"src/lqr_results/design.json").read_text())
    paths = {trim: route(trim) for trim in (.075, .10, .125)}
    with tempfile.TemporaryDirectory() as tmp:
        binary = build_simulator(Path(tmp), (ROOT/"src/src/lqr_gains.h").read_text())

        def trial(path, brake, preview, trim):
            verify_profile(path, 2., 8.)
            result = evaluate(binary, model, path, "tuned", guidance=(brake, preview))
            return dict(brake_ms=brake, exit_preview_ms=preview, trim_m=trim, path=path_version(path), **result)

        def usable(r):
            return r["completed"] and not r["wheel_clip_pct"] and r["min_blend_speed_mps"] > 0

        brakes = [trial(paths[.10], ms, 120, .10) for ms in (0,20,40,60)]
        # A simulated endpoint alone misses the v9 floor overshoot. Enter hold
        # at the firmware's settled-speed threshold while finishing within 1 cm.
        best_stop = min((r for r in brakes if usable(r) and abs(r["finish_along_cm"]) < 1
                         and abs(r["hold_entry_mps"]) <= .02
                         and r["exit_turn_peak_cm"] <= brakes[0]["exit_turn_peak_cm"]+.001),
                        key=lambda r: r["score"])
        ms = best_stop["brake_ms"]
        turns = [trial(path, ms, horizon, trim) for trim,path in paths.items() for horizon in (80,100,120,140)]
        best = min((r for r in turns if usable(r)), key=lambda r: r["score"])
        selected = paths[best["trim_m"]]
        fast = faster_straights(selected)
        accel = trial(fast, ms, best["exit_preview_ms"], best["trim_m"])
        if not usable(accel):
            raise ValueError("Higher-acceleration trial failed simulation")

    if best["trim_m"] == .10:
        header = '#pragma once\n#include "preview_route_table.h"\nnamespace lecture10 { namespace exitTrial = preview; }\n'
    else:
        header = cpp_header(selected, "lecture10::exitTrial")
    header += cpp_header(fast, "lecture10::accelTrial")
    header += f"namespace lecture10 {{ constexpr unsigned stopTrialMs = {ms}, exitTrialMs = {best['exit_preview_ms']}; }}\n"
    (ROOT/"src/src/stop_trial_table.h").write_text(header)
    directory = ROOT/"src/lqr_results/stop_trial"
    directory.mkdir(exist_ok=True)
    report = dict(source="closed-loop simulation, baseline wheel PI", brakes=brakes, turns=turns,
                  selected_stop=best_stop, selected_exit=best, acceleration=accel)
    (directory/"result.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    for r in [*brakes,best,accel]:
        print(r["brake_ms"],r["exit_preview_ms"],r["trim_m"],r["T_s"],r["E_cm"],r["finish_along_cm"],r["hold_entry_mps"],r["score"])


if __name__ == "__main__":
    main()
