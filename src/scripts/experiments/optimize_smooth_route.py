"""Historical coarse-to-fine search for the smooth and measured-envelope trials."""
import argparse
from dataclasses import replace
import json
from pathlib import Path
import tempfile

import numpy as np

from ..trajectory.route import (ANGLE, ROOT, Limits, cpp_header, exit_bearing, make_path,
                                measured_limits, path_version, verify_profile)
from ..trajectory.simulation import build_simulator, evaluate
from ..trajectory.plot import plot_result
from ..trajectory.design_route_lqr import header as gain_header


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exit", choices=["right-angle","parallel"], default="parallel")
    parser.add_argument("--design", type=Path, default=ROOT/"src/lqr_results/design.json")
    parser.add_argument("--max-yaw-rate", type=float, default=.85, help="rad/s")
    parser.add_argument("--yaw-accel", type=float, default=2.5, help="rad/s²")
    parser.add_argument("--outdir", type=Path, required=True)
    parser.add_argument("--header", type=Path, help="output header (default: outdir/smooth_route_table.h)")
    parser.add_argument("--envelope", type=Path, help="measured JSON from floor_envelope.py fit; export score and time trials")
    args = parser.parse_args()
    if not all(np.isfinite(v) and v>0 for v in (args.max_yaw_rate,args.yaw_accel)):
        parser.error("rate and acceleration limits must be finite and positive")
    limits = Limits()
    if args.envelope:
        measurements = json.loads(args.envelope.read_text())
        limits, args.max_yaw_rate, args.yaw_accel = measured_limits(measurements)
        if args.header and args.header.name == "smooth_route_table.h":
            parser.error("use floor_route_table.h for the two measured trials")
    model = json.loads(args.design.read_text())
    bearing = exit_bearing(args.exit)
    args.outdir.mkdir(parents=True,exist_ok=True)
    best = None
    fastest = None
    tried = {}
    with tempfile.TemporaryDirectory() as tmp:
        gains = gain_header(np.array(model["K"]), np.array(model["feedforward"]))
        version = gains.split('version[] = "')[1].split('"')[0]
        if args.envelope and measurements["gain_version"] != version:
            raise ValueError(f"Floor trials and simulated controller must both use {version}")
        binary = build_simulator(Path(tmp), gains)
        def search(entry_values, exit_values):
            nonlocal best, fastest
            for a in entry_values:
                for b in exit_values:
                    trims = (round(float(a),4),round(float(b),4))
                    if min(trims)<.025 or max(trims)>.35:
                        continue
                    for scale in ((.70,.85,1.) if args.envelope else (1.,)):
                        key = (*trims,scale)
                        if key in tried:
                            continue
                        trial = replace(limits,speed=scale*limits.speed,arc=scale*limits.arc)
                        path = make_path(trims,bearing,args.max_yaw_rate,args.yaw_accel,trial)
                        result = evaluate(binary,model,path,"smooth")
                        tried[key] = result
                        if result["completed"]:
                            if best is None or result["score"]<best[0]:
                                best = result["score"], trims, path
                            if fastest is None or result["T_s"]<fastest[0]:
                                fastest = result["T_s"], trims, path
        coarse = [.03,.06,.10,.16,.24,.34]
        search(coarse,coarse)
        if best is None:
            raise SystemExit("No candidate reached the finish before the route deadline")
        for delta in (.025,.008):
            centers = [best[1], fastest[1]] if args.envelope else [best[1]]
            offsets = np.arange(-2,3)*delta
            for a,b in centers:
                search(a+offsets,b+offsets)
        _,trims,path = best
        traces, results = {}, {}
        for mode in ("pivot","smooth"):
            trace = Path(tmp)/(mode+".txt")
            results[mode] = evaluate(binary,model,path,mode,trace)
            traces[mode] = np.loadtxt(trace)
        if args.envelope:
            results["fastest"] = evaluate(binary,model,fastest[2],"smooth")
            results["smooth"]["reference_peaks"] = verify_profile(path,args.max_yaw_rate,args.yaw_accel)
            results["fastest"]["reference_peaks"] = verify_profile(fastest[2],args.max_yaw_rate,args.yaw_accel)
            results["fastest"].update(trims=fastest[1], straight_cap=fastest[2].limits.speed,
                                      arc_cap=fastest[2].limits.arc)
        plot_result(args.outdir,path,[(traces["pivot"],"LQR with pivots","#a86020"),
                                     (traces["smooth"],"LQR with moving turns","#186e80")])
    if args.envelope:
        header = cpp_header(path,"lecture10::floorScore") + cpp_header(fastest[2],"lecture10::floorFast")
        filename = "floor_route_table.h"
    else:
        header = cpp_header(path)
        filename = "smooth_route_table.h"
    (args.header or args.outdir/filename).write_text(header)
    info = dict(gain_version=version,
                path_version=path_version(path),
                exit_geometry=args.exit, exit_heading_deg=float(np.rad2deg(bearing)),
                exit_turn_deg=float(np.rad2deg(np.pi+ANGLE-bearing)), entry_trim_m=trims[0], exit_trim_m=trims[1],
                max_yaw_rad_s=args.max_yaw_rate, max_yaw_accel_rad_s2=args.yaw_accel,
                entry_exit_speed_limit=path.limits.speed, arc_speed_limit=path.limits.arc,
                candidates=len(tried), completed_candidates=sum(r["completed"] for r in tried.values()),
                knots=len(path.knots), table_bytes=path.knots.nbytes, **results)
    if args.envelope:
        info["measured_envelope"] = str(args.envelope)
        info["measured_limit_fraction"] = .85
        info["measurement_source"] = measurements.get("measurement_source","unspecified")
    (args.outdir/"result.json").write_text(json.dumps(info,indent=2,allow_nan=False)+"\n")
    print(json.dumps(info,indent=2))


if __name__ == "__main__":
    main()
