"""Optimize the two moving corners against simulated T (s) + peak marking error (cm)."""
import argparse
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.interpolate import BPoly
from scipy.optimize import linprog
from scipy.sparse import coo_matrix

ROOT = Path(__file__).resolve().parents[2]
ENTRY, RADIUS, GAP, EXIT = 1., .50, .30, 1.50
ANGLE = np.arccos(GAP/(2*RADIUS))
ARC = RADIUS*(np.pi + 2*ANGLE)
ACCEL = .40     # m/s², firmware route braking acceleration
STRAIGHT_SPEED, ARC_SPEED = .30, .25


def exit_bearing(exit_geometry):
    return np.pi if exit_geometry == "parallel" else np.pi+ANGLE-np.pi/2


def tangent(angle):
    return np.stack((np.cos(angle), np.sin(angle)), axis=-1)


def normal(angle):
    return np.stack((-np.sin(angle), np.cos(angle)), axis=-1)


def circle(distance):
    angle = -ANGLE + distance/RADIUS
    return np.array([ENTRY, 0.]) + RADIUS*(normal(-ANGLE)-normal(angle))


@dataclass
class PathData:
    knots: np.ndarray  # s, unwrapped heading, curvature, squared speed limit
    joins: np.ndarray
    bearing: float


def blend(p0, h0, k0, p1, h1, k1, trim):
    # Quintic Hermite curve. At each end match position, tangent and curvature.
    derivative = 2*trim
    ends = [[p, derivative*tangent(h), derivative**2*k*normal(h)]
            for p,h,k in [(p0,h0,k0), (p1,h1,k1)]]
    curve = BPoly.from_derivatives([0., 1.], ends)
    u = np.linspace(0, 1, 321)
    pos, dp, ddp = (curve(u, nu=n) for n in range(3))
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(pos, axis=0), axis=1))]
    heading = np.unwrap(np.arctan2(dp[:,1], dp[:,0]))
    heading += h0 - heading[0]
    curvature = (dp[:,0]*ddp[:,1]-dp[:,1]*ddp[:,0]) / np.linalg.norm(dp, axis=1)**3
    station = np.linspace(0, s[-1], max(49, int(np.ceil(s[-1]/.008))+1))
    return np.column_stack((station, np.interp(station,s,heading), np.interp(station,s,curvature)))


def geometry(entry_trim, exit_trim, bearing):
    # Each trim is a distance along each side of the original corner. The long CCW
    # arc and the finite marked exit are fixed independently of the smoothed path.
    def constant(length, h, curvature):
        s = np.linspace(0, length, int(np.ceil(length/.015))+1)
        return np.column_stack((s, h+curvature*s, np.full_like(s, curvature)))
    parts = [constant(ENTRY-entry_trim, 0, 0),
             blend([ENTRY-entry_trim, 0], 0, 0, circle(entry_trim),
                   -ANGLE+entry_trim/RADIUS, 1/RADIUS, entry_trim),
             constant(ARC-entry_trim-exit_trim, -ANGLE+entry_trim/RADIUS, 1/RADIUS),
             blend(circle(ARC-exit_trim), -ANGLE+(ARC-exit_trim)/RADIUS, 1/RADIUS,
                   np.array([ENTRY,GAP])+exit_trim*tangent(bearing), bearing, 0, exit_trim),
             constant(EXIT-exit_trim, bearing, 0)]
    joins = np.cumsum([part[-1,0] for part in parts])
    for i in range(1,len(parts)):
        parts[i][:,0] += joins[i-1]
        parts[i] = parts[i][1:]
    return np.vstack(parts), joins[:-1]


def speed_limits(points, joins, max_yaw, yaw_accel):
    # q = v². On a knot interval acceleration = q'/2 and yaw acceleration
    # = curvature*q'/2 + curvature'*q. Both endpoint inequalities are linear in q.
    s, _, k = points.T
    ds = np.diff(s)
    i = np.arange(len(ds))
    dk = np.diff(k)/ds
    slopes = [(-.5/ds, .5/ds),
              (dk-k[:-1]/(2*ds), k[:-1]/(2*ds)),
              (-k[1:]/(2*ds), dk+k[1:]/(2*ds))]
    row, col, val, rhs = [], [], [], []
    for (left,right), limit in zip(slopes, (ACCEL, yaw_accel, yaw_accel)):
        for sign in (-1, 1):
            offset = len(rhs)*len(ds)
            row.extend([offset+i, offset+i])
            col.extend([i, i+1])
            val.extend([sign*left, sign*right])
            rhs.append(np.full_like(ds, limit))
    A = coo_matrix((np.concatenate(val), (np.concatenate(row), np.concatenate(col))),
                   shape=(len(rhs)*len(ds),len(s))).tocsr()
    # Bound yaw over the entire interpolated interval, including a speed extremum
    # between knots. Use the tested straight and arc cruise speeds for both routes.
    kmax = np.maximum(abs(k[:-1]), abs(k[1:]))
    vmax = np.where((s>=joins[1]) & (s<=joins[2]), ARC_SPEED, STRAIGHT_SPEED)
    vmax = np.minimum(vmax, max_yaw/np.maximum(1e-9,np.maximum(np.r_[0,kmax], np.r_[kmax,0])))
    vmax[-1] = 0.
    weight = np.r_[ds,0] + np.r_[0,ds]
    sol = linprog(-weight, A_ub=A, b_ub=np.concatenate(rhs),
                  bounds=list(zip(np.zeros_like(s), vmax**2)), method="highs")
    if not sol.success:
        raise ValueError(sol.message)
    return np.maximum(0, sol.x)


def make_path(trims, bearing, max_yaw, yaw_accel):
    points, joins = geometry(*trims, bearing)
    q = speed_limits(points, joins, max_yaw, yaw_accel)
    # Remove redundant interior points on affine straight/arc sections. All
    # transitions and both end knots survive. The board only interpolates.
    slopes = np.diff(np.column_stack((points[:,1:], q)), axis=0)/np.diff(points[:,0,None],axis=0)
    keep = np.r_[True, np.any(abs(np.diff(slopes,axis=0))>1e-7,axis=1), True]
    table = np.column_stack((points, q))[keep].astype(np.float32)
    return PathData(table, joins.astype(np.float32), float(np.float32(bearing)))


def evaluate(binary, model, path, mode, trace=None):
    args = [*model["tau_s"], *model["delay_ticks"], *np.ravel(model["dc"]), mode]
    if trace is not None:
        args.append(trace)
    fields = [f"{v:.10g}" for v in np.r_[np.ravel(model["K"]), np.ravel(model["feedforward"])]]
    fields.extend([f"{path.bearing:.10g}", str(len(path.knots))])
    fields.extend(f"{v:.10g}" for v in np.r_[path.joins, path.knots.ravel()])
    return json.loads(subprocess.check_output([binary, *map(str,args)], text=True, input=" ".join(fields)))


def cpp_header(path):
    def literal(x):
        return f"{x:.9e}f"
    rows = ",\n".join("    {"+", ".join(map(literal,row))+"}" for row in path.knots)
    joins = ", ".join(map(literal,path.joins))
    digest = hashlib.sha256(np.asarray([*path.knots.flat, *path.joins, path.bearing],"<f4").tobytes()).hexdigest()[:10]
    return f"""// Generated by optimize_smooth_route.py. Distances in m, headings in rad.
#pragma once
#include "smooth_trajectory.h"
namespace lecture10 {{
constexpr char smoothVersion[] = "smooth-{digest}";
constexpr PathKnot smoothKnots[] = {{
{rows}
}};
constexpr SmoothPath optimizedPath = {{smoothKnots, sizeof(smoothKnots)/sizeof(smoothKnots[0]),
    {{{joins}}}, {literal(path.bearing)}}};
}}
"""


def plot_result(directory, path, pivot, smooth):
    fig, (ax,vx) = plt.subplots(2,1,figsize=(9,7),layout="constrained")
    arc = circle(np.linspace(0,ARC,350))
    end = np.array([ENTRY,GAP])+EXIT*tangent(path.bearing)
    marked = np.vstack(([0,0],arc,end))
    ax.plot(*marked.T, color="0.45", ls="--", label="Marked centerline")
    for trace,label,color in [(pivot,"LQR with pivots","#a86020"),(smooth,"LQR with moving turns","#186e80")]:
        ax.plot(trace[:,1],trace[:,2],color=color,lw=1.4,label=label)
        vx.plot(trace[:,0],trace[:,3],color=color,lw=1.5,label=label)
    ax.set(aspect="equal", xlabel="Forward from start (m)", ylabel="Left (m)",title="Simulated Lecture 10 route")
    vx.set(xlabel="Time from start (s)",ylabel="Speed (m/s)")
    for panel in (ax,vx):
        panel.legend(fontsize=8)
        panel.grid(alpha=.2)
    fig.savefig(directory/"comparison.png",dpi=160)
    plt.close(fig)


def main():
    from design_route_lqr import build_simulator, header as gain_header

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exit", choices=["right-angle","parallel"], default="parallel")
    parser.add_argument("--design", type=Path, default=ROOT/"src/lqr_results/design.json")
    parser.add_argument("--max-yaw-rate", type=float, default=.85, help="rad/s")
    parser.add_argument("--yaw-accel", type=float, default=2.5, help="rad/s²")
    parser.add_argument("--outdir", type=Path, required=True)
    parser.add_argument("--header", type=Path, help="output header (default: outdir/smooth_route_table.h)")
    args = parser.parse_args()
    if not all(np.isfinite(v) and v>0 for v in (args.max_yaw_rate,args.yaw_accel)):
        parser.error("rate and acceleration limits must be finite and positive")
    model = json.loads(args.design.read_text())
    bearing = exit_bearing(args.exit)
    args.outdir.mkdir(parents=True,exist_ok=True)
    best = None
    tried = {}
    with tempfile.TemporaryDirectory() as tmp:
        gains = gain_header(np.array(model["K"]), np.array(model["feedforward"]))
        binary = build_simulator(Path(tmp), gains)
        def search(entry_values, exit_values):
            nonlocal best
            for a in entry_values:
                for b in exit_values:
                    trims = (round(float(a),4),round(float(b),4))
                    if trims in tried or min(trims)<.025 or max(trims)>.35:
                        continue
                    path = make_path(trims,bearing,args.max_yaw_rate,args.yaw_accel)
                    result = evaluate(binary,model,path,"smooth")
                    tried[trims] = result
                    if result["completed"] and (best is None or result["score"]<best[0]):
                        best = result["score"], trims, path
        coarse = [.03,.06,.10,.16,.24,.34]
        search(coarse,coarse)
        if best is None:
            raise SystemExit("No candidate reached the finish before the route deadline")
        for delta in (.025,.008):
            a,b = best[1]
            offsets = np.arange(-2,3)*delta
            search(a+offsets,b+offsets)
        _,trims,path = best
        traces, results = {}, {}
        for mode in ("pivot","smooth"):
            trace = Path(tmp)/(mode+".txt")
            results[mode] = evaluate(binary,model,path,mode,trace)
            traces[mode] = np.loadtxt(trace)
        plot_result(args.outdir,path,traces["pivot"],traces["smooth"])
    header = cpp_header(path)
    (args.header or args.outdir/"smooth_route_table.h").write_text(header)
    info = dict(gain_version=gains.split('version[] = "')[1].split('"')[0],
                path_version=header.split('smoothVersion[] = "')[1].split('"')[0],
                exit_geometry=args.exit, exit_heading_deg=float(np.rad2deg(bearing)),
                exit_turn_deg=float(np.rad2deg(np.pi+ANGLE-bearing)), entry_trim_m=trims[0], exit_trim_m=trims[1],
                max_yaw_rad_s=args.max_yaw_rate, max_yaw_accel_rad_s2=args.yaw_accel,
                entry_exit_speed_limit=STRAIGHT_SPEED, arc_speed_limit=ARC_SPEED,
                candidates=len(tried), completed_candidates=sum(r["completed"] for r in tried.values()),
                knots=len(path.knots), table_bytes=path.knots.nbytes, **results)
    (args.outdir/"result.json").write_text(json.dumps(info,indent=2,allow_nan=False)+"\n")
    print(json.dumps(info,indent=2))


if __name__ == "__main__":
    main()
