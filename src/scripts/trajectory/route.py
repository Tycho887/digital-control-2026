"""Geometry and feasible reference speeds for the Lecture 10 marking.

Distances are metres along the path. Each exported knot holds distance, heading
(rad), curvature (1/m), and squared speed (m²/s²), in firmware column order.
"""
from dataclasses import dataclass, replace
import hashlib
from pathlib import Path

import numpy as np
from scipy.interpolate import BPoly
from scipy.optimize import linprog
from scipy.sparse import coo_matrix

ROOT = Path(__file__).resolve().parents[3]
ENTRY, RADIUS, GAP, EXIT = 1., .50, .30, 1.50
ANGLE = np.arccos(GAP/(2*RADIUS))
ARC = RADIUS*(np.pi + 2*ANGLE)
ACCEL = .40     # m/s², firmware route braking acceleration
STRAIGHT_SPEED, ARC_SPEED = .30, .25


@dataclass(frozen=True)
class Limits:
    speed: float = STRAIGHT_SPEED
    arc: float = ARC_SPEED
    accel: float = ACCEL
    brake: float = ACCEL
    lateral: float = np.inf
    combined: tuple = ()  # halfplanes nx*a_long + ny*|a_lateral| <= 1


def measured_limits(data):
    fields = ("speed","arc","accel","brake","lateral","yaw","yaw_accel")
    measured = {k: .85*float(data["limits"][k]) for k in fields}
    if not all(np.isfinite(v) and v > 0 for v in measured.values()):
        raise ValueError("invalid measured floor limits")
    planes = tuple(tuple(float(v)/.85 for v in pair) for pair in data["combined"])
    # A measured rectangular hull already has both axis bounds in the scalar limits.
    if any(len(p) != 2 or not np.isfinite(p).all() or p[1] <= 0 for p in planes):
        raise ValueError("invalid combined acceleration halfplane")
    yaw, alpha = measured.pop("yaw"), measured.pop("yaw_accel")
    return Limits(**measured,combined=planes), yaw, alpha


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
    limits: Limits = Limits()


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
    """Sample distance, heading and curvature through all five course segments.

    Each blend trims the same distance off the two markings that meet there.
    The tape circle and the marked finish stay fixed when a blend changes.
    """
    def constant(length, heading, curvature):
        distance = np.linspace(0, length, int(np.ceil(length / .015)) + 1)
        return np.column_stack((distance, heading + curvature * distance,
                                np.full_like(distance, curvature)))

    entry = constant(ENTRY - entry_trim, 0, 0)
    arc_heading = -ANGLE + entry_trim / RADIUS
    arc_end = ARC - exit_trim
    entry_blend = blend([ENTRY - entry_trim, 0], 0, 0, circle(entry_trim),
                        arc_heading, 1 / RADIUS, entry_trim)
    arc = constant(ARC - entry_trim - exit_trim, arc_heading, 1 / RADIUS)
    exit_start = np.array([ENTRY, GAP]) + exit_trim * tangent(bearing)
    exit_blend = blend(circle(arc_end), -ANGLE + arc_end / RADIUS, 1 / RADIUS,
                       exit_start, bearing, 0, exit_trim)
    straight = constant(EXIT - exit_trim, bearing, 0)

    parts = [entry, entry_blend, arc, exit_blend, straight]
    ends = np.cumsum([part[-1, 0] for part in parts])
    for i in range(1, len(parts)):
        parts[i][:, 0] += ends[i - 1]
        parts[i] = parts[i][1:]  # The preceding segment already contains the join.
    return np.vstack(parts), ends[:-1]


def speed_limits(points, joins, max_yaw, yaw_accel, limits=Limits()):
    """Find a feasible speed profile by maximizing distance-weighted squared speed.

    The unknown at each knot is q = speed². For two neighbouring knots,
    a = (q_right - q_left) / (2 * ds). This makes forward acceleration,
    braking and yaw acceleration linear constraints on the two unknowns.
    Closed-loop tracking error enters later when the simulator ranks routes.
    """
    distance, _, curvature = points.T
    ds = np.diff(distance)
    interval = np.arange(len(ds))
    curvature_slope = np.diff(curvature) / ds
    left, right = curvature[:-1], curvature[1:]
    peak_curvature = np.maximum(abs(left), abs(right))

    rows, columns, values, bounds = [], [], [], []

    def constrain(left_weight, right_weight, limit):
        # Add one inequality per interval: w_left*q_left + w_right*q_right <= limit.
        row = len(bounds) * len(ds) + interval
        rows.extend([row, row])
        columns.extend([interval, interval + 1])
        values.extend([left_weight, right_weight])
        bounds.append(np.full_like(ds, limit))

    constrain(-.5 / ds, .5 / ds, limits.accel)
    constrain(.5 / ds, -.5 / ds, limits.brake)

    # Yaw acceleration = curvature * a + curvature_slope * q.
    # Check both ends of each interval and both turn directions.
    yaw_at_left = (curvature_slope - left / (2 * ds), left / (2 * ds))
    yaw_at_right = (-right / (2 * ds), curvature_slope + right / (2 * ds))
    for left_weight, right_weight in (yaw_at_left, yaw_at_right):
        for sign in (-1, 1):
            constrain(sign * left_weight, sign * right_weight, yaw_accel)

    for nx, ny in limits.combined:
        # Each measured half-plane bounds longitudinal and lateral acceleration together.
        constrain(-nx * .5 / ds + ny * peak_curvature, nx * .5 / ds, 1.)
        constrain(-nx * .5 / ds, nx * .5 / ds + ny * peak_curvature, 1.)

    constraints = coo_matrix((np.concatenate(values), (np.concatenate(rows), np.concatenate(columns))),
                             shape=(len(bounds) * len(ds), len(distance))).tocsr()

    # Use the greater adjoining curvature at each knot for yaw and lateral limits.
    knot_curvature = np.maximum(1e-9, np.maximum(np.r_[0, peak_curvature], np.r_[peak_curvature, 0]))
    arc_start, arc_end = joins[1:3]
    on_arc = (distance >= arc_start) & (distance <= arc_end)
    max_speed = np.where(on_arc, limits.arc, limits.speed)
    max_speed[(distance == arc_start) | (distance == arc_end)] = min(limits.arc, limits.speed)
    max_speed = np.minimum(max_speed, np.minimum(max_yaw / knot_curvature,
                                                  np.sqrt(limits.lateral / knot_curvature)))
    max_speed[-1] = 0.  # Stop at the marked finish.
    weight = np.r_[ds, 0] + np.r_[0, ds]
    solution = linprog(-weight, A_ub=constraints, b_ub=np.concatenate(bounds),
                       bounds=list(zip(np.zeros_like(distance), max_speed**2)), method="highs")
    if not solution.success:
        raise ValueError(solution.message)
    return np.maximum(0, solution.x)


def make_path(trims, bearing, max_yaw, yaw_accel, limits=Limits()):
    points, joins = geometry(*trims, bearing)
    q = speed_limits(points, joins, max_yaw, yaw_accel, limits)
    # Remove redundant interior points on affine straight/arc sections. All
    # transitions and both end knots survive. The board only interpolates.
    slopes = np.diff(np.column_stack((points[:,1:], q)), axis=0)/np.diff(points[:,0,None],axis=0)
    keep = np.r_[True, np.any(abs(np.diff(slopes,axis=0))>1e-7,axis=1), True]
    table = np.column_stack((points, q))[keep].astype(np.float32)
    return PathData(table, joins.astype(np.float32), float(np.float32(bearing)), limits)


def verify_profile(path, max_yaw, yaw_accel):
    """Check the exported float table, including extrema between adjacent knots."""
    s, _, k, q = path.knots.T.astype(float)
    ds, dk, dq = np.diff(s), np.diff(k), np.diff(q)
    if np.any(ds <= 0) or np.any(q[:-1] <= 0) or q[-1] != 0:
        raise ValueError("invalid distance or stop speed in exported table")
    a = dq/(2*ds)
    # Compression can remove a join. q is affine between knots, so checking
    # each cruise interval's endpoints and enclosed knots captures its maximum.
    arc_start, arc_end = path.joins[1:3]
    def speed_peak(lo, hi):
        squared = np.r_[np.interp([lo,hi],s,q), q[(s>lo) & (s<hi)]]
        return np.sqrt(max(squared))
    peaks = dict(speed=max(speed_peak(s[0],arc_start), speed_peak(arc_end,s[-1])),
                 arc=speed_peak(arc_start,arc_end), accel=max(a), brake=max(-a),
                 lateral=0., yaw=0., yaw_accel=0., combined=0.)
    # Extrema of k*q and k²*q, with k and q both affine in interval fraction.
    def fraction(numerator, denominator):
        return np.clip(np.divide(numerator, denominator, out=np.zeros_like(ds),
                                 where=denominator!=0),0,1)
    fractions = [0,1,fraction(-dk*q[:-1]-dq*k[:-1],2*dk*dq),
                 fraction(-2*dk*q[:-1]-dq*k[:-1],3*dk*dq)]
    for u in fractions:
        curvature, squared = k[:-1]+u*dk, q[:-1]+u*dq
        lat = abs(curvature)*squared
        peaks["lateral"] = max(peaks["lateral"],max(lat))
        peaks["yaw"] = max(peaks["yaw"],max(abs(curvature)*np.sqrt(squared)))
        peaks["yaw_accel"] = max(peaks["yaw_accel"],max(abs(curvature*a+dk/ds*squared)))
        for nx,ny in path.limits.combined:
            peaks["combined"] = max(peaks["combined"],max(nx*a+ny*lat))
    bounds = dict(speed=path.limits.speed,arc=path.limits.arc,
                  accel=path.limits.accel,brake=path.limits.brake,lateral=path.limits.lateral,
                  yaw=max_yaw,yaw_accel=yaw_accel,combined=1.)
    for key,bound in bounds.items():
        if peaks[key] > bound*1.001+.001:
            raise ValueError(f"exported table exceeds {key} bound: {peaks[key]} > {bound}")
    return peaks


def path_version(path):
    dynamics = (path.limits.accel,path.limits.brake,path.limits.arc)
    identity = [*path.knots.flat,*path.joins,path.bearing]
    if dynamics != (ACCEL,ACCEL,ARC_SPEED):
        identity.extend(dynamics)
    digest = hashlib.sha256(np.asarray(identity,"<f4").tobytes()).hexdigest()[:10]
    return f"smooth-{digest}"


def cpp_header(path, namespace="lecture10"):
    def literal(x):
        return f"{x:.9e}f"
    rows = ",\n".join("    {"+", ".join(map(literal,row))+"}" for row in path.knots)
    joins = ", ".join(map(literal,path.joins))
    dynamics = (path.limits.accel,path.limits.brake,path.limits.arc)
    return f"""// Generated trajectory table. Distances in m, headings in rad.
#pragma once
#include "smooth_trajectory.h"
namespace {namespace} {{
constexpr char smoothVersion[] = "{path_version(path)}";
constexpr PathKnot smoothKnots[] = {{
{rows}
}};
constexpr SmoothPath optimizedPath = {{smoothKnots, sizeof(smoothKnots)/sizeof(smoothKnots[0]),
    {{{joins}}}, {literal(path.bearing)}, {", ".join(map(literal,dynamics))}}};
}}
"""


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
