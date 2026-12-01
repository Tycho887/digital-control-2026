"""Analyze encoder/IMU floor trials and optional synchronized camera measurements."""
import argparse
import csv
import hashlib
import json
import re
from pathlib import Path

import numpy as np
from scipy.signal import savgol_filter
from scipy.spatial import ConvexHull

from .lqr_data import wheel_travel, estimated_course_score, header_numbers, marking_error_cm, read_capture


def video_trace(path, end):
    data = np.genfromtxt(path, delimiter=",", names=True, ndmin=1)
    t, x, y, heading = (data[key] for key in ("t_s", "x_m", "y_m", "heading_deg"))
    if (len(t) < 10 or not np.isfinite([t,x,y,heading]).all() or
            np.any(np.diff(t) <= 0) or np.max(np.diff(t)) > .055 or t[0] > .001 or t[-1] < end):
        raise ValueError(f"{path}: need continuous calibrated video from LED onset through finish")
    # Include the endpoints even if the operator exported extra frames before/after the cue.
    times = np.r_[0., t[(t > 0) & (t < end)], end]
    return times, *[np.interp(times,t,a) for a in (x,y,np.unwrap(np.deg2rad(heading)))]


def wheel_heading(c, travel):
    base = float(re.search(r"wheel base ([\d.]+) m",c.header)[1])
    return (travel[:,1]-travel[:,0])/base


def slip_screen(c):
    """Use the full-rate firmware summary, or estimate disagreement from a buffered route."""
    if c.identification:
        raise ValueError("Slip screening requires a format-4 route or floor trial")
    prefix = "% Wheel/IMU screen windows"
    if prefix in c.header:
        windows,covered,gaps,peak_a,peak_w,first_a,first_w = header_numbers(c,prefix)
        source = "firmware"
    else:
        source = "sampled replay"
        travel = wheel_travel(c)
        distance = travel.mean(axis=1)
        angle = wheel_heading(c,travel)
        t = c.t
        imu = c.rows[:,[49,50]]
        flags = c.rows[:,56].astype(int)
        gyro_ready = (1 << 10) | (1 << 11)
        valid = ((flags & (gyro_ready | (1 << 13))) == gyro_ready) & np.isfinite(imu).all(axis=1)
        # Freshness bits indicate a new IMU reading on the captured tick. A
        # cached reading can span one missed tick; reject extended dropouts.
        for bit in (512,4096):
            fresh_t = np.maximum.accumulate(np.where((flags & bit)!=0,t,-np.inf))
            valid &= t-fresh_t <= 2.1*c.dt
        valid[1:] &= np.diff(t) < 1.6*c.dt
        start = None
        previous = None
        streak = np.zeros(2,dtype=int)
        first = np.full(2,-1.)
        peak = np.zeros(2)
        windows = gaps = 0
        covered = 0.
        for i in range(len(t)):
            if not valid[i]:
                gaps += int(start is not None)
                start = previous = None
                streak[:] = 0
                continue
            if start is None:
                start = i
            span = t[i]-t[start]
            if span < .1:
                continue
            speed = (distance[i]-distance[start])/span
            accel,gyro = np.trapezoid(imu[start:i+1],t[start:i+1],axis=0)/span
            mid = .5*(t[i]+t[start])
            accel_error = 0.
            if previous is not None:
                v0,a0,t0 = previous
                accel_error = (speed-v0)/(mid-t0) - .5*(accel+a0)
                covered += span
            residual = np.abs([accel_error,(angle[i]-angle[start])/span-gyro])
            peak = np.maximum(peak,residual)
            streak = np.where(residual > [.60,.25], streak+1, 0)
            first[(first<0) & (streak>=2)] = t[i]
            previous = (speed,accel,mid)
            start = i
            windows += 1
        first_a,first_w = first
        peak_a,peak_w = peak
    bias = header_numbers(c,"% Floor forward bias") if "% Floor forward bias" in c.header else []
    valid_bias = len(bias)==2 and np.isfinite(bias).all() and abs(bias[1]) <= .15
    # The MPU accelerometer in this firmware uses the +/-4 g range.
    accel_ok = np.all(np.abs(c.rows[:,60:63]) < 3.96)
    qualified = (valid_bias and accel_ok and windows>=3 and gaps==0 and covered >= c.t[-1]-.32
                 and "% WARNING" not in c.header and (source=="firmware" or c.dt<=.03))
    if not qualified:
        status = "inconclusive"
    elif max(first_a,first_w)>=0:
        status = "suspect"
    else:
        status = "no sustained mismatch"
    return dict(source=source,status=status,window_count=int(windows),covered_s=covered,gaps=int(gaps),
                peak_accel_residual_mps2=peak_a,peak_yaw_residual_rad_s=peak_w,
                first_accel_event_s=first_a if first_a>=0 else None,
                first_yaw_event_s=first_w if first_w>=0 else None)


def inspect_trial(c, video=None):
    shape = re.search(r"^% Floor envelope (straight|arc|blend)$", c.header, re.M)
    if not shape:
        raise ValueError(f"{c.label}: expected floor envelope capture; use 'screen' for a route")
    params = header_numbers(c, "% Profile speed")
    result = dict(log=c.label,shape=shape[1],profile=params,
                  stop_reason=next(s[20:] for s in c.header.splitlines() if s.startswith("% Trajectory result ")),
                  peak_wheel_volts=np.max(abs(c.rows[:,24:26])),clip_pct=c.quality()["wheel_clip_pct"])
    if video is None:
        result.update(source="encoder/IMU estimate",screen=slip_screen(c))
        if result["stop_reason"] != "completed envelope" or result["screen"]["status"] != "no sustained mismatch":
            return result
    clock = np.arange(0,c.t[-1],.02)
    if len(clock)<13:
        raise ValueError(f"{c.label}: insufficient maneuver data")
    def derivative(z, order=1):
        return savgol_filter(z,11,2,deriv=order,delta=.02)
    travel = wheel_travel(c)
    wheel_s = np.interp(clock,c.t,travel.mean(axis=1))
    wheel_v = derivative(wheel_s)
    phase = c.phase[np.maximum(0,np.searchsorted(c.t,clock,side="right")-1)]
    stop = np.flatnonzero(phase == 32)
    if video is None:
        if len(stop):
            result["encoder_stop_m"] = wheel_s[-1]-wheel_s[stop[0]]
        v = wheel_v
        along,w = [savgol_filter(np.interp(clock,c.t,c.rows[:,j]),11,2) for j in (49,50)]
        lateral = abs(v*w)
    else:
        t,x,y,h = video_trace(video,c.t[-1])
        x,y,h = (np.interp(clock,t,z) for z in (x,y,h))
        dx,dy = derivative(x),derivative(y)
        v = dx*np.cos(h) + dy*np.sin(h)
        w = derivative(h)
        along = derivative(v)
        lateral = abs(-derivative(x,2)*np.sin(h) + derivative(y,2)*np.cos(h))
        wheel_yaw = derivative(np.interp(clock,c.t,wheel_heading(c,travel)))
        result.update(source="video",encoder_ground_rms_mps=np.mean((wheel_v-v)**2)**.5,
                      wheel_video_yaw_rms_rad_s=np.mean((wheel_yaw-w)**2)**.5,
                      lateral_velocity_rms_mps=np.mean((-dx*np.sin(h)+dy*np.cos(h))**2)**.5)
        if len(stop):
            result["ground_stop_m"] = np.sum(np.hypot(np.diff(x[stop[0]:]),np.diff(y[stop[0]:])))
    if result["stop_reason"] != "completed envelope":
        return result
    if abs(c.dt-.01) > .001 or np.max(np.diff(c.t)) > .016 or "% WARNING" in c.header:
        raise ValueError(f"{c.label}: incomplete 100 Hz capture")
    accel, cruise, brake = (phase == j for j in (30,31,32))
    if min(map(np.count_nonzero, (accel,cruise,brake))) < 3:
        raise ValueError(f"{c.label}: insufficient ramp, cruise or brake samples")
    # Cap observed percentiles by the applied demand; tracking overshoot is not capacity.
    speed, amax, bmax, radius, alpha = params[:5]
    result.update(speed=min(speed,np.median(v[cruise])),
                  accel=min(amax,np.percentile(along[accel],75)),
                  brake=min(bmax,np.percentile(-along[brake],75)))
    if radius:
        moving = accel | cruise | brake
        yawref = np.interp(clock,c.t,c.rows[:,31])
        turning = moving & (yawref/radius > 0)
        slew = moving & (abs(derivative(yawref)) > .05)
        if not turning.any() or not slew.any():
            raise ValueError(f"{c.label}: missing steering excitation")
        result.update(yaw=min(speed/abs(radius), np.percentile(w[turning]*np.sign(radius),90)),
                      yaw_accel=min(alpha,np.percentile(abs(derivative(w)[slew]),75)),
                      lateral=min(speed**2/abs(radius),np.percentile(lateral[turning],90)))
        for key, mask, sign in (("drive_pair",accel,1),("brake_pair",brake,-1)):
            # Select simultaneous longitudinal/lateral demand within the same 100 ms window.
            # Bound each component from below over that window to reject single-frame peaks.
            pairs = [(min(sign*along[i:i+5]), min(lateral[i:i+5]))
                     for i in np.flatnonzero(mask & turning) if i+5 <= len(clock) and
                     np.all((mask & turning)[i:i+5])]
            pairs = [(min(a,amax if sign == 1 else bmax),min(b,result["lateral"]))
                     for a,b in pairs if a > 0 and b > 0]
            result[key] = max(pairs, key=lambda pair: pair[0]*pair[1],default=(0.,0.))
    return result


def fit(manifest):
    groups, failed, seen, videos = {}, [], set(), set()
    gain_version = None
    source = None
    with manifest.open() as f:
        for row in csv.DictReader(f):
            c = read_capture(manifest.parent/row["log"])
            controller = re.search(r"^% Route outer controller (lqr-\w+)$", c.header, re.M)
            if not controller or gain_version not in (None,controller[1]):
                raise ValueError("Use a single logged LQR gain version for an envelope fit")
            gain_version = controller[1]
            video = manifest.parent/row["video"] if row.get("video","").strip() else None
            digest = hashlib.sha256(c.rows.tobytes()).digest()
            if digest in seen:
                raise ValueError("Duplicate capture in repeat set")
            seen.add(digest)
            if video:
                vid = hashlib.sha256(video.read_bytes()).digest()
                if vid in videos:
                    raise ValueError("Duplicate video in repeat set")
                videos.add(vid)
            r = inspect_trial(c,video)
            if source not in (None,r["source"]):
                raise ValueError("Use one measurement source per envelope fit")
            source = r["source"]
            outcome = row["outcome"].strip()
            if outcome not in ("clean","slip","lift","tracking","clearance","aborted"):
                raise ValueError(f"Unknown observed outcome {outcome}")
            key = (r["shape"], *r["profile"][:5])
            if outcome=="clean" and video is None and r["screen"]["status"]!="no sustained mismatch":
                outcome = r["screen"]["status"]
            if outcome == "clean" and r["stop_reason"] == "completed envelope":
                groups.setdefault(key,[]).append(r)
            else:
                failed.append(dict(shape=r["shape"],profile=r["profile"],outcome=outcome,
                                   log=c.label,stop_reason=r["stop_reason"]))
    verified = []
    for key,runs in groups.items():
        # Superseding a failed level needs a new session after investigating it.
        shape,v,a,b,radius,alpha = key
        if len(runs) < 3 or any(row["shape"] == shape and row["profile"][3] == radius and
                np.all(np.array([v,a,b,alpha]) >= np.array(row["profile"])[[0,1,2,4]])
                for row in failed):
            continue
        metrics = ["speed","accel","brake"] + (["yaw","yaw_accel","lateral","drive_pair","brake_pair"] if radius else [])
        verified.append(dict(shape=shape,radius=radius,level=list(key[1:]),logs=[r["log"] for r in runs],
                             **{m:np.min([r[m] for r in runs],axis=0).tolist() for m in metrics}))
    straights = [r for r in verified if r["shape"]=="straight"]
    if not straights:
        raise ValueError("Need three clean straight repeats at the same level")
    limits = {key:max(r[key] for r in straights) for key in ("speed","accel","brake")}
    sides = []
    planes = []
    for sign in (-1,1):
        turns = [r for r in verified if r["radius"]*sign > 0]
        arcs = [r for r in turns if r["shape"]=="arc" and np.isclose(abs(r["radius"]),.50)]
        blends = [r for r in turns if r["shape"]=="blend" and abs(r["radius"])<.50]
        if not arcs or not blends:
            raise ValueError("Need three clean repeats per direction of the 0.50 m arc and a tighter moving turn")
        side = {key:max(r[key] for r in turns) for key in ("lateral","yaw","yaw_accel")}
        side["arc"] = max(r["speed"] for r in arcs)
        sides.append(side)
        for key,axis,direction in (("drive_pair","accel",1),("brake_pair","brake",-1)):
            pairs = [r[key] for r in turns if min(r[key]) > 0]
            if not pairs:
                raise ValueError(f"Missing combined {axis} and lateral measurements in direction {sign}")
            points = [(0,0),(limits[axis],0),(0,side["lateral"])]
            for a,lat in pairs:
                points.append((min(a,limits[axis]),min(lat,side["lateral"])))
            for nx,ny,offset in ConvexHull(points).equations:
                if nx>1e-7 and ny>1e-7:
                    planes.append([direction*nx/-offset,ny/-offset])
    limits.update({k:min(side[k] for side in sides) for k in sides[0]})
    if not all(np.isfinite(v) and v>0 for v in limits.values()):
        raise ValueError("Measured operating limits must be finite and positive")
    return dict(measurement_source=source,gain_version=gain_version,limits=limits, combined=planes, verified=verified, failed=failed)


def physical_score(c, video):
    score = estimated_course_score(c)
    if score is None:
        raise ValueError(f"{c.label}: physical score requires a completed route")
    _,x,y,_ = video_trace(video,score[0])
    e = marking_error_cm(c,x,y)
    return dict(log=c.label,time_s=score[0],video_peak_cm=e,physical_score=score[0]+e,onboard_score=score[2])


def route_score(c, video=None):
    if video:
        result = dict(source="video", **physical_score(c,video))
    else:
        score = estimated_course_score(c)
        if score is None:
            raise ValueError(f"{c.label}: score requires a completed route")
        result = dict(log=c.label,source="onboard odometry estimate",time_s=score[0],
                      estimated_peak_cm=score[1],estimated_score=score[2],screen=slip_screen(c))
    if 26 in c.phase and 24 in c.phase:
        result["exit_turn"] = exit_turn_metrics(c)
    return result


def exit_turn_metrics(c):
    turn = c.phase == 26
    wheel_error = c.rows[turn, 29:31] - c.rows[turn, 41:43]  # motor shaft rad/s
    wheel_rms = np.sqrt(np.mean(wheel_error**2, axis=0))
    first_exit = np.flatnonzero(c.phase == 24)[0]
    bearing = header_numbers(c, "% Exit length")[1]
    heading_error = c.rows[first_exit, 63] - bearing  # both relative to the start
    wrapped_error = (heading_error + np.pi) % (2 * np.pi) - np.pi
    flags = c.rows[:, 56].astype(int)
    gyro_ready = (1 << 9) | (1 << 10) | (1 << 11)  # fresh, offset done, config valid
    fast_exit = (c.phase == 24) & (c.rows[:, 2] > 0.5) & (abs(c.rows[:, 31]) < 0.02)
    gyro = c.rows[fast_exit & ((flags & gyro_ready) == gyro_ready), 50]
    return dict(
        wheel_rms_motor_rad_s_LR=[value if np.isfinite(value) else None for value in wheel_rms],
        heading_abs_error_deg=abs(np.rad2deg(wrapped_error)) if np.isfinite(wrapped_error) else None,
        gyro_std_rad_s=np.std(gyro) if gyro.size >= 2 and np.isfinite(gyro).all() else None,
        gyro_samples=int(gyro.size),
        wheel_clip_samples=int(c.saturation.any(axis=1).sum()),
    )


def controller_metrics(c):
    angle = c.rows[0,34] - c.rows[0,63]
    x, y = c.rows[:,10:12].T
    x, y = np.cos(angle)*x + np.sin(angle)*y, np.cos(angle)*y - np.sin(angle)*x
    entry, _, gap, _ = header_numbers(c, "% Entry, radius")
    length, bearing, _ = header_numbers(c, "% Exit length")
    along = (x[-1]-entry)*np.cos(bearing) + (y[-1]-gap)*np.sin(bearing)
    first_turn, exit_leg = c.phase == 25, c.phase == 24
    if not first_turn.any() or not exit_leg.any():
        raise ValueError(f"{c.label}: controller trial requires a moving entry turn and exit straight")
    yaw_error = c.y[exit_leg,1] - c.rows[exit_leg,31]
    return dict(entry_turn_sampled_peak_cm=marking_error_cm(c, x[first_turn], y[first_turn]),
                finish_along_error_cm=100*(along-length),
                exit_yaw_rms_rad_s=np.sqrt(np.mean(yaw_error**2)),
                wheel_clip_pct=c.quality()["wheel_clip_pct"])


def compare(manifest, by_controller=False):
    runs, seen, videos = {}, set(), set()
    course = source = route = None
    with manifest.open() as f:
        for row in csv.DictReader(f):
            c = read_capture(manifest.parent/row["log"])
            video = manifest.parent/row["video"] if row.get("video","").strip() else None
            digest = hashlib.sha256(c.rows.tobytes()).digest()
            if digest in seen:
                raise ValueError("Duplicate route capture")
            seen.add(digest)
            if video:
                vid = hashlib.sha256(video.read_bytes()).digest()
                if vid in videos:
                    raise ValueError("Duplicate video in route comparison")
                videos.add(vid)
            marking = header_numbers(c,"% Entry, radius") + header_numbers(c,"% Exit length")[:2]
            if course is not None and not np.allclose(marking,course):
                raise ValueError("Each route must use the same physical marking")
            course = marking
            profile = re.search(r"^% Trajectory Lecture 10 ([^:]+):", c.header,re.M)
            if not profile:
                raise ValueError("Expected a versioned route header")
            result = route_score(c,video)
            if source not in (None,result["source"]):
                raise ValueError("Compare scores from the same measurement source")
            source = result["source"]
            group = profile[1]
            if by_controller:
                if route is not None and group != route:
                    raise ValueError("Use one trajectory ID when comparing controllers")
                route = group
                controller = re.search(r"^% Route outer controller (lqr-\w+)$", c.header, re.M)
                if not controller:
                    raise ValueError(f"{c.label}: expected a versioned LQR controller")
                group = controller[1]
                result.update(route=route, **controller_metrics(c))
            preview = re.search(r"^% Steering preview \(ms\) (\d+)", c.header, re.M)
            if preview and int(preview[1]):
                group += f"-preview{preview[1]}"
                result["preview_ms"] = int(preview[1])
                angle = c.rows[0,34] - c.rows[0,63]
                x, y = c.rows[:,10:12].T
                x, y = np.cos(angle)*x + np.sin(angle)*y, np.cos(angle)*y - np.sin(angle)*x
                result["sampled_onboard_peak_cm_by_phase"] = {
                    str(phase): marking_error_cm(c, x[c.phase == phase], y[c.phase == phase])
                    for phase in (20,25,22,26,24,2) if np.any(c.phase == phase)}
            trim = re.search(r"^% Local circle yaw trim \(%\) (\d+)", c.header, re.M)
            if trim and int(trim[1]):
                group += f"-circleTrim{trim[1]}"
                result["circle_trim_pct"] = int(trim[1])
            timing = re.search(r"^% Brake anticipation and exit preview \(ms\) (\d+) (\d+)", c.header, re.M)
            if timing and (int(timing[1]) or int(timing[2]) != result.get("preview_ms", 0)):
                group += f"-brake{timing[1]}-exit{timing[2]}"
            if by_controller:
                # Format-4 run headers snapshot both active CCDEs, including RAM gain trials.
                for side in ("L", "R"):
                    coeffs = re.search(rf"^% Wheel PI {side} .*?,limit ([^\r\n]+)", c.header, re.M)
                    if coeffs:
                        b0, b1, *_ = map(float, coeffs[1].split())
                        group += f"-{side}{b0:.5f},{b1:.5f}"
                scale = re.search(r"gear ([\d.]+), wheel radius ([\d.]+)", c.header)
                if scale:
                    ratio = float(scale[2])/float(scale[1])
                    errors = ratio*(c.rows[:,29:31] - c.rows[:,41:43])
                    for name, mask in (("launch", (c.phase == 20) & (np.gradient(c.rows[:,2], c.t) > .1)),
                                       ("brake", (c.phase == 24) & (np.gradient(c.rows[:,2], c.t) < -.1))):
                        if mask.any():
                            result[name+"_wheel_rms_mps_LR"] = np.sqrt(np.mean(errors[mask]**2, axis=0)).tolist()
                hold = np.flatnonzero(c.phase == 2)
                if len(hold):
                    result["hold_entry_mps"] = c.y[hold[0],0]
            runs.setdefault(group,[]).append(result)
    if len(runs)<2 or min(map(len,runs.values())) < 3:
        kind = "controller" if by_controller else "route"
        raise ValueError(f"Compare at least two {kind} versions with three completed trials per version")
    score_key,error_key = ("physical_score","video_peak_cm") if source=="video" else ("estimated_score","estimated_peak_cm")
    return {name:dict(source=source,runs=group,median_T_s=np.median([r["time_s"] for r in group]),
                      median_E_cm=np.median([r[error_key] for r in group]),
                      median_score=np.median([r[score_key] for r in group]),
                      score_range=np.ptp([r[score_key] for r in group]))
            for name,group in runs.items()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command",required=True)
    sub.add_parser("screen").add_argument("log")
    for name in ("trial","score"):
        cmd = sub.add_parser(name)
        cmd.add_argument("log")
        cmd.add_argument("video",type=Path,nargs="?")
    cmd = sub.add_parser("fit")
    cmd.add_argument("manifest",type=Path)
    cmd.add_argument("--out",type=Path,required=True)
    cmd = sub.add_parser("compare")
    cmd.add_argument("manifest",type=Path)
    cmd.add_argument("--by-controller",action="store_true",help="compare gain versions on one moving-turn trajectory")
    args = parser.parse_args()
    if args.command=="fit":
        result = fit(args.manifest)
        args.out.write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
    elif args.command=="compare":
        result = compare(args.manifest, args.by_controller)
    else:
        c = read_capture(args.log)
        if args.command=="screen":
            result = slip_screen(c)
        elif args.command=="trial":
            result = inspect_trial(c,args.video)
        else:
            result = route_score(c,args.video)
    print(json.dumps(result,indent=2,allow_nan=False))


if __name__ == "__main__":
    main()
