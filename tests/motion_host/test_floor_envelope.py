"""Exercise the camera/log workflow with the same maneuver generator as the Teensy."""
import csv
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from src.scripts.analysis.floor_envelope import compare, fit, inspect_trial, slip_screen, video_trace
from src.scripts.analysis.lqr_data import read_capture
from src.scripts.trajectory.route import make_path, measured_limits


class FloorTrial(unittest.TestCase):
    def test_video_score_keeps_floor_coordinates(self):
        with tempfile.TemporaryDirectory() as tmp:
            work = Path(tmp)
            manifest = work/"routes.csv"
            with manifest.open("w") as f:
                out = csv.writer(f)
                out.writerow(("log","video"))
                for repeat in range(3):
                    for version, duration in (("baseline",2.0),("candidate",1.5)):
                        log = work/f"{version}-{repeat}.log"
                        video = log.with_suffix(".csv")
                        rows = np.zeros((11,71))
                        rows[:,1] = [25, 22, 26, 26, 24, 24, 24, 24, 24, 24, 2]
                        rows[:,9] = 11.4 + repeat*.1
                        rows[:,16] = np.linspace(0,duration*1e6-1000,len(rows))
                        rows[2:4,29:31] = [[1, 6], [4, 2]]
                        rows[2:4,41:43] = [[4, 2], [1, 6]]
                        rows[4,63] = -np.pi - np.deg2rad(6)
                        rows[4:10,2] = [.5, .6, .6, .6, .6, .6]
                        rows[5,31] = -.02
                        rows[4:10,50] = [8, 8, 8, 1, 3, 8]
                        rows[:,56] = (1 << 9) | (1 << 10) | (1 << 11)
                        rows[6,56] = 0
                        rows[9,56] = 1 << 9
                        rows[0,56] += 32 + 64  # both wheels clip in one sample
                        with log.open("w") as stream:
                            stream.write(f"% Basebot log for test\n% log format 4\n% Trajectory Lecture 10 {version}: test\n"
                                         "% Sample time 1000 us, log divider 10, gear 9.6, wheel radius 0.0315 m, wheel base 0.14 m, PPR 48\n"
                                         "% Trajectory result completed exit straight\n"
                                         "% Entry, radius, gap, arc length (m) 1 .5 .3 2.8369\n"
                                         "% Exit length (m), exit heading (rad), arc cruise (m/s) 1.5 3.14159 .25\n"
                                         f"% Estimated route T(s) E(cm) T+E {duration} 7 {duration+7}\n")
                            np.savetxt(stream,rows)
                            stream.write(f"% sent {len(rows)} log lines\n")
                        t = np.linspace(0,duration,101)
                        np.savetxt(video,np.c_[t,t/duration,np.full_like(t,.02+repeat*.001),0*t],
                                   delimiter=",",comments="",header="t_s,x_m,y_m,heading_deg")
                        out.writerow((log.name,video.name))
            result = compare(manifest)
            self.assertAlmostEqual(result["baseline"]["median_score"],4.1)
            self.assertAlmostEqual(result["candidate"]["median_score"],3.6)
            metrics = result["baseline"]["runs"][0]["exit_turn"]
            self.assertEqual(metrics["wheel_rms_motor_rad_s_LR"], [3., 4.])
            self.assertAlmostEqual(metrics["heading_abs_error_deg"], 6., places=3)
            self.assertEqual(metrics["gyro_samples"], 2)
            self.assertEqual(metrics["gyro_std_rad_s"], 1.)
            self.assertEqual(metrics["wheel_clip_samples"], 1)
            with manifest.open() as f:
                log_names = [row["log"] for row in csv.DictReader(f)]
            manifest.write_text("log\n"+"\n".join(log_names)+"\n")
            estimates = compare(manifest)
            self.assertEqual(estimates["baseline"]["source"],"onboard odometry estimate")
            self.assertEqual(estimates["baseline"]["median_score"],9.)
            for name in log_names:
                log = work/name
                version = log.stem.split("-")[0]
                log.write_text(log.read_text().replace(f"% Trajectory Lecture 10 {version}:",
                               f"% Route outer controller lqr-{version}\n% Trajectory Lecture 10 smooth-test:"))
            grouped = compare(manifest, by_controller=True)
            self.assertEqual(grouped["lqr-candidate"]["median_score"], 8.5)
            self.assertAlmostEqual(grouped["lqr-baseline"]["runs"][0]["exit_yaw_rms_rad_s"], .02/np.sqrt(6))
            for name in log_names:
                log = work/name
                version = log.stem.split("-")[0]
                ms = 80 if version == "baseline" else 120
                log.write_text(log.read_text().replace(f"% Route outer controller lqr-{version}",
                               f"% Route outer controller lqr-shared\n% Steering preview (ms) {ms}"))
            compared = compare(manifest, by_controller=True)
            self.assertEqual(compared["lqr-shared-preview120"]["median_score"], 8.5)
            phases = compared["lqr-shared-preview80"]["runs"][0]["sampled_onboard_peak_cm_by_phase"]
            self.assertEqual(set(phases), {"25", "22", "26", "24", "2"})
            for name in log_names:
                log = work/name
                is_baseline = name.startswith("baseline")
                coeffs = "0.04005 -0.03995" if is_baseline else "0.04405 -0.04395"
                start = log.read_text().replace("(ms) 80", "(ms) 120")
                log.write_text(start.replace("% Steering preview",
                    f"% Wheel PI R b0,b1,b2,a1,a2,limit {coeffs} 0 -1 0 9\n% Steering preview"))
            wheels = compare(manifest, by_controller=True)
            self.assertEqual(wheels["lqr-shared-preview120-R0.04405,-0.04395"]["median_score"], 8.5)
            self.assertEqual(wheels["lqr-shared-preview120-R0.04405,-0.04395"]["runs"][0]["exit_turn"], metrics)
            for name in log_names:
                log = work/name
                if name.startswith("candidate"):
                    log.write_text(log.read_text().replace("% Steering preview",
                        "% Brake anticipation and exit preview (ms) 60 140\n% Steering preview"))
            self.assertIn("smooth-test-preview120-brake60-exit140", compare(manifest))
            log.write_text(log.read_text().replace("smooth-test", "smooth-other"))
            with self.assertRaisesRegex(ValueError, "one trajectory"):
                compare(manifest, by_controller=True)

    def test_floor_workflow(self):
        with tempfile.TemporaryDirectory() as tmp:
            work = Path(tmp)
            binary = work/"trial"
            subprocess.run(["c++","-std=c++17","-I",str(ROOT/"src/firmware"),
                            str(ROOT/"tests/motion_host/floor_trial_check.cpp"),"-o",str(binary)],check=True)
            records = []
            for j,radius in enumerate((0,.5,-.5,.21,-.21)):
                trace = np.loadtxt(subprocess.check_output([binary,str(radius)],text=True).splitlines())
                t,ph,x,y,h,d,v,w = trace.T
                rows = np.zeros((len(t),71))
                rows[:,1],rows[:,2],rows[:,16],rows[:,26],rows[:,27],rows[:,31] = ph,v,t*1e6,v,w,w
                rows[:,5:7] = np.rint(np.stack([d-.07*h,d+.07*h],axis=1)*9.6*48/(2*np.pi*.0315))
                rows[:,49] = np.gradient(v,t)
                rows[:,50] = w
                rows[:,56] = 7680  # fresh accel/gyro, calibrated and configured
                shape = "straight" if not radius else "arc" if abs(radius)==.5 else "blend"
                for i in range(3):
                    log,video = work/f"{j}-{i}.log", work/f"{j}-{i}.csv"
                    rows[:,9] = 11.4 + i*.01
                    with log.open("w") as f:
                        f.write(f"% Basebot log for test\n% log format 4\n% Route outer controller lqr-test\n% Floor envelope {shape}\n"
                                "% Sample time 1000 us, log divider 10, gear 9.6, wheel radius 0.0315 m, wheel base 0.14 m, PPR 48\n"
                                "% Floor forward bias and validation residual (m/s^2) 0.47 0\n"
                                f"% Profile speed (SI) .7 1 1 {radius} 3 4 .35\n% Trajectory result completed envelope\n")
                        np.savetxt(f,rows,fmt="%.6f")
                        f.write(f"% sent {len(t)} log lines\n")
                    np.savetxt(video,np.c_[t,x+i*.0001,y,np.rad2deg(h)],delimiter=",",comments="",
                               header="t_s,x_m,y_m,heading_deg")
                    records.append((log.name,video.name,"clean"))
            trial = inspect_trial(read_capture(log),video)
            self.assertLess(trial["encoder_ground_rms_mps"],.012)
            self.assertGreater(trial["ground_stop_m"],.18)
            manifest = work/"manifest.csv"
            def save(records):
                with manifest.open("w") as f:
                    out = csv.writer(f)
                    out.writerow(("log","video","outcome"))
                    out.writerows(records)
            save(records)
            limits,yaw,alpha = measured_limits(fit(manifest))
            self.assertAlmostEqual(limits.speed,.85*.7,places=2)
            path = make_path((.2,.2),np.pi,yaw,alpha,limits)
            s,h,k,q = path.knots.T.astype(float)
            a = np.diff(q)/(2*np.diff(s))
            self.assertLessEqual(max(a),limits.accel+.001)
            self.assertLessEqual(max(-a),limits.brake+.001)
            # Check the actual interpolated speed and curvature between exported knots.
            for fraction in np.linspace(0,1,11):
                curv = k[:-1]+fraction*np.diff(k)
                v2 = q[:-1]+fraction*np.diff(q)
                lat = abs(curv)*v2
                self.assertLessEqual(max(lat),limits.lateral+.001)
                self.assertLessEqual(max(abs(curv)*np.sqrt(v2)),yaw+.001)
                self.assertLessEqual(max(abs(curv*a+np.diff(k)/np.diff(s)*v2)),alpha+.002)
                for nx,ny in limits.combined:
                    self.assertLessEqual(max(nx*a+ny*lat),1.003)
            with manifest.open("w") as f:
                out = csv.writer(f)
                out.writerow(("log","outcome"))
                out.writerows((logname,outcome) for logname,_,outcome in records)
            sensor_fit = fit(manifest)
            self.assertEqual(sensor_fit["measurement_source"],"encoder/IMU estimate")
            self.assertAlmostEqual(measured_limits(sensor_fit)[0].speed,.85*.7,places=2)
            capture = read_capture(log)
            self.assertEqual(slip_screen(capture)["status"],"no sustained mismatch")
            capture.rows[:,50] += 1.
            self.assertEqual(slip_screen(capture)["status"],"suspect")
            self.assertNotIn("speed",inspect_trial(capture))
            capture.rows[:,56] = 0
            self.assertEqual(slip_screen(capture)["status"],"inconclusive")
            capture.header += "\n% Wheel/IMU screen windows, covered s, gaps, peak accel, peak yaw, first accel and yaw event s (SI) 35 3.4 0 0.31 0.5 -1 1.7"
            embedded = slip_screen(capture)
            self.assertEqual(embedded["source"],"firmware")
            self.assertEqual(embedded["first_yaw_event_s"],1.7)
            save(records + records[:1])
            with self.assertRaisesRegex(ValueError,"Duplicate"):
                fit(manifest)
            save([(*records[0][:2],"lift"),*records[1:]])
            with self.assertRaisesRegex(ValueError,"straight repeats"):
                fit(manifest)
            with self.assertRaisesRegex(ValueError,"continuous"):
                video_trace(video,100)


if __name__=="__main__":
    unittest.main()
