# Lecture 10 LQR trials

The route score is **T + E**. T is elapsed wall time in seconds from the start of the full route through the final 0.6 s stop capture. E is the maximum distance in centimeters from the midpoint of the robot's axle to the nearest point on the marked course. The course consists of two finite straights and the long circular arc. One centimeter of peak error costs one second. Partial routes and aborts have no score.

The Teensy evaluates E every control tick from odometry rotated into the starting frame. The completed log header gives T, E and their sum. For older captures the analyzer estimates them from the last logged timestamp and the sampled poses, so the elapsed time can be short by one log period and peak error can be missed between rows. For the physical score, measure peak centerline deviation independently over the full route, for example from an overhead video calibrated against the floor markings.

Run the [current v11 baseline and exit-blend search](../../src/README.md#three-experiment-commands) first to reproduce the deployed route. The sections below document the identification and earlier experiments.

## First floor session

1. Upload the firmware with PlatformIO **Upload and Monitor**. Wait for logging and gyro readiness. Put the robot on the test surface with clearance for about 1.7 m of commanded forward travel and both turn directions.
2. Send `cal lqrid`, then press start. The robot runs 12 steps of 1.5 s each, with straight commands up to 0.30 m/s, isolated turns at ±0.85 rad/s, combined commands at 0.25 m/s and ±0.50 rad/s, and zero-command braking. Only the 1 kHz wheel PIs drive the motors. `cal stop` ends an identification capture early. Wait for the `% sent ... cal lines` footer. Repeat to obtain an independent identification capture.
3. Analyze each run with the command below. The 100 Hz capture includes actual timestamps, body commands, fused rates, gyro, wheel setpoints, encoder counts, wheel voltages and saturation flags. Inspect timing, input independence, wheel clipping, speed during pivots and yaw during straights.
4. For the original pivot-course controller comparison, align the axle midpoint and heading to the same start mark each time. With the robot idle, select `cal controller pid` or `cal controller lqr`, then press start. Alternate repeats with the same battery conditions and ramped profile. Record each physical E and whether the robot stopped at the marked endpoint. Compare T, E and the combined score across completed runs.

In the serial monitor, `cal status` reports the selected route controller and gain version. After `cal lqrid`, look for `calMode=lqrid calArmed=1` before pressing start.

Commands below run from the repository root. A monitor file can contain several buffered runs. Append `#1`, `#2`, etc. to select one, or omit the suffix for the last. The analyzer labels calibration retransmissions as separate blocks. The fitter checks for duplicate samples across the training and validation sets.

```sh
uv run --isolated --locked --python 3.12 python -m src.scripts.analysis.lqr_data \
  'src/logs/session.log#1' 'src/logs/session.log#2' --outdir /tmp/lqr-captures

uv run --isolated --locked --python 3.12 python -m src.scripts.trajectory.design_route_lqr \
  --train 'src/logs/session.log#1' --validate 'src/logs/session.log#2' \
  --outdir /tmp/lqr-trial
```

For a full-route run, add `--floor-error-cm 3.2` to a single-log analyzer invocation, substituting the measured E. It prints the physical score alongside the odometry score. New trial designs write a gain header to the output directory. To build a chosen design into the robot, pass `--header src/firmware/lqr_gains.h` when generating it and rebuild with `pio run -d src`.

## Moving-turn trajectory

Select `cal route balanced` while idle to run the balanced course. To verify the selection before driving, send `cal status` and look for `routeController=lqr-fbbf7fd75a routeShape=smooth-1ae7fee7a5`. In the completed log, phase 25 is the moving entry turn and phase 26 is the moving exit turn. Select `cal route smooth` for the slower moving-turn baseline described below, or `cal route pivot` for its matched pivot comparison. The original pivot-course runs are available with `cal controller pid` and `cal controller lqr`.

The supplied table commands a **parallel return at 180° from entry**. With a 0.50 m circle radius and a 0.30 m gap this takes a 72.54° clockwise turn from the exit tangent. For a floor marking with a 90° clockwise turn from the tangent, pass `--exit right-angle` to both design scripts and rebuild. That marking places the final straight at 162.54°. The smooth trial and its matched pivot trial score against the selected marking.

The Python optimizer replaces each corner with a quintic curve that matches the adjacent marking's position, tangent and curvature at each end. It varies how much length to trim at the two corners. For each geometry it solves a linear program for squared speed along the path, bounding forward acceleration, yaw rate and yaw acceleration. It ranks candidates by closed-loop **T + E** using the fitted plant, the firmware LQR and the wheel-voltage limits. E is measured against the original marked straights and circle. The search covers a family of corner shapes and gives a model-based candidate for floor testing.

```sh
uv run --isolated --locked --python 3.12 python -B -m src.scripts.experiments.optimize_smooth_route \
  --exit parallel --outdir src/lqr_results/smooth --header src/firmware/smooth_route_table.h
pio run -d src
```

The search evaluated 84 candidates at straight and arc cruise speeds of 0.30 and 0.25 m/s, with yaw-rate and yaw-acceleration limits of 0.85 rad/s and 2.5 rad/s². The selected curve starts its entry turn 23.2 cm before the junction and its exit turn 19.9 cm before the end of the marked arc. The Teensy interpolates 111 fixed knots by mean encoder travel to obtain speed, yaw-rate and heading references. At the finish it commands zero speed, holds the final heading, and checks measured speed and yaw rate after the stop-capture interval. The route deadline is 35 s.

| Simulated parallel return with retuned LQR | T (s) | Peak E (cm) | T + E |
| --- | ---: | ---: | ---: |
| Matched pivot LQR | 27.25 | 0.95 | 28.19 |
| Moving-turn LQR | 21.30 | 3.00 | 24.30 |

Minimum simulated speed across the moving turns was 0.153 m/s. For floor comparisons, use the same physical marking and overhead measurement for both trials. The log analyzer reports the odometry score and minimum observed speed in phases 25 and 26. [Course and speed comparison](../../src/lqr_results/smooth/comparison.png) · [Optimization result](../../src/lqr_results/smooth/result.json)

## Faster moving-turn trials

The November 25 12:24:01 floor run completed the baseline in 21.504 s, with 4.38 cm peak estimated error and an onboard score of 25.88. Its highest sampled wheel request was 2.27 V and the encoder/IMU screen found no sustained disagreement in 21.32 s of coverage. This run establishes performance at the baseline speeds. Grip, wheel lift and stopping distance at the higher demands still need floor measurements.

| Closed-loop simulation | Straight / arc cap (m/s) | Accel / brake cap (m/s²) | T (s) | Peak E (cm) | T + E | Minimum turn speed (m/s) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Baseline | 0.30 / 0.25 | 0.40 / 0.40 | 21.30 | 3.00 | 24.30 | 0.153 |
| Baseline with stronger ramps | 0.30 / 0.25 | 1.25 / 1.25 | 20.87 | 3.00 | 23.88 | 0.153 |
| Previous balanced | 0.85 / 0.45 | 1.50 / 1.25 | 11.22 | 4.92 | 16.13 | 0.165 |
| Balanced with late-circle acceleration | 0.85 / 0.55 | 1.50 / 1.25 | 10.70 | 4.92 | 15.62 | 0.165 |
| Sprint | 0.85 / 0.60 | 1.50 / 1.25 | 9.89 | 8.50 | 18.39 | 0.165 |

The optimizer varied the straight and arc speeds independently, the launch and braking ramps, the steering limits and both corner trims. Of 2,718 completed simulations with a single arc speed cap, 1,277 maintained the baseline's minimum simulated turn speed. The previous balanced profile had the lowest T + E in that set. Sprint had the lowest T + E among those finishing within 10 s. Both use the parallel return, initial rest and final stop capture. The selected reference caps for yaw rate, yaw acceleration and lateral acceleration were 2.0 rad/s, 8.0 rad/s² and 1.0 m/s². [Course and speed comparison](../../src/lqr_results/aggressive/comparison.png) · [Limits, endpoint errors and simulation results](../../src/lqr_results/aggressive/result.json)

The 12:38:15 floor run of the previous balanced profile scored 11.311 s + 3.520 cm peak onboard error = 14.831. During the 5.529 s circular arc, median estimated speed was 0.445 m/s at a 0.450 m/s reference, and the peak wheel command was 2.68 V. The new balanced profile holds 0.45 m/s for the first 1.00 m after phase 22 begins. It then accelerates at 0.50 m/s² to 0.55 m/s and brakes at 0.50 m/s² to reach 0.45 m/s at 0.10 m before the exit blend. Each ramp spans 0.10 m. In the next log, compare the phase 22 speed reference and estimate, elapsed time and onboard score with the 12:38:15 run. [Previous balanced floor run](../../src/logs/device-monitor-261125-123815.log)

The simulated peak wheel requests were 7.66 V for balanced and 7.76 V for sprint, both below the 9 V limit. The same model predicts 4.33 V for the baseline where the log shows 2.27 V. Use the floor voltage, speed and slip diagnostics to evaluate each trial. The model was fitted at low speed and assumes rolling contact.

The firmware includes both tables. To regenerate them and build from the repository root, run

```sh
uv run --isolated --locked --python 3.12 python -B -m src.scripts.experiments.optimize_aggressive_route \
  --outdir src/lqr_results/aggressive --header src/firmware/aggressive_route_table.h
pio run -d src
```

1. Upload the build and check `cal status` for `firmware=floor-route-v11`. Use the floor envelope trials below to work up to the proposed speeds and check braking distance and turning grip on the course surface.
2. Select the balanced course while idle with `cal route balanced`. Check `routeShape=smooth-1ae7fee7a5`, `routeController=lqr-fbbf7fd75a` and `stationary floor bias ready=1`, then press start. A second press or `cal stop` ends the run.
3. Compare the finished run with `cal route smooth` from the same start mark. Score the onboard estimate and review encoder/IMU disagreements with `python -m src.scripts.analysis.floor_envelope score <log>`. For a 10 s trial, select `cal route sprint` and check `routeShape=smooth-83f4fb5247`.

### Balanced heading-weight trial

Firmware `floor-route-v8` offers two controllers on route `smooth-1ae7fee7a5`. Select one while idle, then check `cal status` before pressing Start.

| Selection | Heading weight | Controller ID | Simulated time (s) | Peak E (cm) | T + E |
| --- | ---: | --- | ---: | ---: | ---: |
| `cal route balanced` | 200 | `lqr-fbbf7fd75a` | 10.698 | 4.918 | 15.616 |
| `cal route balanced280` | 280 | `lqr-f3a3c797cf` | 10.698 | 4.448 | 15.146 |

Both use the 100 Hz LQR, speed and yaw weights of 100 and 12, command-change penalty of 64, and 9 V wheel limits. The trial's simulated peak wheel request is 7.89 V. The normalized gain over 10–50 Hz is 0.928 and the worst closed-loop pole magnitude over 0–40 ms of extra delay is 0.961.

Alternate the two selections for three runs each from the same start mark. Measure the signed distance from the axle midpoint to the marked finish after each stop (positive past the finish). Enter one log path per row in a CSV with header `log`, relative to the CSV directory. For multiple runs in one capture file use `file.log#1`, `file.log#2`, etc.

```sh
uv run --isolated --locked --python 3.12 python -m src.scripts.analysis.floor_envelope compare --by-controller trials.csv
```

The report groups full-rate onboard scores by controller ID and includes each run's sampled entry-turn peak error, signed along-track finish error, exit yaw-rate RMS error and wheel clipping. Compare median T + E and inspect the phase 24 yaw-rate trace for sustained oscillation. Adopt 280 if the median improves without renewed sustained exit oscillation or wheel clipping. If stopping dominates the remaining error, compare the ruler measurements with onboard finish errors and the speed at entry to phase 2 before changing braking.

## November 25 oscillation and exit alignment

The 11:33:45 capture ran the first moving-turn LQR (`lqr-d06ea0dc8f`, `smooth-e7b9a90283`). From 17.955 to 20.634 s on the exit straight, the references were constant at 0.30 m/s and 0 rad/s. Fused speed ranged from 0.247 to 0.347 m/s and yaw rate from −1.27 to +1.31 rad/s. The wheel loops received yaw commands from −9.49 to +9.44 rad/s during that interval. The gyro and wheel feedback also contain the oscillation. Only one of 1,174 logged rows showed a wheel at its voltage limit. The 19 ms sampling interval limits frequency identification above 26.3 Hz. [Measured tracking and exit-straight detail](../../src/lqr_results/device-monitor-261125-113345_lqr.png)

| Steady exit straight, excluding 1 s at either end | Speed RMS error (m/s) | Yaw-rate RMS error (rad/s) |
| --- | ---: | ---: |
| 11:30:03 PID, pivot route | 0.0070 | 0.046 |
| 11:33:45 LQR, moving-turn route | 0.0273 | 0.758 |

Odometry displacement through the middle of each straight gives 162.89° between travel directions. The first route commanded 162.54° and finished with a heading estimate of 162.57°. Its onboard score was 22.30 s + 4.00 cm = 26.30 on that marking. The new default uses the parallel marking to address the reported angle. An overhead measurement of both straight directions can reveal any remaining heading bias or wheel slip.

After selecting the baseline with `cal route smooth`, `cal status` should report `lqr-fbbf7fd75a` and `smooth-19f2eb310c`. Run the analyzer on the next capture for the same steady-exit metrics and the angle between straight legs.

```sh
uv run --isolated --locked --python 3.12 python -m src.scripts.analysis.lqr_data \
  src/logs/device-monitor-261125-113345.log --outdir src/lqr_results
```

## Model and gain selection

The fitter identifies the plant seen by the outer controller, from applied body-rate commands to fused speed and yaw rate. It fits whole-run responses with one time constant and a possible input delay per output. Inputs are held between logged timestamps. With two or more training runs it keeps a cross term only when that output's leave-one-run-out RMS improves by at least 5%. With one training run it fits diagonal channels. A separate capture evaluates the final prediction. The route captures were collected under PID feedback and sampled at 19 ms. The independent wheel-PI steps are the next check on the time constants and coupling.

| Output | Preliminary transfer function | Held-out RMS |
| --- | --- | --- |
| Speed | 1.015 / (0.0733 s + 1) | 0.0155 m/s |
| Yaw rate | 0.860 / (0.606 s + 1) | 0.122 rad/s |

Here `s` is the Laplace variable. Both fitted delays were zero on the 10 ms search grid. The delay resolution and logged bandwidth limit this estimate.

The design discretizes the identified plant with a zero-order hold, integrates yaw into heading, and solves the discrete Riccati equation offline. The embedded state contains speed, yaw rate, heading and the previous speed and yaw commands. The controller applies equilibrium feedforward and feedback on speed, yaw-rate and wrapped heading errors. The precomputed gains run at 100 Hz and the wheel PIs enforce their 9 V limits at 1 kHz.

The retune adds a quadratic cost on the change in command between 10 ms samples, with weight `S = 64 R`. At constant reference this adds as much cost as command effort at about 2 Hz. The design screens candidate gains on a 0.5 Hz grid from 10 to 50 Hz around and above the logged 14 Hz peak. It requires a normalized rate-to-command gain at most one on that grid and stable model poles with 0, 10, 20, 30 and 40 ms of extra transport delay. It ranks passing designs by simulated T + E on a moving-turn route with 0.20 m trimmed at each corner. The path optimizer then refines those trims using the selected gains.

The selected diagonal Q weights are 100, 12 and 200 for speed, yaw rate and heading. At 14.4 Hz a sinusoidal speed disturbance produces 0.17 times its amplitude in speed-command correction, down from 1.74. For a yaw-rate disturbance with the corresponding integrated heading, the gain falls from 7.49 to 0.61. These are controller sensitivities. The floor response also depends on the wheel loops, estimator and surface. The first-order plant omits the oscillation seen on hardware and the simulator integrates motion without slip.

To reproduce the checked-in design and calculate its state matrices, gains, candidate scores and validation plot, run the following commands. The three identification and validation captures are tracked in `src/logs/`. [Design results](../../src/lqr_results/design.json) · [Held-out prediction](../../src/lqr_results/validation.png) · [Ramped-route tracking](../../src/lqr_results/device-monitor-261125-105408_lqr.png)

```sh
uv run --isolated --locked --python 3.12 python -m src.scripts.trajectory.design_route_lqr \
  --train src/logs/device-monitor-261125-103611.log src/logs/device-monitor-261125-104313.log \
  --validate src/logs/device-monitor-261125-105408.log --outdir src/lqr_results \
  --header src/firmware/lqr_gains.h

uv run --isolated --locked --python 3.12 python tests/motion_host/test_route_lqr.py
```

## Floor experiment and faster route trials

The pre-experiment firmware is checkpoint `a7db06d`. Its 11:42:17 capture ran the parallel return in 18.905 s. Peak sampled wheel request was 3.14 V, with zero logged wheel saturation. Fused exit-straight yaw-rate RMS error was 0.047 rad/s. The wheels recorded 5.277 m while fused travel was 3.485 m. The forward acceleration fed to the estimator during initial rest had a median of −4.38 m/s². The onboard peak error was 47.91 cm. Integrating the wheel increments with logged heading gives 3.17 cm. Both estimates need the floor measurement.

The baseline smooth path is 5.263 m long. With the 0.20 s initial rest and 0.60 s stop capture, a 10 s route requires 0.572 m/s average while moving. A kinematic calculation on that path gives 9.31 s at 0.85 m/s straight, 0.65 m/s arc, 1.5 m/s² acceleration and braking, 2 rad/s yaw and 8 rad/s² yaw acceleration. These values illustrate the timing target. Use the floor measurements below to set the robot's operating limits.

### v11 right-wheel gain trial

On `cal route trim`, the LQR commands body speed and yaw rate and the two wheel PIs track the resulting shaft-speed setpoints. The standalone yaw-rate PI is bypassed. In three December 1 runs the right wheel's RMS speed error was about twice the left wheel's during the moving exit turn. The hypothesis is that a 10% increase in right-wheel proportional gain will improve tracking and reduce the heading error as the robot leaves the turn. The mapped gyro measures whether this also increases yaw oscillation on the following straight.

| Baseline capture (Dec 1) | Exit-turn wheel RMS, L / R (motor rad/s) | Absolute exit angle error (°), onboard | Fast-exit gyro SD (rad/s) | Wheel clipping (samples) |
|---|---:|---:|---:|---:|
| `device-monitor-261201-120322.log` | 7.42 / 15.69 | 5.69 | 0.101 | 0 |
| `device-monitor-261201-120404.log` | 8.62 / 15.95 | 5.71 | 0.134 | 0 |
| `device-monitor-261201-120452.log` | 7.11 / 16.39 | 5.86 | 0.138 | 0 |

1. Flash the firmware using PlatformIO **Upload and Monitor**. Select `cal route trim80` to reproduce the 0.80 m/s wheel-gain trial. Setting A is active at boot. To repeat the comparison, alternate A1, B1, A2, B2, A3, B3 from the same mark and heading. While idle, send `cal gains right 0.044 0.100` to select B or `cal gains right 0.040 0.100` to return to A. Keep the surface, battery range and all other settings consistent. Wait for the transfer footer after each run and record any measured physical exit-angle error at the turn-to-straight handoff alongside the capture ID.
2. Create a one-column CSV with header `log` and the six captures in run order. Paths are relative to the CSV. For six runs in a fresh monitor file, use `session.log#1` through `session.log#6`. From the repository root run the comparison below. Check for exactly two groups differing only in the right-wheel coefficients. A has b0/b1 of 0.04005/−0.03995 and B has 0.04405/−0.04395. Runs within each group retain manifest order.

   ```sh
   uv run --isolated --locked --python 3.12 python -m src.scripts.analysis.floor_envelope compare --by-controller trials.csv
   ```

3. Read each run's `exit_turn` fields. Wheel RMS uses setpoint minus filtered feedback over phase 26. Heading error is the wrapped absolute difference between the onboard angle since start and the route's exit bearing at the first phase-24 sample. Gyro SD uses fresh, calibrated mapped gyro readings during phase 24 with forward reference above 0.5 m/s and absolute yaw reference below 0.02 rad/s. A null metric means the measurement is unavailable. Clipping counts logged samples over the entire run. The same fields are available from `floor_envelope score` for a single log.
4. Compare A1 with B1, and likewise for pairs 2 and 3. Keep B only if right-wheel RMS and absolute exit-angle error both decrease in the same two or more pairs, with improvements clearly exceeding A's run-to-run scatter. B's median gyro SD should stay at or below the upper end of A's range, with zero new wheel clipping. Record the paired results and decision. A reset restores A. If wheel tracking improves alone, examine the timing of the yaw reference, LQR command and gyro response through phase 26 before selecting another gain.

#### December 1 floor results

The four post-flash captures all used B, the same LQR, 120 ms exit preview and 2% circle trim. The A captures above preceded the flash, so these are separate batches. The angles below come from onboard heading. At the start of the exit straight the robot still needed to rotate clockwise to reach 180°. Overshoot measures the largest subsequent excursion past 180° during that straight.

| Capture | Exit-turn wheel RMS, L / R (motor rad/s) | Angle still to turn at handoff (°) | Subsequent overshoot (°) | Fast-exit gyro SD (rad/s) |
|---|---:|---:|---:|---:|
| `device-monitor-261201-123919.log` | 8.12 / 14.67 | 6.00 | 1.31 | 0.133 |
| `device-monitor-261201-124002.log` | 8.06 / 16.06 | 6.33 | 1.31 | 0.106 |
| `device-monitor-261201-124127.log` | 8.32 / 15.36 | 5.90 | 1.07 | 0.109 |
| `device-monitor-261201-124204.log` | 8.08 / 16.69 | 5.53 | 1.31 | 0.119 |

The median right-wheel RMS fell from 15.95 to 15.71 motor rad/s. Median angle still to turn increased from 5.71° to 5.95°, and overshoot increased from 1.15° to 1.31°. Measured from handoff to the first sample that stayed within ±1° through the rest of the exit straight, median settling time was 1.22 s with A and 1.35 s with B. Neither batch logged wheel-voltage clipping. B did not meet the trial's keep rule. Use A for the next comparison. [Exit-turn overlays](../../src/logs/261201-right-wheel-exit-comparison.png)

#### Restored gains and next exit-preview trial

Both repeat runs used the trim route, right Kp 0.040, left Kp 0.050, and Ki 0.100 on both wheels. Both completed with zero logged wheel clipping. The fast-exit gyro standard deviations were 0.127 and 0.109 rad/s, within the earlier baseline range. Angles are onboard estimates.

| December 1 capture | Exit-turn wheel RMS, L / R (motor rad/s) | Exit-turn yaw RMS (rad/s) | Clockwise angle still needed at handoff | Subsequent overshoot | Time to stay within ±1° |
|---|---:|---:|---:|---:|---:|
| `device-monitor-261201-125118.log` | 8.02 / 15.32 | 0.406 | 5.51° | 1.24° | 1.29 s |
| `device-monitor-261201-125329.log` | 8.51 / 15.88 | 0.392 | 5.94° | 0.94° | 0.42 s |

The exit-preview trial build booted into `cal route trim` with **110 ms exit-blend preview**. On the current firmware, `cal route trim80` reproduces the 120 ms baseline on the same route. Use 120 ms steering preview elsewhere, 60 ms braking anticipation, 2% local circle trim, and the same route table and LQR. The existing `cal route exit` preset selects a different configuration. Replaying the same encoder travel gave roughly 1° more clockwise yaw reference integrated over the second half of each exit blend at 110 ms. In the closed-loop simulator the heading at handoff shifted about 0.53° clockwise, while subsequent overshoot grew by 0.70°. The simulator already turned past 180° at the baseline handoff, whereas both floor runs fell short. Use the floor runs to decide whether the timing change helps. [Measured response and replayed reference](../../src/logs/261201-restored-gains-exit-preview.png)

For three alternating pairs, record the axle heading against the tape at handoff as well as the log. Keep 110 ms if at least two pairs improve and the median handoff error falls by at least 0.5° (the five baseline runs span 0.43°), with median overshoot at or below 1.3°, fast-exit gyro standard deviation at or below 0.14 rad/s and zero logged wheel clipping. Otherwise retain 120 ms.

#### First 110 ms floor capture and circle tracking

The 13:03:29 capture completed on `smooth-b3cfde3857` with 110 ms exit preview, 2% circle trim and the restored wheel gains. Against the median of the five 120 ms runs above, the onboard route score fell from 13.50 to 13.01, exit-heading shortfall from 5.71° to 5.64°, and subsequent overshoot from 1.15° to 0.83°. Fast-exit gyro SD was 0.109 rad/s and neither wheel clipped. The 0.07° handoff improvement is smaller than the 0.5° target. Keep 120 ms as the comparison baseline pending matched repeats.

To measure geometric tracking, rotate fused positions into the starting frame and find the nearest point on the nominal route reconstructed from its heading knots. At rest the estimated endpoint error fell from a median 3.61 cm to 1.66 cm. On the circle, lateral RMS sampled every centimetre of encoder travel increased from 1.40 to 1.60 cm. The largest inward deviation was 3.07 cm near 1.69 m of travel, followed by a 1.62 cm outward deviation. The five baseline runs showed the same pattern, with inward peaks of 2.15–2.83 cm. The exit-preview setting takes effect later. [Course overlay and signed lateral error](../../src/logs/261201-130329-planned-path-comparison.png)

For the geometric tracking trial, Start defaults to **0.75 m/s circle cruise** (`cal route trim`, `smooth-7da69c493f`). Select `cal route trim80` for the **0.80 m/s** baseline (`smooth-b3cfde3857`). Both use 120 ms exit preview. Keep the path geometry, acceleration and braking settings, wheel gains and LQR fixed. At the nominal 0.50 m radius the change lowers cruise lateral acceleration from 1.28 to 1.125 m/s². The simulated course takes 9.98 s versus 9.83 s. In three alternating pairs, compare the circle RMS and peak inward error, and check the axle midpoint against the tape near the first peak with an overhead recording. Keep the slower speed if both errors improve in at least two pairs, the physical offset improves and the extra time is acceptable.

#### First 0.75 m/s circle run

Capture `device-monitor-261201-131403.log` completed in 10.00 s with the 0.75 m/s table, 120 ms steering and exit preview, and zero logged wheel clipping. The comparison uses the five earlier 0.80 m/s runs with the same preview, trim and controller gains. All position and heading measurements below use onboard odometry.

| Measurement | 0.80 m/s median (five runs) | 0.75 m/s (one run) |
|---|---:|---:|
| Circle lateral RMS, sampled every centimetre of encoder travel | 1.40 cm | 1.43 cm |
| Peak inward / outward circle error | 2.61 / 1.64 cm | 2.84 / 1.32 cm |
| Endpoint error at rest | 3.61 cm | 1.95 cm |
| Clockwise heading shortfall at circle entry | 7.91° | 7.50° |
| Clockwise heading shortfall at exit / subsequent overshoot | 5.71° / 1.15° | 6.10° / 0.88° |
| Route time / onboard T + E | 9.87 s / 13.50 | 10.00 s / 13.02 |

The first slower run improved the finish and the outward swing. It did not meet the circle RMS and inward-peak targets. Complete the three matched speed pairs before selecting a cruise speed. Record axle-midpoint offset near 1.64 m of travel and body heading as the axle enters the circle at 1.10 m. [Circle-speed comparison and entry heading](../../src/logs/261201-131403-circle-speed-comparison.png)

If independent observation confirms the clockwise heading shortfall, the next single-parameter floor test is **110 ms yaw preview during the moving entry turn**, against 120 ms at the selected cruise speed. Leave the exit at 120 ms. Replaying the slower run's encoder travel moves the clockwise-to-counterclockwise reference crossing about 10 ms later, adding 0.86° of clockwise reference integrated through entry. The nominal simulator already turns about 3.9° too far at this handoff and predicts worse circle RMS at 110 ms. Use the measured handoff angle, peak inward deviation and circle RMS to judge that trial. Retain the change only if all three improve in at least two of three pairs.

### Local circle yaw trim

The v11 power-on trial (`cal route trim`) reduces the previewed yaw-rate reference on the constant-radius circle around the farthest +x tape mark, where +x follows the entry straight. The reduction ramps smoothly from zero at 45° before the mark to 2% at 15° before it, holds through 15° past the mark, and returns to zero at 45° past it. At 0.75 m/s cruise the full reduction takes 1.500 rad/s to 1.470 rad/s. At 0.80 m/s it takes 1.600 rad/s to 1.568 rad/s. The window uses nominal path heading at the current encoder distance. The original circle-trim comparison used 120 ms exit preview for both modes. To repeat it at 0.80 m/s, use `cal route trim80` for the trimmed runs.

Alternate `cal route stop` (baseline, `circleTrimPct=0`) and `cal route trim80` (`circleTrimPct=2`) three times each. Record signed axle-midpoint offsets at the −45°, +x and +45° tape marks (inward negative), plus finish offset. Compare median absolute +x error, downstream error and finish accuracy. The log header identifies the applied trim. The simulator predicts about 0.6 mm additional +x reach and scores of 11.52 (baseline) and 11.56 (trim).

### Stop and wheel PI trials

All four profiles follow the same Lecture 10 marking. Select one while idle. Select `cal route stop` for the v10 braking baseline. The v10 wheel PI defaults were left Kp/Ki 0.050/0.100 and right 0.040/0.100.

| Selection | Terminal anticipation | Exit preview | Straight acceleration | Simulated T / peak E / score |
|---|---:|---:|---:|---|
| `cal route preview120` | 0 ms | 120 ms | 1.50 m/s² | 9.610 s / 1.69 cm / 11.30 |
| `cal route stop` | 60 ms | 120 ms | 1.50 m/s² | 9.834 s / 1.69 cm / 11.52 |
| `cal route exit` | 60 ms | 140 ms | 1.50 m/s² | 9.834 s / 1.69 cm / 11.52 |
| `cal route accel` | 60 ms | 140 ms | 1.75 m/s² | 9.757 s / 1.69 cm / 11.44 |

1. **Wheel PI comparison.** On v9 or v10 select `cal route preview120`. While idle alternate `cal gains right 0.040 0.100` and `cal gains right 0.044 0.100`, three runs each from the same start. The second command sets CCDE b0/b1 to 0.04405/−0.04395. Reset restores defaults. Use the higher Kp only if median score and right-wheel ramp tracking improve without recurring exit oscillations or clipping. If adopted, repeat the existing `cal lqrid` identification/validation procedure with that PI before relying on the baseline plant predictions.
2. **Braking.** Hold the chosen gains fixed and alternate `preview120` and `stop` for three runs each. Measure the signed distance from the axle midpoint to the finish with a ruler after every run. Compare median absolute longitudinal offset (target below 1 cm), speed entering hold, phase 26 peak deviation and full score. The signed simulated stop offset changed from +0.21 to −0.85 cm. On v9 the floor-estimated offset was +4.36 cm. The terminal speed cap reserves measured speed × anticipation time from remaining encoder travel. The normal finish and settle gates still apply.
3. **Exit.** Compare `stop` against `exit`. The 12-candidate simulation selected a 0.10 m exit trim and 140 ms exit preview. The predicted score difference is only 0.003. Use repeatable floor results to choose between them.
4. **Acceleration.** After repeatable improvement on `exit`, compare `exit` against `accel`. Check acceleration and wheel/IMU yaw disagreement on the initial straight, clipping, stopping and median score. The circle and terminal braking parameters match between these profiles.

For each pair, list the six captures in a CSV with a `log` column. Run `python -m src.scripts.analysis.floor_envelope compare --by-controller trials.csv` for the wheel PI trial, and `python -m src.scripts.analysis.floor_envelope compare trials.csv` for the route trials. Reports distinguish braking and exit-preview settings even on identical route tables. For wheel PI trials the report includes left/right RMS tracking error during launch and final braking. Regenerate the tables and sweep report with `uv run --isolated --locked --python 3.12 python -m src.scripts.experiments.design_stop_trial`.

### Steering preview trial

The v9 default runs the full Lecture 10 course at up to 1.00 m/s on the straights and 0.80 m/s on the circle. Both preview modes use the same route table and heading-weight-280 gains. Heading feedback includes a signed cross-track correction with 0.35 m lookahead, bounded to 0.25 rad. Only the yaw-rate reference looks ahead in time. The shared guidance simulation gives 9.61 s for both modes, with peak errors of 1.69 cm at 120 ms and 2.80 cm at 80 ms. Regenerate with `uv run --isolated --locked --python 3.12 python -m src.scripts.experiments.design_preview_route`.

Alternate `cal route preview120` and `cal route preview80` for three runs each from the same mark. Check `previewMs` and the stationary bias in `cal status` before Start. Record signed forward and sideways axle offsets at rest. Put each log path into a CSV with a `log` column and run `python -m src.scripts.analysis.floor_envelope compare --by-controller trials.csv`. Use median onboard T + E, sampled peak deviation by phase, and the floor measurements to compare the two settings.

### Full-course circle speed trial

The v8 power-on trial uses the slide 3 marking and balanced moving junctions. On the constant-radius segment, the generator fits acceleration, cruise and braking between the two junction speeds with a 0.95 m/s target. It ranks ramp pairs by simulated T + peak E under caps of 0.50 m/s² acceleration and 0.80 m/s² braking. The selected ramps are 0.30 and 0.80 m/s². The 0.85 m/s straight cap and 1.50/1.25 m/s² straight acceleration/braking limits come from balanced. Regenerate from the repository root:

```sh
uv run --isolated --locked --python 3.12 python -m src.scripts.experiments.optimize_course_trial --target 0.95 --outdir src/lqr_results/course_trial --header src/firmware/course_trial_table.h
```

| Simulated route | T (s) | Peak E (cm) | T + E | Peak circle speed (m/s) | Time at cruise reference (s) | Minimum junction speed (m/s) | Peak wheel request (V) | Wheel clipping |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Balanced | 10.698 | 4.92 | 15.62 | 0.551 | 2.128 | 0.165 | 7.66 | 0% |
| Circle trial | 9.060 | 8.71 | 17.77 | 0.950 | 0.815 | 0.165 | 7.66 | 0% |

Run once, inspect the marking and the log, and repeat twice if clean. Compare onboard scores with the balanced floor runs (14.371 and 15.356), and record whether the robot visibly drifts and stops on the marking. Review the speed and gyro tracking and wheel/IMU disagreement separately for phases 25 (entry junction), 22 (circle), and 26 (exit junction). In phase 22, check that the 0.95 m/s and 1.90 rad/s plateau is reached. A suspect run confined to a junction calls for adjusting that transition. For circle slip or persistent tracking loss, regenerate with a 0.825 m/s target. After three clean passes reaching target and improving median score, try 1.075 m/s. A run that misses its target leaves the speed bound open.

### Identify the firmware and selected experiment

Send `cal status`. The November 25 floor capture used `firmware=floor-slip-v1`. The current image reports `firmware=floor-route-v11`, `routeShape=smooth-7da69c493f`, `routeController=lqr-f3a3c797cf` and `previewMs=120 brakeMs=60 exitPreviewMs=120 circleTrimPct=2` across the status lines at power-on. Select the v8 profile with `cal route trial`. Select `cal route arc120` for the previous isolated arc. After a successful `cal envelope` command, look for `routeShape=envelope calMode=envelope calArmed=1` before the button press. A completed envelope log contains `% Floor envelope straight`, `arc` or `blend` and a 10 ms log interval. The one-shot selection expires after that maneuver.

### Find the operating speed on the 0.50 m radius left arc

- Measure 4.00 m of clear travel along the curved path and check room for the whole robot. Select `cal route arc120` and run it once. Review the final 0.50 s of cruise for median speed and yaw rate within 10% of 1.20 m/s and 2.40 rad/s. A clean pass completes normally, stops within 1.20 m of the brake command, shows no sustained encoder/IMU disagreement, and has no visible outward drift or wheel lift.
- Repeat a clean pass twice. Three clean runs establish a new lower bound. Review stopping room and logs before choosing a higher speed.
- The 0.70 m/s baseline is available with `cal route arc70`. If 1.20 m/s loses grip or tracking, test the midpoint with `cal envelope arc 0.95 0.50 0.80 0.50 2.50 4.00 1.20`. Re-arm each one-shot before Start. Bisect the latest passing and failing speeds down to a gap of 0.05 m/s, applying the same relative tracking criteria at each speed. Repeat inconclusive captures. A clearance stop calls for checking the available space before drawing a traction conclusion.
- Use the fastest repeatably clean speed as a candidate for a scored full-course run.

The November 25 12:02:37 capture contains the floor bias and smooth-launch headers from the preceding experiment firmware. It ran the baseline route at a 19 ms log interval. T was 21.615 s, onboard E was 3.55 cm, encoder travel was 5.270 m and fused travel was 5.303 m. Replaying the buffered encoder and IMU samples in 100 ms windows gives peak disagreements of 0.535 m/s² longitudinally and 0.171 rad/s in yaw. The proposed thresholds registered zero sustained events on this run.

### First session

1. Build and upload. Place the robot on the course surface and leave it stationary. `cal status` reports `stationary floor bias ready=1` after two quiet half-second windows with fresh accelerometer samples, healthy gyro, still encoders and zero wheel drive. The first window measures forward bias and the second checks the mean residual. Motion restarts qualification. Select `cal route smooth` and press start to record a baseline route log. The buffered log records the applied bias and residual. The preparation time is outside T.
2. Measure the clear distance from the axle midpoint to the end of the available test lane. Verify clearance across the **whole swept area** for turns in both directions. Mark the starting axle position and stopping zone on the floor. If a camera is available, the 200 ms solid status LED pulse starts at log time zero.
3. Send one command of the form `cal envelope SHAPE V A B R ALPHA CLEAR STOP`. V is cruise speed (m/s), A and B are positive acceleration and braking magnitudes (m/s²), R is signed radius in metres (positive left, negative right, zero for straight), and ALPHA is the yaw acceleration limit (rad/s²). CLEAR is available travel in metres. STOP is the conservative stopping distance at the requested speed. The firmware uses the larger of STOP and the calculated braking distance, plus 0.30 m of clearance. Supply measured space each time. It refuses profiles without room to accelerate and brake.
4. For a **3 m clear lane**, start with `cal envelope straight 0.30 0.40 0.40 0 2.5 3.0 0.35`. The initial 0.35 m stopping allowance is provisional. Press once for one rise, cruise and brake cycle. A second press or `cal stop` stops the trial. A clearance brake, exhausted clearance, lost gyro or timeout has a distinct stop reason. Logs use format 4 at 100 Hz and can be retrieved with `log`. The 9 V wheel PI limit applies throughout. After the trial the next unarmed start runs the previously selected route.
5. Use floor marks to check actual stopping room. The trial report includes encoder travel from the brake command to rest. Wheel spin and locked-wheel sliding can bias that estimate. For a higher speed, initially budget at least the longest clean previous stop distance multiplied by the squared ratio of new to old speed. Keep extra room where braking or surface conditions vary. Increase **one demand by approximately 20% per level**. Use separate sweeps for speed, launch acceleration and braking. Shorten the test or lower the demand if the available space limits the run.
6. At the tested baseline arc speed, use `cal envelope arc 0.25 0.40 0.40 0.50 2.5 3.0 0.35` and repeat with radius −0.50. The arc accelerates and brakes while steering. Use `blend` for a moving entry into and exit from a tighter turn. Start at lower speed when reducing radius, for example `cal envelope blend 0.15 0.40 0.40 0.25 2.5 3.0 0.35`, then repeat on the other side. Test yaw slew separately from speed. Use measured limits and stopping allowances for subsequent levels.
7. Obtain **three clean independent runs at each selected boundary**, including both arc and blend directions. Inspect the encoder/IMU disagreement report, visible tracking, wheel lift and stopping room. Interrupt on visible lift, persistent slip, loss of tracking or insufficient space. Have an observer watch the wheels from the side. The firmware cannot infer incipient wheel lift from the axle encoders. Record the first failed setting and return to the prior clean level.

### Analyze the floor data

The camera-free screen compares mean forward wheel acceleration with the body-forward, stationary-bias-corrected accelerometer, and differential wheel yaw rate with the mapped gyro. The board integrates IMU readings over the same 100 ms windows as encoder travel. Two consecutive windows exceeding 0.60 m/s² on the acceleration channel or 0.25 rad/s on the yaw channel flag suspected slip. The run header records peak discrepancies, coverage, gaps and the first event times. Bits 14 and 15 in diagnostic column 57 mark sustained acceleration and yaw disagreements. The thresholds are provisional, selected from one low-speed floor run. The screen is diagnostic and leaves the control law unchanged.

Constant equal wheel spin, some lateral drift, and slip below threshold can escape detection. Tilt, vibration, a wheel-radius or track-width error, and sensor delay can cause a mismatch. The board and analyzer use the raw projected gyro and bias-corrected accelerometer inputs before wheel fusion. Physical peak route error and wheel lift still require independent observations.

Run from the repository root. For the locked Python environment, invoke each script with `uv run --isolated --locked --python 3.12 python` in place of `python`. Replace the example paths with the actual captures and traces. Append `#2`, etc. to a monitor filename to select a particular buffered run.

```sh
python -m src.scripts.analysis.lqr_data src/logs/device-monitor-261125-114217.log --outdir /tmp/baseline
python -m src.scripts.analysis.floor_envelope screen src/logs/device-monitor-261125-120237.log
python -m src.scripts.analysis.floor_envelope trial session.log
python -m src.scripts.analysis.floor_envelope fit trials.csv --out floor-limits.json
python -m src.scripts.experiments.optimize_smooth_route --envelope floor-limits.json --exit parallel \
  --outdir /tmp/faster-route --header src/firmware/floor_route_table.h
pio run -d src
```

For the camera-free fit, use a CSV with columns `log,outcome` and paths relative to the manifest. Outcomes are `clean`, `slip`, `lift`, `tracking`, `clearance` or `aborted`. Mark observed lift or path failures even when the IMU agrees with the wheels. The fit excludes suspect and inconclusive sensor-only runs. Keep three independent clean runs per selected boundary on a single surface, payload, controller and battery range. Speed and stopping travel come from the encoders, acceleration and braking from the accelerometer, yaw from the gyro, and lateral acceleration from the kinematic estimate |wheel speed × gyro yaw rate|. The fitted JSON labels these estimates and retains failed levels. The original camera-backed fit remains available with an additional `video` column and a calibrated trace for every row.

The optimizer uses 85% of the measured limits, searches multiple cruise speeds and corner shapes, then checks the exported float knots between stations. It writes both candidate tables to `floor_route_table.h`. Upload the rebuild. Use `cal route smooth` for the slower baseline route, `cal route score` for the lowest simulated T + E, and `cal route fast` for the lowest simulated T. Each candidate uses its own measured launch cap and the same LQR gains. The simulation uses the preliminary plant fitted near baseline speeds, so assign promotion using the physical comparison.

Alternate the baseline and candidate runs at the same start mark. Run `python -m src.scripts.analysis.floor_envelope score route.log` to obtain onboard T, estimated E, estimated score and the slip screen. For repeat comparisons, supply a CSV with column `log` to `python -m src.scripts.analysis.floor_envelope compare routes.csv`. The output reports each run and the median and range per route version. Measured floor deviations can be supplied separately through the existing `lqr_data.py --floor-error-cm` option.

### Optional camera measurement

Export a calibrated axle trace from the video tracker as CSV with columns `t_s,x_m,y_m,heading_deg`. Set zero time at LED onset, use metres in the floor plane and counterclockwise heading from +x. Use the axle midpoint and fixed marking coordinates, with +x along the entry straight and +y toward the return. This preserves a physical starting-position error in the course score. For example, track a marker over the axle midpoint and a second marker along the forward centerline. Use the first marker for x and y, and compute heading in degrees from atan2 of the forward marker’s y and x offsets. Correct for marker height when calibrating an oblique camera. Include frames from the pulse through full stop at 30 fps or faster. Keep one synchronized overhead trace per run.

Supply the video CSV as a second argument to `trial` or `score`, or add a `video` column to every row for `fit` or `compare`. The camera-backed score uses axle positions in marking coordinates for physical peak error.
