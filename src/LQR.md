# Lecture 10 LQR trials

The route score is **T + E**. T is elapsed wall time in seconds from the start of the full route through the final 0.6 s stop capture. E is the maximum distance in centimeters from the midpoint of the robot's axle to the nearest point on the marked course. The course consists of two finite straights and the long circular arc. One centimeter of peak error costs one second. Partial routes and aborts have no score.

The Teensy evaluates E every control tick from odometry rotated into the starting frame. The completed log header gives T, E and their sum. For older captures the analyzer estimates them from the last logged timestamp and the sampled poses, so the elapsed time can be short by one log period and peak error can be missed between rows. For the physical score, measure peak centerline deviation independently over the full route, for example from an overhead video calibrated against the floor markings.

## First floor session

1. Upload the firmware with PlatformIO **Upload and Monitor**. Wait for logging and gyro readiness. Put the robot on the test surface with clearance for about 1.7 m of commanded forward travel and both turn directions.
2. Send `cal lqrid`, then press start. The robot runs 12 steps of 1.5 s each, with straight commands up to 0.30 m/s, isolated turns at ±0.85 rad/s, combined commands at 0.25 m/s and ±0.50 rad/s, and zero-command braking. Only the 1 kHz wheel PIs drive the motors. `cal stop` ends an identification capture early. Wait for the `% sent ... cal lines` footer. Repeat to obtain an independent identification capture.
3. Analyze each run with the command below. The 100 Hz capture includes actual timestamps, body commands, fused rates, gyro, wheel setpoints, encoder counts, wheel voltages and saturation flags. Inspect timing, input independence, wheel clipping, speed during pivots and yaw during straights.
4. For the original pivot-course controller comparison, align the axle midpoint and heading to the same start mark each time. With the robot idle, select `cal controller pid` or `cal controller lqr`, then press start. Alternate repeats with the same battery conditions and ramped profile. Record each physical E and whether the robot stopped at the marked endpoint. Compare T, E and the combined score across completed runs.

In the serial monitor, `cal status` reports the selected route controller and gain version. After `cal lqrid`, look for `calMode=lqrid calArmed=1` before pressing start.

Commands below run from the repository root. A monitor file can contain several buffered runs. Append `#1`, `#2`, etc. to select one, or omit the suffix for the last. The analyzer labels calibration retransmissions as separate blocks. The fitter checks for duplicate samples across the training and validation sets.

```sh
uv run --isolated --locked --python 3.12 python src/scripts/lqr_data.py \
  'src/logs/session.log#1' 'src/logs/session.log#2' --outdir /tmp/lqr-captures

uv run --isolated --locked --python 3.12 python src/scripts/design_route_lqr.py \
  --train 'src/logs/session.log#1' --validate 'src/logs/session.log#2' \
  --outdir /tmp/lqr-trial
```

For a full-route run, add `--floor-error-cm 3.2` to a single-log analyzer invocation, substituting the measured E. It prints the physical score alongside the odometry score. New trial designs write a gain header to the output directory. To build a chosen design into the robot, pass `--header src/src/lqr_gains.h` when generating it and rebuild with `pio run -d src`.

## Moving-turn trajectory

After uploading or power-cycling, press start to run the two moving turns with LQR. To verify the selection before driving, send `cal status` and look for `routeController=lqr-… routeShape=smooth-…`. In the completed log, phase 25 is the moving entry turn and phase 26 is the moving exit turn. Send `cal route pivot` for a comparison using the same gains and course, or `cal route smooth` to switch back. The original pivot-course runs are available with `cal controller pid` and `cal controller lqr`.

The supplied table commands a **parallel return at 180° from entry**. With a 0.50 m circle radius and a 0.30 m gap this takes a 72.54° clockwise turn from the exit tangent. For a floor marking with a 90° clockwise turn from the tangent, pass `--exit right-angle` to both design scripts and rebuild. That marking places the final straight at 162.54°. The smooth trial and its matched pivot trial score against the selected marking.

The Python optimizer replaces each corner with a quintic curve that matches the adjacent marking's position, tangent and curvature at each end. It varies how much length to trim at the two corners. For each geometry it solves a linear program for squared speed along the path, bounding forward acceleration, yaw rate and yaw acceleration. It ranks candidates by closed-loop **T + E** using the fitted plant, the firmware LQR and the wheel-voltage limits. E is measured against the original marked straights and circle. The search covers a family of corner shapes and gives a model-based candidate for floor testing.

```sh
uv run --isolated --locked --python 3.12 python -B src/scripts/optimize_smooth_route.py \
  --exit parallel --outdir src/lqr_results/smooth --header src/src/smooth_route_table.h
pio run -d src
```

The search evaluated 84 candidates at straight and arc cruise speeds of 0.30 and 0.25 m/s, with yaw-rate and yaw-acceleration limits of 0.85 rad/s and 2.5 rad/s². The selected curve starts its entry turn 23.2 cm before the junction and its exit turn 19.9 cm before the end of the marked arc. The Teensy interpolates 111 fixed knots by mean encoder travel to obtain speed, yaw-rate and heading references. At the finish it commands zero speed, holds the final heading, and checks measured speed and yaw rate after the stop-capture interval. The route deadline is 35 s.

| Simulated parallel return with retuned LQR | T (s) | Peak E (cm) | T + E |
| --- | ---: | ---: | ---: |
| Matched pivot LQR | 27.25 | 0.95 | 28.19 |
| Moving-turn LQR | 21.30 | 3.00 | 24.30 |

Minimum simulated speed across the moving turns was 0.153 m/s. For floor comparisons, use the same physical marking and overhead measurement for both trials. The log analyzer reports the odometry score and minimum observed speed in phases 25 and 26. [Course and speed comparison](lqr_results/smooth/comparison.png) · [Optimization result](lqr_results/smooth/result.json)

## November 25 oscillation and exit alignment

The 11:33:45 capture ran the first moving-turn LQR (`lqr-d06ea0dc8f`, `smooth-e7b9a90283`). From 17.955 to 20.634 s on the exit straight, the references were constant at 0.30 m/s and 0 rad/s. Fused speed ranged from 0.247 to 0.347 m/s and yaw rate from −1.27 to +1.31 rad/s. The wheel loops received yaw commands from −9.49 to +9.44 rad/s during that interval. The gyro and wheel feedback also contain the oscillation. Only one of 1,174 logged rows showed a wheel at its voltage limit. The 19 ms sampling interval limits frequency identification above 26.3 Hz. [Measured tracking and exit-straight detail](lqr_results/device-monitor-261125-113345_lqr.png)

| Steady exit straight, excluding 1 s at either end | Speed RMS error (m/s) | Yaw-rate RMS error (rad/s) |
| --- | ---: | ---: |
| 11:30:03 PID, pivot route | 0.0070 | 0.046 |
| 11:33:45 LQR, moving-turn route | 0.0273 | 0.758 |

Odometry displacement through the middle of each straight gives 162.89° between travel directions. The first route commanded 162.54° and finished with a heading estimate of 162.57°. Its onboard score was 22.30 s + 4.00 cm = 26.30 on that marking. The new default uses the parallel marking to address the reported angle. An overhead measurement of both straight directions can reveal any remaining heading bias or wheel slip.

After uploading, `cal status` should report `lqr-fbbf7fd75a` and `smooth-19f2eb310c`. Run the analyzer on the next capture for the same steady-exit metrics and the angle between straight legs.

```sh
uv run --isolated --locked --python 3.12 python src/scripts/lqr_data.py \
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

To reproduce the checked-in design and calculate its state matrices, gains, candidate scores and validation plot, run the following commands. The repository ignores raw monitor logs, so another checkout needs copies of the three named captures. [Design results](lqr_results/design.json) · [Held-out prediction](lqr_results/validation.png) · [Ramped-route tracking](lqr_results/device-monitor-261125-105408_lqr.png)

```sh
uv run --isolated --locked --python 3.12 python src/scripts/design_route_lqr.py \
  --train src/logs/device-monitor-261125-103611.log src/logs/device-monitor-261125-104313.log \
  --validate src/logs/device-monitor-261125-105408.log --outdir src/lqr_results \
  --header src/src/lqr_gains.h

uv run --isolated --locked --python 3.12 python tests/motion_host/test_route_lqr.py
```
