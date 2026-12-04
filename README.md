# Digital Control 2026

We built and tested a digital controller for a Teensy 4.1 differential-drive robot. The final project follows a marked course with two straights and a circular arc. Its score combines elapsed time in seconds with peak axle-midpoint tracking error in centimetres.

## Write the report

Edit the six numbered files under `report/sections/`. They cover the course, plant model, state estimation, control design, experiments and conclusions. Each section includes writing prompts and paths to project evidence. Set the title and authors in the main document, then fill in the preface with each member’s engineering and writing contributions. [Report entry point](report/main.tex) · [Sections](report/sections/)

To import into Overleaf, run this command from the repository root, then choose **New Project → Upload Project**, select `robot-report.zip`, and open `main.tex` with the **pdfLaTeX** compiler.

```sh
(cd report && zip -r -FS ../robot-report.zip main.tex sections)
```

The outline compiles using those files alone. When you add figures or a bibliography, put them inside `report/` and include them in the ZIP command.

## Build the firmware

Open `src/` as the PlatformIO project in VS Code, or run the following from the repository root with the PlatformIO CLI. The `teensy41` environment builds the sketch in `src/firmware/`. The firmware guide also covers USB capture and the **Upload and Monitor** action. [Firmware guide](src/README.md#firmware-and-capture)

```sh
pio run -d src -e teensy41
```

## Reproduce an experiment

From the repository root, simulate the deployed 0.75 m/s circle route using uv and a C++17 compiler. The reference result for `smooth-7da69c493f` is 9.980 s with 1.729 cm simulated peak marking error.

```sh
uv run --isolated --locked --python 3.12 python src/scripts/trajectory_optimize.py baseline
```

To inspect a saved floor run, start MATLAB in the repository root. This example uses a tracked capture and saves plots to a temporary directory.

```matlab
addpath('src/scripts')
r = log_plotting('src/logs/device-monitor-261125-114217.log', tempdir);
```

The experiment guide includes the route search and Kalman gain calculation. The trial record identifies the firmware, controller and route used for each comparison. Selected raw captures are tracked. December 1 raw monitor logs are local to the recording checkout, while their comparison plots and trial notes are in Git. [Experiment commands](src/README.md#three-experiment-commands) · [Floor trials](documentation/experiments/LQR.md)

## Find a weekly exercise

| Weeks | Material |
| --- | --- |
| [01](weekly_exercises/week01/) · [02](weekly_exercises/week02/) | DC motor model, identification, controllers and the motor-log notebook |
| [03](weekly_exercises/week03/) · [04](weekly_exercises/week04/) | Difference-equation stability, discrete response and pole/zero exercises |
| [05](weekly_exercises/week05/README_sampling.md) · [06](weekly_exercises/week06/README.md) | Sampling and zero-order hold, robot models, motor tuning and simulated trajectories |
| [07](weekly_exercises/week07/) · [08](weekly_exercises/week08/) | Discrete PID tuning and control-signal plots, followed by the earlier Kalman design |

Some early exercises read a specific September or October monitor file. Use the filename and log format specified by that exercise. The saved models, plots and result tables are kept with their week.

## Repository map

| Directory | Contents |
| --- | --- |
| [report/](report/) | Self-contained Overleaf project |
| [src/firmware/](src/firmware/) | Robot sketch, sensor drivers, estimator, controllers and deployed route tables |
| [src/models/](src/models/) | Simulink motor model, controller parameter scripts and Kalman gain solver |
| [src/scripts/](src/scripts/) | MATLAB entry points and Python tools for simulation, log analysis and earlier experiments |
| [src/logs/](src/logs/) · [src/lqr_results/](src/lqr_results/) | Robot captures and plots, fitted plant, controller designs and simulation results |
| [src/platformio/](src/platformio/) · [src/platformio.ini](src/platformio.ini) | Build configuration and upload/monitor hook |
| [src/references/](src/references/) · [src/archive/](src/archive/) | Sensor datasheets, reference estimator, historical firmware and legacy build utilities |
| [documentation/](documentation/) | Lecture material, design specifications and experiment records |
| [weekly_exercises/](weekly_exercises/) | Course exercises grouped by week |
| [tests/](tests/) | Host-side firmware and analysis checks |
