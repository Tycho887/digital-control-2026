"""Exercise the same float controller as the Teensy, including a delayed design."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from src.scripts.trajectory.design_route_lqr import (Plant, band_gain, check_capture, delay_stress_radius, design,
                              header, matrices, predict)
from src.scripts.analysis.lqr_data import read_capture

# Feed one row per 1 ms tick. Reset between runs, just as start() does.
DRIVER = r"""
#include "lqr_control.h"
#include "lecture10_score.h"
#include <cassert>
#include <iomanip>
#include <iostream>
int main() {
  using namespace lecture10;
  assert(markingError(0.5f, 0) < 1e-6f);
  assert(markingError(-0.5f, gap) < 1e-6f);
  assert(std::abs(markingError(1.0f, gap/2) - gap/2) < 1e-6f);
  const float cx = entryDistance + sqrtf(radius*radius - gap*gap/4);
  assert(markingError(cx+radius, gap/2) < 1e-6f);
  assert(std::abs(markingError(-0.6f, gap) - 0.1f) < 1e-6f);
  lqr::Controller c;
  int reset;
  float vref, wref, err, v, w;
  while (std::cin >> reset >> vref >> wref >> err >> v >> w) {
    if (reset) c = {};
    c.update(vref, wref, err, v, w);
    std::cout << std::setprecision(9) << c.command[0] << ' ' << c.command[1] << '\n';
  }
}
"""


class RouteLQR(unittest.TestCase):
    def test_float_tracking(self):
        report = json.loads((ROOT/"src/lqr_results/design.json").read_text())
        for shipped, delay in [(True, report["delay_ticks"]), (False, [1, 3])]:
            plant = Plant(np.array(report["tau_s"]), np.array(delay), np.array(report["dc"]))
            K, F, _ = design(plant, report["selected_Q"])
            with tempfile.TemporaryDirectory() as directory:
                tmp = Path(directory)
                (tmp/"driver.cpp").write_text(DRIVER)
                includes = []
                if not shipped:
                    (tmp/"lqr_gains.h").write_text(header(K, F))
                    includes = ["-I", str(tmp)]
                subprocess.run(["c++", "-std=c++17", *includes, "-I", str(ROOT/"src/firmware"),
                                str(tmp/"driver.cpp"), "-o", str(tmp/"driver")], check=True)
                expected, inputs = [], []
                for tick in range(110):
                    reset = tick in (0, 63)
                    if reset:
                        history = np.zeros(K.shape[1]-3)
                        age = 0
                    vr, wr = ((0.3, -0.85) if tick < 45 else (0., 0.))
                    # Both directions across +/-pi, a stop command and a fresh start.
                    err = np.sin(tick*.17)*.3 + (2*np.pi if tick < 50 else -2*np.pi)
                    v, w = np.sin(tick*.11)*.2, np.cos(tick*.1)*.5
                    inputs.append(f"{int(reset)} {vr} {wr} {err} {v} {w}")
                    if age % 10 == 0:
                        errors = np.r_[v-vr, w-wr, -np.arctan2(np.sin(err), np.cos(err)), history]
                        command = F @ [vr, wr] - K @ errors
                        if len(history):
                            history = np.r_[command, history[:-2]]
                    age += 1
                    expected.append(command)
                output = subprocess.check_output([tmp/"driver"], input="\n".join(inputs), text=True)
                np.testing.assert_allclose(np.fromstring(output, sep=" ").reshape(-1,2),
                                           expected, atol=3e-5, rtol=3e-5)

    def test_delay_state_matrices(self):
        plant = Plant(np.array([.07, .6]), np.array([0, 2]), np.array([[1., .1], [.03, .9]]))
        A, B = matrices(plant)
        u = np.random.default_rng(42).normal(size=(100, 2))
        y = np.zeros_like(u)
        x = np.zeros(len(A))
        for k, value in enumerate(u):
            y[k] = x[:2]
            x = A@x + B@value
        np.testing.assert_allclose(predict(plant, (u, y)), y, atol=1e-12)

    def test_command_history_and_gain_screen(self):
        report = json.loads((ROOT/"src/lqr_results/design.json").read_text())
        plant = Plant(*(np.array(report[key]) for key in ("tau_s", "delay_ticks", "dc")))
        K, F, _ = design(plant, report["selected_Q"], report["move_weight_relative_to_R"])
        self.assertGreaterEqual(K.shape[1], 5)
        # At constant rates the previous command is the plant trim. Reapplying
        # the feedback must return that same trim for either input direction.
        trim = np.linalg.inv(plant.dc)
        equilibrium = F.copy()
        for start in range(3, K.shape[1], 2):
            equilibrium -= K[:, start:start+2] @ trim
        np.testing.assert_allclose(equilibrium, trim, atol=1e-10)
        search = report["gain_search"]
        low, high = search["band_hz"]
        hz = np.arange(low, high + .01, search["band_step_hz"])
        self.assertLessEqual(band_gain(K, hz), search["maximum_band_gain"])
        self.assertLess(delay_stress_radius(plant, K), 1)

    def test_balanced_heading_trial(self):
        report = json.loads((ROOT/"src/lqr_results/design.json").read_text())
        plant = Plant(*(np.array(report[key]) for key in ("tau_s", "delay_ticks", "dc")))
        K, F, _ = design(plant, [100, 12, 280], move_weight=64)
        self.assertEqual((ROOT/"src/firmware/balanced280_gains.h").read_text(),
                         header(K, F, "lqr::balanced280"))
        self.assertLessEqual(band_gain(K, np.arange(10., 50.1, .5)), 1.)
        self.assertLess(delay_stress_radius(plant, K), 1.)

    def test_identification_capture(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"capture.log"
            data = np.zeros((1800, 57))
            data[:,1] = 7
            steps = np.arange(1800)//150
            data[:,40] = 10 + steps
            data[:,55] = np.isin(steps,[1,2,8,9,10]) * .2
            data[:,47] = np.isin(steps,[4,6,8,9]) * .5
            data[:,56] = np.arange(1800)*10000
            with path.open("w") as f:
                f.write("% CAL lqrid\n")
                np.savetxt(f, data, fmt="%.5g")
                f.write("% sent 1800 cal lines\n")
            capture = read_capture(path)
            check_capture(capture)
            np.testing.assert_allclose(capture.u, data[:,[55,47]])
            capture.t[-1] += 0.03
            with self.assertRaises(ValueError):
                check_capture(capture)
            original = path.read_text()
            path.write_text(original + original.replace("% sent 1800", "% sent 1799"))
            self.assertEqual(read_capture(str(path) + "#1").label, "capture_run1")
            with self.assertRaises(ValueError):
                read_capture(path)


if __name__ == "__main__":
    unittest.main()
