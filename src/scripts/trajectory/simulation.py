"""Run a candidate through the same guidance and interpolation used on the robot."""
import json
from pathlib import Path
import subprocess

import numpy as np

from .route import ROOT


def build_simulator(tmp, coefficients):
    (tmp / "lqr_gains.h").write_text(coefficients)
    binary = tmp / "route"
    subprocess.run(["c++", "-std=c++17", "-O2", "-I", str(tmp), "-I", str(ROOT/"src/firmware"),
                    str(Path(__file__).with_name("simulate_route_lqr.cpp")), "-o", str(binary)], check=True)
    return binary


def evaluate(binary, model, path, mode, trace=None, *, guidance=()):
    args = [*model["tau_s"], *model["delay_ticks"], *np.ravel(model["dc"]), mode]
    if trace is not None:
        args.append(trace)
    fields = [f"{v:.10g}" for v in np.r_[np.ravel(model["K"]), np.ravel(model["feedforward"])]]
    fields.extend([f"{path.bearing:.10g}", str(len(path.knots)),
                   *map(str,(path.limits.accel,path.limits.brake,path.limits.arc))])
    fields.extend(f"{v:.10g}" for v in np.r_[path.joins, path.knots.ravel()])
    fields.extend(map(str, guidance))
    return json.loads(subprocess.check_output([binary, *map(str,args)], text=True, input=" ".join(fields)))
