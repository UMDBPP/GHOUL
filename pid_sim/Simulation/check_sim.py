#!/usr/bin/env python3
"""Regression checks for the simulator and its tools.  Run: python3 check_sim.py

Everything is built and run in a temporary directory.
"""

import os
import re
import subprocess
import sys
import tempfile

import sweep_grid
import sweep_payload

HERE = os.path.dirname(os.path.abspath(__file__))

FILTER_TEST = """
#include <stdio.h>
#include <stdint.h>
#include "IIRFirstOrder.h"
int main(void) {
  int32_t alphas[] = {975, 990, 992, 995};
  for (int a = 0; a < 4; a++)
    for (int in = -1000; in <= 1000; in += 200) {
      IIRFirstOrder f;
      IIRFirstOrder_Init(&f, alphas[a]);
      for (int i = 0; i < 20000; i++) IIRFirstOrder_Update(&f, in);
      if (f.out != in) { printf("%d -> %d\\n", in, f.out); return 1; }
    }
  return 0;
}
"""


def build(source, tmp, name):
    cpath, out = os.path.join(tmp, name + ".c"), os.path.join(tmp, name)
    with open(cpath, "w") as f:
        f.write(source)
    subprocess.run(["gcc", "-Wall", "-Wextra", "-Werror", "-O2", cpath, "-I",
                    HERE, "-o", out, "-lm"], check=True)
    return out


def run(cmd, cwd):
    return subprocess.run([str(c) for c in cmd], cwd=cwd, check=True,
                          capture_output=True, text=True).stdout


def main():
    failures = []

    def check(name, ok):
        print(("ok    " if ok else "FAIL  ") + name)
        if not ok:
            failures.append(name)

    with open(sweep_grid.SIM_C) as f:
        source = f.read()

    with tempfile.TemporaryDirectory() as tmp:
        csv_path = os.path.join(tmp, "sim_output.csv")

        filt = build(FILTER_TEST, tmp, "filter")
        check("filter settles exactly on a constant input",
              subprocess.run([filt]).returncode == 0)

        sim = build(source, tmp, "sim")
        first = run([sim, 42], tmp)
        with open(csv_path, "rb") as f:
            data = f.read()
        check("same seed gives the same output", run([sim, 42], tmp) == first)
        with open(os.path.join(HERE, "sim_output.csv"), "rb") as f:
            check("committed sim_output.csv is seed 42", f.read() == data)

        calm = build(sweep_grid.replace_define(source, "WIND_MAX_MPS", "0.0"),
                     tmp, "calm")
        run([calm, 1], tmp)
        low, high, mean, _ = sweep_grid.read_csv_metrics(csv_path)
        check("calm-air run holds 23 km",
              abs(mean - 23.0) <= 0.5 and high - low <= 1.0)

        sealed = build(sweep_grid.replace_define(
            source, "VENT_VALVE_DIAMETER_M", "0.000001"), tmp, "sealed")
        burst = re.search(r"Balloon burst at (\d+) m", run([sealed, 42], tmp))
        check("sealed balloon bursts at 27-30 km",
              burst is not None and 27000 <= int(burst.group(1)) <= 30000)

        parsed = sweep_payload.parse_output(first)
        check("sweep_payload reports kilometres", 15 < parsed["h3_km"] < 35)

        grid = os.path.join(tmp, "grid.csv")
        run([sys.executable, os.path.join(HERE, "sweep_grid.py"),
             "--payload-lb", "10,16", "--ascent-mps", "5,6",
             "--target-km", "20,23", "--csv", grid], tmp)
        for color in ("payload_lb", "h3_km"):
            run([sys.executable, os.path.join(HERE, "plot_xy.py"), "--csv",
                 grid, "--x", "initial_ascent_mps", "--y", "h3_km", "--color",
                 color, "--agg", "mean", "--out", os.path.join(tmp, "p.png")],
                tmp)
        run([sys.executable, os.path.join(HERE, "plot_sweep.py"), "--csv",
             grid, "--outdir", tmp], tmp)
        check("sweep and plot tools run on a multi-target sweep", True)

    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
