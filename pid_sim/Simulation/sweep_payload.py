#!/usr/bin/env python3
"""Sweep payload mass through the balloon simulation.

This is the older payload-only helper.  For independent payload, fill-rate,
and valve sweeps use sweep_grid.py instead.

The script reads sim.c, substitutes only PAYLOAD_MASS_KG (and optionally
VENT_VALVE_DIAMETER_M), compiles each variant in a temporary directory, and
runs it with several deterministic seeds.  The repository's sim.c and
sim_output.csv are left untouched.

Example:
    python3 sweep_payload.py --min-lb 10 --max-lb 16 --runs 5
    python3 sweep_payload.py --valve-mm 18 --csv sweep_18mm.csv
"""

import argparse
import csv
import os
import re
import subprocess
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SIM_C = os.path.join(HERE, "sim.c")
LB_TO_KG = 0.45359237


def replace_define(source, name, value):
    pattern = rf"#define {name} [^\s/]+"
    source, count = re.subn(pattern, f"#define {name} {value}", source)
    if count != 1:
        raise RuntimeError(f"expected one definition of {name}, found {count}")
    return source


def parse_output(text):
    def number(pattern, cast=float):
        match = re.search(pattern, text)
        return cast(match.group(1)) if match else None

    h2_m = number(r"Altitude at 2 hours: (-?\d+) m", int)
    h3_m = number(r"Altitude at 3 hours: (-?\d+) m", int)
    return {
        "target_min": number(r"Target altitude of \d+ m reached at (\d+) min", int),
        "h2_km": None if h2_m is None else h2_m / 1000.0,
        "h3_km": None if h3_m is None else h3_m / 1000.0,
        "vent_s": number(r"Total vent time: ([\d.]+) s", float),
        "burst": "Balloon burst" in text,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--min-lb", type=float, default=10.0)
    parser.add_argument("--max-lb", type=float, default=16.0)
    parser.add_argument("--step-lb", type=float, default=1.0)
    parser.add_argument("--runs", type=int, default=5,
                        help="number of seeds per payload")
    parser.add_argument("--seed-base", type=int, default=1)
    parser.add_argument("--valve-mm", type=float, default=None,
                        help="override VENT_VALVE_DIAMETER_M for the sweep")
    parser.add_argument("--csv", default=os.path.join(HERE, "payload_sweep.csv"))
    args = parser.parse_args()

    with open(SIM_C) as f:
        base = f.read()

    if args.valve_mm is not None:
        base = replace_define(base, "VENT_VALVE_DIAMETER_M", args.valve_mm / 1000.0)

    payloads = []
    lb = args.min_lb
    while lb <= args.max_lb + 1e-9:
        payloads.append(lb)
        lb += args.step_lb

    rows = []
    with tempfile.TemporaryDirectory(prefix="balloon_sweep_") as build:
        for lb in payloads:
            kg = lb * LB_TO_KG
            source = replace_define(base, "PAYLOAD_MASS_KG", f"{kg:.8f}")
            cpath = os.path.join(build, f"sim_{lb:g}lb.c")
            opath = os.path.join(build, f"sim_{lb:g}lb.out")
            with open(cpath, "w") as f:
                f.write(source)
            subprocess.run(
                ["gcc", "-O2", cpath, "-I", HERE, "-o", opath, "-lm"],
                check=True,
            )

            for run in range(args.runs):
                seed = args.seed_base + run
                proc = subprocess.run(
                    [opath, str(seed)], capture_output=True, text=True,
                )
                result = parse_output(proc.stdout)
                result.update({"payload_lb": lb, "payload_kg": kg, "seed": seed})
                rows.append(result)

    print(f"{'lb':>5} {'kg':>7} {'target min':>12} {'2 h km':>8} "
          f"{'3 h km':>8} {'vent s':>8}")
    for lb in payloads:
        subset = [r for r in rows if r["payload_lb"] == lb]

        def span(key):
            values = [r[key] / 1000 if key.endswith("_km") else r[key]
                      for r in subset if r[key] is not None]
            if not values:
                return "missed"
            return f"{min(values):g}-{max(values):g}"

        print(f"{lb:5g} {lb * LB_TO_KG:7.2f} {span('target_min'):>12} "
              f"{span('h2_km'):>8} {span('h3_km'):>8} {span('vent_s'):>8}")

    fieldnames = ["payload_lb", "payload_kg", "seed", "target_min", "h2_km",
                  "h3_km", "vent_s", "burst"]
    with open(args.csv, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    print(f"\nwrote {args.csv}")


if __name__ == "__main__":
    main()
