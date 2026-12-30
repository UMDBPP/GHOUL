#!/usr/bin/env python3
"""Sweep payload, initial helium fill, and effective vent diameter.

The simulator reads PAYLOAD_MASS_KG, INITIAL_ASCENT_RATE, and
VENT_VALVE_DIAMETER_M from sim.c at compile time.  This script substitutes
those three defines into temporary copies, compiles each case, and runs it
with fixed seeds.  The repository's sim.c and sim_output.csv are untouched.

Axes accept a single value, a comma-separated list, or a range written as
``lo:hi:step``.

Examples:
    # Full payload/fill grid at the default valve, using all CPUs
    python3 sweep_grid.py --runs 10 --csv payload_fill.csv

    # Limit to four worker processes
    python3 sweep_grid.py --runs 2 --jobs 4 --csv payload_fill.csv

    # A valve-diameter sweep at the nominal 14 lb / 5.8 m/s point
    python3 sweep_grid.py --payload-lb 14 --ascent-mps 5.8 \
        --valve-mm 16:40:2 --runs 3 --csv valve_sweep.csv

    # Controller deadband sweep at the default 32 mm valve
    python3 sweep_grid.py --payload-lb 14 --ascent-mps 5.8 --valve-mm 32 \
        --deadband 200:1600:200 --runs 3 --csv deadband_sweep.csv

    # A small 2-D valve/payload map at one fill rate
    python3 sweep_grid.py --payload-lb 10:16:1 --ascent-mps 5.8 \
        --valve-mm 16,20,24,28,32,36 --runs 1 --csv valve_payload.csv
"""

import argparse
import csv
import os
import re
import statistics
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor, as_completed

HERE = os.path.dirname(os.path.abspath(__file__))
SIM_C = os.path.join(HERE, "sim.c")
LB_TO_KG = 0.45359237


def parse_axis(text):
    """Turn '10:16:0.5', '14', or '10,12,14' into a sorted list of floats."""
    text = text.strip()
    if ":" in text:
        parts = text.split(":")
        if len(parts) != 3:
            raise argparse.ArgumentTypeError(f"bad range {text!r}")
        lo, hi, step = (float(p) for p in parts)
        if step <= 0:
            raise argparse.ArgumentTypeError("range step must be positive")
        values = []
        value = lo
        while value <= hi + 1e-9:
            values.append(round(value, 6))
            value += step
        return values
    return [float(part) for part in text.split(",") if part.strip()]


def replace_define(source, name, value):
    pattern = rf"#define {name} ([^\s/]+)"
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
        "target_min": number(r"Target altitude of \d+ m reached at (\d+) min",
                             int),
        "h2_km": None if h2_m is None else h2_m / 1000.0,
        "h3_km": None if h3_m is None else h3_m / 1000.0,
        "vent_s": number(r"Total vent time: ([\d.]+) s"),
        "burst": "Balloon burst" in text,
    }


def read_csv_metrics(csv_path):
    """Return final-30-minute altitude range and the initial helium fill."""
    if not os.path.exists(csv_path):
        return None, None, None
    altitudes = []
    fill_kg = None
    with open(csv_path, newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            if fill_kg is None:
                try:
                    fill_kg = float(row["Helium Mass (kg)"])
                except (KeyError, ValueError):
                    pass
            try:
                t = float(row["Time (s)"])
            except (KeyError, ValueError):
                continue
            if t >= 2.5 * 60 * 60:
                altitudes.append(int(row["Altitude (mm)"]) / 1e6)
    if not altitudes:
        return None, None, fill_kg
    return min(altitudes), max(altitudes), fill_kg


def fmt_range(values, unit=""):
    values = [v for v in values if v is not None]
    if not values:
        return "none"
    return f"{min(values):.2f}-{max(values):.2f}{unit}"


def fmt_mean(values, unit=""):
    values = [v for v in values if v is not None]
    if not values:
        return "none"
    return f"{statistics.mean(values):.2f}{unit}"


def run_case(task):
    """Compile and run one sweep case.  Runs in a worker thread."""
    (case_index, payload_lb, ascent_mps, valve_mm, deadband, base, build_dir,
     runs, seed_base, no_csv_metrics) = task

    payload_kg = payload_lb * LB_TO_KG
    ascent_mm_s = int(round(ascent_mps * 1000.0))
    source = replace_define(base, "PAYLOAD_MASS_KG", f"{payload_kg:.8f}")
    source = replace_define(source, "INITIAL_ASCENT_RATE", f"{ascent_mm_s}")
    source = replace_define(source, "VENT_VALVE_DIAMETER_M",
                            f"{valve_mm / 1000.0:.6f}")
    source = replace_define(source, "FLOAT_ASCENT_RATE_DEADBAND",
                            f"{int(round(deadband))}")

    case_dir = os.path.join(build_dir, f"case_{case_index:04d}")
    os.makedirs(case_dir, exist_ok=True)
    cpath = os.path.join(case_dir, "sim.c")
    opath = os.path.join(case_dir, "sim.out")
    with open(cpath, "w") as f:
        f.write(source)
    subprocess.run(["gcc", "-O2", cpath, "-I", HERE, "-o", opath, "-lm"],
                   check=True, capture_output=True, text=True)

    case_rows = []
    for run in range(runs):
        seed = seed_base + run
        proc = subprocess.run([opath, str(seed)], cwd=case_dir,
                              capture_output=True, text=True)
        result = parse_output(proc.stdout)
        if not no_csv_metrics:
            h3_min, h3_max, fill_kg = read_csv_metrics(
                os.path.join(case_dir, "sim_output.csv"))
        else:
            h3_min, h3_max, fill_kg = None, None, None
        result.update({
            "payload_lb": payload_lb,
            "payload_kg": payload_kg,
            "initial_ascent_mps": ascent_mps,
            "valve_mm": valve_mm,
            "deadband_mm_s": deadband,
            "helium_fill_kg": fill_kg,
            "seed": seed,
            "h3_min_km": h3_min,
            "h3_max_km": h3_max,
        })
        case_rows.append((case_index, run, result))
    return case_rows


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--payload-lb", type=parse_axis, default=parse_axis("10:16:0.5"),
                        help="payload axis, default 10:16:0.5 lb")
    parser.add_argument("--ascent-mps", type=parse_axis, default=parse_axis("4:7:0.1"),
                        help="initial ascent-rate axis, default 4:7:0.1 m/s")
    parser.add_argument("--valve-mm", type=parse_axis, default=None,
                        help="effective vent diameter axis; default uses sim.c")
    parser.add_argument("--deadband", type=parse_axis, default=None,
                        help="FLOAT_ASCENT_RATE_DEADBAND axis (mm/s); "
                             "default uses sim.c")
    parser.add_argument("--runs", type=int, default=1,
                        help="number of fixed seeds per case")
    parser.add_argument("--seed-base", type=int, default=1)
    parser.add_argument("--jobs", type=int, default=0,
                        help="parallel worker processes (0 = one per CPU)")
    parser.add_argument("--csv", default=os.path.join(HERE, "sweep_grid.csv"))
    parser.add_argument("--no-csv-metrics", action="store_true",
                        help="skip reading each case's sim_output.csv")
    args = parser.parse_args()

    with open(SIM_C) as f:
        base = f.read()

    valve_source = re.search(r"#define VENT_VALVE_DIAMETER_M ([^\s/]+)", base)
    if valve_source is None:
        raise RuntimeError("could not read VENT_VALVE_DIAMETER_M from sim.c")
    default_valve_mm = float(valve_source.group(1)) * 1000.0
    valves = args.valve_mm if args.valve_mm is not None else [default_valve_mm]

    deadband_source = re.search(
        r"#define FLOAT_ASCENT_RATE_DEADBAND ([^\s/]+)", base)
    if deadband_source is None:
        raise RuntimeError("could not read FLOAT_ASCENT_RATE_DEADBAND from sim.c")
    default_deadband = float(deadband_source.group(1))
    deadbands = args.deadband if args.deadband is not None else [default_deadband]

    cases = []
    for payload_lb in args.payload_lb:
        for ascent_mps in args.ascent_mps:
            for valve_mm in valves:
                for deadband in deadbands:
                    cases.append((payload_lb, ascent_mps, valve_mm, deadband))

    jobs = args.jobs if args.jobs > 0 else (os.cpu_count() or 1)
    jobs = max(1, min(jobs, len(cases)))

    rows = []
    total_runs = len(cases) * args.runs
    done = 0
    with tempfile.TemporaryDirectory(prefix="balloon_grid_") as build:
        # Each case compiles once and then runs its seeds.  The work is in
        # subprocesses (gcc + sim.out), so threads in this process are enough
        # to use every core without copying the simulator source between
        # processes.
        tasks = [(case_index, payload_lb, ascent_mps, valve_mm, deadband,
                  base, build, args.runs, args.seed_base, args.no_csv_metrics)
                 for case_index, (payload_lb, ascent_mps, valve_mm, deadband)
                 in enumerate(cases)]

        if jobs == 1:
            results = (run_case(task) for task in tasks)
        else:
            pool = ThreadPoolExecutor(max_workers=jobs)
            futures = [pool.submit(run_case, task) for task in tasks]
            results = (future.result() for future in as_completed(futures))

        try:
            for case_rows in results:
                for _, _, result in case_rows:
                    rows.append(result)
                done += len(case_rows)
                if done % 25 == 0 or done == total_runs:
                    print(f"  {done}/{total_runs} runs", file=sys.stderr,
                          flush=True)
        finally:
            if jobs != 1:
                pool.shutdown(wait=True)

    # Restore a stable row order even though cases finish out of order.
    rows.sort(key=lambda r: (r["payload_lb"], r["initial_ascent_mps"],
                             r["valve_mm"], r["deadband_mm_s"], r["seed"]))

    fieldnames = ["payload_lb", "payload_kg", "initial_ascent_mps", "valve_mm",
                  "deadband_mm_s", "helium_fill_kg", "seed", "target_min",
                  "h2_km", "h3_km", "h3_min_km", "h3_max_km", "vent_s",
                  "burst"]
    with open(args.csv, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)

    print(f"\nwrote {args.csv} ({len(rows)} runs)\n")

    # Aggregate by payload and by fill rate.  These are the two axes the
    # control response is being judged against.
    def aggregate(label, key, values):
        print(f"by {label}")
        print(f"{label:>14} {'reach':>7} {'h3 mean':>9} {'h3 range':>15} "
              f"{'vent mean':>10} {'vent range':>15}")
        for value in values:
            subset = [r for r in rows if abs(r[key] - value) < 1e-9]
            reached = sum(1 for r in subset if r["target_min"] is not None)
            h3 = [r["h3_km"] for r in subset if r["h3_km"] is not None]
            vent = [r["vent_s"] for r in subset if r["vent_s"] is not None]
            print(f"{value:14.2f} {reached:3d}/{len(subset):<3d} "
                  f"{fmt_mean(h3, ' km'):>9} {fmt_range(h3, ' km'):>15} "
                  f"{fmt_mean(vent, ' s'):>10} {fmt_range(vent, ' s'):>15}")

    aggregate("payload (lb)", "payload_lb", args.payload_lb)
    print()
    aggregate("ascent (m/s)", "initial_ascent_mps", args.ascent_mps)
    if len(valves) > 1:
        print()
        aggregate("valve (mm)", "valve_mm", valves)
    if len(deadbands) > 1:
        print()
        aggregate("deadband (mm/s)", "deadband_mm_s", deadbands)

    print("\ncolumns: payload_lb, payload_kg, initial_ascent_mps, valve_mm, "
          "deadband_mm_s, helium_fill_kg, seed, target_min, h2_km, h3_km, "
          "h3_min_km, h3_max_km, vent_s, burst")


if __name__ == "__main__":
    main()
