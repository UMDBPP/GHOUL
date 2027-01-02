#!/usr/bin/env python3
"""Sweep balloon conditions and controller settings.

The simulator reads its configuration from compile-time definitions. This
script substitutes sweep values into temporary copies, compiles each case,
and runs it with fixed seeds. The repository's sim.c and sim_output.csv are
untouched.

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

    # Compare stable holds from 18 km through 30 km
    python3 sweep_grid.py --target-km 18,20,23,25,27,30 \
        --wind-max-mps 0,0.5,1,1.5 \
        --payload-lb 10,14,16 --ascent-mps 4.5,5.8,7 \
        --deadband 1400,1600,2000 --min-deadband 25,50,100 --runs 3 \
        --csv controller_tuning.csv
"""

import argparse
import csv
import itertools
import math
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
    """Return final-30-minute altitude range/mean and the initial helium fill."""
    if not os.path.exists(csv_path):
        return None, None, None, None
    with open(csv_path) as f:
        lines = f.read().splitlines()
    if len(lines) < 2:
        return None, None, None, None
    header = next(csv.reader([lines[0]]))
    time_col = header.index("Time (s)")
    altitude_col = header.index("Altitude (mm)")
    fill_kg = float(lines[1].split(",")[header.index("Helium Mass (kg)")])
    cutoff = float(lines[-1].split(",")[time_col]) - 30 * 60
    # Walk back from the end: only the final window is needed, and parsing the
    # whole file dominated the run time of a sweep.
    altitudes = []
    for line in reversed(lines[1:]):
        fields = line.split(",")
        if float(fields[time_col]) < cutoff:
            break
        altitudes.append(int(fields[altitude_col]) / 1e6)
    return (min(altitudes), max(altitudes), statistics.fmean(altitudes),
            fill_kg)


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
    (case_index, payload_lb, ascent_mps, target_km, wind_max_mps, valve_mm,
     deadband, min_deadband, taper_lead_m, taper_m, altitude_control_time_s,
     filter_tau_s, vent_rate_error_full_duty_mms, base, build_dir, runs,
     seed_base, no_csv_metrics) = task

    payload_kg = payload_lb * LB_TO_KG
    ascent_mm_s = int(round(ascent_mps * 1000.0))
    source = replace_define(base, "PAYLOAD_MASS_KG", f"{payload_kg:.8f}")
    source = replace_define(source, "INITIAL_ASCENT_RATE", f"{ascent_mm_s}")
    source = replace_define(source, "WIND_MAX_MPS", f"{wind_max_mps:.6f}")
    source = replace_define(source, "VENT_VALVE_DIAMETER_M",
                            f"{valve_mm / 1000.0:.6f}")
    source = replace_define(source, "FLOAT_ASCENT_RATE_DEADBAND",
                            f"{int(round(deadband))}")
    source = replace_define(source, "FLOAT_ASCENT_RATE_MIN_DEADBAND",
                            f"{int(round(min_deadband))}")
    source = replace_define(source, "FLOAT_TAPER_LEAD_M",
                            f"{int(round(taper_lead_m))}")
    source = replace_define(source, "FLOAT_TAPER_M", f"{int(round(taper_m))}")
    source = replace_define(source, "IIR_FILTER_TAU_S", f"{filter_tau_s:.6f}")
    source = replace_define(
        source, "VENT_RATE_ERROR_FULL_DUTY_MMS",
        f"{int(round(vent_rate_error_full_duty_mms))}")
    source = replace_define(source, "ALTITUDE_CONTROL_TIME_S",
                            f"{int(round(altitude_control_time_s))}")
    source, count = re.subn(
        r"int setpoint = \d+ \* 1000;",
        f"int setpoint = {int(round(target_km * 1000.0))} * 1000;",
        source,
    )
    if count != 1:
        raise RuntimeError(f"expected one setpoint definition, found {count}")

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
            h3_min, h3_max, h3_mean, fill_kg = read_csv_metrics(
                os.path.join(case_dir, "sim_output.csv"))
        else:
            h3_min, h3_max, h3_mean, fill_kg = None, None, None, None
        result.update({
            "payload_lb": payload_lb,
            "payload_kg": payload_kg,
            "initial_ascent_mps": ascent_mps,
            "target_km": target_km,
            "wind_max_mps": wind_max_mps,
            "valve_mm": valve_mm,
            "deadband_mm_s": deadband,
            "min_deadband_mm_s": min_deadband,
            "taper_lead_m": taper_lead_m,
            "taper_m": taper_m,
            "altitude_control_time_s": altitude_control_time_s,
            "filter_tau_s": filter_tau_s,
            "vent_rate_error_full_duty_mms":
                vent_rate_error_full_duty_mms,
            "helium_fill_kg": fill_kg,
            "seed": seed,
            "h3_min_km": h3_min,
            "h3_max_km": h3_max,
            "h3_mean_km": h3_mean,
        })
        result["stable_hold"] = (
            result["target_min"] is not None
            and not result["burst"]
            and h3_min is not None
            and h3_max is not None
            and h3_mean is not None
            and abs(h3_mean - target_km) <= 0.5
            and h3_max - h3_min <= 1.0
        ) if h3_min is not None else None
        case_rows.append((case_index, run, result))
    return case_rows


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--payload-lb", type=parse_axis, default=parse_axis("10:16:0.5"),
                        help="payload axis, default 10:16:0.5 lb")
    parser.add_argument("--ascent-mps", type=parse_axis, default=parse_axis("4:7:0.1"),
                        help="initial ascent-rate axis, default 4:7:0.1 m/s")
    parser.add_argument("--target-km", type=parse_axis, default=None,
                        help="target altitude axis in km; default uses sim.c")
    parser.add_argument("--wind-max-mps", type=parse_axis, default=None,
                        help="maximum absolute wind target in m/s; default "
                             "uses sim.c")
    parser.add_argument("--valve-mm", type=parse_axis, default=None,
                        help="effective vent diameter axis; default uses sim.c")
    parser.add_argument("--deadband", type=parse_axis, default=None,
                        help="FLOAT_ASCENT_RATE_DEADBAND axis (mm/s), used "
                             "well below the target; default uses sim.c")
    parser.add_argument("--min-deadband", type=parse_axis, default=None,
                        help="deadband axis (mm/s) at the end of the taper; "
                             "default uses sim.c")
    parser.add_argument("--taper-lead-m", type=parse_axis, default=None,
                        help="distance below target where the deadband starts "
                             "to shrink (m); default uses sim.c")
    parser.add_argument("--taper-m", type=parse_axis, default=None,
                        help="altitude span of the deadband taper (m, > 0); "
                             "default uses sim.c")
    parser.add_argument("--altitude-control-time-s", type=parse_axis,
                        default=None,
                        help="altitude-error-to-ascent-rate time constant; "
                             "default uses sim.c")
    parser.add_argument("--filter-tau-s", type=parse_axis, default=None,
                        help="ascent-rate IIR filter time constant in seconds; "
                             "default uses sim.c")
    parser.add_argument("--vent-rate-error-full-duty-mms", type=parse_axis,
                        default=None,
                        help="rate error in mm/s that produces maximum vent "
                             "pulse density; default uses sim.c")
    parser.add_argument("--runs", type=int, default=1,
                        help="number of fixed seeds per case")
    parser.add_argument("--seed-base", type=int, default=1)
    parser.add_argument("--jobs", type=int, default=0,
                        help="parallel worker processes (0 = one per CPU)")
    parser.add_argument("--csv", default=os.path.join(HERE, "sweep_grid.csv"))
    parser.add_argument("--no-csv-metrics", action="store_true",
                        help="skip reading each case's sim_output.csv")
    args = parser.parse_args()
    if (args.altitude_control_time_s is not None
            and any(value <= 0 or not value.is_integer()
                    for value in args.altitude_control_time_s)):
        parser.error(
            "--altitude-control-time-s values must be positive whole seconds")
    if (args.filter_tau_s is not None
            and any(value <= 0 or not math.isfinite(value)
                    for value in args.filter_tau_s)):
        parser.error("--filter-tau-s values must be positive and finite")
    if (args.vent_rate_error_full_duty_mms is not None
            and any(value <= 0 or not value.is_integer()
                    for value in args.vent_rate_error_full_duty_mms)):
        parser.error(
            "--vent-rate-error-full-duty-mms values must be positive "
            "whole numbers")

    if args.taper_m is not None and any(v < 1 for v in args.taper_m):
        parser.error("--taper-m values must be at least 1")

    with open(SIM_C) as f:
        base = f.read()

    def axis_or_default(values, name):
        if values is not None:
            return values
        match = re.search(rf"#define {name} ([^\s/]+)", base)
        if match is None:
            raise RuntimeError(f"could not read {name} from sim.c")
        return [float(match.group(1))]

    valve_source = re.search(r"#define VENT_VALVE_DIAMETER_M ([^\s/]+)", base)
    if valve_source is None:
        raise RuntimeError("could not read VENT_VALVE_DIAMETER_M from sim.c")
    default_valve_mm = float(valve_source.group(1)) * 1000.0
    valves = args.valve_mm if args.valve_mm is not None else [default_valve_mm]

    target_source = re.search(r"int setpoint = (\d+) \* 1000;", base)
    if target_source is None:
        raise RuntimeError("could not read setpoint from sim.c")
    default_target_km = int(target_source.group(1)) / 1000.0
    targets = args.target_km if args.target_km is not None else [default_target_km]

    wind_source = re.search(r"#define WIND_MAX_MPS ([^\s/]+)", base)
    if wind_source is None:
        raise RuntimeError("could not read WIND_MAX_MPS from sim.c")
    default_wind_max_mps = float(wind_source.group(1))
    wind_values = (args.wind_max_mps if args.wind_max_mps is not None
                   else [default_wind_max_mps])

    deadbands = axis_or_default(args.deadband, "FLOAT_ASCENT_RATE_DEADBAND")
    min_deadbands = axis_or_default(args.min_deadband,
                                    "FLOAT_ASCENT_RATE_MIN_DEADBAND")
    taper_leads = axis_or_default(args.taper_lead_m, "FLOAT_TAPER_LEAD_M")
    tapers = axis_or_default(args.taper_m, "FLOAT_TAPER_M")
    control_times = axis_or_default(args.altitude_control_time_s,
                                    "ALTITUDE_CONTROL_TIME_S")
    filter_tau_values = axis_or_default(args.filter_tau_s, "IIR_FILTER_TAU_S")
    pulse_scale_values = axis_or_default(args.vent_rate_error_full_duty_mms,
                                         "VENT_RATE_ERROR_FULL_DUTY_MMS")

    cases = list(itertools.product(
        args.payload_lb, args.ascent_mps, targets, wind_values, valves,
        deadbands, min_deadbands, taper_leads, tapers, control_times,
        filter_tau_values, pulse_scale_values))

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
        tasks = [(case_index, *case, base, build, args.runs, args.seed_base,
                  args.no_csv_metrics)
                 for case_index, case in enumerate(cases)]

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
    rows.sort(key=lambda r: (r["target_km"], r["wind_max_mps"],
                             r["payload_lb"], r["initial_ascent_mps"],
                             r["valve_mm"], r["deadband_mm_s"],
                             r["min_deadband_mm_s"], r["taper_lead_m"],
                             r["taper_m"],
                             r["altitude_control_time_s"], r["filter_tau_s"],
                             r["vent_rate_error_full_duty_mms"],
                             r["seed"]))

    fieldnames = ["target_km", "wind_max_mps", "payload_lb", "payload_kg",
                  "initial_ascent_mps", "valve_mm", "deadband_mm_s",
                  "min_deadband_mm_s", "taper_lead_m", "taper_m",
                  "altitude_control_time_s", "filter_tau_s",
                  "vent_rate_error_full_duty_mms", "helium_fill_kg", "seed",
                  "target_min", "h2_km", "h3_km", "h3_min_km", "h3_max_km",
                  "h3_mean_km", "vent_s", "burst", "stable_hold"]
    with open(args.csv, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)

    print(f"\nwrote {args.csv} ({len(rows)} runs)\n")

    # Aggregate by payload and by fill rate.  These are the two axes the
    # control response is being judged against.
    def aggregate(label, key, values):
        print(f"by {label}")
        print(f"{label:>14} {'reach':>7} {'stable':>8} {'h3 mean':>9} "
              f"{'h3 range':>15} {'vent mean':>10} {'vent range':>15}")
        for value in values:
            subset = [r for r in rows if abs(r[key] - value) < 1e-9]
            reached = sum(1 for r in subset if r["target_min"] is not None)
            stable = sum(1 for r in subset if r["stable_hold"] is True)
            h3 = [r["h3_km"] for r in subset if r["h3_km"] is not None]
            vent = [r["vent_s"] for r in subset if r["vent_s"] is not None]
            stable_summary = (f"{stable}/{len(subset)}"
                              if not args.no_csv_metrics
                              else "n/a")
            print(f"{value:14.2f} {reached:3d}/{len(subset):<3d} "
                  f"{stable_summary:>8} {fmt_mean(h3, ' km'):>9} "
                  f"{fmt_range(h3, ' km'):>15} "
                  f"{fmt_mean(vent, ' s'):>10} {fmt_range(vent, ' s'):>15}")

    aggregate("payload (lb)", "payload_lb", args.payload_lb)
    print()
    aggregate("ascent (m/s)", "initial_ascent_mps", args.ascent_mps)
    if len(targets) > 1:
        print()
        aggregate("target (km)", "target_km", targets)
    if len(wind_values) > 1:
        print()
        aggregate("wind max (m/s)", "wind_max_mps", wind_values)
    if len(valves) > 1:
        print()
        aggregate("valve (mm)", "valve_mm", valves)
    if len(deadbands) > 1:
        print()
        aggregate("deadband (mm/s)", "deadband_mm_s", deadbands)
    if len(min_deadbands) > 1:
        print()
        aggregate("min deadband (mm/s)", "min_deadband_mm_s", min_deadbands)
    if len(taper_leads) > 1:
        print()
        aggregate("taper lead (m)", "taper_lead_m", taper_leads)
    if len(tapers) > 1:
        print()
        aggregate("taper (m)", "taper_m", tapers)
    if len(control_times) > 1:
        print()
        aggregate("altitude control (s)", "altitude_control_time_s",
                  control_times)
    if len(filter_tau_values) > 1:
        print()
        aggregate("filter tau (s)", "filter_tau_s", filter_tau_values)
    if len(pulse_scale_values) > 1:
        print()
        aggregate("vent full duty (mm/s)",
                  "vent_rate_error_full_duty_mms", pulse_scale_values)

    print("\ncolumns: " + ", ".join(fieldnames))


if __name__ == "__main__":
    main()
