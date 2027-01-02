#!/usr/bin/env python3
"""Plot the relationships in a sweep_grid.py CSV.

The script auto-detects which sweep axes actually vary.  A sweep over several
targets is plotted as altitude error, so different targets are not averaged
together.  It writes:

  *_curves.png          response versus each swept axis
  *_heatmaps.png        response surfaces for each pair of swept axes
  *_relationships.png   scatter matrix with correlation coefficients
  *_correlation.png     correlation heatmap

It uses only matplotlib and numpy, so it runs headless:

    python3 plot_sweep.py --csv payload_fill.csv
    python3 plot_sweep.py --csv valve_sweep.csv --outdir plots/valve
"""

import argparse
import csv
import itertools
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

AXES = [
    ("payload_lb", "Payload (lb)"),
    ("initial_ascent_mps", "Initial ascent (m/s)"),
    ("valve_mm", "Effective vent (mm)"),
    ("deadband_mm_s", "Deadband (mm/s)"),
    ("target_km", "Target altitude (km)"),
    ("wind_max_mps", "Max wind (m/s)"),
    ("min_deadband_mm_s", "Min deadband (mm/s)"),
    ("taper_lead_m", "Taper lead (m)"),
    ("taper_m", "Taper span (m)"),
    ("altitude_control_time_s", "Altitude control (s)"),
    ("filter_tau_s", "Filter tau (s)"),
    ("vent_rate_error_full_duty_mms", "Full-duty error (mm/s)"),
]

RESPONSES = [
    ("h3_km", "3 h altitude (km)", "target"),
    ("vent_s", "Total vent time (s)", None),
    ("h3_span_km", "Final-30-min altitude span (km)", None),
    ("target_min", "Time to target (min)", None),
]

NUMERIC_COLUMNS = [
    "payload_lb", "payload_kg", "initial_ascent_mps", "valve_mm",
    "deadband_mm_s", "helium_fill_kg", "seed", "target_min", "h2_km",
    "h3_km", "h3_min_km", "h3_max_km", "vent_s", "target_km",
    "wind_max_mps", "min_deadband_mm_s", "taper_lead_m", "taper_m",
    "altitude_control_time_s", "filter_tau_s",
    "vent_rate_error_full_duty_mms",
]


def load_rows(path, default_target_km=23.0):
    rows = []
    with open(path, newline="") as f:
        for raw in csv.DictReader(f):
            row = {}
            for column in NUMERIC_COLUMNS:
                value = raw.get(column)
                if value is None or value == "":
                    continue
                try:
                    row[column] = float(value)
                except ValueError:
                    pass
            row["reached"] = row.get("target_min") is not None
            row["burst"] = str(raw.get("burst", "")).strip().lower() == "true"
            if "h3_km" in row:
                row["h3_error_km"] = row["h3_km"] - row.get("target_km",
                                                           default_target_km)
            if "h3_min_km" in row and "h3_max_km" in row:
                row["h3_span_km"] = row["h3_max_km"] - row["h3_min_km"]
            rows.append(row)
    return rows


def unique_values(rows, key):
    values = sorted({round(row[key], 6) for row in rows if key in row})
    return values


def varying_axes(rows):
    axes = []
    for key, label in AXES:
        values = unique_values(rows, key)
        if len(values) > 1:
            axes.append((key, label, values))
    return axes


def available_responses(rows):
    responses = []
    for key, label, style in RESPONSES:
        if style == "target":
            key, label = altitude_response(rows)
        if any(key in row for row in rows):
            responses.append((key, label, style))
    return responses


def mean_curve(rows, xkey, ykey):
    groups = {}
    for row in rows:
        if xkey not in row or ykey not in row:
            continue
        groups.setdefault(round(row[xkey], 6), []).append(row[ykey])
    xs = sorted(groups)
    counts = [len(groups[x]) for x in xs]
    means = [float(np.mean(groups[x])) for x in xs]
    mins = [float(np.min(groups[x])) for x in xs]
    maxs = [float(np.max(groups[x])) for x in xs]
    return xs, means, mins, maxs, counts


def altitude_response(rows):
    """Use altitude error when the sweep mixes targets, else altitude."""
    if len(unique_values(rows, "target_km")) > 1:
        return "h3_error_km", "3 h altitude error (km)"
    return "h3_km", "3 h altitude (km)"


def plot_curves(rows, axes, responses, outpath, target_km):
    if not axes or not responses:
        return False
    nrows, ncols = len(responses), len(axes)
    fig, axs = plt.subplots(nrows, ncols, figsize=(4.8 * ncols, 3.4 * nrows),
                            squeeze=False, constrained_layout=True)
    for i, (ykey, ylabel, style) in enumerate(responses):
        for j, (xkey, xlabel, xvalues) in enumerate(axes):
            ax = axs[i][j]
            points_x = [row[xkey] for row in rows if xkey in row and ykey in row]
            points_y = [row[ykey] for row in rows if xkey in row and ykey in row]
            ax.scatter(points_x, points_y, s=14, alpha=0.28, color="tab:blue",
                       edgecolors="none")
            xs, means, mins, maxs, counts = mean_curve(rows, xkey, ykey)
            ax.fill_between(xs, mins, maxs, color="tab:blue", alpha=0.15)
            ax.plot(xs, means, "-o", color="tab:blue", markersize=3.5,
                    linewidth=1.4)
            if style == "target":
                ax.axhline(target_km, color="tab:red", linewidth=1.0,
                           linestyle="--", label="target")
                ax.legend(fontsize=8, loc="best")
            if len(xs) > 12:
                ax.tick_params(axis="x", labelrotation=45)
            ax.set_xlabel(xlabel)
            ax.set_ylabel(ylabel)
            ax.grid(alpha=0.25)
            ax.set_title(f"{ylabel} vs {xlabel}", fontsize=10)
    fig.suptitle("Sweep response curves (points: runs, line: mean, band: "
                 "min-max)", fontsize=12)
    fig.savefig(outpath, dpi=150)
    plt.close(fig)
    return True


def response_grid(rows, xkey, ykey, value_key):
    xvalues = unique_values(rows, xkey)
    yvalues = unique_values(rows, ykey)
    grid = np.full((len(yvalues), len(xvalues)), np.nan)
    for i, y in enumerate(yvalues):
        for j, x in enumerate(xvalues):
            values = [row[value_key] for row in rows
                      if abs(row.get(xkey, math.nan) - x) < 1e-9
                      and abs(row.get(ykey, math.nan) - y) < 1e-9
                      and value_key in row]
            if values:
                grid[i, j] = float(np.mean(values))
    return xvalues, yvalues, grid


def plot_heatmaps(rows, axes, outpath):
    pairs = list(itertools.combinations(axes, 2))
    if not pairs:
        return False
    value_plots = [
        altitude_response(rows),
        ("vent_s", "Total vent time (s)"),
        ("reached", "Target reached fraction"),
    ]
    value_plots = [(key, label) for key, label in value_plots
                   if any(key in row for row in rows)]
    fig, axs = plt.subplots(len(value_plots), len(pairs),
                            figsize=(5.2 * len(pairs), 4.0 * len(value_plots)),
                            squeeze=False, constrained_layout=True)
    for i, (value_key, value_label) in enumerate(value_plots):
        for j, ((xkey, xlabel, _), (ykey, ylabel, _)) in enumerate(pairs):
            ax = axs[i][j]
            if value_key == "reached":
                work = []
                for row in rows:
                    if xkey in row and ykey in row:
                        copy = dict(row)
                        copy["reached"] = 1.0 if row["reached"] else 0.0
                        work.append(copy)
                xvalues, yvalues, grid = response_grid(work, xkey, ykey,
                                                       "reached")
            else:
                xvalues, yvalues, grid = response_grid(rows, xkey, ykey,
                                                       value_key)
            if np.all(np.isnan(grid)):
                ax.axis("off")
                continue
            image = ax.imshow(grid, origin="lower", aspect="auto",
                              interpolation="nearest", cmap="viridis")
            ax.set_xticks(range(len(xvalues)))
            ax.set_yticks(range(len(yvalues)))
            ax.set_xticklabels([f"{v:g}" for v in xvalues], rotation=45)
            ax.set_yticklabels([f"{v:g}" for v in yvalues])
            ax.set_xlabel(xlabel)
            ax.set_ylabel(ylabel)
            ax.set_title(f"{value_label}\nmean over seeds/other axes",
                         fontsize=10)
            fig.colorbar(image, ax=ax, shrink=0.9)
            if grid.size <= 100 and not np.all(np.isnan(grid)):
                for yi in range(len(yvalues)):
                    for xi in range(len(xvalues)):
                        if not math.isnan(grid[yi, xi]):
                            ax.text(xi, yi, f"{grid[yi, xi]:.3g}",
                                    ha="center", va="center", fontsize=7,
                                    color="white" if grid[yi, xi] < np.nanmean(grid) else "black")
    fig.suptitle("Sweep response surfaces", fontsize=12)
    fig.savefig(outpath, dpi=150)
    plt.close(fig)
    return True


def relationship_columns(rows):
    order = ([key for key, _ in AXES]
             + ["helium_fill_kg", altitude_response(rows)[0], "vent_s",
                "target_min"])
    columns = []
    for key in order:
        values = [row[key] for row in rows if key in row]
        if len(values) >= 2 and len(set(round(v, 6) for v in values)) > 1:
            columns.append(key)
    return columns


def plot_relationships(rows, outpath):
    columns = relationship_columns(rows)
    if len(columns) < 2:
        return False
    n = len(columns)
    fig, axs = plt.subplots(n, n, figsize=(2.8 * n, 2.8 * n),
                            constrained_layout=True)
    reached = np.array([row["reached"] for row in rows])
    colors = np.where(reached, "tab:green", "tab:orange")
    for i, ykey in enumerate(columns):
        for j, xkey in enumerate(columns):
            ax = axs[i][j]
            index = [k for k, row in enumerate(rows)
                     if xkey in row and ykey in row]
            pairs = [(rows[k][xkey], rows[k][ykey]) for k in index]
            if i == j:
                values = [y for _, y in pairs]
                ax.hist(values, bins=20, color="tab:blue", alpha=0.75)
            elif i > j:
                xs = [x for x, _ in pairs]
                ys = [y for _, y in pairs]
                ax.scatter(xs, ys, s=8, alpha=0.35,
                           c=[colors[k] for k in index], edgecolors="none")
            else:
                xs = [x for x, _ in pairs]
                ys = [y for _, y in pairs]
                if len(xs) >= 2:
                    corr = np.corrcoef(xs, ys)[0, 1]
                    ax.text(0.5, 0.5, f"r = {corr:.2f}", ha="center",
                            va="center", transform=ax.transAxes, fontsize=11)
                ax.set_xticks([])
                ax.set_yticks([])
                ax.set_facecolor("#f4f4f4")
            if i == n - 1:
                ax.set_xlabel(xkey.replace("_", " "))
            if j == 0:
                ax.set_ylabel(ykey.replace("_", " "))
    fig.suptitle("Sweep relationships (green: target reached, orange: missed)",
                 fontsize=12)
    fig.savefig(outpath, dpi=150)
    plt.close(fig)
    return True


def plot_correlation(rows, outpath):
    columns = relationship_columns(rows)
    if len(columns) < 2:
        return False
    matrix = np.full((len(columns), len(columns)), np.nan)
    for i, ykey in enumerate(columns):
        for j, xkey in enumerate(columns):
            pairs = [(row[xkey], row[ykey]) for row in rows
                     if xkey in row and ykey in row]
            xs = [x for x, _ in pairs]
            ys = [y for _, y in pairs]
            if len(xs) >= 2 and np.std(xs) > 0 and np.std(ys) > 0:
                matrix[i, j] = np.corrcoef(xs, ys)[0, 1]
    fig, ax = plt.subplots(figsize=(1.2 * len(columns) + 3,
                                    1.0 * len(columns) + 2),
                           constrained_layout=True)
    image = ax.imshow(matrix, vmin=-1, vmax=1, cmap="coolwarm")
    ax.set_xticks(range(len(columns)))
    ax.set_yticks(range(len(columns)))
    ax.set_xticklabels([c.replace("_", " ") for c in columns], rotation=45,
                       ha="right")
    ax.set_yticklabels([c.replace("_", " ") for c in columns])
    for i in range(len(columns)):
        for j in range(len(columns)):
            if not math.isnan(matrix[i, j]):
                ax.text(j, i, f"{matrix[i, j]:.2f}", ha="center", va="center",
                        fontsize=8,
                        color="white" if abs(matrix[i, j]) > 0.55 else "black")
    fig.colorbar(image, ax=ax, shrink=0.8, label="Pearson r")
    ax.set_title("Correlation between sweep variables")
    fig.savefig(outpath, dpi=150)
    plt.close(fig)
    return True


def main():
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--csv", required=True, help="sweep_grid.py CSV")
    parser.add_argument("--outdir", default="plots",
                        help="output directory (default: plots)")
    parser.add_argument("--prefix", default=None,
                        help="output filename prefix (default: CSV stem)")
    parser.add_argument("--target-km", type=float, default=None,
                        help="target line; default is the CSV's target_km, "
                             "or 23 if the column is missing")
    parser.add_argument("--no-curves", action="store_true")
    parser.add_argument("--no-heatmaps", action="store_true")
    parser.add_argument("--no-relationships", action="store_true")
    parser.add_argument("--no-correlation", action="store_true")
    args = parser.parse_args()

    rows = load_rows(args.csv, 23.0 if args.target_km is None
                     else args.target_km)
    if not rows:
        raise SystemExit(f"no rows found in {args.csv}")

    os.makedirs(args.outdir, exist_ok=True)
    stem = args.prefix or os.path.splitext(os.path.basename(args.csv))[0]
    axes = varying_axes(rows)
    targets = unique_values(rows, "target_km")
    target_km = args.target_km
    if len(targets) > 1:
        target_km = 0.0  # curves show altitude error
    elif target_km is None:
        target_km = targets[0] if targets else 23.0
    responses = available_responses(rows)

    if not axes:
        print("note: no varying sweep axis found; only relationship plots will "
              "be written")

    written = []
    if not args.no_curves:
        path = os.path.join(args.outdir, f"{stem}_curves.png")
        if plot_curves(rows, axes, responses, path, target_km):
            written.append(path)
    if not args.no_heatmaps:
        path = os.path.join(args.outdir, f"{stem}_heatmaps.png")
        if plot_heatmaps(rows, axes, path):
            written.append(path)
    if not args.no_relationships:
        path = os.path.join(args.outdir, f"{stem}_relationships.png")
        if plot_relationships(rows, path):
            written.append(path)
    if not args.no_correlation:
        path = os.path.join(args.outdir, f"{stem}_correlation.png")
        if plot_correlation(rows, path):
            written.append(path)

    if not written:
        print("nothing to plot")
        return
    for path in written:
        print(path)


if __name__ == "__main__":
    main()
