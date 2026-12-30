#!/usr/bin/env python3
"""Plot one arbitrary relationship from a simulation or sweep CSV.

This is the ad-hoc companion to plot_sweep.py.  Pick any numeric columns:

    python3 plot_xy.py --csv sweep_grid.csv \
        --x initial_ascent_mps --y h3_km --color payload_lb

    python3 plot_xy.py --csv sim_output.csv \
        --x "Balloon Volume (m3)" --y "Ascent Rate (mm/s)" --agg mean

    python3 plot_xy.py --csv valve_sweep.csv \
        --x valve_mm --y vent_s --agg median --fit
"""

import argparse
import csv
import os
import sys

import matplotlib
if "--show" not in sys.argv:
    matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def parse_float(value):
    if value is None:
        return None
    value = value.strip()
    if value == "":
        return None
    try:
        return float(value)
    except ValueError:
        return None


def load_csv(path):
    rows = []
    with open(path, newline="") as f:
        for raw in csv.DictReader(f):
            rows.append(raw)
    return rows


def numeric_column(rows, key):
    values = [parse_float(row.get(key)) for row in rows]
    return all(value is not None for value in values)


def series(rows, key):
    return [parse_float(row.get(key)) for row in rows]


def categorical_colors(values):
    unique = []
    for value in values:
        if value not in unique:
            unique.append(value)
    cmap = plt.get_cmap("tab10")
    mapping = {value: cmap(i % 10) for i, value in enumerate(unique)}
    return [mapping[value] for value in values], mapping


def aggregate(xs, ys, mode):
    groups = {}
    for x, y in zip(xs, ys):
        groups.setdefault(x, []).append(y)
    xout = sorted(groups)
    if mode == "median":
        yout = [float(np.median(groups[x])) for x in xout]
    else:
        yout = [float(np.mean(groups[x])) for x in xout]
    ymin = [float(np.min(groups[x])) for x in xout]
    ymax = [float(np.max(groups[x])) for x in xout]
    return xout, yout, ymin, ymax


def linear_fit(xs, ys):
    xs = np.asarray(xs, dtype=float)
    ys = np.asarray(ys, dtype=float)
    if len(xs) < 2 or np.std(xs) == 0:
        return None
    slope, intercept = np.polyfit(xs, ys, 1)
    predicted = slope * xs + intercept
    residual = ys - predicted
    ss_res = float(np.sum(residual ** 2))
    ss_tot = float(np.sum((ys - np.mean(ys)) ** 2))
    r2 = 1.0 - ss_res / ss_tot if ss_tot > 0 else 0.0
    return slope, intercept, r2


def main():
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--csv", required=True)
    parser.add_argument("--x", required=True)
    parser.add_argument("--y", required=True)
    parser.add_argument("--color", default=None,
                        help="numeric color column or categorical column")
    parser.add_argument("--size", default=None,
                        help="numeric marker-size column")
    parser.add_argument("--agg", choices=["none", "mean", "median"],
                        default="none",
                        help="aggregate repeated x values")
    parser.add_argument("--fit", action="store_true",
                        help="draw a least-squares line and R^2")
    parser.add_argument("--out", default=None)
    parser.add_argument("--title", default=None)
    parser.add_argument("--xlabel", default=None)
    parser.add_argument("--ylabel", default=None)
    parser.add_argument("--logx", action="store_true")
    parser.add_argument("--logy", action="store_true")
    parser.add_argument("--alpha", type=float, default=0.45)
    parser.add_argument("--marker-size", type=float, default=18.0)
    parser.add_argument("--cmap", default="viridis")
    parser.add_argument("--show", action="store_true")
    args = parser.parse_args()

    rows = load_csv(args.csv)
    if not rows:
        raise SystemExit(f"no rows in {args.csv}")

    xs = series(rows, args.x)
    ys = series(rows, args.y)

    kept = []
    for index, (x, y) in enumerate(zip(xs, ys)):
        if x is None or y is None:
            continue
        if args.logx and x <= 0:
            continue
        if args.logy and y <= 0:
            continue
        kept.append(index)

    if not kept:
        raise SystemExit("no complete x/y pairs after filtering")

    xs = [xs[i] for i in kept]
    ys = [ys[i] for i in kept]
    kept_rows = [rows[i] for i in kept]

    colors = None
    colorbar_label = None
    categorical_map = None
    numeric_color = False
    if args.color:
        raw_colors = [row.get(args.color) for row in kept_rows]
        if numeric_column(kept_rows, args.color):
            numeric_color = True
            colors = [float(value) for value in raw_colors]
            colorbar_label = args.color
        else:
            colors, categorical_map = categorical_colors(raw_colors)

    sizes = None
    if args.size:
        sizes = [parse_float(row.get(args.size)) for row in kept_rows]
        if any(value is None for value in sizes):
            raise SystemExit(f"column {args.size!r} is not fully numeric")
        sizes = np.asarray(sizes, dtype=float)
        span = sizes.max() - sizes.min()
        sizes = args.marker_size * (0.5 + 1.5 * (sizes - sizes.min()) /
                                    (span if span > 0 else 1.0))
    else:
        sizes = args.marker_size

    fig, ax = plt.subplots(figsize=(8, 5.5), constrained_layout=True)

    if args.agg == "none" or not args.color:
        if colors is not None:
            scatter = ax.scatter(xs, ys, c=colors, s=sizes, alpha=args.alpha,
                                 cmap=args.cmap, edgecolors="none")
            if colorbar_label:
                fig.colorbar(scatter, ax=ax, label=colorbar_label)
        else:
            ax.scatter(xs, ys, s=sizes, alpha=args.alpha, color="tab:blue",
                       edgecolors="none")
    elif numeric_color:
        cmap = plt.get_cmap(args.cmap)
        unique_colors = sorted(set(colors))
        if len(unique_colors) <= 20:
            # A small number of numeric color levels (for example payload
            # values) acts like a set of labeled groups.  Map each level
            # through the colormap and add a colorbar instead of passing a
            # raw float to matplotlib as a color.
            norm = plt.Normalize(vmin=unique_colors[0],
                                 vmax=unique_colors[-1])
            groups = {}
            for x, y, color in zip(xs, ys, colors):
                groups.setdefault(color, []).append((x, y))
            for color_value in unique_colors:
                xg, yg = zip(*groups[color_value])
                xa, ya, ymin, ymax = aggregate(xg, yg, args.agg)
                mapped = cmap(norm(color_value))
                ax.fill_between(xa, ymin, ymax, color=mapped, alpha=0.12)
                ax.plot(xa, ya, "-o", color=mapped, markersize=4)
            scalar = plt.cm.ScalarMappable(norm=norm, cmap=cmap)
            scalar.set_array([])
            fig.colorbar(scalar, ax=ax, label=colorbar_label)
        else:
            # Continuous numeric color: aggregate y by x and color the
            # aggregated points by the mean color value at each x.
            xa, ya, ymin, ymax = aggregate(xs, ys, args.agg)
            color_groups = {}
            for x, color in zip(xs, colors):
                color_groups.setdefault(x, []).append(color)
            mean_colors = [float(np.mean(color_groups[x])) for x in xa]
            ax.fill_between(xa, ymin, ymax, color="tab:blue", alpha=0.15)
            ax.plot(xa, ya, "-", color="tab:blue", linewidth=0.8, alpha=0.6)
            scatter = ax.scatter(xa, ya, c=mean_colors, cmap=args.cmap,
                                 s=args.marker_size, edgecolors="none",
                                 zorder=3)
            fig.colorbar(scatter, ax=ax, label=colorbar_label)
    else:
        # Categorical color: aggregate separately for each color group.
        groups = {}
        for x, y, color in zip(xs, ys, colors):
            groups.setdefault(color, []).append((x, y))
        for color, pairs in groups.items():
            xg, yg = zip(*pairs)
            xa, ya, ymin, ymax = aggregate(xg, yg, args.agg)
            ax.fill_between(xa, ymin, ymax, color=color, alpha=0.12)
            ax.plot(xa, ya, "-o", color=color, markersize=4)

    if args.agg != "none" and not args.color:
        xa, ya, ymin, ymax = aggregate(xs, ys, args.agg)
        ax.fill_between(xa, ymin, ymax, color="tab:blue", alpha=0.15,
                        label="min-max")
        ax.plot(xa, ya, "-o", color="tab:blue", markersize=4,
                label=f"{args.agg} by {args.x}")

    if args.fit:
        fit = linear_fit(xs, ys)
        if fit is not None:
            slope, intercept, r2 = fit
            order = np.argsort(xs)
            xfit = np.asarray(xs)[order]
            yfit = slope * xfit + intercept
            ax.plot(xfit, yfit, "--", color="tab:red", linewidth=1.3)
            ax.text(0.02, 0.98,
                    f"y = {slope:.4g}x + {intercept:.4g}\nR² = {r2:.3f}",
                    transform=ax.transAxes, ha="left", va="top", fontsize=9,
                    bbox=dict(boxstyle="round", facecolor="white", alpha=0.8))

    if categorical_map is not None:
        handles = [plt.Line2D([], [], marker="o", linestyle="",
                              color=color, label=str(value))
                   for value, color in categorical_map.items()]
        ax.legend(handles=handles, title=args.color, fontsize=8,
                  title_fontsize=9)

    ax.set_xlabel(args.xlabel or args.x)
    ax.set_ylabel(args.ylabel or args.y)
    ax.set_title(args.title or f"{args.y} vs {args.x}")
    ax.grid(alpha=0.25)
    if args.logx:
        ax.set_xscale("log")
    if args.logy:
        ax.set_yscale("log")

    out = args.out
    if out is None:
        stem = os.path.splitext(os.path.basename(args.csv))[0]
        safe_x = args.x.replace(" ", "_").replace("/", "_")
        safe_y = args.y.replace(" ", "_").replace("/", "_")
        out = f"{stem}_{safe_x}_vs_{safe_y}.png"
    fig.savefig(out, dpi=150)
    print(out)
    if args.show:
        plt.show()
    plt.close(fig)


if __name__ == "__main__":
    main()
