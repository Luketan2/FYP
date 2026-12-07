"""Shear force vs displacement across the three sample states at 1.4 g/cm3 and
0 N: ice-cemented (plot_icy), icy granular (plot_co2) and dry (the paper's
ambient runs).

One representative run per group, the triplicate run with the median peak, so
the comparison is not buried under nine-odd curves. Each run is processed as
its own figures process it: ice-cemented unsmoothed (brittle drops), icy
granular and dry smoothed, as in the paper.

The ice-cemented runs peak at 10-110 N, the others at 1.5-1.7 N, so on one
linear axis the small ones flatten onto zero. Each figure comes in two layouts:

  comparison_<name>_inset.png     one axis, the 0-2.2 N band repeated as an inset
  comparison_<name>_stacked.png   (a) full scale over (b) the 0-2.2 N band

for <name>:
  ice_cemented_vs_icy_granular    every ice-cemented and icy granular content
  dry_vs_ice                      dry, icy granular and ice-cemented, all at 2 %

No titles: the report's captions carry them.

Usage:
    python plot_ice_comparison.py
"""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import to_rgb

import plot_envelope as pe
import plot_icy as pi
import plot_co2 as pco

PREFIX = "comparison"
X_END = 5.0             # mm, as on the ice-cemented figures
SMALL_TOP = 2.2         # N, the band the inset and panel (b) show
DENSITY = pi.CAMPAIGN_DENSITY
ICE, GRANULAR, DRY = pe.SERIES_COLOURS[2], pe.SERIES_COLOURS[0], pco.DRY_COLOUR


def shade(colour, k):
    """colour lightened towards white by k (0 = as is)."""
    return tuple(c + (1 - c) * k for c in to_rgb(colour))


def median_run(runs):
    return sorted(runs, key=lambda r: r["peak_y"])[len(runs) // 2]


def series():
    """{"ice": {w: run}, "granular": {w: run}, "dry": run}, representative runs."""
    ice = [r for r in pi.load_campaign(pi.ICE_CEMENTED) if not r["clipped"]]
    granular = [pco.load_run(n) for n in pco.RUNS]
    return {"ice": {w: median_run([r for r in ice if r["w"] == w]) for w in sorted({r["w"] for r in ice})},
            "granular": {w: median_run([r for r in granular if r["w"] == w])
                         for w in sorted({r["w"] for r in granular})},
            "dry": median_run(pco.dry_runs())}


def draw(ax, lines, small_only=False):
    for ln in lines:
        r = ln["run"]
        if small_only and r["peak_y"] > SMALL_TOP:
            continue
        keep = r["x"] <= X_END
        ax.plot(r["x"][keep], r["y"][keep], color=ln["colour"], linewidth=1.3, zorder=3,
                label=None if small_only else ln["label"])
        ax.plot(r["peak_x"], r["peak_y"], "o", color=ln["colour"], markeredgecolor="black",
                markeredgewidth=0.8, markersize=5.5 if small_only else 6, zorder=4)
    ax.set_xlim(-1, X_END + 0.1)


def legend(ax):
    handles, labels = ax.get_legend_handles_labels()
    ax.legend(handles, labels, loc="lower center", bbox_to_anchor=(0.5, 1.02), ncol=min(3, len(labels)),
              handlelength=1.8, columnspacing=1.4, borderpad=0.55,
              title=r"LHS-1, $\rho$ = %.1f g/cm$^3$, 0 N" % DENSITY, title_fontsize="medium")


def plot_inset(lines, name):
    fig, ax = plt.subplots(figsize=(7.0, 5.6))
    fig.subplots_adjust(top=0.80)       # the legend sits above the axes, inside the frame
    draw(ax, lines)
    top = max(ln["run"]["peak_y"] for ln in lines)
    ax.set_ylim(-0.03 * top, top * 1.08)
    ax.set_xlabel("Displacement (mm)")
    ax.set_ylabel("Shear Force (N)")
    pe.finish_axes(ax)
    legend(ax)
    # upper right, from 2 mm on: the ice-cemented runs have dropped off their peaks by then
    axin = ax.inset_axes([0.50, 0.40, 0.47, 0.55])
    draw(axin, lines, small_only=True)
    axin.set_ylim(0, SMALL_TOP)
    pe.finish_axes(axin, xbins=6, ybins=5)
    axin.tick_params(labelsize=8.5)
    axin.set_facecolor("white")
    axin.set_ylabel("Shear Force (N)", fontsize=9)
    # the band outlined, without connectors: from a full-width band they only cross the curves
    zoom = ax.indicate_inset_zoom(axin, edgecolor="#606060", linewidth=0.8)
    for line in getattr(zoom, "connectors", None) or zoom[1]:
        line.set_visible(False)
    pe.save(fig, PREFIX, name + "_inset")
    plt.close(fig)


def plot_stacked(lines, name):
    fig, (ax, axs) = plt.subplots(2, 1, figsize=(7.0, 7.0), sharex=True,
                                  gridspec_kw={"height_ratios": [1.5, 1], "hspace": 0.08})
    draw(ax, lines)
    top = max(ln["run"]["peak_y"] for ln in lines)
    ax.set_ylim(-0.03 * top, top * 1.08)
    draw(axs, lines, small_only=True)
    axs.set_ylim(0, SMALL_TOP)
    for a, tag in ((ax, "(a)"), (axs, "(b)")):
        a.set_ylabel("Shear Force (N)")
        pe.finish_axes(a)
        a.text(0.012, 0.975, tag, transform=a.transAxes, ha="left", va="top", fontweight="bold",
               bbox={"boxstyle": "square,pad=0.15", "facecolor": "white", "edgecolor": "none"}, zorder=6)
    ax.tick_params(labelbottom=False)
    axs.set_xlabel("Displacement (mm)")
    legend(ax)
    pe.save(fig, PREFIX, name + "_stacked")
    plt.close(fig)


def main():
    pe.apply_style()
    s = series()
    for kind in ("ice", "granular"):
        for w, r in s[kind].items():
            print("   %-9s w = %-4g %s  peak %.2f N at %.2f mm" % (kind, w, r["file"], r["peak_y"], r["peak_x"]))
    print("   dry              %s  peak %.2f N at %.2f mm" % (s["dry"]["file"], s["dry"]["peak_y"], s["dry"]["peak_x"]))

    # lighter = less ice
    ice_ws, gr_ws = list(s["ice"]), list(s["granular"])
    ice_lines = [{"run": s["ice"][w], "colour": shade(ICE, 0.55 * (len(ice_ws) - 1 - i) / max(1, len(ice_ws) - 1)),
                  "label": "Ice-cemented, $w$ = %g %%" % w} for i, w in enumerate(ice_ws)]
    gr_lines = [{"run": s["granular"][w], "colour": shade(GRANULAR, 0.5 * (len(gr_ws) - 1 - i) / max(1, len(gr_ws) - 1)),
                 "label": "Icy granular, $w$ = %g %%" % w} for i, w in enumerate(gr_ws)]
    dry_line = {"run": s["dry"], "colour": DRY, "label": "Dry"}

    both = ice_lines + gr_lines
    w2 = [dry_line,
          {"run": s["granular"][2.0], "colour": GRANULAR, "label": "Icy granular, $w$ = 2 %"},
          {"run": s["ice"][2.0], "colour": ICE, "label": "Ice-cemented, $w$ = 2 %"}]
    for lines, name in ((both, "ice_cemented_vs_icy_granular"), (w2, "dry_vs_ice")):
        plot_inset(lines, name)
        plot_stacked(lines, name)


if __name__ == "__main__":
    main()
