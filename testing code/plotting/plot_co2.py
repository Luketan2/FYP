"""Granular CO2 (dry ice) LHS-1 at 1.4 g/cm3 and 0 N, in the layout of the
ice-cemented campaign figure (plot_icy):

  co2_curves_strength.png   (a) shear force vs displacement, colour = CO2 content,
                            with the dry 1.4 g/cm3 runs at 0 N alongside;
                            (b) mean peak shear stress vs ice content on a log
                            axis: CO2 granular, the measured H2O ice-cemented
                            means and dry at w = 0
  co2_summary.csv           the numbers behind it

The CO2 runs fail gradually at 1-2 N, like the dry runs, so they are processed
exactly as the dry ones are for the paper (plot_curves.process, smoothing on);
at these forces the smoothing moves a peak by under 0.03 N. The ice-cemented
means are plot_icy's own (unsmoothed: those runs fail in a brittle drop), less
the 3 % run, which reached the load cell limit.

Usage:
    python plot_co2.py
"""
import csv
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import FuncFormatter, LogLocator, NullFormatter, NullLocator

import plot_envelope as pe
import plot_curves as pc
import plot_icy as pi

HERE = os.path.dirname(os.path.abspath(__file__))
PREFIX = "co2"
DENSITY = 1.4

# all in Data/campaigns/014_CO2_granular, 6 Nov 2026. Also there but left out:
# 14-27-06 (2 %, at 1.27 g/cm3)
RUNS = [
    "shear_test_06-11-2026_12-42-54.csv",   # 2 %; logged a 9 g mass gain over the test
    "shear_test_06-11-2026_13-10-31.csv",   # 2 %
    "shear_test_06-11-2026_14-58-34.csv",   # 2 %
    "shear_test_06-11-2026_15-22-24.csv",   # 5 %
    "shear_test_06-11-2026_15-44-10.csv",   # 5 %
    "shear_test_06-11-2026_16-05-57.csv",   # 5 %
]
# the 30 Oct runs, in 014_CO2_granular/bad (judged not good, 7 Nov 2026):
# drawn only on the experimental comparison figure. The 12 % runs there are
# left out altogether: their dry ice sublimated before the test, leaving a
# sample of effectively lower density, so they read weaker than dry sand
BAD_RUNS = [
    "shear_test_30-10-2026_10-39-25.csv",   # 3 %
    "shear_test_30-10-2026_11-12-31.csv",   # 3 %
    "shear_test_30-10-2026_11-23-12.csv",   # 3 %
]
X_END = 6.2            # mm; the runs stop between 4.1 and 6.1 mm, some still rising
DRY_COLOUR, ICE_COLOUR = "#404040", pe.SERIES_COLOURS[2]


SPIKE_N = 0.5           # N off the local 5-sample median: a load cell read glitch
                        # (15-22-24 reads 0.39, 1.49, -16.04, 0.40 N at contact),
                        # not the ~0.05 N noise or the rise of a real curve


def despike(y):
    """Isolated read glitches replaced by the line through their neighbours, so
    the smoothing does not spread them into a dip or a bump."""
    pad = np.pad(y, 2, mode="edge")
    med = np.median(np.lib.stride_tricks.sliding_window_view(pad, 5), axis=1)
    bad = np.abs(y - med) > SPIKE_N
    if bad.any():
        good = np.flatnonzero(~bad)
        y = y.copy()
        y[bad] = np.interp(np.flatnonzero(bad), good, y[good])
    return y, int(bad.sum())


def load_run(name, despiked=True):
    """despiked=False keeps the paper's processing exactly, for the dry runs."""
    path = pi.find(name)
    x, y, meta = pc.read_run(path)
    spikes = 0
    if despiked:
        y, spikes = despike(y)
    r = pc.process_xy(x, y, meta)
    r["spikes"] = spikes
    tail = r["x"] >= r["x"][-1] - 1.0
    # the dry runs carry no moisture field
    r.update(file=name, w=float((meta.get("Moisture Content") or "0").split()[0]), clipped=False,
             slope_end=float(np.polyfit(r["x"][tail], r["y"][tail], 1)[0]))
    return r


def dry_runs():
    """The dry ambient runs at 0 N and DENSITY that the paper reports."""
    rows = pe.selected_runs(pe.read_sections(pi.DRY_EXPORT)["SHEAR STRESS VS NORMAL STRESS - SELECTED RUNS"])
    names = [r["File"].strip() for r in rows
             if (r.get("Condition") or "").strip() == "ambient"
             and abs(pe.fnum(r, "Density (g/cm3)") - DENSITY) < 0.01 and pe.fnum(r, "Normal Force (N)") < 0.05]
    return [load_run(n, despiked=False) for n in names]


def mean_sd(values):
    v = np.asarray(values, float)
    return v.mean(), (v.std(ddof=1) if len(v) > 1 else 0.0), len(v)


def point(ax, w, mean, sd, n, marker, face, size=7, label_left=False, label_below=False, edge="black"):
    """A mean +/-1 SD, labelled with its value and n (to its right, or left;
    below rather than above the marker's level with label_below)."""
    ax.errorbar(w, mean, yerr=sd, fmt=marker, markersize=size, markerfacecolor=face,
                markeredgecolor=edge, markeredgewidth=1.2 if edge != "black" else 0.8, ecolor="black",
                elinewidth=0.8, capsize=3.5, capthick=0.8, zorder=5, clip_on=False)
    ax.annotate("%s kPa\n($n$ = %d)" % (("%.2f" if mean < 1 else "%.1f") % mean, n), (w, mean),
                xytext=(-9 if label_left else 9, -4 if label_below else 2), textcoords="offset points",
                va="top" if label_below else "bottom", ha="right" if label_left else "left",
                fontsize="small", color="#202020", zorder=6)


def draw_co2(ax, co2_groups, runs=True, colour=None, label=r"Icy granular, $\rho$ = %.1f g/cm$^3$: mean of triplicate runs (±1 SD)" % DENSITY,
             left=()):
    """The mean at each CO2 content and, with runs, each run (small). Without a
    colour the markers carry their panel (a) colours and the legend is grey."""
    for g in co2_groups:
        tau = [pi.stress_kpa(r["peak_y"]) for r in g["runs"]]
        if runs:
            ax.plot([g["w"]] * len(tau), tau, "o", markersize=4, color=colour or g["colour"], alpha=0.75,
                    markeredgewidth=0, zorder=4)
        point(ax, g["w"], *mean_sd(tau), "^", colour or g["colour"], size=7.5, label_left=g["w"] in left)
    ax.plot([], [], "^", markersize=7.5, markerfacecolor=colour or "#808080", markeredgecolor="black",
            markeredgewidth=0.8, label=label)
    if runs:
        ax.plot([], [], "o", markersize=4, color=colour or "#808080", alpha=0.75, markeredgewidth=0,
                label="Icy granular, individual runs")


def draw_ice(ax, ice_means):
    # labels on the left: on the right, each runs into the next point's error bar
    for w, mean, sd, n, _ in ice_means:
        point(ax, w, mean, sd, n, "o", ICE_COLOUR, label_left=True)
    ax.plot([], [], "o", markersize=7, markerfacecolor=ICE_COLOUR, markeredgecolor="black",
            markeredgewidth=0.8, label=r"Ice-cemented, $\rho$ = %.1f g/cm$^3$: mean of triplicate runs (±1 SD)" % DENSITY)


def draw_dry(ax, dry):
    point(ax, 0, *mean_sd([pi.stress_kpa(r["peak_y"]) for r in dry]), "s", DRY_COLOUR, size=6.5)
    ax.plot([], [], "s", markersize=6.5, markerfacecolor=DRY_COLOUR, markeredgecolor="black",
            markeredgewidth=0.8, label=r"Dry, $\rho$ = %.1f g/cm$^3$, ambient" % DENSITY)


def draw_co2_strength(ax, co2_groups, dry):
    """CO2 granular means and the dry runs at w = 0, on a linear axis: means only,
    one colour, ticks at the tested contents."""
    # two-line label: on one line the legend is wider than this narrow panel
    draw_co2(ax, co2_groups, runs=False, colour=pe.SERIES_COLOURS[0],
             label="Icy granular, $\\rho$ = %.1f g/cm$^3$:\nmean of triplicate runs (±1 SD)" % DENSITY)
    draw_dry(ax, dry)
    ax.set_xlabel(r"Ice Content ($w$, wt%)")
    ax.set_ylabel(r"Peak Shear Stress ($\tau_f$, kPa)")
    ax.set_xlim(-0.8, max(g["w"] for g in co2_groups) + 1.6)     # room for the last label, narrow figure
    ax.set_ylim(0, 0.6)
    # lower right, clear of the dry point's error bar at w = 0
    pe.marker_only_legend(ax, loc="lower right", handletextpad=0.5, borderpad=0.55)
    pe.finish_axes(ax)
    ax.set_xticks([0] + [g["w"] for g in co2_groups])
    ax.xaxis.set_minor_locator(NullLocator())


def draw_co2_strength_with_bad(ax, co2_groups, bad_groups, dry):
    """Experimental: draw_co2_strength plus the runs judged bad (open markers),
    just to compare."""
    colour = pe.SERIES_COLOURS[0]
    # a label right of a 6 Nov point would run into a 30 Oct point 1 % along
    bad_ws = {g["w"] for g in bad_groups}
    draw_co2(ax, co2_groups, runs=False, colour=colour, label="Icy granular, 6 Nov, mean (±1 SD)",
             left={g["w"] for g in co2_groups if g["w"] + 1 in bad_ws})
    for g in bad_groups:
        point(ax, g["w"], *mean_sd([pi.stress_kpa(r["peak_y"]) for r in g["runs"]]), "^", "white",
              size=7.5, label_below=True, edge=colour)
    ax.plot([], [], "^", markersize=7.5, markerfacecolor="white", markeredgecolor=colour,
            markeredgewidth=1.2, label="Icy granular, 30 Oct (judged bad)")
    draw_dry(ax, dry)
    ax.set_xlabel(r"Ice Content ($w$, wt%)")
    ax.set_ylabel(r"Peak Shear Stress ($\tau_f$, kPa)")
    ws = sorted({g["w"] for g in co2_groups + bad_groups})
    ax.set_xlim(-0.8, ws[-1] + 2.2)
    ax.set_ylim(0, 0.7)
    pe.marker_only_legend(ax, loc="lower left", handletextpad=0.5, borderpad=0.55)
    pe.finish_axes(ax)
    ax.set_xticks([0] + ws)
    ax.xaxis.set_minor_locator(NullLocator())


def draw_strength(ax, co2_groups, ice_means, dry, co2_colour=None):
    """CO2 granular, H2O ice-cemented and dry together on a log axis, means only.
    Without co2_colour the CO2 means keep their panel (a) colours."""
    draw_co2(ax, co2_groups, runs=False, colour=co2_colour)
    draw_ice(ax, ice_means)
    draw_dry(ax, dry)
    ax.set_xlabel(r"Ice Content ($w$, wt%)")
    ax.set_ylabel(r"Peak Shear Stress ($\tau_f$, kPa)")
    ax.set_xlim(-0.25, max(g["w"] for g in co2_groups) + 1.0)     # room for the last label
    ax.set_yscale("log")
    ax.set_ylim(0.2, 150)
    pe.marker_only_legend(ax, loc="center right", handletextpad=0.5, borderpad=0.55)
    pe.finish_axes(ax)
    # finish_axes sets linear locators; put the log ones back, labelled as plain numbers
    ax.yaxis.set_major_locator(LogLocator(base=10))
    ax.yaxis.set_minor_locator(LogLocator(base=10, subs=np.arange(2, 10)))
    ax.yaxis.set_major_formatter(FuncFormatter(lambda v, _: "%g" % v))
    ax.yaxis.set_minor_formatter(NullFormatter())


def write_summary(runs, co2_groups, ice_means, dry):
    out = os.path.join(HERE, PREFIX, "%s_summary.csv" % PREFIX)
    with open(out, "w", newline="", encoding="utf-8") as fh:
        fh.write("# CO2 granular LHS-1, %.1f g/cm3, 0 N; processed as the dry runs (plot_co2.py)\n" % DENSITY)
        wr = csv.writer(fh)
        wr.writerow(["PEAK SHEAR STRESS - PER RUN"])
        wr.writerow(["File", "CO2 Content (%)", "Peak Shear Force (N)", "Peak Shear Stress (kPa)",
                     "Displacement at Peak (mm)", "End Displacement (mm)", "Last 1 mm Slope (N/mm)"])
        for r in runs:
            wr.writerow([r["file"], "%g" % r["w"], "%.3f" % r["peak_y"], "%.3f" % pi.stress_kpa(r["peak_y"]),
                         "%.2f" % r["peak_x"], "%.2f" % r["x"][-1], "%.3f" % r["slope_end"]])
        wr.writerow([])
        wr.writerow(["MEAN PEAK SHEAR STRESS"])
        wr.writerow(["Series", "Content (%)", "Runs", "Mean (kPa)", "SD (kPa)", "Mean Force (N)"])
        rows = [("Icy granular (CO2)", g["w"], mean_sd([pi.stress_kpa(r["peak_y"]) for r in g["runs"]])) for g in co2_groups]
        rows += [("Ice-cemented (H2O)", w, (m, s, n)) for w, m, s, n, _ in ice_means]
        rows += [("Dry, ambient", 0, mean_sd([pi.stress_kpa(r["peak_y"]) for r in dry]))]
        for series, w, (m, s, n) in rows:
            wr.writerow([series, "%g" % w, n, "%.3f" % m, "%.3f" % s if n > 1 else "",
                         "%.2f" % (m * pc.BOX_AREA_MM2 / 1000)])
    print("   wrote %s" % os.path.relpath(out, HERE).replace(os.sep, "/"))


def main():
    pe.apply_style()
    runs = [load_run(n) for n in RUNS]
    dry = dry_runs()
    print("CO2 granular LHS-1, %.1f g/cm3, 0 N  (%d runs)" % (DENSITY, len(runs)))
    for r in runs + dry:
        print("   %-36s w = %-3g peak %.3f N (%.3f kPa) at %.2f mm, ends %.2f mm%s"
              % (r["file"], r["w"], r["peak_y"], pi.stress_kpa(r["peak_y"]), r["peak_x"], r["x"][-1],
                 "  still rising (%.2f N/mm)" % r["slope_end"] if r["slope_end"] > 0.1 else ""))

    co2_groups = []
    for i, w in enumerate(sorted({r["w"] for r in runs})):
        rs = [r for r in runs if r["w"] == w]
        co2_groups.append({"w": w, "colour": pe.SERIES_COLOURS[i % len(pe.SERIES_COLOURS)], "runs": rs,
                           "label": "$w$ = %.1f %%" % w})
    dry_group = {"w": 0, "colour": DRY_COLOUR, "runs": dry,
                 "label": "Dry"}
    ice_means = pi.campaign_means([r for r in pi.load_campaign(pi.ICE_CEMENTED) if not r["clipped"]])

    fig, (ax, axs) = plt.subplots(1, 2, figsize=(13.4, 5.2), gridspec_kw={"width_ratios": [1.3, 1], "wspace": 0.2})
    pi.draw_curves(ax, co2_groups + [dry_group], x_end=X_END, legend_loc="lower right")
    pi.set_title(ax, "(a) Shear force vs displacement: CO$_2$ granular LHS-1, %.1f g/cm$^3$, 0 N" % DENSITY)
    draw_strength(axs, co2_groups, ice_means, dry)
    pi.set_title(axs, "(b) Mean peak shear stress vs ice content")
    pi.save(fig, PREFIX, "curves_strength")
    plt.close(fig)

    # panel (a) on its own, the icy granular runs only
    fig, ax = plt.subplots(figsize=(7.0, 4.9))
    pi.draw_curves(ax, co2_groups, x_end=X_END, legend_loc="lower right",
                   legend_title=r"Icy granular, $\rho$ = %.1f g/cm$^3$" % DENSITY)
    pi.save(fig, PREFIX, "force_vs_displacement")
    plt.close(fig)

    bad = [load_run(n) for n in BAD_RUNS]
    bad_groups = [{"w": w, "runs": [r for r in bad if r["w"] == w]} for w in sorted({r["w"] for r in bad})]

    # the strength panels on their own
    # the CO2 one is narrow: three points across a full-width panel read as
    # unrelated, and close together they compare at a glance
    for name, title, width, draw in (
            ("strength_vs_co2_content",
             "Mean peak shear stress vs CO$_2$ content:\nLHS-1, %.1f g/cm$^3$, 0 N" % DENSITY, 4.8,
             lambda ax: draw_co2_strength(ax, co2_groups, dry)),
            ("strength_vs_co2_content_with_bad",
             "Experimental: mean peak shear stress vs CO$_2$ content,\nincluding the 30 Oct runs judged bad", 6.0,
             lambda ax: draw_co2_strength_with_bad(ax, co2_groups, bad_groups, dry)),
            ("strength_all_conditions",
             "Mean peak shear stress vs ice content: CO$_2$, H$_2$O and dry", 7.0,
             lambda ax: draw_strength(ax, co2_groups, ice_means, dry, co2_colour=pe.SERIES_COLOURS[0]))):
        fig, ax = plt.subplots(figsize=(width, 5.2))
        # the y label needs ~0.85 in; at 4.3 in wide the default left margin
        # leaves it outside the figure, under the frame
        fig.subplots_adjust(left=max(0.125, 0.85 / width))
        draw(ax)
        pi.set_title(ax, title)
        pi.save(fig, PREFIX, name)
        plt.close(fig)
    write_summary(runs, co2_groups, ice_means, dry)


if __name__ == "__main__":
    main()
