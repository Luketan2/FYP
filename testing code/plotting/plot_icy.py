"""Ice-cemented LHS-1: the dry-data figures' counterparts for the frozen runs.

Every ice-cemented run is sheared with no applied normal load, so there is no
failure envelope or friction angle to fit; moisture (ice) content takes the
place that density has in the dry figures:

  icy_force_vs_displacement.png   shear force vs displacement, colour = moisture
                                  content, the peak of each run marked
  icy_strength_vs_moisture.png    peak shear stress vs moisture content, markers
                                  = mean of the replicates, error bars = +/-1 SD,
                                  line = least squares fit through the individual
                                  runs, with the dry ambient runs at 0 N for scale
  icy_summary.csv                 the numbers behind both
  icy_frozen_old_vs_new.png       every run in Data/campaigns/016_ice_cemented,
                                  recent and earlier (August) runs in different
                                  colours, any saved in raw counts converted
                                  with the load cell calibration

Curves are processed as plot_curves.process does (contact alignment, zeroing)
but not smoothed: these samples fail in a brittle drop of tens of newtons within
a sample or two, and the 51-point Savitzky-Golay filter overshoots such a drop,
lifting the peaks 4-8 % above anything recorded. The noise it is there to remove
(~0.05 N) is negligible against peaks of 7-190 N.

The load cell reads at most ~190 N (the HX711's full scale under the April
calibration). A run that reaches it records a flat top, so its peak is only a
lower bound: it is drawn open, with an arrow, and left out of the fit.

Every sample is 1.4 g/cm3 (CAMPAIGN_DENSITY). Runs in EXCLUDE are left out of
every figure, so each moisture content is a triplicate. No figure has a title:
the report's captions carry them (TITLES).

Usage:
    python plot_icy.py
"""
import csv
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import plot_envelope as pe
import plot_curves as pc

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, "..", "Data")
PREFIX = "icy"

# found by name anywhere under Data/, so they can be filed into a campaign
# folder later without touching this list; moisture content comes from the header
RUNS = [
    # 28 Oct 2026, density logged as 1.6 g/cm3 (to be recalculated)
    "shear_test_28-10-2026_10-38-49.csv",   # 1 %, single run; "possible shearing before
                                            # the run during guide removal"
    "shear_test_28-10-2026_10-27-26.csv",   # 2 %
    # 3 Nov 2026, logged "ice cemented"
    "shear_test_03-11-2026_11-57-30.csv",   # 1.5 %
    "shear_test_03-11-2026_12-16-02.csv",   # 1.5 %
    "shear_test_03-11-2026_12-32-00.csv",   # 1.5 %
    # 13 Nov 2026, 1.4 g/cm3, run by Mietta: the 1 % triplicate, less 14-41-35
    # (left out for longer before testing, so probably partly melted; in 016/bad/)
    "shear_test_13-11-2026_14-28-29.csv",   # 1 %
    "shear_test_13-11-2026_14-54-54.csv",   # 1 %
    # 18 Nov 2026, 1.4 g/cm3
    "shear_test_18-11-2026_17-23-33.csv",   # 2 %, box lifted; recorded with the sign reversed (corrected)
    "shear_test_18-11-2026_17-34-36.csv",   # 2 %, box lifted again
]

# Left out of every figure and mean so that each content is a triplicate
# (the team's choice, 22 Nov 2026); the files stay in 016_ice_cemented
EXCLUDE = {
    "shear_test_28-10-2026_10-46-42.csv": "3 %: reached the load cell limit, peak only an estimate",
    "shear_test_18-11-2026_17-48-14.csv": "1 %: 10.6 kPa, about 3x the other 1 % runs, ductile curve",
    "shear_test_26-08-2026_15-45-58.csv": "2 %: the earlier (August) frozen-wet batch",
}

# no titles: the report's figure captions carry them (team, 22 Nov 2026)
TITLES = False

FLAT_PTS = 20          # a maximum held this many samples is the load cell limit
                        # (the 3 % run holds 190.37 N for 171)
X_END = 5.0             # mm; runs stop anywhere from 2.5 to 6.2 mm, and past 5 mm
                        # there is only the residual of the longest one

# the dry ambient runs at 0 N bracketing the 1.6 g/cm3 logged for these samples,
# from the export the dry figures use
DRY_EXPORT = os.path.join(HERE, "combined", "envelope_combined.csv")
DRY_DENSITIES = (1.5, 1.7)


def set_title(ax, text):
    if TITLES:
        pe.set_title(ax, text)


def save(fig, prefix, name):
    """pe.save, without the empty band a missing title leaves under the frame."""
    if not TITLES:
        fig.subplots_adjust(top=0.95)
    pe.save(fig, prefix, name)


def find(name):
    for root, _, files in os.walk(DATA):
        if name in files:
            return os.path.join(root, name)
    raise FileNotFoundError("%s is not under Data/" % name)


def stress_kpa(force_n):
    return force_n / pc.BOX_AREA_MM2 * 1000.0


def load_groups():
    """[{"w", "colour", "runs"}] in order of moisture content."""
    by_w = {}
    for name in RUNS:
        path = find(name)
        r = pc.process(path, smooth=False)
        _, _, meta = pc.read_run(path)
        r.update(file=name, notes=meta.get("Notes", ""),
                 clipped=int((r["y"] == r["y"].max()).sum()) >= FLAT_PTS)
        by_w.setdefault(float(meta["Moisture Content"].split()[0]), []).append(r)
    return [{"w": w, "colour": pe.SERIES_COLOURS[i % len(pe.SERIES_COLOURS)], "runs": by_w[w]}
            for i, w in enumerate(sorted(by_w))]


def moisture_label(w):
    return "$w$ = %.1f %%" % w


def dry_zero_load(density):
    """Peak shear stress (kPa) of the dry ambient runs at 0 N and this density,
    as reported in the paper (the same selection as its figures)."""
    runs = pe.selected_runs(pe.read_sections(DRY_EXPORT)["SHEAR STRESS VS NORMAL STRESS - SELECTED RUNS"])
    return np.array([pe.fnum(r, "Peak Shear Stress (kPa)") for r in runs
                     if (r.get("Condition") or "").strip() == "ambient"
                     and abs(pe.fnum(r, "Density (g/cm3)") - density) < 0.01
                     and pe.fnum(r, "Normal Force (N)") < 0.05])


def dry_band():
    means = [float(dry_zero_load(d).mean()) for d in DRY_DENSITIES]
    return min(means), max(means)


def linear_fit(groups):
    """Least squares through every run that stayed under the load cell limit."""
    w = np.array([g["w"] for g in groups for r in g["runs"] if not r["clipped"]])
    tau = np.array([stress_kpa(r["peak_y"]) for g in groups for r in g["runs"] if not r["clipped"]])
    a, b, r2, _ = pe.ols(w, tau)
    return a, b, r2, w


def estimate_peak(r):
    """Where a run that reached the load cell limit would have peaked.

    The displacement kept recording while the force sat at the limit, so the
    failure point is known: the end of the flat top, where the force drops.
    The loading curve's stiffness falls steadily towards failure, so its top
    half (from half the limit up to it) is fitted with a quadratic and that is
    evaluated at the failure point. Range: the limit itself (the sample held at
    least that) up to the stiffness of the last 0.1 mm held constant to failure."""
    x, y = r["x"], r["y"]
    at = np.flatnonzero(y == y.max())
    i0, i1 = at[0], at[-1]
    m = (x >= 0) & (x < x[i0]) & (y >= 0.5 * y[i0])
    poly = np.polyfit(x[m], y[m], 2)
    last = (x >= x[i0] - 0.1) & (x < x[i0])
    slope = np.polyfit(x[last], y[last], 1)[0]
    return {"x": float(x[i1]), "peak": float(np.polyval(poly, x[i1])), "lo": float(y[i0]),
            "hi": float(y[i0] + slope * (x[i1] - x[i0])), "poly": poly, "i0": i0, "i1": i1}


# ── figure 1: shear force vs displacement ──────────────────────────────────
def plot_curves(groups, title="Shear force vs displacement: ice-cemented LHS-1, 0 N",
                name="force_vs_displacement"):
    fig, ax = plt.subplots(figsize=(7.0, 4.9))
    draw_curves(ax, groups, legend_title=r"Ice-cemented, $\rho$ = %.1f g/cm$^3$" % CAMPAIGN_DENSITY)
    set_title(ax, title)
    save(fig, PREFIX, name)
    plt.close(fig)


def draw_curves(ax, groups, x_end=X_END, legend_loc="center right", legend_title=None):
    """One colour per group, labelled g["label"] (default: its moisture content);
    a run with a "tag" has it written beside its peak, and one with an
    "estimate" is drawn dashed from the load cell limit to its estimated peak."""
    limit, estimated = None, False
    for g in groups:
        for r in g["runs"]:
            e = r.get("estimate")
            if e:
                x, y = r["x"], r["y"]
                ax.plot(x[:e["i0"] + 1], y[:e["i0"] + 1], color=g["colour"], linewidth=1.3, zorder=3)
                xs = np.linspace(x[e["i0"]], e["x"], 30)
                ax.plot(np.r_[xs, e["x"]], np.r_[np.polyval(e["poly"], xs), y[e["i1"] + 1]],
                        color=g["colour"], linewidth=1.1, linestyle="--", zorder=3)
                post = np.arange(e["i1"] + 1, len(x))
                post = post[x[post] <= x_end]
                ax.plot(x[post], y[post], color=g["colour"], linewidth=1.3, zorder=3)
                ax.plot(e["x"], e["peak"], "o", markersize=6, zorder=4, markerfacecolor="white",
                        markeredgecolor=g["colour"], markeredgewidth=1.2)
                limit, estimated = e["lo"], True
                continue
            keep = r["x"] <= x_end
            ax.plot(r["x"][keep], r["y"][keep], color=g["colour"], linewidth=1.3, zorder=3)
            # a peak at the load cell limit is drawn open: the real one is higher
            ax.plot(r["peak_x"], r["peak_y"], "o", markersize=6, zorder=4,
                    markerfacecolor="white" if r["clipped"] else g["colour"],
                    markeredgecolor=g["colour"] if r["clipped"] else "black",
                    markeredgewidth=1.0 if r["clipped"] else 0.8)
            if r.get("tag"):
                ax.annotate(r["tag"], (r["peak_x"], r["peak_y"]), xytext=(6, 3),
                            textcoords="offset points", fontsize="small", color=g["colour"],
                            fontweight="bold", zorder=5,
                            bbox={"boxstyle": "square,pad=0.1", "facecolor": "white", "edgecolor": "none"})
            if r["clipped"]:
                limit = r["peak_y"]
        # legend entry, filled whatever the runs' peaks
        ax.plot([], [], "o", color=g["colour"], markeredgecolor="black", markeredgewidth=0.8,
                markersize=6, label=g.get("label") or moisture_label(g["w"]))
    if estimated:
        ax.plot([], [], "o", markersize=6, markerfacecolor="white", markeredgecolor="#404040",
                markeredgewidth=1.2, label="Estimated peak (dashed: extrapolated)")

    if limit is not None:
        ax.axhline(limit, color="#808080", linestyle="--", linewidth=0.9, zorder=2)
        ax.text(x_end, limit, "Load cell limit (%.0f N)" % limit, ha="right", va="bottom",
                fontsize="small", color="#404040", zorder=5)

    ax.set_xlabel("Displacement (mm)")
    ax.set_ylabel("Shear Force (N)")
    ax.set_xlim(-1, x_end + 0.1)
    top = max(r["estimate"]["peak"] if r.get("estimate") else r["peak_y"] for g in groups for r in g["runs"])
    ax.set_ylim(min(0, ax.get_ylim()[0]), top * 1.10)
    pe.marker_only_legend(ax, loc=legend_loc, handletextpad=0.5, borderpad=0.55, title=legend_title,
                          title_fontsize="medium")
    pe.finish_axes(ax)


# ── figure 2: peak shear stress vs moisture content ────────────────────────
def plot_strength(groups):
    clipped = [(g["w"], stress_kpa(r["peak_y"])) for g in groups for r in g["runs"] if r["clipped"]]
    # fit, dry baseline, and one line per run at the load cell limit
    fig, ax, axeq = pe.figure_with_equation_panel(2 + len(clipped), width=6.2)
    colour = pe.SERIES_COLOURS[0]
    eq_lines, top = [], 0.0
    # legend entry for the means: an errorbar's own entry would always be listed last
    ax.plot([], [], "o", markersize=6.2, markerfacecolor=colour, markeredgecolor="black",
            markeredgewidth=0.7, label="Measured (error bars: ±1 SD of replicates)")

    a, b, r2, w_fit = linear_fit(groups)
    pad = 0.08
    xs = np.linspace(w_fit.min() - pad, w_fit.max() + pad, 50)
    ax.plot(xs, a + b * xs, color=colour, linewidth=1.4, zorder=2)
    top = max(top, float((a + b * xs).max()))
    eq_lines.append(r"Linear fit, $w$ = %.1f–%.1f %%:   $\tau_f\,(w)$ = %.1f$\,w$ %s %.1f kPa,   $R^2$ = %.3f"
                    % (w_fit.min(), w_fit.max(), b, "+" if a >= 0 else "$-$", abs(a), r2))

    ws, means, sds = [], [], []
    for g in groups:
        tau = [stress_kpa(r["peak_y"]) for r in g["runs"] if not r["clipped"]]
        if tau:
            ws.append(g["w"])
            means.append(np.mean(tau))
            sds.append(np.std(tau, ddof=1) if len(tau) > 1 else 0.0)
    ws, means, sds = np.array(ws), np.array(means), np.array(sds)
    ax.errorbar(ws, means, yerr=sds, fmt="o", markersize=6.2,
                markerfacecolor=colour, markeredgecolor="black", markeredgewidth=0.7,
                ecolor="black", elinewidth=0.8, capsize=3, capthick=0.8,
                linestyle="none", zorder=3)
    top = max(top, float((means + sds).max()))

    for i, (w, tau) in enumerate(clipped):
        ax.plot(w, tau, "o", markersize=6.2, markerfacecolor="white", markeredgecolor=colour,
                markeredgewidth=1.0, zorder=3,
                label="Load cell limit reached (lower bound)" if i == 0 else None)
        ax.annotate("", xy=(w, tau * 1.13), xytext=(w, tau * 1.015), zorder=3,
                    arrowprops={"arrowstyle": "-|>", "color": colour, "linewidth": 1.0,
                                "shrinkA": 0, "shrinkB": 0})
        eq_lines.append(r"$w$ = %.1f %%:   $\tau_f$ $\geq$ %.1f kPa   (load cell limit, not fitted)" % (w, tau))
        top = max(top, tau * 1.13)

    lo, hi = dry_band()
    ax.axhspan(lo, hi, color="#B0B0B0", linewidth=0, zorder=1,
               label=r"Dry, ambient, $\rho$ = %.1f–%.1f g/cm$^3$" % DRY_DENSITIES)
    eq_lines.append(r"Dry, ambient, $\rho$ = %.1f–%.1f g/cm$^3$:   $\tau_f$ = %.2f–%.2f kPa at $\sigma_n$ = 0"
                    % (DRY_DENSITIES + (lo, hi)))

    set_title(ax, "Peak shear stress vs moisture content: ice-cemented LHS-1, 0 N")
    ax.set_xlabel(r"Moisture Content ($w$, %)")
    ax.set_ylabel(r"Peak Shear Stress ($\tau_f$, kPa)")
    # past the last point but short of the next labelled tick, which the paper
    # version's fixed right margin would cut through
    ax.set_xlim(0, max(g["w"] for g in groups) + 0.4)
    ax.set_ylim(0, top * 1.22)
    pe.marker_only_legend(ax, loc="upper left", handletextpad=0.5, borderpad=0.55)
    pe.finish_axes(ax)
    pe.fill_equation_panel(axeq, eq_lines)
    save(fig, PREFIX, "strength_vs_moisture")
    plt.close(fig)


# ── figure 3: every run in the ice-cemented campaign, earlier and recent ───
# The folder holds the recent runs and the one good August frozen run (the
# rest of 008_frozen_wet was judged bad). Runs before EARLIER_BEFORE are drawn
# in colours of their own. A run that reached the load cell limit gets an
# estimated peak (estimate_peak), drawn open, with its range as the error bar.
ICE_CEMENTED = os.path.join(DATA, "campaigns", "016_ice_cemented")
EARLIER_BEFORE = (2026, 10)                 # (year, month)
# purple stays with the earlier runs, as on the first version of this figure
RECENT_COLOURS = [pe.SERIES_COLOURS[i] for i in (0, 1, 2, 4)]
OLD_COLOURS = [pe.SERIES_COLOURS[3]]
CAMPAIGN_DENSITY = 1.4      # g/cm3, every ice-cemented sample; its dry runs at 0 N sit at w = 0

CALIBRATION = os.path.join(DATA, "Calibrations", "loadcell_cal_2026-04-13.csv")
RAW_COUNTS = 1000       # no force in N gets near this; raw counts run at ~44 000 per N


def calibration_fit():
    """raw = slope F + intercept, least squares over the calibration points
    (the GUI fits the same: -44396.21, -2474.54)."""
    rows = [l.split(",") for l in open(CALIBRATION, encoding="utf-8") if l[:1].isdigit()]
    slope, intercept = np.polyfit([float(r[1]) for r in rows], [float(r[2]) for r in rows], 1)
    return slope, intercept


def load_campaign(folder):
    """Every run in the folder, any saved in raw counts converted to N as the
    GUI's Apply Calibration does with "Invert sign" ticked: the recorded column
    is already sign-flipped, so converting "as fitted" turns the force negative."""
    slope, intercept = calibration_fit()
    runs = []
    for name in sorted(f for f in os.listdir(folder) if f.lower().endswith(".csv") and f not in EXCLUDE):
        x, y, meta = pc.read_run(os.path.join(folder, name))
        calibrated = bool(np.abs(y).max() > RAW_COUNTS)
        if calibrated:
            y = -(y - intercept) / slope
        r = pc.process_xy(x, y, meta, smooth=False)
        d, m, yr = name.split("_")[2].split("-")
        r.update(file=name, calibrated=calibrated, w=float(meta["Moisture Content"].split()[0]),
                 earlier=(int(yr), int(m)) < EARLIER_BEFORE,
                 clipped=int((r["y"] == r["y"].max()).sum()) >= FLAT_PTS)
        if r["clipped"]:
            r["estimate"] = estimate_peak(r)
        r["strength"] = r["estimate"]["peak"] if r["clipped"] else r["peak_y"]
        runs.append(r)
    return runs


def campaign_means(runs):
    """[(w, mean, sd, n, estimated)] in kPa, earlier and recent runs pooled."""
    out = []
    for w in sorted({r["w"] for r in runs}):
        rs = [r for r in runs if r["w"] == w]
        tau = np.array([stress_kpa(r["strength"]) for r in rs])
        out.append((w, tau.mean(), tau.std(ddof=1) if len(tau) > 1 else 0.0, len(tau),
                    any(r["clipped"] for r in rs)))
    return out


def plot_old_vs_new():
    """The ice-cemented campaign, two panels: (a) the curves, one colour per
    moisture content for the recent runs and other colours for the earlier ones,
    whose peaks carry their dates; (b) the mean peak shear stress at each
    moisture content."""
    runs = load_campaign(ICE_CEMENTED)
    for r in runs:
        e = r.get("estimate")
        print("   %-36s w = %-4g peak %.2f N at %.2f mm%s" % (
            r["file"], r["w"], r["peak_y"], r["peak_x"],
            " (load cell limit; estimated %.1f N, range %.1f-%.1f, failed at %.2f mm)"
            % (e["peak"], e["lo"], e["hi"], e["x"]) if e
            else " (converted from raw counts)" if r["calibrated"] else ""))

    groups = []
    for earlier, colours in ((False, RECENT_COLOURS), (True, OLD_COLOURS)):
        ws = sorted({r["w"] for r in runs if r["earlier"] == earlier})
        for i, w in enumerate(ws):
            rs = sorted((r for r in runs if r["earlier"] == earlier and r["w"] == w),
                        key=lambda r: pc.run_time(r["file"]))
            # no test dates: these figures are for the paper
            for r in rs:
                r["tag"] = None
            groups.append({"w": w, "colour": colours[i % len(colours)], "runs": rs, "earlier": earlier,
                           "label": moisture_label(w) + ("  (earlier test)" if earlier else "")})

    fig, (ax, axs) = plt.subplots(1, 2, figsize=(13.4, 5.2), gridspec_kw={"width_ratios": [1.3, 1], "wspace": 0.2})
    draw_curves(ax, groups)
    set_title(ax, "(a) Shear force vs displacement: ice-cemented LHS-1, 0 N")
    means = campaign_means(runs)
    draw_means(axs, groups, means)
    set_title(axs, "(b) Mean peak shear stress vs moisture content")
    save(fig, PREFIX, "campaign_curves_strength")
    plt.close(fig)

    # panel (b) on its own
    fig, ax = plt.subplots(figsize=(7.0, 5.2))
    draw_means(ax, groups, means, runs=False)
    ax.set_xlabel(r"Ice Content ($w$, wt%)")
    set_title(ax, r"Mean peak shear stress vs ice content: ice-cemented LHS-1, %.1f g/cm$^3$, 0 N"
                 % CAMPAIGN_DENSITY)
    save(fig, PREFIX, "strength_vs_ice_content")
    plt.close(fig)
    write_campaign_summary(runs, means)


def draw_means(ax, groups, means, runs=True):
    """The mean at each moisture content (+/-1 SD), any estimated peak with its
    range, and with runs each run's peak shear stress (small, in its curve's colour)."""
    recent_colour = {g["w"]: g["colour"] for g in groups if not g["earlier"]}
    for g in groups if runs else []:
        for r in g["runs"]:
            if r["clipped"]:
                continue
            ax.plot(r["w"], stress_kpa(r["strength"]), "o", markersize=4, color=g["colour"],
                    alpha=0.75, markeredgewidth=0, zorder=4)
    top = 0.0
    for w, mean, sd, n, estimated in means:
        colour = recent_colour.get(w, "#404040")
        if estimated:
            e = next(r["estimate"] for g in groups for r in g["runs"] if r["w"] == w and r["clipped"])
            lo, hi = stress_kpa(e["lo"]), stress_kpa(e["hi"])
            ax.errorbar(w, mean, yerr=[[mean - lo], [hi - mean]], fmt="o", markersize=7,
                        markerfacecolor="white", markeredgecolor=colour, markeredgewidth=1.4,
                        ecolor=colour, elinewidth=1.0, capsize=3.5, capthick=1.0, zorder=5)
            top = max(top, hi)
        else:
            ax.errorbar(w, mean, yerr=sd, fmt="o", markersize=7, markerfacecolor=colour,
                        markeredgecolor="black", markeredgewidth=0.8, ecolor="black",
                        elinewidth=0.8, capsize=3.5, capthick=0.8, zorder=5)
            top = max(top, mean + sd)
        ax.annotate("%.1f kPa\n($n$ = %d)" % (mean, n), (w, mean), xytext=(9, 2),
                    textcoords="offset points", va="bottom", fontsize="small", color="#202020", zorder=6)

    dry = dry_zero_load(CAMPAIGN_DENSITY)
    ax.errorbar(0, dry.mean(), yerr=dry.std(ddof=1), fmt="s", markersize=6.5, markerfacecolor="#404040",
                markeredgecolor="black", markeredgewidth=0.8, ecolor="black", elinewidth=0.8,
                capsize=3.5, capthick=0.8, zorder=5, clip_on=False)
    ax.annotate("%.2f kPa\n($n$ = %d)" % (dry.mean(), len(dry)), (0, dry.mean()), xytext=(9, 2),
                textcoords="offset points", va="bottom", fontsize="small", color="#202020", zorder=6)

    # legend entries only: the markers above carry the moisture colours
    ax.plot([], [], "o", markersize=7, markerfacecolor="#808080", markeredgecolor="black",
            markeredgewidth=0.8, label=r"Ice-cemented, $\rho$ = %.1f g/cm$^3$: mean of triplicate runs (±1 SD)"
            % CAMPAIGN_DENSITY)
    if runs:
        ax.plot([], [], "o", markersize=4, color="#808080", alpha=0.75, markeredgewidth=0, label="Individual runs")
    if any(m[4] for m in means):
        ax.plot([], [], "o", markersize=7, markerfacecolor="white", markeredgecolor="#404040",
                markeredgewidth=1.4, label="Estimated (load cell limit reached;\nbar: limit to constant-stiffness extrapolation)")
    ax.plot([], [], "s", markersize=6.5, markerfacecolor="#404040", markeredgecolor="black",
            markeredgewidth=0.8, label=r"Dry, $\rho$ = %.1f g/cm$^3$, ambient" % CAMPAIGN_DENSITY)
    ax.set_xlabel(r"Moisture Content ($w$, %)")
    ax.set_ylabel(r"Peak Shear Stress ($\tau_f$, kPa)")
    ax.set_xlim(-0.15, max(m[0] for m in means) + 0.6)
    ax.set_ylim(0, top * 1.45)
    pe.marker_only_legend(ax, loc="upper left", handletextpad=0.5, borderpad=0.55)
    pe.finish_axes(ax)


def write_campaign_summary(runs, means):
    out = os.path.join(HERE, PREFIX, "%s_campaign_summary.csv" % PREFIX)
    with open(out, "w", newline="", encoding="utf-8") as fh:
        fh.write("# every run in Data/campaigns/016_ice_cemented, 0 N; peaks from unsmoothed curves (plot_icy.py)\n")
        wr = csv.writer(fh)
        wr.writerow(["PEAK SHEAR STRESS - PER RUN"])
        wr.writerow(["File", "Moisture Content (%)", "Earlier Test", "Peak Shear Force (N)", "Peak Shear Stress (kPa)",
                     "Displacement at Peak (mm)", "Load Cell Limit Reached", "Estimate Range (N)"])
        for r in sorted(runs, key=lambda r: (r["w"], pc.run_time(r["file"]))):
            e = r.get("estimate")
            wr.writerow([r["file"], "%g" % r["w"], "yes" if r["earlier"] else "no", "%.2f" % r["strength"],
                         "%.2f" % stress_kpa(r["strength"]), "%.2f" % (e["x"] if e else r["peak_x"]),
                         "yes (estimated)" if e else "no", "%.1f-%.1f" % (e["lo"], e["hi"]) if e else ""])
        wr.writerow([])
        wr.writerow(["MEAN PEAK SHEAR STRESS - PER MOISTURE CONTENT"])
        wr.writerow(["Moisture Content (%)", "Runs", "Mean (kPa)", "SD (kPa)", "Mean Force (N)", "Note"])
        for w, mean, sd, n, estimated in means:
            wr.writerow(["%g" % w, n, "%.2f" % mean, "%.2f" % sd if n > 1 else "", "%.1f" % (mean * pc.BOX_AREA_MM2 / 1000),
                         "estimated: load cell limit reached" if estimated else ""])
        dry = dry_zero_load(CAMPAIGN_DENSITY)
        wr.writerow(["0", len(dry), "%.3f" % dry.mean(), "%.3f" % dry.std(ddof=1), "%.2f" % (dry.mean() * pc.BOX_AREA_MM2 / 1000),
                     "dry, %g g/cm3, ambient, from the paper's export" % CAMPAIGN_DENSITY])
    print("   wrote %s" % os.path.relpath(out, HERE).replace(os.sep, "/"))


def write_summary(groups):
    a, b, r2, w_fit = linear_fit(groups)
    lo, hi = dry_band()
    out = os.path.join(HERE, PREFIX, "%s_summary.csv" % PREFIX)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w", newline="", encoding="utf-8") as fh:
        fh.write("# ice-cemented LHS-1, 0 N applied normal load; peaks from unsmoothed curves (plot_icy.py)\n")
        wr = csv.writer(fh)
        wr.writerow(["PEAK SHEAR STRESS - PER RUN"])
        wr.writerow(["File", "Moisture Content (%)", "Peak Shear Force (N)", "Peak Shear Stress (kPa)",
                     "Displacement at Peak (mm)", "Load Cell Limit Reached", "Notes"])
        for g in groups:
            for r in g["runs"]:
                wr.writerow([r["file"], "%g" % g["w"], "%.2f" % r["peak_y"], "%.2f" % stress_kpa(r["peak_y"]),
                             "%.2f" % r["peak_x"], "yes" if r["clipped"] else "no", r["notes"]])
        wr.writerow([])
        wr.writerow(["PEAK SHEAR STRESS - PER MOISTURE CONTENT"])
        wr.writerow(["Moisture Content (%)", "Runs", "Mean Peak Shear Stress (kPa)", "SD (kPa)", "Note"])
        for g in groups:
            tau = [stress_kpa(r["peak_y"]) for r in g["runs"] if not r["clipped"]]
            if tau:
                wr.writerow(["%g" % g["w"], len(tau), "%.2f" % np.mean(tau),
                             "%.2f" % np.std(tau, ddof=1) if len(tau) > 1 else "", ""])
            else:
                wr.writerow(["%g" % g["w"], len(g["runs"]),
                             ">= %.2f" % min(stress_kpa(r["peak_y"]) for r in g["runs"]), "",
                             "load cell limit reached: lower bound"])
        wr.writerow([])
        wr.writerow(["LINEAR FIT"])
        wr.writerow(["Moisture Range (%)", "Runs", "Slope (kPa per %)", "Intercept (kPa)", "R2"])
        wr.writerow(["%g-%g" % (w_fit.min(), w_fit.max()), len(w_fit), "%.3f" % b, "%.3f" % a, "%.4f" % r2])
        wr.writerow([])
        wr.writerow(["DRY BASELINE - AMBIENT AT 0 N"])
        wr.writerow(["Density (g/cm3)", "Mean Peak Shear Stress (kPa)"])
        wr.writerow(["%g-%g" % DRY_DENSITIES, "%.3f-%.3f" % (lo, hi)])
    print("   wrote %s" % os.path.relpath(out, HERE).replace(os.sep, "/"))


def main():
    pe.apply_style()
    groups = load_groups()
    print("Ice-cemented LHS-1, 0 N  (%d runs)" % sum(len(g["runs"]) for g in groups))
    for g in groups:
        print("   w = %-4g %s" % (g["w"], "  ".join("peak %.2f N (%.2f kPa) at %.2f mm%s"
                                                  % (r["peak_y"], stress_kpa(r["peak_y"]), r["peak_x"],
                                                     " (load cell limit)" if r["clipped"] else "")
                                                  for r in g["runs"])))
    plot_curves(groups)
    plot_strength(groups)
    write_summary(groups)
    print("Ice-cemented campaign, earlier and recent")
    plot_old_vs_new()


if __name__ == "__main__":
    main()
