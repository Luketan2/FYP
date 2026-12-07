"""Publication figures from a GUI envelope export.

Reads the sectioned CSV written by the Direct Shear GUI ("⬇ CSV" on the failure
envelope / cohesion charts) and produces two figures per dataset, in the style
of a journal figure: serif type, a black frame around the whole figure, dense
major and minor gridlines, a boxed legend, and the fitted relationships listed
in their own panel beneath the plot.

  <prefix>_failure_envelope.png    peak shear stress vs normal stress, one
                                       series per campaign, markers = mean of the
                                       replicates at each load, error bars =
                                       +/-1 SD, line = least squares fit through
                                       the individual runs.
  <prefix>_cohesion_vs_density.png cohesion vs density with the standard
                                       error of each envelope intercept, plus an
                                       exponential fit per condition.

Where a dataset holds both ambient and vacuum runs, colour identifies the
density and the line style identifies the condition (ambient solid with filled
markers, vacuum dashed with open markers).

Usage:
    python plot_envelope.py                       every dataset in DATASETS
    python plot_envelope.py export.csv "My title" myprefix
"""
import csv
import datetime
import io
import json
import os
import sys
from collections import Counter

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from matplotlib.ticker import AutoMinorLocator, MaxNLocator

HERE = os.path.dirname(os.path.abspath(__file__))

DATASETS = [
    {"csv": "envelope_ambient.csv",  "title": "Ambient runs",       "prefix": "ambient", "surface": True},
    {"csv": "envelope_vacuum.csv",   "title": "Vacuum runs",        "prefix": "vacuum",  "surface": True},
    {"csv": "envelope_combined.csv", "title": "Ambient and vacuum", "prefix": "combined"},
]

# ±1 standard deviation of the replicates ("sd"), or standard error ("sem")
ERROR_BARS = "sd"

# Every figure and fit uses the same runs: those marked In Envelope in the
# export, up to the 2.2 N load (2.246 N) that the vacuum tests reached, so
# ambient and vacuum cover the same stress range. Runs listed here are left out.
MAX_NORMAL_FORCE_N = 2.25
EXCLUDE_RUNS = {
    # 1.5 g/cm3, 1.4 N, in the vacuum campaign folder but tagged ambient
    "shear_test_08-09-2026_16-46-14.csv",
}

SERIES_COLOURS = ["#1F4E9C", "#C00000", "#217346", "#7030A0", "#BF8F00"]
SERIES_MARKERS = ["o", "s", "^", "D", "v"]
COND_ORDER = {"ambient": 0, "vacuum": 1}


# ── reading the sectioned export ───────────────────────────────────────────
def read_sections(path):
    """Split the export into {SECTION TITLE: [row dicts]}."""
    with open(path, encoding="utf-8-sig", newline="") as fh:
        raw = fh.read()
    lines = raw.replace("\r\n", "\n").replace("\r", "\n").split("\n")
    sections, title, buf = {}, None, []

    def flush():
        if title and buf:
            sections[title] = list(csv.DictReader(io.StringIO("\n".join(buf))))

    for line in lines:
        if line.startswith("#"):
            continue
        if line.strip() == "":
            flush()
            title, buf = None, []
            continue
        if title is None and "," not in line:
            title = line.strip()
            continue
        if title is not None:
            buf.append(line)
    flush()
    return sections


def fnum(row, key):
    v = (row.get(key) or "").strip()
    try:
        return float(v)
    except ValueError:
        return float("nan")


def selected_runs(runs):
    """The runs every fit uses: In Envelope, at most MAX_NORMAL_FORCE_N, and not
    in EXCLUDE_RUNS."""
    return [r for r in runs
            if (r.get("In Envelope") or "").strip() == "yes"
            and (r.get("File") or "").strip() not in EXCLUDE_RUNS
            and fnum(r, "Normal Force (N)") <= MAX_NORMAL_FORCE_N]


def cohesion_groups(runs):
    """One envelope per (condition, density) from the selected runs, in the
    layout of the export's COHESION VS DENSITY section. Computed here rather
    than read from the export, so it always matches the runs the other figures
    use."""
    buckets = {}
    for r in runs:
        d = fnum(r, "Density (g/cm3)")
        if d > 0:
            buckets.setdefault(((r.get("Condition") or "").strip(), round(d, 2)), []).append(r)
    out = []
    for (cond, dens), rows in sorted(buckets.items(), key=lambda kv: (COND_ORDER.get(kv[0][0], 9), kv[0][1])):
        x = np.array([fnum(r, "Normal Stress (kPa)") for r in rows])
        y = np.array([fnum(r, "Peak Shear Stress (kPa)") for r in rows])
        enough = len(set(np.round(x, 6))) >= 2 and len(x) >= 3
        a, b, r2, se_a = ols(x, y) if enough else (float("nan"),) * 4
        out.append({"Condition": cond, "Density (g/cm3)": "%g" % dens, "Runs": str(len(rows)),
                    "Cohesion c (kPa)": "%.10g" % a if enough else "",
                    "c Std Error (kPa)": "%.10g" % se_a if enough else "",
                    "Friction Angle phi (deg)": "%.10g" % np.degrees(np.arctan(b)) if enough else "",
                    "Envelope R2": "%.10g" % r2 if enough else "",
                    "In Exponential Fit": "yes" if enough else "no (needs 2+ normal stresses)"})
    return out


def ols(x, y):
    """Least squares y = a + b x, with R² and the standard error of a."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    n = len(x)
    b, a = np.polyfit(x, y, 1)
    resid = y - (a + b * x)
    ss_res = float((resid ** 2).sum())
    ss_tot = float(((y - y.mean()) ** 2).sum())
    r2 = 1 - ss_res / ss_tot if ss_tot > 0 else 1.0
    se_a = (
        np.sqrt(ss_res / (n - 2)) * np.sqrt(1 / n + x.mean() ** 2 / ((x - x.mean()) ** 2).sum())
        if n > 2 else float("nan")
    )
    return a, b, r2, se_a


# ── house style: journal figure ────────────────────────────────────────────
def apply_style():
    available = {f.name for f in matplotlib.font_manager.fontManager.ttflist}
    family = next((f for f in ("Times New Roman", "Cambria", "DejaVu Serif") if f in available),
                  "DejaVu Serif")
    plt.rcParams.update({
        "font.family": "serif",
        "font.serif": [family],
        "mathtext.fontset": "stix",
        "font.size": 10.5,
        "axes.titlesize": 12,
        "axes.labelsize": 11.5,
        "legend.fontsize": 9,
        "xtick.labelsize": 10,
        "ytick.labelsize": 10,
        "figure.facecolor": "white",
        "axes.facecolor": "white",
        "savefig.facecolor": "white",
        "axes.edgecolor": "black",
        "axes.linewidth": 1.0,
        "axes.grid": True,
        "grid.color": "#C8C8C8",
        "grid.linewidth": 0.6,
        "grid.linestyle": "-",
        "xtick.direction": "out",
        "ytick.direction": "out",
        "xtick.color": "black",
        "ytick.color": "black",
        "legend.frameon": True,
        "legend.edgecolor": "black",
        "legend.framealpha": 1.0,
        "legend.fancybox": False,
        "figure.dpi": 120,
    })
    return family


def finish_axes(ax, xbins=10, ybins=10):
    """Black box on all four sides, dense major gridlines, minor grid between."""
    for side in ("top", "right", "bottom", "left"):
        ax.spines[side].set_visible(True)
        ax.spines[side].set_color("black")
        ax.spines[side].set_linewidth(1.0)
    ax.xaxis.set_major_locator(MaxNLocator(nbins=xbins, steps=[1, 2, 2.5, 5, 10]))
    ax.yaxis.set_major_locator(MaxNLocator(nbins=ybins, steps=[1, 2, 2.5, 5, 10]))
    ax.xaxis.set_minor_locator(AutoMinorLocator(2))
    ax.yaxis.set_minor_locator(AutoMinorLocator(2))
    ax.grid(True, which="major", color="#C8C8C8", linewidth=0.6, zorder=0)
    ax.grid(True, which="minor", color="#E8E8E8", linewidth=0.5, zorder=0)
    ax.tick_params(which="major", length=4.5, width=0.9, color="black")
    ax.tick_params(which="minor", length=2.5, width=0.7, color="#808080")
    ax.set_axisbelow(True)


def frame_figure(fig):
    """The black border drawn round the whole figure in the reference."""
    fig.add_artist(Rectangle((0.004, 0.004), 0.992, 0.992, transform=fig.transFigure,
                             fill=False, edgecolor="black", linewidth=1.1, zorder=1000))


def figure_with_equation_panel(n_lines, width=7.0, plot_height=4.7):
    """Plot on top, fit equations in their own boxed panel underneath: the data
    fills the panel, so the equations cannot sit inside it without covering
    something."""
    panel_height = 0.30 + 0.30 * n_lines
    gap = 0.85          # room for the x tick labels and axis label between the two
    # margins set in inches rather than left to the default fractions, which put
    # 11% of the figure height of dead space under the panel and inside the frame
    bottom_in, top_in = 0.16, 0.45
    fig_h = plot_height + gap + panel_height + bottom_in + top_in
    fig, (ax, axeq) = plt.subplots(
        2, 1, figsize=(width, fig_h),
        gridspec_kw={"height_ratios": [plot_height, panel_height],
                     "hspace": gap / ((plot_height + panel_height) / 2.0)})
    fig.subplots_adjust(bottom=bottom_in / fig_h, top=1 - top_in / fig_h)
    axeq.grid(False)
    axeq.set_xticks([])
    axeq.set_yticks([])
    axeq.set_facecolor("white")
    for side in ("top", "right", "bottom", "left"):
        axeq.spines[side].set_visible(True)
        axeq.spines[side].set_color("black")
        axeq.spines[side].set_linewidth(1.0)
    return fig, ax, axeq


def fill_equation_panel(axeq, lines, header="Fitted relationships"):
    slots = len(lines) + 1          # header plus one row per relationship
    axeq.text(0.018, 1 - 0.5 / slots, header, transform=axeq.transAxes, va="center", ha="left",
              fontsize=10, fontweight="bold", color="black")
    for i, text in enumerate(lines):
        axeq.text(0.045, 1 - (i + 1.5) / slots, text, transform=axeq.transAxes,
                  va="center", ha="left", fontsize=10.2)


def marker_only_legend(ax, **kw):
    """Legend showing just the marker. The error bars are self-evident on the
    data points, and inside a small swatch a bar with caps reads as part of the
    symbol -- which matters when filled vs open markers carry meaning."""
    handles, labels = ax.get_legend_handles_labels()
    # an ErrorbarContainer's first element is its marker line
    handles = [h[0] if hasattr(h, "lines") else h for h in handles]
    return ax.legend(handles, labels, **kw)


def set_title(ax, text):
    ax.set_title(text, pad=9, fontweight="bold", color="black")


def save(fig, prefix, name):
    """Each dataset writes into its own folder. Filenames keep the prefix too,
    so a figure still says what it is once it has been pasted into a report."""
    out_dir = os.path.join(HERE, prefix)
    os.makedirs(out_dir, exist_ok=True)
    frame_figure(fig)
    out = os.path.join(out_dir, "%s_%s.png" % (prefix, name))
    fig.savefig(out, dpi=300, bbox_inches="tight", pad_inches=0.12)
    print("   wrote %s" % os.path.relpath(out, HERE).replace(os.sep, "/"))


def cond_of(rows):
    """The condition a campaign was run under (majority of its runs)."""
    return Counter((r.get("Condition") or "").strip() for r in rows).most_common(1)[0][0]


# ── figure 1: failure envelope ─────────────────────────────────────────────
def plot_envelope(runs, title, prefix):
    by_campaign = {}
    for r in runs:
        if (r.get("In Envelope") or "").strip() != "yes":
            continue
        by_campaign.setdefault(r["Campaign"], []).append(r)

    series = [{"camp": c, "rows": rs, "density": fnum(rs[0], "Density (g/cm3)"), "cond": cond_of(rs)}
              for c, rs in by_campaign.items()]
    series.sort(key=lambda s: (-s["density"], COND_ORDER.get(s["cond"], 9)))
    mixed = len({s["cond"] for s in series}) > 1

    densities = sorted({s["density"] for s in series}, reverse=True)
    dens_idx = {d: i for i, d in enumerate(densities)}

    fig, ax, axeq = figure_with_equation_panel(len(series))
    summary, eq_lines = [], []

    for s in series:
        rows, camp, density, cond = s["rows"], s["camp"], s["density"], s["cond"]
        i = dens_idx[density]
        colour = SERIES_COLOURS[i % len(SERIES_COLOURS)]
        marker = SERIES_MARKERS[i % len(SERIES_MARKERS)]
        vacuum = mixed and cond == "vacuum"

        sigma_all = np.array([fnum(r, "Normal Stress (kPa)") for r in rows])
        tau_all = np.array([fnum(r, "Peak Shear Stress (kPa)") for r in rows])

        levels = sorted(set(np.round(sigma_all, 6)))
        xs = np.array(levels)
        means = np.array([tau_all[np.isclose(sigma_all, s_)].mean() for s_ in levels])
        sds = np.array([tau_all[np.isclose(sigma_all, s_)].std(ddof=1)
                        if (np.isclose(sigma_all, s_)).sum() > 1 else 0.0 for s_ in levels])
        ns = np.array([(np.isclose(sigma_all, s_)).sum() for s_ in levels])
        err = sds if ERROR_BARS == "sd" else sds / np.sqrt(np.maximum(ns, 1))

        a, b, r2, se_a = ols(sigma_all, tau_all)
        phi = np.degrees(np.arctan(b))
        summary.append((camp, cond, density, len(rows), a, se_a, phi, r2))

        # a mixed figure already carries the condition, so the run count would
        # only lengthen the wording
        label = (r"$\rho$ = %.1f g/cm$^3$, %s" % (density, cond) if mixed
                 else r"$\rho$ = %.1f g/cm$^3$  ($n$ = %d)" % (density, len(rows)))
        eq_lines.append(r"$\rho$ = %.1f%s:   $\tau_f$ = %.3f + $\sigma_n\,$tan(%.1f$\degree$),   $R^2$ = %.3f"
                        % (density, (" " + cond) if mixed else "", a, phi, r2))

        xline = np.linspace(0, sigma_all.max() * 1.10, 50)
        ax.plot(xline, a + b * xline, color=colour, linewidth=1.3,
                linestyle="--" if vacuum else "-", zorder=2)
        ax.errorbar(
            xs, means, yerr=err, fmt=marker, markersize=5.4,
            markerfacecolor="white" if vacuum else colour,
            markeredgecolor=colour if vacuum else "black", markeredgewidth=1.0 if vacuum else 0.7,
            ecolor="black", elinewidth=0.8, capsize=3, capthick=0.8,
            linestyle="none", zorder=3, label=label,
        )

    set_title(ax, "Direct shear failure envelope: %s" % title)
    ax.set_xlabel(r"Normal Stress ($\sigma_n$, kPa)")
    ax.set_ylabel(r"Peak Shear Stress ($\tau_f$, kPa)")
    ax.set_xlim(left=0)
    top = max(l.get_ydata().max() for l in ax.get_lines() if len(l.get_ydata()))
    ax.set_ylim(0, top * 1.16)
    marker_only_legend(ax, loc="upper left", handletextpad=0.5, borderpad=0.55,
                       ncol=2 if len(series) > 3 else 1, columnspacing=1.2)
    finish_axes(ax)
    fill_equation_panel(axeq, eq_lines)
    save(fig, prefix, "failure_envelope")
    plt.close(fig)
    return summary


# ── figure 2: cohesion vs density ──────────────────────────────────────────
def plot_cohesion(groups, title, prefix):
    by_cond = {}
    for g in groups:
        if (g.get("Cohesion c (kPa)") or "").strip():
            by_cond.setdefault(g["Condition"], []).append(g)
    dropped = [g for g in groups if not (g.get("Cohesion c (kPa)") or "").strip()]

    if not any(len(v) >= 2 for v in by_cond.values()):
        print("   cohesion figure skipped: no condition has cohesion at 2+ densities")
        return

    mixed = len(by_cond) > 1
    fig, ax, axeq = figure_with_equation_panel(len(by_cond), width=6.2)
    top, lo, hi, eq_lines = 0.0, None, None, []

    for ci, cond in enumerate(sorted(by_cond, key=lambda c: COND_ORDER.get(c, 9))):
        pts = by_cond[cond]
        colour = SERIES_COLOURS[ci % len(SERIES_COLOURS)]
        vacuum = mixed and cond == "vacuum"
        dens = np.array([fnum(g, "Density (g/cm3)") for g in pts])
        # cohesion is reported in Pa: these values are fractions of a kPa, so Pa
        # avoids a leading "0.00" on every label
        coh = np.array([fnum(g, "Cohesion c (kPa)") for g in pts]) * 1000.0
        err = np.array([fnum(g, "c Std Error (kPa)") for g in pts]) * 1000.0
        order = np.argsort(dens)
        dens, coh, err = dens[order], coh[order], err[order]
        lo = dens.min() if lo is None else min(lo, dens.min())
        hi = dens.max() if hi is None else max(hi, dens.max())

        if len(dens) >= 2:
            B, lnA = np.polyfit(dens, np.log(coh), 1)
            A = float(np.exp(lnA))
            if len(dens) < 3:
                eq_lines.append(r"%s:   $c\,(\rho)$ = %.3g $e^{%.3f\rho}$ Pa   (Only two values, exact fit)"
                                % (cond.capitalize(), A, B))
            else:
                pred = np.log(A) + B * dens
                r2 = 1 - ((np.log(coh) - pred) ** 2).sum() / ((np.log(coh) - np.log(coh).mean()) ** 2).sum()
                eq_lines.append(r"%s:   $c\,(\rho)$ = %.3g $e^{%.3f\rho}$ Pa,   $R^2_{\ln c}$ = %.3f"
                                % (cond.capitalize(), A, B, r2))
            pad = 0.04
            xs = np.linspace(dens.min() - pad, dens.max() + pad, 200)
            curve = A * np.exp(B * xs)
            ax.plot(xs, curve, color=colour, linewidth=1.4,
                    linestyle="-" if cond == "ambient" else ":", zorder=2)   # ambient solid, vacuum dotted
            top = max(top, float(curve.max()))

        ax.errorbar(dens, coh, yerr=err, fmt=SERIES_MARKERS[ci % len(SERIES_MARKERS)], markersize=6.2,
                    markerfacecolor="white" if vacuum else colour,
                    markeredgecolor=colour if vacuum else "black", markeredgewidth=1.0 if vacuum else 0.7,
                    ecolor="black", elinewidth=0.8, capsize=3, capthick=0.8,
                    linestyle="none", zorder=3,
                    label=cond.capitalize() if mixed
                          else "Measured (error bars: standard error of intercept)")
        top = max(top, float((coh + err).max()))

    set_title(ax, "Cohesion vs density: %s" % title)
    ax.set_xlabel(r"Density ($\rho$, g/cm$^3$)")
    ax.set_ylabel(r"Cohesion ($c$, Pa)")
    # a wider window than the data needs, so the few density points read as a
    # group rather than being strung across the panel
    ax.set_xlim(lo - 0.16, hi + 0.16)
    ax.set_ylim(0, top * 1.22)
    marker_only_legend(ax, loc="upper left", handletextpad=0.5, borderpad=0.55)
    finish_axes(ax)
    fill_equation_panel(axeq, eq_lines)
    save(fig, prefix, "cohesion_vs_density")
    plt.close(fig)

    for g in dropped:
        print("   note: %s %s g/cm3 left off the cohesion figure (%s)"
              % (g.get("Condition"), g.get("Density (g/cm3)"), g.get("In Exponential Fit")))


# ── figure 3: friction angle vs density ────────────────────────────────────
def friction_groups(runs):
    """phi and its standard error per (condition, density).

    The export carries phi but not its uncertainty, so both are recomputed from
    the individual runs. SE(phi) comes from the standard error of the fitted
    slope by the delta method: d(arctan b)/db = 1/(1 + b^2)."""
    buckets = {}
    for r in runs:
        if (r.get("In Envelope") or "").strip() != "yes":
            continue
        d = fnum(r, "Density (g/cm3)")
        if not (d > 0):
            continue
        buckets.setdefault(((r.get("Condition") or "").strip(), round(d, 2)), []).append(r)

    out = []
    for (cond, dens), rows in buckets.items():
        x = np.array([fnum(r, "Normal Stress (kPa)") for r in rows])
        y = np.array([fnum(r, "Peak Shear Stress (kPa)") for r in rows])
        if len(set(np.round(x, 6))) < 2 or len(x) < 3:
            continue
        n = len(x)
        b, a = np.polyfit(x, y, 1)
        resid = y - (a + b * x)
        s = np.sqrt((resid ** 2).sum() / (n - 2))
        se_b = s / np.sqrt(((x - x.mean()) ** 2).sum())
        out.append({"cond": cond, "dens": dens, "n": n,
                    "phi": np.degrees(np.arctan(b)),
                    "se_phi": np.degrees(se_b / (1 + b ** 2))})
    out.sort(key=lambda g: (COND_ORDER.get(g["cond"], 9), g["dens"]))
    return out


def plot_friction(runs, title, prefix):
    groups = friction_groups(runs)
    by_cond = {}
    for g in groups:
        by_cond.setdefault(g["cond"], []).append(g)
    if not any(len(v) >= 2 for v in by_cond.values()):
        print("   friction figure skipped: no condition has 2+ densities")
        return

    mixed = len(by_cond) > 1
    fig, ax, axeq = figure_with_equation_panel(len(by_cond), width=6.2)
    top, lo, hi, eq_lines = 0.0, None, None, []

    for ci, cond in enumerate(sorted(by_cond, key=lambda c: COND_ORDER.get(c, 9))):
        pts = sorted(by_cond[cond], key=lambda g: g["dens"])
        colour = SERIES_COLOURS[ci % len(SERIES_COLOURS)]
        vacuum = mixed and cond == "vacuum"
        dens = np.array([g["dens"] for g in pts])
        phi = np.array([g["phi"] for g in pts])
        err = np.array([g["se_phi"] for g in pts])
        lo = dens.min() if lo is None else min(lo, dens.min())
        hi = dens.max() if hi is None else max(hi, dens.max())

        if len(dens) >= 2:
            b, a = np.polyfit(dens, phi, 1)
            if len(dens) < 3:
                eq_lines.append(r"%s:   $\varphi\,(\rho)$ = %.1f + %.1f$\rho$ deg   (Only two values, exact fit)"
                                % (cond.capitalize(), a, b))
            else:
                pred = a + b * dens
                r2 = 1 - ((phi - pred) ** 2).sum() / ((phi - phi.mean()) ** 2).sum()
                eq_lines.append(r"%s:   $\varphi\,(\rho)$ = %.1f + %.1f$\rho$ deg,   $R^2$ = %.3f"
                                % (cond.capitalize(), a, b, r2))
            pad = 0.04
            xs = np.linspace(dens.min() - pad, dens.max() + pad, 100)
            ax.plot(xs, a + b * xs, color=colour, linewidth=1.4,
                    linestyle="-" if cond == "ambient" else ":", zorder=2)   # ambient solid, vacuum dotted
            top = max(top, float((a + b * xs).max()))

        ax.errorbar(dens, phi, yerr=err, fmt=SERIES_MARKERS[ci % len(SERIES_MARKERS)], markersize=6.2,
                    markerfacecolor="white" if vacuum else colour,
                    markeredgecolor=colour if vacuum else "black", markeredgewidth=1.0 if vacuum else 0.7,
                    ecolor="black", elinewidth=0.8, capsize=3, capthick=0.8,
                    linestyle="none", zorder=3,
                    label=cond.capitalize() if mixed
                          else "Measured (error bars: standard error of slope)")
        top = max(top, float((phi + err).max()))

    set_title(ax, "Internal friction angle vs density: %s" % title)
    ax.set_xlabel(r"Density ($\rho$, g/cm$^3$)")
    ax.set_ylabel(r"Internal Friction Angle ($\varphi$, deg)")
    ax.set_xlim(lo - 0.16, hi + 0.16)
    ax.set_ylim(0, top * 1.28)
    marker_only_legend(ax, loc="upper left", handletextpad=0.5, borderpad=0.55)
    finish_axes(ax)
    fill_equation_panel(axeq, eq_lines)
    save(fig, prefix, "friction_vs_density")
    plt.close(fig)


# ── figure 4: shear strength surface over normal stress and density ────────
# tau(sigma, rho) = c(rho) + sigma tan(phi(rho)), with c(rho) = A e^(B rho) and
# phi(rho) linear: the relations on the cohesion and friction figures, combined.
# Every source -- a GUI export or a published table -- is reduced to plain
# (rho, sigma, tau) points first, so all surfaces come from the identical model.

SURFACE_STYLE = {                       # colour, marker, filled
    "ambient": ("#1F4E9C", "o", True),
    "vacuum":  ("#C00000", "s", False),
    "dotson":  ("#404040", "^", True),
}


def surface_points(runs):
    """(rho, sigma, tau) for the runs of the export's majority condition, so a
    stray mislabelled run cannot sneak a second condition into one surface."""
    cond = Counter((r.get("Condition") or "").strip() for r in runs).most_common(1)[0][0]
    keep = [r for r in selected_runs(runs)
            if (r.get("Condition") or "").strip() == cond
            and fnum(r, "Density (g/cm3)") > 0]
    return (np.array([round(fnum(r, "Density (g/cm3)"), 2) for r in keep]),
            np.array([fnum(r, "Normal Stress (kPa)") for r in keep]),
            np.array([fnum(r, "Peak Shear Stress (kPa)") for r in keep]))


def load_dotson():
    path = os.path.join(HERE, "dotson", "dotson_data.csv")
    if not os.path.exists(path):
        return None
    rows = [l for l in open(path, encoding="utf-8") if l.strip() and not l.startswith("#")]
    data = list(csv.DictReader(io.StringIO("".join(rows))))
    return (np.array([fnum(r, "Density (g/cm3)") for r in data]),
            np.array([fnum(r, "Normal Stress (kPa)") for r in data]),
            np.array([fnum(r, "Shear Strength (kPa)") for r in data]))


def fit_surface(rho, sig, tau):
    """Envelope per density, then c exponential and phi linear across density."""
    per = []
    for d in sorted(set(np.round(rho, 3))):
        m = np.isclose(rho, d)
        if len(set(np.round(sig[m], 6))) < 2:
            continue
        b, a = np.polyfit(sig[m], tau[m], 1)
        per.append((d, a, b))
    if len(per) < 2 or any(a <= 0 for _, a, _ in per):
        return None
    dens = np.array([p[0] for p in per])
    B, lnA = np.polyfit(dens, np.log([p[1] for p in per]), 1)
    pb, pa = np.polyfit(dens, np.degrees(np.arctan([p[2] for p in per])), 1)

    def f(s, r):
        return np.exp(lnA) * np.exp(B * r) + s * np.tan(np.radians(pa + pb * r))

    pred = f(sig, rho)
    r2 = 1 - ((tau - pred) ** 2).sum() / ((tau - tau.mean()) ** 2).sum()
    return {"f": f, "A": float(np.exp(lnA)), "B": B, "pa": pa, "pb": pb, "r2": r2,
            "rho_lo": dens.min(), "rho_hi": dens.max(), "sig_hi": sig.max(), "n_dens": len(dens)}


def draw_surface(ax, model, rho, sig, tau, key, label=None, grid=26, lw=0.45):
    colour, marker, filled = SURFACE_STYLE.get(key, ("#555555", "o", True))
    # the surface covers each source's tested range only -- no extrapolation
    R, S = np.meshgrid(np.linspace(model["rho_lo"], model["rho_hi"], grid),
                       np.linspace(0, model["sig_hi"], grid))
    ax.plot_wireframe(R, S, model["f"](S, R), rstride=1, cstride=1,
                      color=colour, linewidth=lw, alpha=0.85)
    ax.scatter(rho, sig, tau, marker=marker, s=22, depthshade=False,
               facecolors=colour if filled else "white", edgecolors=colour if not filled else "black",
               linewidths=0.9 if not filled else 0.5, label=label)


def style_3d(ax, title, zmax):
    # origin nearest the viewer, normal stress receding left, density right
    ax.view_init(elev=24, azim=-135)
    ax.set_xlabel(r"Density ($\rho$, g/cm$^3$)", labelpad=10)
    ax.set_ylabel(r"Normal Stress ($\sigma_n$, kPa)", labelpad=10)
    ax.set_zlabel(r"Shear Strength ($\tau_f$, kPa)", labelpad=8)
    ax.set_zlim(0, zmax * 1.05)
    # 0.1 g/cm3 steps: at 0.05 the labels run into each other on a 1.4-1.8 axis
    ax.xaxis.set_major_locator(MaxNLocator(nbins=5, steps=[1, 2, 5, 10]))
    for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
        axis.set_pane_color((1, 1, 1, 1))
        axis._axinfo["grid"].update(color="#D0D0D0", linewidth=0.6)
    ax.set_box_aspect(None, zoom=0.97)
    ax.set_title(title, pad=0, fontweight="bold")


def surface_equation(m):
    return (r"$\tau_f$ = %.3g $e^{%.3f\rho}$ + $\sigma_n$ tan(%.1f + %.1f$\rho$)$\degree$,   $R^2$ = %.3f"
            % (m["A"], m["B"], m["pa"], m["pb"], m["r2"]))


def plot_surface(rho, sig, tau, title, prefix):
    model = fit_surface(rho, sig, tau)
    if model is None:
        print("   surface skipped: needs cohesion > 0 at 2+ densities")
        return None
    fig = plt.figure(figsize=(7.2, 5.8))
    # a 3D box sits in a lot of empty axes area; let it fill the figure, leaving
    # room for the title above and the equation below
    fig.subplots_adjust(left=0.0, right=1.0, bottom=0.07, top=0.95)
    ax = fig.add_subplot(projection="3d")
    draw_surface(ax, model, rho, sig, tau, prefix, grid=31)
    style_3d(ax, "Shear strength surface: %s" % title, max(tau.max(), model["f"](model["sig_hi"], model["rho_hi"])))
    note = "" if model["n_dens"] >= 3 else "   (Only two values, exact fit)"
    fig.text(0.5, 0.035, surface_equation(model) + note, ha="center", fontsize=10.2)
    save(fig, prefix, "shear_strength_surface")
    plt.close(fig)
    print("   surface: %d densities, %d points, R2 = %.3f" % (model["n_dens"], len(rho), model["r2"]))
    return model


def plot_surface_comparison(sets, title="Shear strength surface comparison",
                            name="shear_strength_surfaces"):
    """All sources on one set of axes. sets: [(label, key, rho, sig, tau)]"""
    fig = plt.figure(figsize=(7.6, 6.8))
    fig.subplots_adjust(left=0.0, right=1.0, bottom=0.16, top=0.95)
    ax = fig.add_subplot(projection="3d")
    zmax, lines = 0.0, []
    for label, key, rho, sig, tau in sets:
        model = fit_surface(rho, sig, tau)
        if model is None:
            continue
        # a coarser mesh per surface keeps three overlapping wireframes legible
        draw_surface(ax, model, rho, sig, tau, key, label=label, grid=16, lw=0.55)
        zmax = max(zmax, tau.max(), model["f"](model["sig_hi"], model["rho_hi"]))
        lines.append("%s:  %s" % (label, surface_equation(model)))
    style_3d(ax, title, zmax)
    ax.legend(loc="upper left", bbox_to_anchor=(0.0, 0.93), handletextpad=0.4, borderpad=0.5)
    fig.text(0.5, 0.02, "\n".join(lines), ha="center", va="bottom", fontsize=9.4, linespacing=1.6)
    save(fig, "comparison", name)
    plt.close(fig)


# ── interactive explorer: the same surfaces as a single self-contained HTML ──

EXPLORER_SYMBOLS = {"ambient": ("circle", "circle"), "vacuum": ("square", "square"),
                    "dotson": ("diamond", "triangle-up")}      # 3D (no triangles there), 2D


def levels(values, gap):
    """Tested levels: sorted values merged into clusters closer than gap."""
    out = []
    for v in sorted(values):
        if out and v - out[-1][-1] < gap:
            out[-1].append(v)
        else:
            out.append([v])
    return [round(float(np.mean(c)), 3) for c in out]


# Dotson's own published surface, as supplied:
#   tau = sigma tan(20.86 rho^2 - 33.93 rho + 38.93 deg) + 0.46 e^(4.60 rho)
# 0.46 is in Pa (taken as kPa it gives c = 288 kPa at 1.4 g/cm3); stored in kPa.
DOTSON_PUBLISHED = {"A": 0.46e-3, "B": 4.60, "phi_poly": [38.93, -33.93, 20.86],
                    "rho_lo": 1.4, "rho_hi": 1.8}


def published_model(rho, sig, tau):
    """Dotson's published equation in the fit_surface layout, scored against his table."""
    m = DOTSON_PUBLISHED
    phi = sum(c * rho ** i for i, c in enumerate(m["phi_poly"]))
    pred = m["A"] * np.exp(m["B"] * rho) + sig * np.tan(np.radians(phi))
    r2 = 1 - ((tau - pred) ** 2).sum() / ((tau - tau.mean()) ** 2).sum()
    return dict(m, r2=r2, sig_hi=sig.max(), n_dens=len(set(np.round(rho, 3))))


def write_explorer(sets):
    sources, all_rho, all_sig = [], [], []
    for label, key, rho, sig, tau in sets:
        # Dotson appears twice: his published equation, and the same model form
        # fitted to his tabulated points; both carry those points for reference
        variants = [(key, label, "fit")]
        if key == "dotson":
            variants = [("dotson", "Dotson (published equation)", "published"),
                        ("dotson_fit", "Dotson (fitted to his data)", "fit")]
        for vkey, vlabel, kind in variants:
            if kind == "published":
                m = published_model(rho, sig, tau)
            else:
                m = fit_surface(rho, sig, tau)
                if m is None:
                    continue
                m = dict(m, phi_poly=[float(m["pa"]), float(m["pb"])])
            _, _, filled = SURFACE_STYLE.get(key, ("#555555", "o", True))
            s3, s2 = EXPLORER_SYMBOLS.get(key, ("circle", "circle"))
            sources.append({
                "key": vkey, "label": vlabel, "filled": filled, "symbol3d": s3, "symbol2d": s2,
                "published": kind == "published", "external": key == "dotson",
                "A": float(m["A"]), "B": float(m["B"]), "phi_poly": [float(c) for c in m["phi_poly"]],
                "r2": float(m["r2"]), "rho_lo": float(m["rho_lo"]), "rho_hi": float(m["rho_hi"]),
                "sig_hi": float(m["sig_hi"]), "n_dens": int(m["n_dens"]), "n_points": int(len(rho)),
                "points": [[round(float(a), 3), round(float(b), 4), round(float(c), 4)]
                           for a, b, c in zip(rho, sig, tau)],
            })
        all_rho += list(rho)
        all_sig += list(sig)
    if not sources:
        return
    data = {"sources": sources,
            "rho_levels": levels(all_rho, 0.03), "sig_levels": levels(all_sig, 0.03),
            "rho_tol": 0.025, "sig_tol": 0.02,
            "generated": datetime.date.today().isoformat()}
    template = open(os.path.join(HERE, "explorer_template.html"), encoding="utf-8").read()
    out = os.path.join(HERE, "comparison", "shear_strength_explorer.html")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w", encoding="utf-8") as fh:
        fh.write(template.replace("__DATA__", json.dumps(data)))
    print("   wrote %s" % os.path.relpath(out, HERE).replace(os.sep, "/"))


def run_dataset(ds):
    # the export lives beside its figures; a freshly dropped one in plotting/
    # is still picked up
    if os.path.isabs(ds["csv"]):
        path = ds["csv"]
    else:
        path = os.path.join(HERE, ds["prefix"], ds["csv"])
        if not os.path.exists(path) and os.path.exists(os.path.join(HERE, ds["csv"])):
            path = os.path.join(HERE, ds["csv"])
    print("%s  (%s)" % (ds["title"], os.path.basename(path)))
    sections = read_sections(path)
    exported = sections.get("SHEAR STRESS VS NORMAL STRESS - SELECTED RUNS", [])
    runs = selected_runs(exported)
    fits = sections.get("FAILURE ENVELOPE FIT - PER CAMPAIGN FOLDER", [])
    groups = cohesion_groups(runs)
    left_out = sum(1 for r in exported if (r.get("In Envelope") or "").strip() == "yes") - len(runs)
    print("   %d runs (%d left out: above %.2f N or excluded), %d campaigns, %d density groups"
          % (len(runs), left_out, MAX_NORMAL_FORCE_N, len(fits), len(groups)))

    summary = plot_envelope(runs, ds["title"], ds["prefix"])
    plot_cohesion(groups, ds["title"], ds["prefix"])
    plot_friction(runs, ds["title"], ds["prefix"])
    surface_pts = None
    if ds.get("surface"):
        surface_pts = surface_points(runs)
        plot_surface(*surface_pts, ds["title"], ds["prefix"])

    print("   %-16s %-8s %6s %5s %10s %10s %8s"
          % ("campaign", "cond", "rho", "runs", "c (kPa)", "phi (deg)", "R2"))
    for camp, cond, density, n, a, se_a, phi, r2 in summary:
        print("   %-16s %-8s %6.2f %5d %10.4f %10.2f %8.4f" % (camp, cond, density, n, a, phi, r2))

    # the export's own per-campaign fits use every run, so they only match
    # where nothing was left out
    if left_out:
        print("   (runs left out, so the export's own fits are not compared)")
        print()
        return surface_pts
    worst = 0.0
    for camp, _, _, _, a, _, phi, r2 in summary:
        row = next((f for f in fits if f["Campaign"] == camp), None)
        if not row:
            continue
        worst = max(worst, abs(a - fnum(row, "Cohesion c (kPa)")),
                    abs(phi - fnum(row, "Friction Angle phi (deg)")),
                    abs(r2 - fnum(row, "R2")))
    print("   largest disagreement with the export's own fits: %.2e" % worst)
    print()
    return surface_pts


def main():
    family = apply_style()
    print("font: %s | error bars: %s"
          % (family, "+/-1 SD of replicates" if ERROR_BARS == "sd" else "standard error"))
    print()
    if len(sys.argv) > 1:
        run_dataset({"csv": sys.argv[1],
                     "title": sys.argv[2] if len(sys.argv) > 2 else os.path.basename(sys.argv[1]),
                     "prefix": sys.argv[3] if len(sys.argv) > 3 else "figure"})
    else:
        surfaces = []
        for ds in DATASETS:
            pts = run_dataset(ds)
            if pts is not None:
                surfaces.append(("This study (%s)" % ds["prefix"], ds["prefix"]) + pts)

        dotson = load_dotson()
        if dotson is not None:
            print("Dotson  (dotson/dotson_data.csv)")
            plot_surface(*dotson, "Dotson", "dotson")
            surfaces.append(("Dotson", "dotson") + dotson)
            print()

        if len(surfaces) > 1:
            print("Comparison of %d surfaces" % len(surfaces))
            plot_surface_comparison(surfaces)
            pair = [x for x in surfaces if x[1] in ("ambient", "dotson")]
            if len(pair) == 2:
                plot_surface_comparison(pair, "Shear strength surfaces: ambient vs Dotson",
                                        "ambient_vs_dotson_surfaces")
        if surfaces:
            write_explorer(surfaces)


if __name__ == "__main__":
    main()
