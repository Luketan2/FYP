"""Shear travel sensitivity check: how much could the results move if the
low-density runs had been sheared further?

The ambient tests were stopped at 4 mm of travel to stop simulant spilling from
the box, and at 1.4 and 1.5 g/cm3 some curves were still rising when they
stopped. This is a sensitivity analysis only: nothing in the data or in the
paper's results is corrected. It asks how far c and phi could move if every run
had been sheared to TARGET_MM (10% of the 60 mm box width).

  1. Each run is processed as in plot_curves (contact alignment, ripple notch,
     SG 51/3). A run is "still rising" if the slope over its last 1 mm is above
     RISING_SLOPE.
  2. Each still-rising run, except those in NOT_EXTENDED (vacuum 1.5 g/cm3,
     which were already sheared to about 5 mm), is extended to TARGET_MM three
     ways:
     Both line extensions start from the end of a least-squares line fitted
     over the last 1 mm, not the last recorded point, so noise at the very end
     does not shift them:
       straight line   -- that line's slope held constant
       decaying slope  -- that slope falling linearly to zero at TARGET_MM,
                          i.e. half the straight-line rise (best estimate)
       hyperbola       -- tau0 + d/(a + b d) fitted to the whole curve
  3. The extension methods are checked on runs that did go further (vacuum
     1.5 g/cm3, 5-6 mm; the 004 sand runs, 10 mm): each is cut at 2.5-3.8 mm
     where it is still rising, and every method's predicted peak is compared
     with the real one.
  4. The envelopes are refitted with the export peaks plus each method's gain,
     for every condition, and compared with the reported values.

Writes plotting/truncation/: truncation_sensitivity.pdf, the figures, and
per_run.csv, hindcast.csv and sensitivity.csv.

Usage:  python plot_truncation.py
"""

import csv
import datetime
import glob
import os
import warnings

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.platypus import PageBreak, SimpleDocTemplate, Spacer
from reportlab.lib import colors
from scipy.optimize import curve_fit

import plot_envelope as pe
import plot_curves as pc
from plot_verification import FONT, P, PAGE_W, bullets, facts, keep, picture, pm, table

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, "..", "Data")
OUT_DIR = os.path.join(HERE, "truncation")
OUT = os.path.join(OUT_DIR, "truncation_sensitivity.pdf")
EXPORT = os.path.join(HERE, "combined", "envelope_combined.csv")

AREA_M2 = 0.06 * 0.06
TARGET_MM = 6.0          # 10% of the 60 mm box width
RISING_SLOPE = 0.1       # N/mm over the last 1 mm
# left as recorded: the vacuum 1.5 g/cm3 runs were sheared to ~5 mm already (team decision, 18 Oct 2026)
NOT_EXTENDED = {("vacuum", 1.5)}
SLOPE_WINDOW_MM = 1.0
HINDCAST_CUTS = (2.5, 3.0, 3.5, 3.8)
HINDCAST_RUNS = ["campaigns/011_1.5gcm_vac/*/*.csv", "campaigns/004_dry_bunnings/*/*.csv"]
METHODS = ["line", "decay", "hyperbola"]
METHOD_NAMES = {"none": "Reported", "line": "Straight line",
                "decay": "Decaying slope (best estimate)", "hyperbola": "Hyperbola"}
METHOD_COLOURS = {"line": "#C00000", "decay": "#1F4E9C", "hyperbola": "#217346"}
GROUPS = [("ambient", 1.4), ("ambient", 1.5), ("ambient", 1.7), ("vacuum", 1.5), ("vacuum", 1.7)]

warnings.filterwarnings("ignore", category=RuntimeWarning)


# ── extending a curve ──────────────────────────────────────────────────────
def end_trend(x, y):
    """Least-squares line over the last SLOPE_WINDOW_MM: (level at the last
    point, slope). The level is where the extensions start, so a run that
    happens to end on a dip or spike does not shift them."""
    m = x >= x[-1] - SLOPE_WINDOW_MM
    s, c = np.polyfit(x[m], y[m], 1)
    return float(c + s * x[-1]), float(s)


def end_slope(x, y):
    return end_trend(x, y)[1]


def hyperbola(d, t0, a, b):
    return t0 + d / (a + b * d)


def fit_hyperbola(x, y):
    m = x > 0
    try:
        p, _ = curve_fit(hyperbola, x[m], y[m], p0=[0.7, 0.5, 1 / max(y.max(), 1e-3)],
                         bounds=([0, 1e-6, 1e-6], [5, 50, 50]), maxfev=20000)
        return p
    except (RuntimeError, ValueError):
        return None


def extension(x, y, method, target):
    """(xs, ys) of the curve extended from the end of its trend line to target,
    or None. "decay_last" starts from the last recorded point instead, kept
    for comparison in the hindcast."""
    x_end = x[-1]
    level, s = end_trend(x, y)
    if method == "decay_last":
        level = y[-1]
    if target <= x_end:
        return None
    xs = np.linspace(x_end, target, 60)
    if method == "line":
        return xs, level + max(s, 0) * (xs - x_end)
    if method in ("decay", "decay_last"):       # slope falls linearly from s to 0 at the target
        d = xs - x_end
        return xs, level + max(s, 0) * (d - d ** 2 / (2 * (target - x_end)))
    if method == "hyperbola":
        p = fit_hyperbola(x, y)
        return None if p is None else (xs, hyperbola(xs, *p))
    raise ValueError(method)


def predicted_peak(x, y, method, target):
    if method == "none":
        return float(y.max())
    if method == "kondner":     # d/tau = a + b d on d >= 0.5 mm, through the origin
        m = x >= 0.5
        b, a = np.polyfit(x[m], x[m] / y[m], 1)
        return max(float(y.max()), target / (a + b * target))
    if method in ("exponential", "power"):
        fn, p0, lo, hi = {
            "exponential": (lambda d, t0, A, d0: t0 + A * (1 - np.exp(-d / d0)),
                            [0.7, y.max(), 1.0], [0, 0, 0.01], [5, 20, 20]),
            "power": (lambda d, t0, k, n: t0 + k * d ** n, [0.5, 0.5, 0.5], [0, 0, 0.05], [5, 20, 1.0]),
        }[method]
        m = x > 0
        try:
            p, _ = curve_fit(fn, x[m], y[m], p0=p0, bounds=(lo, hi), maxfev=20000)
        except (RuntimeError, ValueError):
            return float("nan")
        return max(float(y.max()), float(fn(np.linspace(0.01, target, 300), *p).max()))
    ext = extension(x, y, method, target)
    return float(y.max()) if ext is None else max(float(y.max()), float(ext[1].max()))


# ── the runs in the paper ──────────────────────────────────────────────────
def paper_runs():
    rows = pe.selected_runs(pe.read_sections(EXPORT)["SHEAR STRESS VS NORMAL STRESS - SELECTED RUNS"])
    runs = []
    for r in rows:
        path = os.path.join(DATA, r["Folder"], r["File"])
        c = pc.process(path)
        x, y = c["x"], c["y"]
        k = x >= 0
        x, y = x[k], y[k]
        run = {"file": r["File"], "cond": r["Condition"].strip(), "rho": pe.fnum(r, "Density (g/cm3)"),
               "normal": pe.fnum(r, "Normal Force (N)"), "x": x, "y": y,
               "export_peak": pe.fnum(r, "Peak Shear Stress (kPa)") * AREA_M2 * 1000,
               "travel": float(x[-1]), "peak": float(y.max()), "peak_x": float(x[np.argmax(y)]),
               "slope": end_slope(x, y)}
        run["rising"] = run["slope"] > RISING_SLOPE
        run["extend"] = run["rising"] and (run["cond"], round(run["rho"], 1)) not in NOT_EXTENDED
        run["gain"] = {m: (max(0.0, predicted_peak(x, y, m, TARGET_MM) - run["peak"]) if run["extend"] else 0.0)
                       for m in METHODS}
        runs.append(run)
    return runs


def envelope(points):
    """Mohr-Coulomb fit of (normal N, peak N): c, SE c (Pa), phi, SE phi (deg), R²."""
    s = np.array([p[0] for p in points]) / AREA_M2
    t = np.array([p[1] for p in points]) / AREA_M2
    X = np.c_[np.ones_like(s), s]
    beta = np.linalg.lstsq(X, t, rcond=None)[0]
    r = t - X @ beta
    cov = (r @ r) / (len(t) - 2) * np.linalg.inv(X.T @ X)
    phi = np.degrees(np.arctan(beta[1]))
    se_phi = np.degrees(np.sqrt(cov[1, 1]) / (1 + beta[1] ** 2))
    r2 = 1 - (r @ r) / ((t - t.mean()) ** 2).sum()
    return beta[0], np.sqrt(cov[0, 0]), phi, se_phi, r2


def sensitivity(runs):
    out = {}
    for method in ["none"] + METHODS:
        for cond, rho in GROUPS:
            pts = [(r["normal"], r["export_peak"] + (0 if method == "none" else r["gain"][method]))
                   for r in runs if r["cond"] == cond and abs(r["rho"] - rho) < 1e-6]
            raised = sum(1 for r in runs if r["cond"] == cond and abs(r["rho"] - rho) < 1e-6
                         and method != "none" and r["gain"][method] > 0.005)
            out[method, cond, rho] = envelope(pts) + (raised,)
    return out


# ── hindcast on runs that went further ─────────────────────────────────────
HINDCAST_METHODS = ["none", "line", "decay", "decay_last", "hyperbola", "kondner", "exponential", "power"]
HINDCAST_NAMES = {"none": "No extension", "line": "Straight line", "decay": "Decaying slope",
                  "decay_last": "Decaying slope from last point",
                  "hyperbola": "Hyperbola (offset)", "kondner": "Kondner hyperbola",
                  "exponential": "Exponential approach", "power": "Power law"}


def hindcast():
    curves, cases = [], []
    for pattern in HINDCAST_RUNS:
        for path in sorted(glob.glob(os.path.join(DATA, pattern)), key=pc.run_time):
            if os.path.basename(path) in pe.EXCLUDE_RUNS:
                continue
            c = pc.process(path)
            k = c["x"] >= 0
            x, y = c["x"][k], c["y"][k]
            target = min(TARGET_MM, float(x[-1]))
            w = x <= target
            true, true_x = float(y[w].max()), float(x[w][np.argmax(y[w])])
            if true_x > x[-1] - 0.3:          # no real peak inside the run: truth unknown
                continue
            curve = {"path": path, "x": x, "y": y, "true": true, "true_x": true_x, "target": target,
                     "label": "%s, %s" % ("sand (004)" if "004" in path else "LHS-1 vac 1.5",
                                          os.path.basename(path)[11:30]), "cuts": []}
            for cut in HINDCAST_CUTS:
                m = x <= cut
                xc, yc = x[m], y[m]
                if cut > true_x - 0.2 or end_slope(xc, yc) <= RISING_SLOPE \
                        or np.argmax(yc) < len(yc) - len(yc) // 8:
                    continue
                pred = {m_: predicted_peak(xc, yc, m_, target) for m_ in HINDCAST_METHODS}
                case = {"curve": curve["label"], "cut": cut, "true": true,
                        "err": {m_: 100 * (pred[m_] / true - 1) for m_ in HINDCAST_METHODS}, "pred": pred}
                curve["cuts"].append(case)
                cases.append(case)
            if curve["cuts"]:
                curves.append(curve)
    return curves, cases


def error_stats(cases, method):
    e = np.array([c["err"][method] for c in cases])
    e = e[np.isfinite(e)]
    return e.mean(), np.abs(e).mean(), e[np.argmax(np.abs(e))]


# ── figures ────────────────────────────────────────────────────────────────
def fig_runs(runs, cond, rho, path):
    sel = sorted([r for r in runs if r["cond"] == cond and abs(r["rho"] - rho) < 1e-6],
                 key=lambda r: (r["normal"], r["file"]))
    ncol = 4
    nrow = int(np.ceil(len(sel) / ncol))
    fig, axs = plt.subplots(nrow, ncol, figsize=(10.5, 2.35 * nrow + 0.5), squeeze=False)
    for ax, r in zip(axs.flat, sel):
        ax.plot(r["x"], r["y"], color="#555555", lw=0.8, label="measured")
        ax.plot(r["peak_x"], r["peak"], "o", color="black", ms=3.5, zorder=5)
        if r["extend"]:
            for m in METHODS:
                ext = extension(r["x"], r["y"], m, TARGET_MM)
                if m == "hyperbola" and ext is not None:
                    p = fit_hyperbola(r["x"], r["y"])
                    xx = np.linspace(0.02, TARGET_MM, 200)
                    ext = (xx, hyperbola(xx, *p))
                if ext is not None:
                    ax.plot(ext[0], ext[1], "--", color=METHOD_COLOURS[m], lw=1.0, label=METHOD_NAMES[m])
            g = r["gain"]["decay"] / r["peak"] * 100
            note = "still rising: best est. +%.0f%%" % g
        elif r["rising"]:
            note = "still rising: left as recorded"
        else:
            note = "levelled off: no extension"
        ax.axvline(TARGET_MM, color="#999999", lw=0.6, ls=":")
        ax.set_xlim(-0.2, TARGET_MM + 0.3)
        ax.set_ylim(bottom=min(0, r["y"].min()))
        ax.set_title("%.2f N  %s" % (r["normal"], r["file"][11:30]), fontsize=8.5)
        ax.text(0.03, 0.04, note, transform=ax.transAxes, fontsize=7.2,
                color="#1F4E9C" if r["extend"] else "#555555")
        ax.tick_params(labelsize=7.5)
    for ax in list(axs.flat)[len(sel):]:
        ax.axis("off")
    for ax in axs[:, 0]:
        ax.set_ylabel("Shear force (N)", fontsize=8.5)
    for ax in axs[-1, :]:
        ax.set_xlabel("Displacement (mm)", fontsize=8.5)
    handles = [plt.Line2D([], [], color="#555555", lw=0.8, label="Measured (processed)"),
               plt.Line2D([], [], marker="o", color="black", ls="", ms=3.5, label="Recorded peak")] + \
              [plt.Line2D([], [], color=METHOD_COLOURS[m], ls="--", label=METHOD_NAMES[m]) for m in METHODS]
    fig.legend(handles=handles, loc="upper center", ncol=5, fontsize=8, frameon=False)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(path, dpi=160)
    plt.close(fig)


def fig_hindcast_curves(curves, path):
    ncol = 4
    nrow = int(np.ceil(len(curves) / ncol))
    fig, axs = plt.subplots(nrow, ncol, figsize=(10.5, 2.5 * nrow + 0.5), squeeze=False)
    for ax, c in zip(axs.flat, curves):
        ax.plot(c["x"], c["y"], color="#555555", lw=0.8)
        ax.plot(c["true_x"], c["true"], "*", color="black", ms=8, zorder=6)
        for case in c["cuts"]:
            ax.axvline(case["cut"], color="#BBBBBB", lw=0.6)
            for m in ("line", "decay", "hyperbola"):
                ax.plot(case["cut"], case["pred"][m], "o", ms=3.2, color=METHOD_COLOURS[m])
        ax.set_xlim(-0.2, max(c["x"][-1], TARGET_MM) + 0.2)
        ax.set_title(c["label"], fontsize=8.2)
        ax.tick_params(labelsize=7.5)
    for ax in list(axs.flat)[len(curves):]:
        ax.axis("off")
    handles = [plt.Line2D([], [], color="#555555", lw=0.8, label="Full run"),
               plt.Line2D([], [], marker="*", color="black", ls="", ms=8, label="Real peak (to 6 mm)"),
               plt.Line2D([], [], color="#BBBBBB", lw=0.8, label="Cut point")] + \
              [plt.Line2D([], [], marker="o", color=METHOD_COLOURS[m], ls="", ms=4,
                          label="Predicted from cut: " + METHOD_NAMES[m].split(" (")[0].lower()) for m in METHODS]
    fig.legend(handles=handles, loc="upper center", ncol=3, fontsize=8, frameon=False)
    fig.supxlabel("Displacement (mm)", fontsize=9)
    fig.supylabel("Shear force (N)", fontsize=9)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(path, dpi=160)
    plt.close(fig)


def fig_hindcast_errors(cases, path):
    late = [c for c in cases if c["cut"] >= 3.5]
    fig, ax = plt.subplots(figsize=(7.0, 3.6))
    ms = HINDCAST_METHODS
    for i, m in enumerate(ms):
        for dx, sel, col in ((-0.15, cases, "#9A9A9A"), (0.15, late, "#1F4E9C")):
            e = np.array([c["err"][m] for c in sel])
            ax.plot(np.full(len(e), i + dx), e, "o", ms=3, color=col, alpha=0.6)
            ax.plot([i + dx - 0.1, i + dx + 0.1], [np.nanmean(e)] * 2, color="black", lw=1.6)
    ax.axhline(0, color="black", lw=0.8)
    ax.set_xticks(range(len(ms)))
    ax.set_xticklabels([HINDCAST_NAMES[m] for m in ms], rotation=20, ha="right", fontsize=8.5)
    ax.set_ylabel("Predicted / real peak − 1 (%)")
    ax.legend(handles=[plt.Line2D([], [], marker="o", ls="", color="#9A9A9A", label="All cuts (2.5–3.8 mm)"),
                       plt.Line2D([], [], marker="o", ls="", color="#1F4E9C", label="Cuts at 3.5–3.8 mm"),
                       plt.Line2D([], [], color="black", lw=1.6, label="Mean (bias)")], fontsize=8, loc="upper left")
    pe.finish_axes(ax, ybins=8)
    ax.xaxis.set_minor_locator(matplotlib.ticker.NullLocator())
    fig.tight_layout()
    fig.savefig(path, dpi=170)
    plt.close(fig)


def fig_sensitivity(S, path):
    fig, axs = plt.subplots(1, 2, figsize=(9.5, 3.8))
    offs = {"none": -0.012, "hyperbola": -0.004, "decay": 0.004, "line": 0.012}
    cols = {"none": "black", **METHOD_COLOURS}
    for ax, k, se_k, lab in ((axs[0], 0, 1, "Cohesion c (Pa)"), (axs[1], 2, 3, "Friction angle φ (°)")):
        for m in ["none"] + METHODS:
            for cond, mk in (("ambient", "o"), ("vacuum", "s")):
                rhos = [r for c, r in GROUPS if c == cond]
                v = [S[m, cond, r][k] for r in rhos]
                e = [S[m, cond, r][se_k] for r in rhos]
                ax.errorbar(np.array(rhos) + offs[m] + (0.003 if cond == "vacuum" else 0), v, yerr=e, fmt=mk,
                            ms=4.5, color=cols[m], mfc=cols[m] if cond == "ambient" else "white",
                            capsize=2, lw=0.8)
        ax.set_xlabel("Density ρ (g/cm³)")
        ax.set_ylabel(lab)
        pe.finish_axes(ax, xbins=6, ybins=8)
    handles = [plt.Line2D([], [], marker="o", ls="", color=cols[m], label=METHOD_NAMES[m]) for m in ["none"] + METHODS]
    handles += [plt.Line2D([], [], marker="o", ls="", color="#555555", label="Ambient (filled)"),
                plt.Line2D([], [], marker="s", ls="", color="#555555", mfc="white", label="Vacuum (open)")]
    fig.legend(handles=handles, loc="upper center", ncol=3, fontsize=8, frameon=False)
    fig.tight_layout(rect=(0, 0, 1, 0.86))
    fig.savefig(path, dpi=170)
    plt.close(fig)


def fig_envelopes(runs, S, path):
    fig, axs = plt.subplots(1, 2, figsize=(9.0, 3.6))
    for ax, (cond, rho) in zip(axs, [("ambient", 1.4), ("ambient", 1.5)]):
        sel = [r for r in runs if r["cond"] == cond and abs(r["rho"] - rho) < 1e-6]
        s = np.array([r["normal"] for r in sel]) / AREA_M2 / 1000
        for m, mk in (("none", "o"), ("decay", "^")):
            t = np.array([r["export_peak"] + (0 if m == "none" else r["gain"][m]) for r in sel]) / AREA_M2 / 1000
            col = "black" if m == "none" else METHOD_COLOURS[m]
            ax.plot(s + (0.006 if m == "decay" else 0), t, mk, ms=4, color=col, mfc="white" if m == "decay" else col)
            c, _, phi, _, _ = S[m, cond, rho][:5]
            xx = np.linspace(0, 0.65, 10)
            ax.plot(xx, c / 1000 + xx * np.tan(np.radians(phi)), "-" if m == "none" else "--", color=col, lw=1,
                    label="%s: c %.0f Pa, φ %.1f°" % ("Reported" if m == "none" else "Best estimate", c, phi))
        ax.set_title("%s, %.1f g/cm³" % (cond.capitalize(), rho), fontsize=10)
        ax.set_xlabel("Normal stress (kPa)")
        ax.legend(fontsize=7.5, loc="upper left")
        pe.finish_axes(ax, xbins=7, ybins=7)
    axs[0].set_ylabel("Peak shear stress (kPa)")
    fig.tight_layout()
    fig.savefig(path, dpi=170)
    plt.close(fig)


# ── outputs ────────────────────────────────────────────────────────────────
def write_csvs(runs, cases, S):
    with open(os.path.join(OUT_DIR, "per_run.csv"), "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["File", "Condition", "Density (g/cm3)", "Normal force (N)", "Travel after contact (mm)",
                    "Peak position (mm)", "Recorded peak (N)", "End slope (N/mm)", "Still rising"]
                   + ["Peak to %g mm, %s (N)" % (TARGET_MM, METHOD_NAMES[m]) for m in METHODS])
        for r in runs:
            w.writerow([r["file"], r["cond"], r["rho"], r["normal"], "%.3f" % r["travel"], "%.3f" % r["peak_x"],
                        "%.4f" % r["export_peak"], "%.3f" % r["slope"], "yes" if r["rising"] else "no"]
                       + ["%.4f" % (r["export_peak"] + r["gain"][m]) for m in METHODS])
    with open(os.path.join(OUT_DIR, "hindcast.csv"), "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["Curve", "Cut (mm)", "Real peak (N)"] + ["%s error (%%)" % HINDCAST_NAMES[m] for m in HINDCAST_METHODS])
        for c in cases:
            w.writerow([c["curve"], c["cut"], "%.4f" % c["true"]] + ["%.2f" % c["err"][m] for m in HINDCAST_METHODS])
    with open(os.path.join(OUT_DIR, "sensitivity.csv"), "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["Scenario", "Condition", "Density (g/cm3)", "c (Pa)", "c SE (Pa)", "phi (deg)", "phi SE (deg)",
                    "R2", "Runs raised"])
        for (m, cond, rho), v in S.items():
            w.writerow([METHOD_NAMES[m], cond, rho] + ["%.2f" % x for x in v[:5]] + [v[5]])


def footer(canvas, doc):
    canvas.saveState()
    canvas.setFont(FONT, 8)
    canvas.setFillColor(colors.HexColor("#555555"))
    canvas.drawString(18 * mm, 10 * mm, "Shear travel sensitivity check (not a correction)")
    canvas.drawRightString(A4[0] - 18 * mm, 10 * mm, "Page %d" % doc.page)
    canvas.restoreState()


def gap(S, m, rho):
    a, v = S[m, "ambient", rho], S[m, "vacuum", rho]
    return a[2] - v[2], np.hypot(a[3], v[3]), a[0] - v[0], np.hypot(a[1], v[1])


def build_pdf(runs, curves, cases, S, figs):
    late = [c for c in cases if c["cut"] >= 3.5]
    lhs = [c for c in cases if "LHS-1" in c["curve"]]
    n_rise = {g: (sum(r["rising"] for r in runs if (r["cond"], r["rho"]) == g),
                  sum(1 for r in runs if (r["cond"], r["rho"]) == g)) for g in GROUPS}
    g_rep, g_best = gap(S, "none", 1.5), gap(S, "decay", 1.5)
    g_all = [gap(S, m, 1.5)[0] for m in METHODS]
    max_gain = max(r["gain"]["decay"] / r["peak"] * 100 for r in runs)
    dphi = {rho: S["decay", "ambient", rho][2] - S["none", "ambient", rho][2] for rho in (1.4, 1.5)}
    dc = max(abs(S["decay", c, r][0] - S["none", c, r][0]) for c, r in GROUPS)
    dc_pct = max(abs(S["decay", c, r][0] / S["none", c, r][0] - 1) * 100 for c, r in GROUPS)
    st = {m: error_stats(late, m) for m in HINDCAST_METHODS}

    story = [P("Shear travel sensitivity check", "title"),
             P("How much could the results move if the low-density runs had been sheared further? "
               "Generated %s by plotting/plot_truncation.py." % datetime.date.today().isoformat(), "sub"),
             facts([
                 ("Status", "<b>Sensitivity analysis only.</b> Nothing in the data or the paper is corrected; "
                            "Table III and every reported number stay as they are."),
                 ("Question", "The ambient tests stopped at 4 mm of travel to stop simulant spilling. At 1.4 and "
                              "1.5 g/cm³ some curves were still rising. How far could c and φ move if those runs had "
                              "reached %g mm (10%% of the box width)? The vacuum 1.5 g/cm³ runs, already sheared to "
                              "about 5 mm, are left as recorded." % TARGET_MM),
                 ("Still rising", "Ambient 1.4: %d of %d runs; ambient 1.5: %d of %d; ambient 1.7: %d of %d; "
                                  "vacuum 1.5: %d of %d; vacuum 1.7: %d of %d."
                                  % sum((n_rise[g] for g in GROUPS), ())),
                 ("Best estimate", "Affected peaks up to %.0f%% higher; φ up by %.1f° at 1.4 and %.1f° at 1.5 g/cm³; "
                                   "cohesion changes by at most %.0f Pa (%.0f%%). The 1.7 g/cm³ results do not change."
                                   % (max_gain, dphi[1.4], dphi[1.5], dc, dc_pct)),
                 ("What it affects", "The density trends and the 1.7 g/cm³ vacuum finding hold. The 1.5 g/cm³ "
                                     "vacuum − ambient friction-angle difference goes from %.1f ± %.1f° to %.1f ± %.1f° "
                                     "(%.1f–%.1f° across the three methods), so the 1.5 g/cm³ agreement is sensitive to the "
                                     "travel limit." % (g_rep[0], g_rep[1], g_best[0], g_best[1], min(g_all), max(g_all))),
             ]),
             Spacer(1, 8),
             P("1. What was measured", "h1"),
             P("Travel is measured from contact, after processing as in plot_curves (contact alignment, ripple "
               "notch on marked runs, SG 51/3). A run is <i>still rising</i> if the slope over its last %g mm is "
               "above %g N/mm. The vacuum runs were sheared further than the ambient ones."
               % (SLOPE_WINDOW_MM, RISING_SLOPE))]
    rows = [["Condition", "ρ (g/cm³)", "Runs", "Travel, mean (range) mm", "Peak position, mean mm", "Still rising"]]
    for g in GROUPS:
        sel = [r for r in runs if (r["cond"], r["rho"]) == g]
        t = [r["travel"] for r in sel]
        rows.append([g[0].capitalize(), "%.1f" % g[1], len(sel), "%.2f (%.2f–%.2f)" % (np.mean(t), min(t), max(t)),
                     "%.2f" % np.mean([r["peak_x"] for r in sel]), "%d" % n_rise[g][0]])
    story += [table(rows, widths=[22 * mm, 18 * mm, 13 * mm, 42 * mm, 36 * mm, 22 * mm]),
              P("2. How the curves are extended", "h1"),
              P("Each still-rising run is extended to %g mm in three ways. Runs that had levelled off are left as "
                "recorded, as are the vacuum 1.5 g/cm³ runs, which were already sheared to about 5 mm. The two line extensions start from the end of a least-squares line fitted over the last "
                "%g mm, not from the last recorded point, so a run that happens to end on a dip or spike does not "
                "shift them. This anchor predicted the hindcast peaks slightly better than the last point did "
                "(Section 3)." % (TARGET_MM, SLOPE_WINDOW_MM))]
    story += bullets([
        "<b>Straight line</b>: the trend line's slope held constant. The curves are flattening, so this "
        "overestimates (Section 3).",
        "<b>Decaying slope</b> (best estimate): that slope falls linearly to zero at %g mm, so the curve rises "
        "half as much as the straight line. Chosen because it predicted the real peaks "
        "with the smallest error (Section 3)." % TARGET_MM,
        "<b>Hyperbola</b>: τ = τ₀ + δ/(a + bδ) fitted to the whole curve (Kondner form with an offset for the "
        "initial jump). Because it follows the whole curve rather than the last 1 mm, it can "
        "land above or below the decaying slope.",
    ])
    story += [P("The gain each method predicts is added to the run's export peak, and the envelopes are refitted. "
                "Only the peaks of extended runs change.")]

    story += [PageBreak(), P("3. Checking the extensions on runs that went further", "h1"),
              P("The vacuum 1.5 g/cm³ runs (5–6 mm) and the 004 sand runs (10 mm, a different material on the "
                "early rig) went past their peak. Each was cut at %s mm wherever it was still rising there, and "
                "each method predicted the peak within %g mm (or the run's end) from the cut curve. Runs whose "
                "peak was at their very end are skipped, because the real peak is unknown. "
                "This gave %d cases from %d curves (%d cases from LHS-1)."
                % (", ".join("%g" % c for c in HINDCAST_CUTS), TARGET_MM, len(cases), len(curves), len(lhs)))]
    rows = [["Method", "Bias, all cuts", "Mean |error|, all cuts", "Bias, 3.5–3.8 mm", "Mean |error|, 3.5–3.8 mm",
             "Worst, 3.5–3.8 mm"]]
    for m in HINDCAST_METHODS:
        a, b = error_stats(cases, m), st[m]
        rows.append([HINDCAST_NAMES[m], "%+.1f%%" % a[0], "%.1f%%" % a[1], "%+.1f%%" % b[0], "%.1f%%" % b[1],
                     "%+.1f%%" % b[2]])
    story += [table(rows, widths=[38 * mm, 24 * mm, 30 * mm, 26 * mm, 30 * mm, 26 * mm]), Spacer(1, 6),
              keep(picture(figs["hindcast_err"], PAGE_W), P("Error of each method's predicted peak against the real "
                   "one. Black bars are the mean (bias). Cuts at 3.5–3.8 mm match where the ambient runs stopped.",
                   "cap")),
              P("LHS-1 cases on their own (%d cases):" % len(lhs)),
              table([["Method", "Bias", "Mean |error|"]] +
                    [[HINDCAST_NAMES[m], "%+.1f%%" % error_stats(lhs, m)[0], "%.1f%%" % error_stats(lhs, m)[1]]
                     for m in HINDCAST_METHODS], widths=[38 * mm, 24 * mm, 30 * mm], small=True),
              Spacer(1, 4),
              P("The straight line overestimates and no extension underestimates. The decaying slope has the "
                "smallest mean error; the offset hyperbola has a similar bias at the late cuts but more scatter. "
                "<b>Caveat:</b> only %d of the %d curves are LHS-1, and the decaying-slope rule was picked from "
                "these candidates on the same cases, so its error here is probably a little optimistic."
                % (len({c['curve'] for c in lhs}), len(curves))),
              keep(picture(figs["hindcast_curves"], PAGE_W, 230 * mm), P("Every hindcast curve, with its cut points and "
                   "the peak each extension predicted from each cut.", "cap"))]

    story += [PageBreak(), P("4. Sensitivity of the results", "h1"),
              P("Envelopes refitted with each scenario's peaks, for every condition. Errors are 1 SE; the "
                "friction-angle SE is propagated from the slope SE as in the paper.")]
    rows = [["Condition", "ρ"] + [METHOD_NAMES[m] for m in ["none"] + METHODS]]
    for g in GROUPS:
        rows.append([g[0].capitalize(), "%.1f" % g[1]] +
                    ["c %s Pa<br/>φ %s°%s" % (pm(S[m, g[0], g[1]][0], S[m, g[0], g[1]][1], "%.1f"),
                                              pm(S[m, g[0], g[1]][2], S[m, g[0], g[1]][3], "%.2f"),
                                              "" if m == "none" else "<br/>%d runs raised" % S[m, g[0], g[1]][5])
                     for m in ["none"] + METHODS])
    story += [table(rows, widths=[20 * mm, 10 * mm] + [36 * mm] * 4, small=True), Spacer(1, 6)]
    rows = [["", METHOD_NAMES["none"], METHOD_NAMES["hyperbola"], METHOD_NAMES["decay"], METHOD_NAMES["line"]]]
    for rho in (1.5, 1.7):
        gs = [gap(S, m, rho) for m in ("none", "hyperbola", "decay", "line")]
        rows.append(["Ambient − vacuum φ, %.1f g/cm³" % rho] + [pm(g[0], g[1], "%.1f") + "°" for g in gs])
        rows.append(["Ambient − vacuum c, %.1f g/cm³" % rho] + [pm(g[2], g[3], "%.1f") + " Pa" for g in gs])
    fits = [["Ambient density fits"]]
    for m in ["none", "hyperbola", "decay", "line"]:
        rh = np.array([1.4, 1.5, 1.7])
        cs = [S[m, "ambient", r][0] for r in rh]
        ps = [S[m, "ambient", r][2] for r in rh]
        B, lnA = np.polyfit(rh, np.log(cs), 1)
        b1, b0 = np.polyfit(rh, ps, 1)
        fits[0].append("c = %.2f e<super>%.3fρ</super> Pa<br/>φ = %.1f + %.1fρ" % (np.exp(lnA), B, b0, b1))
    story += [table(rows + fits, widths=[44 * mm] + [32 * mm] * 4, small=True), Spacer(1, 6),
              keep(picture(figs["sensitivity"], PAGE_W), P("Cohesion and friction angle under each scenario. Only "
                   "the ambient 1.4 and 1.5 g/cm³ values move.", "cap")),
              keep(picture(figs["envelopes"], PAGE_W), P("Ambient 1.4 and 1.5 g/cm³ failure envelopes as reported (filled, solid) and with "
                   "the best-estimate peaks (open, dashed).", "cap"))]

    for i, g in enumerate(GROUPS):
        story += [PageBreak()] if i == 0 else []
        story += [keep(P("5.%d Every run: %s, %.1f g/cm³" % (i + 1, g[0], g[1]), "h1"),
                       picture(figs["runs", g], PAGE_W, 225 * mm),
                       P("Processed curves with the three extensions to %g mm (dotted line). Runs that had "
                         "levelled off are not extended." % TARGET_MM, "cap"))]

    story += [PageBreak(), P("6. Per-run values", "h1")]
    rows = [["Run", "Cond.", "ρ", "N", "Travel (mm)", "Peak at (mm)", "Recorded peak (N)", "End slope (N/mm)"] +
            ["To %g mm: %s" % (TARGET_MM, METHOD_NAMES[m].split(" (")[0].lower()) for m in METHODS]]
    for r in sorted(runs, key=lambda r: (r["cond"], r["rho"], r["normal"], r["file"])):
        rows.append([r["file"][11:30], r["cond"][:3], "%.1f" % r["rho"], "%.2f" % r["normal"], "%.2f" % r["travel"],
                     "%.2f" % r["peak_x"], "%.3f" % r["export_peak"],
                     ("<b>%.2f</b>" if r["rising"] else "%.2f") % r["slope"]] +
                    ["%.3f (+%.0f%%)" % (r["export_peak"] + r["gain"][m], 100 * r["gain"][m] / r["export_peak"])
                     if r["gain"][m] > 0.005 else "–" for m in METHODS])
    story += [table(rows, widths=[27 * mm, 10 * mm, 8 * mm, 10 * mm, 13 * mm, 13 * mm, 16 * mm, 15 * mm] + [21 * mm] * 3,
                    small=True),
              P("Bold end slopes are still rising (above %g N/mm); all but the vacuum 1.5 g/cm³ ones are extended. The recorded peak is the export value the paper "
                "uses; the extended peaks add each method's gain to it." % RISING_SLOPE, "cap")]
    return story


def main():
    pe.apply_style()
    os.makedirs(OUT_DIR, exist_ok=True)
    runs = paper_runs()
    curves, cases = hindcast()
    S = sensitivity(runs)
    figs = {"hindcast_curves": os.path.join(OUT_DIR, "hindcast_curves.png"),
            "hindcast_err": os.path.join(OUT_DIR, "hindcast_errors.png"),
            "sensitivity": os.path.join(OUT_DIR, "sensitivity_c_phi.png"),
            "envelopes": os.path.join(OUT_DIR, "envelopes_best_estimate.png")}
    for g in GROUPS:
        figs["runs", g] = os.path.join(OUT_DIR, "runs_%s_%.1f.png" % g)
        fig_runs(runs, g[0], g[1], figs["runs", g])
    fig_hindcast_curves(curves, figs["hindcast_curves"])
    fig_hindcast_errors(cases, figs["hindcast_err"])
    fig_sensitivity(S, figs["sensitivity"])
    fig_envelopes(runs, S, figs["envelopes"])
    write_csvs(runs, cases, S)
    doc = SimpleDocTemplate(OUT, pagesize=A4, leftMargin=18 * mm, rightMargin=18 * mm,
                            topMargin=16 * mm, bottomMargin=18 * mm, title="Shear travel sensitivity check")
    doc.build(build_pdf(runs, curves, cases, S, figs), onFirstPage=footer, onLaterPages=footer)

    print("Reported vs best estimate (decaying slope):")
    for g in GROUPS:
        a, b = S["none", g[0], g[1]], S["decay", g[0], g[1]]
        print("  %-7s %.1f  c %6.1f -> %6.1f Pa   phi %5.2f -> %5.2f deg" % (g[0], g[1], a[0], b[0], a[2], b[2]))
    for m in ("none", "hyperbola", "decay", "line"):
        d = gap(S, m, 1.5)
        print("  1.5 phi gap, %-31s %.2f +/- %.2f" % (METHOD_NAMES[m] + ":", d[0], d[1]))
    print("Hindcast: %d cases from %d curves" % (len(cases), len(curves)))
    late = [c for c in cases if c["cut"] >= 3.5]
    for m in HINDCAST_METHODS:
        print("  %-22s bias %+5.1f%%  MAE %4.1f%%  (3.5-3.8 mm: %+5.1f%%, %4.1f%%)"
              % ((HINDCAST_NAMES[m],) + error_stats(cases, m)[:2] + error_stats(late, m)[:2]))
    print("Wrote", OUT)


if __name__ == "__main__":
    main()
