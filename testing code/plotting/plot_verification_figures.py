"""Verification reports for the other two extended-overlay figures: internal
friction angle vs density, and the direct shear failure envelopes.

One PDF per figure, each combining what plot_verification.py and
plot_verification_overlay.py do separately for the cohesion figure. Every
source on the figure has a section: where it came from, the plotted values
against the source, screenshots of the source with the plotted values marked
in pink, and then the overlay check -- the report's figure as published, this
project's values alone on axes stretched to the report's scale, and the two
laid one over the other.

The plotted values come from plot_overlay (same loader, same fits), so each
report describes its figure as it currently stands. The report-reading and
PDF helpers are those of plot_verification.py; the axis positions of the extra
report figures used here are in FIGURES below.

Writes plotting/extended_overlay/friction_vs_density_verification.pdf and
plotting/extended_overlay/failure_envelopes_verification.pdf.

Usage:  python plot_verification_figures.py [friction | envelopes]
"""

import datetime
import os
import sys
import tempfile

import numpy as np
import openpyxl
from scipy import ndimage, stats
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patheffects as patheffects
from reportlab.lib import colors
from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.platypus import PageBreak, SimpleDocTemplate, Spacer

import plot_envelope as pe
import plot_overlay as po
import plot_verification as pv
import plot_verification_overlay as pvo
from plot_verification import P, PAGE_W, keep, picture, pm, shot, table

DOCS = {
    "friction": {"title": "Internal friction angle vs density: source verification and overlay check",
                 "short": "Friction angle vs density: verification",
                 "figure": "friction_vs_density", "out": "friction_vs_density_verification.pdf"},
    "envelopes": {"title": "Direct shear failure envelopes: source verification and overlay check",
                  "short": "Failure envelopes: verification",
                  "figure": "failure_envelopes", "out": "failure_envelopes_verification.pdf"},
}

pv.REPORTS.update({
    "agarwal": "agarwal_2023/Agarwal_2023_ANZ_Density_strength_compressibility.pdf",
    "yin": "yin_2023/Yin_2023_PSS_Shear_properties_LHS-1_LMS-1.pdf",
})
# Same layout as plot_verification.FIGURES, measured on the 300 dpi renderings.
pv.FIGURES.update({
    "dotson_fig2": {"at": ("dotson24", 1), "x": (112.5, 0.70, 558.21), "y": (592.0, 0.0, 5.405),
                    "axes": ((0.70, 2.10, 0.2), (0, 100, 10))},
    "dotson23_fig6": {"at": ("dotson23", 12), "x": (149.5, 0.70, 856.43), "y": (764.0, 0.0, 7.728),
                      "axes": ((0.70, 2.10, 0.2), (0, 90, 10))},
    # vector graphics: the box is the figure's frame, the axes are its gridlines
    "agarwal_fig3": {"at": ("agarwal", 3), "clip": (311.0, 543.0, 538.2, 744.7),
                     "x": (121.0, 0.0, 5.9547), "y": (754.0, 0.0, 5.917),
                     "axes": ((0, 125, 25), (0, 120, 20))},
    "yin_fig2b": {"at": ("yin", 2), "x": (796.5, 0.0, 4.804), "y": (628.5, 0.0, 4.736),
                  "axes": ((0, 125, 25), (0, 125, 25))},
})
# phi(rho) = a rho^2 + b rho + c as printed by Dotson et al.: all simulants in
# atmosphere (2023, Eq. 3), and LHS-1 in vacuum (2024, Fig. 2)
DOTSON_PHI_ATMOSPHERE = (20.86, -33.932, 38.93)
DOTSON_PHI_VACUUM = (23.76, -17.984, 38.93)
DOTSON_BOX_M = 0.09              # side of the Dotson et al. (2024) shear box

EMAIL = pv.EMAIL
OWN = "Measured by the project team. Not from a paper or an email."
# type of source, document, how it reached the project
ORIGIN = {
    "ambient": ("Own tests", "Direct Shear GUI export, plotting/ambient/envelope_ambient.csv (run files in "
                "Data/campaigns).", OWN),
    "vacuum": ("Own tests", "Direct Shear GUI export, plotting/vacuum/envelope_vacuum.csv (run files in "
               "Data/campaigns).", "Measured by the project team in the Swinburne vacuum chamber in "
               "September 2026. Not from a paper."),
    "agarwal_2023_LHS-1": (
        "Published paper", "Agarwal, Kuo, Jaksa and Scott (2023), 14th ANZ Conference on Geomechanics, "
        "Cairns: Fig. 3 and Table 7.", "Listed in the " + EMAIL + " as the “Adelaide University work”."),
    "dotson_2023_LHS-1_published": (
        "Published paper", "Dotson et al. (2024), 55th LPSC abstract #1726, Fig. 2, which replots the 2023 "
        "results. Checked against the original: Dotson et al. (2023), Icarus (arXiv:2403.11029), Fig. 6.",
        "2024 abstract: link in the " + EMAIL + " (“Conference work from Dotson”). 2023 paper: not in "
        "the emails; filed separately on 9 October 2026."),
    "dotson_2024_LHS-1_vacuum": (
        "Published paper", "Dotson, McNair, Cox, Dove, Britt and Metzger (2024), 55th LPSC abstract #1726, "
        "Figs. 1 and 2. The abstract has no table.",
        "Link in the " + EMAIL + " (“Conference work from Dotson”)."),
    "long_fox_2021_LHS-1": (
        "Published paper", "Long-Fox, Landsman, Britt, Morales Gonzalez and Schultz (2021), Space Resources "
        "Week abstract.", "Link in the " + EMAIL + " (ResearchGate, under “more work” from Jared "
        "Long-Fox)."),
    "long_fox_2022_LHS-1_dried": (
        "Published paper", "Long-Fox, Lucas, Landsman, Millwater, Britt and Neal (2022), ASCE Earth &amp; "
        "Space 2022: Fig. 4 and Table 1.", "Not linked individually in the printed emails, which refer to "
        "“more work from Jared”. Filed in the project on 25 September 2026."),
    "long_fox_2023_LHS-1": (
        "Data file referred to in an internal email, checked against published papers",
        "Exolith Lab workbook 20210927_JLF-CM_LHS-1_9_23.xlsx (raw tests of 23 September 2021, not itself "
        "published). Published as Millwater et al. (2022), 53rd LPSC abstract #2038, and Long-Fox et al. "
        "(2023), Advances in Space Research.",
        "The " + EMAIL + ", links the Millwater abstract and says “see Excel data from Jared Long-Fox”. "
        "The workbook was filed in the project on 25 September 2026."),
    "yin_2023_LHS-1": (
        "Published paper", "Yin, Cheng, Liu and Chen (2023), Planetary and Space Science 226, 105630: "
        "Fig. 2.", "Linked in a later email from the supervisor (21 September 2026)."),
}
SHORT_TYPE = {"Own tests": "Own tests", "Published paper": "Paper"}
FITTED = "A straight line is fitted here to the tests at each density; "
METHOD = {
    "friction": {
        "own": FITTED + "φ is the angle of its slope and the bar is the standard error of that angle.",
        "agarwal_2023_LHS-1": "Six tests read from Fig. 3 (vector graphics) and a line fitted to them here. "
                              "The density is not stated; it is derived from the relative density.",
        "dotson_2023_LHS-1_published": "Points and bars digitised from the figure. Bars are half the "
                                       "plotted error bar; points without a bar have none that can be "
                                       "told apart in the figure.",
        "dotson_2024_LHS-1_vacuum": "Points and bars digitised from Fig. 2. Bars are half the plotted "
                                    "error bar, which the abstract does not define.",
        "long_fox_2021_LHS-1": "φ, its 1-sigma uncertainty and the density as stated in the text.",
        "long_fox_2022_LHS-1_dried": "35 tests digitised from Fig. 4 and a line fitted to them here. "
                                     "Density from Table 1.",
        "long_fox_2023_LHS-1": "Line fitted here to the 35 workbook rows, pooled at their mean density; "
                               "the horizontal bar is the per-test density range.",
        "yin_2023_LHS-1": "Three peak strengths digitised from Fig. 2 and a line fitted through the origin, "
                          "as the authors did (c = 0).",
    },
    "envelopes": {
        "own": FITTED + "markers are the mean and standard deviation of the repeats at each load.",
        "dotson_2024_LHS-1_vacuum": "No test points are published. Each line is τ = c + σ tan φ from the c "
                                    "and φ digitised from Figs. 1 and 2, drawn over the stress range the "
                                    "stated normal loads give on the 9 cm box.",
        "long_fox_2021_LHS-1": "The line is τ = c + σ tan φ from the c and φ stated in the text, drawn over "
                               "the range of its five normal loads. Its tests are not plotted.",
        "long_fox_2022_LHS-1_dried": "35 tests digitised from Fig. 4. Line fitted here; markers are the "
                                     "mean and standard deviation of the five repeats at each load.",
        "long_fox_2023_LHS-1": "The 35 workbook rows. Line fitted here; markers are the mean and standard "
                               "deviation of the five repeats at each load.",
    },
}


# ── plotted values ─────────────────────────────────────────────────────────
class Context:
    def __init__(self, build, kind):
        self.build, self.kind = build, kind
        self.sources = po.load_sources()
        self.env = {s["key"]: po.envelopes(s) for s in self.sources}
        self.xmax = po.own_stress_limit(self.sources, self.env)
        self.span = {s["key"]: po.stress_span(s, self.env) for s in self.sources}
        self.norm = po.density_norm(self.sources, self.env)
        self.pts = {}
        for s in self.sources:
            key = s["key"]
            if kind == "friction":
                self.pts[key] = po.density_envelopes(s, self.env, False, self.xmax)[0]
            else:       # as plot_overlay.plot_envelopes chooses what to draw
                es = [e for e in self.env[key] if po.drawable(s, e)]
                near = self.span[key] and (self.xmax is None or self.span[key][0] <= self.xmax)
                self.pts[key] = es if near else []
        self.shown = [s for s in self.sources if self.pts[s["key"]]]
        # the straight line plot_overlay draws through a source's friction angles: (a, b) or None
        self.fits = {}
        for s in self.shown:
            es = self.pts[s["key"]]
            b, a = np.polyfit([e["dens"] for e in es], [e["phi"] for e in es], 1) if len(es) > 1 else (0, 0)
            self.fits[s["key"]] = (float(a), float(b)) if len(es) > 1 else None

    def path(self, name):
        return os.path.join(self.build, name)

    def section(self, key):
        keys = [s["key"] for s in self.shown]
        return "section %d" % (keys.index(key) + 1) if key in keys else ""

    def limits(self, s, e):
        """The stress range an envelope is drawn over, as plot_overlay.plot_envelopes."""
        if e["x"] is not None:
            return 0.0, float(e["x"].max()) * 1.08
        return self.span[s["key"]]


def se_phi(e):
    return e["se_phi"] if np.isfinite(e["se_phi"]) else float("nan")


def c_pa(e):
    return e["c"] * 1000.0


def direct_bar(e):
    """The bar a report quotes for phi: the standard error of the slope turned
    straight into degrees. The delta method used on the plot divides it by 1 + tan^2 phi."""
    return se_phi(e) * (1 + e["b"] ** 2)


# ── figures ────────────────────────────────────────────────────────────────
def phi_points(ax, s, es, colour=True, labels=False):
    d = np.array([e["dens"] for e in es])
    v = np.array([e["phi"] for e in es], float)
    err = np.nan_to_num(np.array([se_phi(e) for e in es]))
    if not colour:
        ax.plot(d, v, s["marker"], markersize=4.2, color=pv.OTHERS, markeredgecolor="#9A9A9A",
                markeredgewidth=0.5, linestyle="none", zorder=2)
        return
    xerr = None
    if s.get("pool"):
        xerr = np.clip(np.array([[e["dens"] - e["rho_spread"][0] for e in es],
                                 [e["rho_spread"][1] - e["dens"] for e in es]]), 0, None)
    style = {k: val for k, val in po.marker_style(s).items() if k != "marker"}
    ax.errorbar(d, v, yerr=err, xerr=xerr, fmt=s["marker"], markersize=6.5, linestyle="none",
                ecolor="black", elinewidth=0.8, capsize=3, capthick=0.8, zorder=4, **style)
    if labels:
        for x, y, e in zip(d, v, err):
            ax.annotate("%.1f" % y, (x, y + e), xytext=(0, 5), textcoords="offset points",
                        ha="center", va="bottom", fontsize=8, zorder=5,
                        path_effects=[patheffects.withStroke(linewidth=2.5, foreground="white")])


def envelope_lines(ax, C, s, colour=True, labels=False):
    for e in C.pts[s["key"]]:
        lo, hi = C.limits(s, e)
        if not colour:
            xs = np.array([lo, hi])
            ax.plot(xs, e["c"] + e["b"] * xs, color=pv.OTHERS, linewidth=0.8, zorder=1)
            continue
        col = po.envelope_colour(C.norm, e)
        po.draw_envelope(ax, s, e, col, lo, hi)
        if labels:
            ax.annotate("%.2f" % e["dens"], (hi, e["c"] + e["b"] * hi), xytext=(3, 0),
                        textcoords="offset points", ha="left", va="center", fontsize=7.4, color=col,
                        annotation_clip=False)


def save_small(fig, ax, out):
    pv.small_axes(ax)
    fig.savefig(out, dpi=220, bbox_inches="tight", pad_inches=0.05)
    plt.close(fig)


def fig_combined(C, focus, out):
    fig, ax = plt.subplots(figsize=(3.75, 3.3))
    if C.kind == "friction":
        every = [e for s in C.shown for e in C.pts[s["key"]]]
        for s in C.shown:
            mine = s["key"] == focus["key"]
            es, fit = C.pts[s["key"]], C.fits[s["key"]]
            if fit:
                d = [e["dens"] for e in es]
                xs = np.linspace(min(d) - 0.03, max(d) + 0.03, 20)
                ax.plot(xs, fit[0] + fit[1] * xs, color=s["colour"] if mine else pv.OTHERS,
                        linestyle=po.condition_line(s) if mine else "-", linewidth=1.4 if mine else 0.8,
                        zorder=3 if mine else 1)
            phi_points(ax, s, es, colour=mine)
        ax.set_xlim(min(e["dens"] for e in every) - 0.1, max(e["dens"] for e in every) + 0.1)
        ax.set_ylim(0, 1.12 * max(e["phi"] + np.nan_to_num(se_phi(e)) for e in every))
        ax.set_xlabel(r"Density ($\rho$, g/cm$^3$)")
        ax.set_ylabel(r"Friction angle ($\varphi$, deg)")
    else:
        for s in C.shown:
            if s["key"] != focus["key"]:
                envelope_lines(ax, C, s, colour=False)
        envelope_lines(ax, C, focus)
        ax.set_xlim(0, C.xmax)
        ax.set_ylim(0, 1.05 * max(e["c"] + e["b"] * C.limits(s, e)[1]
                                  for s in C.shown for e in C.pts[s["key"]]))
        ax.set_xlabel(r"Normal stress ($\sigma_n$, kPa)")
        ax.set_ylabel(r"Peak shear stress ($\tau_f$, kPa)")
    save_small(fig, ax, out)


def fig_standalone(C, s, out):
    es = C.pts[s["key"]]
    fig, ax = plt.subplots(figsize=(3.75, 3.3))
    if C.kind == "friction":
        fit = C.fits[s["key"]]
        d = np.array([e["dens"] for e in es])
        top = max(e["phi"] + np.nan_to_num(se_phi(e)) for e in es)
        lo, hi = d.min() - 0.07, d.max() + 0.07
        if s.get("pool"):
            lo, hi = min(lo, es[0]["rho_spread"][0] - 0.03), max(hi, es[0]["rho_spread"][1] + 0.03)
        if fit:
            xs = np.linspace(d.min() - 0.03, d.max() + 0.03, 20)
            ax.plot(xs, fit[0] + fit[1] * xs, color=s["colour"], linestyle=po.condition_line(s), linewidth=1.4,
                    zorder=3, label=r"plotted: %.1f + %.1f$\rho$" % fit)
            top = max(top, float((fit[0] + fit[1] * xs).max()))
            ax.legend(loc="upper left", fontsize=7.6, handlelength=2.6, borderpad=0.5)
        phi_points(ax, s, es, labels=True)
        ax.set_xlim(lo, hi)
        ax.set_ylim(0, top * (1.42 if fit else 1.3))
        ax.set_xlabel(r"Density ($\rho$, g/cm$^3$)")
        ax.set_ylabel(r"Friction angle ($\varphi$, deg)")
    else:
        envelope_lines(ax, C, s, labels=True)
        hi = max(C.limits(s, e)[1] for e in es)
        ax.set_xlim(0, hi * 1.12)
        ax.set_ylim(0, 1.08 * max(e["c"] + e["b"] * C.limits(s, e)[1] for e in es))
        ax.set_xlabel(r"Normal stress ($\sigma_n$, kPa)")
        ax.set_ylabel(r"Peak shear stress ($\tau_f$, kPa)")
    save_small(fig, ax, out)


def fig_panels(C, s, out):
    """The tests at each density, the line fitted to them, its intercept c and slope angle phi."""
    es = C.pts[s["key"]]
    n = len(es)
    cols = min(n, 3)
    rows = -(-n // cols)
    fig, axes = plt.subplots(rows, cols, figsize=(max(2.25 * cols + 0.4, 3.4), 2.45 * rows), squeeze=False)
    for ax in axes.flat[n:]:
        ax.set_visible(False)
    for ax, e in zip(axes.flat, es):
        xs = np.array([0.0, e["x"].max() * 1.05])
        ax.plot(e["x"], e["y"], s["marker"], markersize=3.6, markerfacecolor="white",
                markeredgecolor=s["colour"], markeredgewidth=0.8, linestyle="none", zorder=3)
        ax.plot(xs, e["c"] + e["b"] * xs, color=pv.MARK, linewidth=1.2, zorder=2)
        ax.set_xlim(0, xs[1])
        ax.set_ylim(0, max(e["y"].max(), e["c"]) * 1.45)
        rho = "%.2f" % e["dens"] if not s.get("pool") else "%.3f (mean)" % e["dens"]
        ax.set_title(r"$\rho$ = %s g/cm$^3$" % rho, fontsize=8.5, pad=4)
        ax.text(0.05, 0.96, "φ = %.2f ± %.2f°\nc = %.1f Pa\nn = %d,  R² = %.3f"
                % (e["phi"], se_phi(e), c_pa(e), e["n"], e["r2"]),
                transform=ax.transAxes, va="top", ha="left", fontsize=7.2,
                bbox={"facecolor": "white", "edgecolor": "none", "pad": 1.5})
        pe.finish_axes(ax, xbins=4, ybins=6)
        ax.tick_params(labelsize=7)
        ax.set_xlabel(r"Normal stress (kPa)", fontsize=8)
    for row in axes:
        row[0].set_ylabel("Peak shear stress (kPa)", fontsize=8)
    fig.tight_layout(w_pad=0.6, h_pad=0.9)
    fig.savefig(out, dpi=220, bbox_inches="tight", pad_inches=0.05)
    plt.close(fig)


# ── reading the report figures back ────────────────────────────────────────
def detect(fig_key, colour, legend):
    """Filled blue or red markers of a Dotson figure, located from its pixels
    alone, as (x, y) on its axes. legend = (right, bottom) pixel of the legend box."""
    img = pv.figure_pixels(fig_key).astype(int)
    r, g, b = img[..., 0], img[..., 1], img[..., 2]
    mask = (b - r > 60) & (b > 140) if colour == "blue" else (r - g > 120) & (r - b > 120)
    lab, _ = ndimage.label(mask)
    out = []
    for i, sl in enumerate(ndimage.find_objects(lab), start=1):
        ys, xs = np.nonzero(lab[sl] == i)
        if len(ys) < 30:                         # a dot of a trend line
            continue
        cx, cy = sl[1].start + (xs.min() + xs.max()) / 2.0, sl[0].start + (ys.min() + ys.max()) / 2.0
        if cx < legend[0] and cy < legend[1]:
            continue
        out.append(tuple(float(v) for v in pv.from_pixels(fig_key, cx, cy)))
    return out


def grey_markers(fig_key):
    """Light-grey filled markers of Fig. 6 of Dotson et al. (2023), the fill of its
    LHS-1 series, located from the pixels alone as (rho, phi). Darker greys (the
    glass beads) and coloured markers are left out."""
    img = pv.figure_pixels(fig_key).astype(int)
    hi, lo = img.max(2), img.min(2)
    lab, _ = ndimage.label(ndimage.binary_opening((hi - lo < 14) & (hi > 125) & (hi < 215), iterations=2))
    out = []
    for i, sl in enumerate(ndimage.find_objects(lab), start=1):
        ys, xs = np.nonzero(lab[sl] == i)
        w, h = xs.max() - xs.min() + 1, ys.max() - ys.min() + 1
        if not 40 <= len(ys) <= 300 or not 0.7 < w / h < 1.4:
            continue
        cx, cy = sl[1].start + (xs.min() + xs.max()) / 2.0, sl[0].start + (ys.min() + ys.max()) / 2.0
        out.append(tuple(float(v) for v in pv.from_pixels(fig_key, cx, cy)))
    return sorted(out)


def nearest(found, x, y, tol_x, tol_y):
    """The marker read from the pixels that a plotted value corresponds to, or None."""
    best = min(found, key=lambda f: ((f[0] - x) / tol_x) ** 2 + ((f[1] - y) / tol_y) ** 2, default=None)
    if best is None or abs(best[0] - x) > tol_x or abs(best[1] - y) > tol_y:
        return None
    return best


def reread(fig_key, colour, legend, es, value, tol_y):
    """Each plotted value against the marker found at its place in the report figure:
    rows of (found or None), and the largest density and value differences."""
    found = detect(fig_key, colour, legend)
    got = [nearest(found, e["dens"], value(e), 0.012, tol_y) for e in es]
    hits = [(g, e) for g, e in zip(got, es) if g]
    worst = (max((abs(g[0] - e["dens"]) for g, e in hits), default=float("nan")),
             max((abs(g[1] - value(e)) for g, e in hits), default=float("nan")))
    return got, worst, len(hits) == len(es)


def rings_on(C, name, fig_key, es, value, fmt, bar=None, tags=True, size=13):
    """The report figure with a pink ring on each plotted value (and its bar, and a label)."""
    def draw(ax):
        for i, e in enumerate(es):
            px, py = pv.to_pixels(fig_key, e["dens"], value(e))
            pv.ring(ax, px, py, size=size)
            b = bar(e) if bar else float("nan")
            if np.isfinite(b):
                _, hi = pv.to_pixels(fig_key, e["dens"], value(e) + b)
                _, lo = pv.to_pixels(fig_key, e["dens"], value(e) - b)
                ax.plot([px + 13, px + 13], [lo, hi], color=pv.MARK, linewidth=1.1, zorder=5)
                for y in (lo, hi):
                    ax.plot([px + 8, px + 18], [y, y], color=pv.MARK, linewidth=1.1, zorder=5)
            if tags:
                text = fmt % (e["dens"], value(e)) + (" ± %.1f" % b if np.isfinite(b) else "")
                pv.tag(ax, px, py, text, *((-12, 24, "right") if i % 2 == 0 else (14, -24, "left")))
    return pv.overlay(C, name, fig_key, draw, width=6.4)


# ── overlay-check drawings (pink, see-through, on the report's axes) ───────
def draw_phi(s, es, fit=None):
    def draw(ax):
        d = np.array([e["dens"] for e in es])
        err = np.array([se_phi(e) for e in es])
        if np.isfinite(err).all():
            pvo.points(ax, d, [e["phi"] for e in es], s["marker"], err)
        else:                    # bars only where the file has them
            pvo.points(ax, d, [e["phi"] for e in es], s["marker"])
            ok = np.isfinite(err)
            ax.errorbar(d[ok], np.array([e["phi"] for e in es])[ok], yerr=err[ok], fmt="none",
                        ecolor=pvo.OURS, elinewidth=2.6, capsize=5.5, capthick=1.6, alpha=0.45, zorder=4)
        if fit:
            xs = np.linspace(d.min() - 0.03, d.max() + 0.03, 20)
            pvo.line(ax, xs, fit[0] + fit[1] * xs)
    return draw


def draw_cohesion(s, es):
    def draw(ax):
        err = np.array([e["se_c"] * 1000.0 for e in es])
        pvo.points(ax, [e["dens"] for e in es], [c_pa(e) for e in es], s["marker"],
                   err if np.isfinite(err).all() else None)
    return draw


def draw_tests(e, lo, hi, intercept=True):
    """The tests (where this project has them), the Mohr-Coulomb line and its intercept."""
    def draw(ax):
        if e["x"] is not None:
            pvo.points(ax, e["x"], e["y"], "o", size=7.5)
        xs = np.array([lo, hi])
        pvo.line(ax, xs, e["c"] + e["b"] * xs)
        if intercept:
            pvo.points(ax, [0], [e["c"]], "D", size=8)
    return draw


# ── the sources ────────────────────────────────────────────────────────────
# Each returns what its section needs: result (kind, text), rows of plotted
# against source, notes on the line drawn, evidence flowables, and overlays as
# (heading, report figure, draw, what is drawn, what to look for).
def own_work(C, s):
    key = s["key"]
    es = C.pts[key]
    runs = pv.export_rows(key)
    fr = C.kind == "friction"
    rows = [["Density (g/cm³)", "Tests", "Normal stress (kPa)", "Plotted φ ± SE (°)", "R²",
             "Recomputed φ ± SE (°)", "Difference (°)"] if fr else
            ["Density (g/cm³)", "Tests", "Normal stress (kPa)", "Plotted c (Pa)", "Plotted φ (°)",
             "Recomputed c (Pa)", "Recomputed φ (°)", "R²"]]
    means = [["Density (g/cm³)", "Normal force (N)", "Normal stress (kPa)", "Tests",
              "Plotted mean ± SD (kPa)", "Recomputed mean ± SD (kPa)"]]
    worst = worst_c = worst_m = 0.0
    for e in es:
        mine = [r for r in runs if round(pe.fnum(r, "Density (g/cm3)"), 2) == round(e["dens"], 2)]
        x = np.array([pe.fnum(r, "Normal Stress (kPa)") for r in mine])
        y = np.array([pe.fnum(r, "Peak Shear Stress (kPa)") for r in mine])
        res = stats.linregress(x, y)             # a routine the plots do not use
        phi2 = float(np.degrees(np.arctan(res.slope)))
        se2 = float(np.degrees(res.stderr / (1 + res.slope ** 2)))
        worst = max(worst, abs(phi2 - e["phi"]))
        worst_c = max(worst_c, abs(res.intercept * 1000.0 - c_pa(e)))
        span = "%.3f–%.3f" % (e["x"].min(), e["x"].max())
        if fr:
            rows.append(["%.2f" % e["dens"], len(mine), span, pm(e["phi"], se_phi(e), "%.2f"),
                         "%.3f" % e["r2"], pm(phi2, se2, "%.2f"), "%.3f" % (phi2 - e["phi"])])
        else:
            rows.append(["%.2f" % e["dens"], len(mine), span, "%.1f" % c_pa(e), "%.2f" % e["phi"],
                         "%.1f" % (res.intercept * 1000.0), "%.2f" % phi2, "%.3f" % e["r2"]])
            xs, mean, sd = po.group_means(e)
            force = np.array([pe.fnum(r, "Normal Force (N)") for r in mine])
            for f in sorted(set(np.round(force, 3))):    # grouped by load, not by stress as the plot does
                g = y[np.round(force, 3) == f]
                i = int(np.argmin(np.abs(xs - x[np.round(force, 3) == f].mean())))
                sd2 = g.std(ddof=1) if len(g) > 1 else 0.0
                worst_m = max(worst_m, abs(g.mean() - mean[i]), abs(sd2 - sd[i]))
                means.append(["%.2f" % e["dens"], "%.3f" % f, "%.4f" % xs[i], len(g),
                              "%.4f ± %.4f" % (mean[i], sd[i]), "%.4f ± %.4f" % (g.mean(), sd2)])
    fig_panels(C, s, C.path(key + "_env.png"))
    runs_table = [["Density (g/cm³)", "Normal force (N)", "Normal stress (kPa)", "Peak shear stress (kPa)",
                   "Run file (Data/campaigns/…)"]]
    for r in runs:
        runs_table.append(["%.2f" % pe.fnum(r, "Density (g/cm3)"), "%.3f" % pe.fnum(r, "Normal Force (N)"),
                           "%.4f" % pe.fnum(r, "Normal Stress (kPa)"),
                           "%.4f" % pe.fnum(r, "Peak Shear Stress (kPa)"),
                           "%s/%s" % ((r.get("Folder") or "").replace("campaigns/", ""), r.get("File"))])
    panels = keep(P("How each %s was obtained" % ("friction angle" if fr else "line"), "h2"),
                  picture(C.path(key + "_env.png"), PAGE_W, 62 * mm),
                  P("Tests (open markers) and the fitted line (pink) at each density. φ is the angle of the "
                    "line's slope; c is where it meets the vertical axis.", "cap"))
    data = [P("Source data: the runs behind these %s" % ("points" if fr else "lines"), "h2"),
            table(runs_table, [w * mm for w in (20, 21, 25, 29, 79)], small=True)]
    if fr:
        fit = C.fits[key]
        notes = [P("<b>φ(ρ) = %.1f + %.1fρ deg</b>, a straight line fitted here to the %d points. There is "
                   "no report equation." % (fit + (len(es),)))]
        if len(es) == 2:
            notes.append(P("Two points define the line exactly, so it says nothing about goodness of fit."))
        return {"result": ("ok", "All %d friction angles recomputed from the %d runs in the export with a "
                                 "separate regression routine; largest difference %.3f°. This checks the "
                                 "step from export to plot, not the measurements."
                                 % (len(es), len(runs), worst)),
                "rows": rows, "widths": [22, 13, 27, 31, 14, 34, 24], "notes": notes,
                "evidence": [panels] + data, "overlays": []}
    return {"result": ("ok", "All %d lines refitted from the %d runs in the export with a separate "
                             "regression routine: largest differences %.2f Pa in c and %.3f° in φ. The "
                             "markers match the mean and standard deviation recomputed per load within "
                             "%.4f kPa. This checks the step from export to plot, not the measurements."
                             % (len(es), len(runs), worst_c, worst, worst_m)),
            "rows": rows, "widths": [21, 12, 26, 21, 21, 25, 26, 14],
            "notes": [P("Each line is τ = c + σ tan φ for one density, drawn from zero to just past the "
                        "highest normal stress tested. Its colour on the figure is the density.")],
            "evidence": [panels,
                         keep(P("Markers: mean and standard deviation of the repeats at each load", "h2"),
                              table(means, [w * mm for w in (22, 24, 28, 14, 40, 44)], small=True))] + data,
            "overlays": []}


def dotson_2023(C, s):
    key = s["key"]
    es = C.pts[key]
    got, (wd, wv), all_found = reread("dotson_fig2", "blue", (640, 145), es, lambda e: e["phi"], 1.5)
    rows = [["Density plotted (g/cm³)", "Plotted φ (°)", "Plotted bar (°)", "Read again from the figure: "
             "density", "Read again: φ (°)", "Density difference", "φ difference (°)"]]
    for e, f in zip(es, got):
        rows.append(["%.3f" % e["dens"], "%.1f" % e["phi"],
                     "± %.1f" % se_phi(e) if np.isfinite(se_phi(e)) else "none",
                     "%.3f" % f[0] if f else "–", "%.1f" % f[1] if f else "–",
                     "%+.3f" % (f[0] - e["dens"]) if f else "–", "%+.1f" % (f[1] - e["phi"]) if f else "–"])
    fig2 = rings_on(C, key + "_fig2", "dotson_fig2", es, lambda e: e["phi"], "%.3f, %.1f", se_phi)
    # the original paper's figure, read independently: which plotted values have an LHS-1 marker there
    greys = grey_markers("dotson23_fig6")
    on6 = [nearest(greys, e["dens"], e["phi"], 0.012, 1.5) for e in es]
    other = [g for g in greys if g not in on6 and g[0] < 1.3]     # grey, but not LHS-1 (see the notes)
    worst6 = max((abs(g[1] - e["phi"]) for g, e in zip(on6, es) if g), default=float("nan"))
    for row, g in zip(rows[1:], on6):
        row.append("%.1f" % g[1] if g else "no LHS-1 marker")
    rows[0].append("On Fig. 6 of the 2023 paper: φ (°)")

    def draw6(ax):
        for e, g in zip(es, on6):
            px, py = pv.to_pixels("dotson23_fig6", e["dens"], e["phi"])
            if g:
                pv.ring(ax, px, py, size=11)
                continue
            ax.plot(px, py, "s", markersize=15, markerfacecolor="none", markeredgecolor=pv.MARK,
                    markeredgewidth=1.1, linestyle="none", zorder=5)
            pv.tag(ax, px, py, "%.3f, %.1f:\nno LHS-1 marker" % (e["dens"], e["phi"]),
                   *((-44, 74, "right") if e is es[0] else (14, 78, "left")))
        for i, g in enumerate(other):
            px, py = pv.to_pixels("dotson23_fig6", *g)
            ax.plot(px, py, "D", markersize=13, markerfacecolor="none", markeredgecolor="#333333",
                    markeredgewidth=1.0, linestyle="none", zorder=5)
            ax.annotate("%.2f, %.1f\nLHS-1D, dried" % g, (px, py), xytext=(0, -24 if i != 2 else 24),
                        textcoords="offset points", ha="center", va="center", fontsize=7.4, color="#333333",
                        fontweight="bold", zorder=6,
                        path_effects=[patheffects.withStroke(linewidth=2.4, foreground="white")])

    fig6 = pv.overlay(C, key + "_fig6", "dotson23_fig6", draw6, width=6.4)
    a, b = C.fits[key]
    q = DOTSON_PHI_ATMOSPHERE
    quad = lambda x: q[0] * x * x + q[1] * x + q[2]
    ends = (es[0]["dens"], es[-1]["dens"])
    agree = ("Re-reading the markers from the figure's pixels reproduces %s plotted values within %.3f g/cm³ "
             "and %.1f°." % ("all %d" % len(es) if all_found else "%d of the %d"
                             % (sum(1 for g in got if g), len(es)), wd, wv))
    # the points below 1.4 g/cm3 are blue in the 2024 replot but are not LHS-1 markers in the 2023 paper
    low = [e for e in es if e["dens"] < 1.38]
    main = [e for e in es if e["dens"] >= 1.38]
    mw = C.pts.get("long_fox_2023_LHS-1")
    caveat = (" Read independently from the pixels of the 2023 paper's own Fig. 6, %d of the %d have an LHS-1 "
              "marker at their place, within %.1f°." % (sum(1 for g in on6 if g), len(es), worst6))
    if low:
        caveat += (" <b>Caveat on the %d points below 1.4 g/cm³ (%s):</b> the 2024 abstract colours them as "
                  "LHS-1 from the 2023 paper, but the 2023 paper's own Fig. 6 has no LHS-1 marker at either "
                  "place. At 1.32 g/cm³ it shows the value it quotes from Millwater et al. (31.5°)%s; at "
                  "1.35 g/cm³ it shows nothing. They may not be Dotson's own measurements."
                  % (len(low), " and ".join("%.3f" % e["dens"] for e in low),
                     ", which is already on this figure as a separate source (%.2f° at %.3f g/cm³)"
                     % (mw[0]["phi"], mw[0]["dens"]) if mw else ""))
    return {
        "result": ("ok" if all_found and not low else "note",
                   agree + ("" if all_found else " The others overlap neighbouring markers; compare their "
                            "rings on the screenshot by eye.") +
                   " No friction angle for LHS-1 is stated as a number in either paper, so the values are "
                   "as precise as the figure can be read." + caveat),
        "rows": rows, "widths": [22, 17, 17, 27, 20, 21, 20, 30],
        "notes": [
            P("<b>φ(ρ) = %.1f + %.1fρ deg</b>, a straight line fitted here to the %d points. It is not "
              "the authors' equation." % (a, b, len(es))),
            P("<b>Grey markers that are not plotted.</b> Fig. 6 of the 2023 paper has %d more grey circles, "
              "at %s g/cm³. They are not LHS-1: the loosest LHS-1 in the paper is 1.32 g/cm³ (Table 4), they "
              "sit at the densities of the LHS-1D tests (the dried LHS-1D series, which the legend lists in "
              "orange), and the 2024 abstract does not colour them as LHS-1."
              % (len(other), ", ".join("%.2f" % g[0] for g in other))) if other else Spacer(1, 0),
            P("Dotson et al. print φ(ρ) = %.2fρ² − %.3fρ + %.2f (Equation 3 of the 2023 paper, repeated on "
              "Fig. 2 of the 2024 abstract). That curve is fitted to <b>all simulants</b> in atmosphere, not "
              "to LHS-1, so it is not drawn. It gives %.1f° at %.2f and %.1f° at %.2f g/cm³; the line "
              "plotted here gives %.1f° and %.1f°."
              % (q[0], -q[1], q[2], quad(ends[0]), ends[0], quad(ends[1]), ends[1],
                 a + b * ends[0], a + b * ends[1])),
            shot(pv.page_extract(C, key + "_eq3", "dotson23", 11, (72, 575, 525, 672),
                                 ["Equation 3", "0.652"]),
                 "Screenshot: Equation 3 of Dotson et al. (2023), p. 12, fitted to every sample.",
                 PAGE_W * 0.9)],
        "evidence": [
            keep(P("Extract from the 2024 abstract (the replot the values were read from)", "h2"),
                 shot(fig2, "Screenshot: Fig. 2 of Dotson et al. (2024), p. 2. Pink rings, bars and labels "
                            "(density, φ ± bar) are the plotted values on the report's axes; each sits on "
                            "a blue LHS-1 marker." + ("" if low else " The two blue markers below 1.4 g/cm³ "
                            "(1.321 g/cm³, 31.4° and 1.353 g/cm³, 30.0°) are not plotted: the 2023 paper's "
                            "own figure has no LHS-1 marker at either place."),
                      PAGE_W * 0.9)),
            keep(P("Extract from the original paper: Dotson et al. (2023)", "h2"),
                 shot(fig6, "Screenshot: Fig. 6 of Dotson et al. (2023), p. 13. Pink rings: the %d plotted "
                            "values that have a grey LHS-1 marker here.%s%s"
                            % (sum(1 for g in on6 if g),
                               " Pink squares: the %d plotted values that do not. The one at 1.32 g/cm³ "
                               "lies on the white diamond, “LHS-1 (Millwater et al., 2021)”; there is "
                               "nothing at 1.35 g/cm³." % sum(1 for g in on6 if not g)
                               if not all(on6) else "",
                               " Black diamonds: grey markers that are not LHS-1 and are not plotted."
                               if other else ""), PAGE_W * 0.9))],
        "overlays": [
            ("Dotson et al. (2024), Fig. 2", "dotson_fig2", draw_phi(s, es, (a, b)),
             "The %d Dotson et al. (2023) friction angles (triangles, with their bars where they have one) "
             "and the straight line fitted to them here." % len(es),
             "Each pink triangle should cover a blue circle and each pink bar should end where the "
             "report's error bar ends. The pink band is this project's line: the report draws no line "
             "through the LHS-1 points alone, so it has nothing to lie on."),
            ("Dotson et al. (2023), Fig. 6", "dotson23_fig6", draw_phi(s, es, (a, b)),
             "The same %d points and line, on the original paper's figure. The figure also shows the "
             "paper's other simulants, which are not plotted in this project." % len(es),
             "The pink triangles at 1.4, 1.5, 1.6, 1.7 and 1.8 g/cm³ should cover the grey LHS-1 markers. "
             + ("<b>The two below 1.4 g/cm³ do not:</b> the one at 1.32 lies on the white diamond (the "
                "Millwater et al. value the paper quotes) and the one at 1.35 has no marker under it. " if low
                else "") + "The grey circles left of 1.3 g/cm³ are dried LHS-1D, not LHS-1, so nothing is "
             "drawn on them. The report's dotted curve is its fit to all simulants.")],
    }


def dotson_2024(C, s):
    key = s["key"]
    es = C.pts[key]
    fr = C.kind == "friction"
    phi, (wd, wv), phi_ok = reread("dotson_fig2", "red", (640, 145), es, lambda e: e["phi"], 2.0)
    fig2 = rings_on(C, key + "_fig2", "dotson_fig2", es, lambda e: e["phi"], "%.3f, %.1f", se_phi)
    text = shot(pv.page_extract(C, key + "_phi", "dotson24", 1, (70, 440, 298, 575), ["63-82", "44-50"]),
                "Screenshot: the friction angle range in the text, Results, p. 2. Plotted values span "
                "%.1f to %.1f°." % (min(e["phi"] for e in es), max(e["phi"] for e in es)), PAGE_W * 0.62)
    over2 = ("Dotson et al. (2024), Fig. 2", "dotson_fig2",
             draw_phi(s, es, C.fits[key] if fr else None),
             "The five vacuum friction angles (plus signs, with their bars)" +
             (" and the straight line fitted to them here." if fr else "."),
             "Each pink plus sign should cover a red triangle and each pink bar should end where the "
             "report's error bar ends." + (" The pink band is this project's straight line; the report's "
                                           "red dotted curve is its own quadratic, so the two need not "
                                           "coincide." if fr else ""))
    if fr:
        rows = [["Density plotted (g/cm³)", "Plotted φ (°)", "Plotted bar (°)", "Read again from the "
                 "figure: density", "Read again: φ (°)", "Density difference", "φ difference (°)"]]
        for e, f in zip(es, phi):
            rows.append(["%.3f" % e["dens"], "%.1f" % e["phi"], "± %.1f" % se_phi(e),
                         "%.3f" % f[0] if f else "–", "%.1f" % f[1] if f else "–",
                         "%+.3f" % (f[0] - e["dens"]) if f else "–",
                         "%+.1f" % (f[1] - e["phi"]) if f else "–"])
        a, b = C.fits[key]
        q = DOTSON_PHI_VACUUM
        quad = lambda x: q[0] * x * x + q[1] * x + q[2]
        ends = (es[0]["dens"], es[-1]["dens"])
        eq = pv.figure_zoom(C, key + "_eq", "dotson_fig2", (150, 150, 600, 235))
        return {
            "result": ("ok" if phi_ok else "note",
                       ("Re-reading the %d markers from the figure's pixels reproduces the plotted values "
                        "within %.3f g/cm³ and %.1f°." % (len(es), wd, wv) if phi_ok else
                        "Not every marker could be located automatically; compare the rings on the "
                        "screenshot by eye.") + " The range matches the 63–82° stated in the text."),
            "rows": rows, "widths": [26, 21, 21, 30, 24, 26, 26],
            "notes": [
                P("<b>φ(ρ) = %.1f + %.1fρ deg</b>, a straight line fitted here to the five digitised "
                  "points." % (a, b)),
                P("<b>This is not the authors' curve.</b> Fig. 2 of the abstract prints φ(ρ) = %.2fρ² − "
                  "%.3fρ + %.2f (R² = 0.7396) for LHS-1 in vacuum. The printed curve gives %.1f° at %.3f and "
                  "%.1f° at %.3f g/cm³; the line plotted here gives %.1f° and %.1f°. On the cohesion figure "
                  "the authors' own equation is drawn for this source; on this figure it is not."
                  % (q[0], -q[1], q[2], quad(ends[0]), ends[0], quad(ends[1]), ends[1],
                     a + b * ends[0], a + b * ends[1])),
                shot(eq, "Screenshot: the vacuum fit printed on Fig. 2 of Dotson et al. (2024).",
                     PAGE_W * 0.5)],
            "evidence": [keep(P("Extract from the report", "h2"),
                              shot(fig2, "Screenshot: Fig. 2 of Dotson et al. (2024), p. 2. Pink rings, bars "
                                         "and labels (density, φ ± bar) are the plotted values on the "
                                         "report's axes.", PAGE_W * 0.9)), text],
            "overlays": [over2],
        }

    coh, (wd1, wc), coh_ok = reread("dotson_fig1", "red", (600, 140), es, c_pa, 25.0)
    fig1 = rings_on(C, key + "_fig1", "dotson_fig1", es, c_pa, "%.3f, %.0f", lambda e: e["se_c"] * 1000.0)
    rows = [["Density (g/cm³)", "Plotted c (Pa)", "Read again from Fig. 1: c (Pa)", "Plotted φ (°)",
             "Read again from Fig. 2: φ (°)", "Line drawn: τ at the ends of the range (kPa)"]]
    lo, hi = C.span[key]
    for e, fc, fp in zip(es, coh, phi):
        rows.append(["%.3f" % e["dens"], "%.0f" % c_pa(e), "%.0f" % fc[1] if fc else "–", "%.1f" % e["phi"],
                     "%.1f" % fp[1] if fp else "–", "%.2f to %.2f" % (e["c"] + e["b"] * lo, e["c"] + e["b"] * hi)])
    area = DOTSON_BOX_M ** 2
    load = shot(pv.page_extract(C, key + "_text", "dotson24", 0, (313, 131, 545, 205.5),
                                ["9 cm x 9 cm", "1.52", "1.79", "160", "mTorr", ["0.1-6.7", "6.7"]]),
                "Screenshot: box size, density range, pressure and normal loads, Methods, p. 1.",
                PAGE_W * 0.62)
    ok = coh_ok and phi_ok
    return {
        "result": ("note",
                   ("Both parameters of every line are confirmed: re-reading the markers from the pixels of "
                    "Figs. 1 and 2 reproduces c within %.0f Pa and φ within %.1f°. " % (wc, wv) if ok else
                    "Not every marker could be located automatically; compare the rings on the "
                    "screenshots by eye. ") +
                   "<b>Caveat:</b> the abstract publishes no shear stress against normal stress data, so "
                   "these five lines are reconstructed from c and φ and cannot be compared with test "
                   "points. Their steepness follows from the reported φ of 63–82°."),
        "rows": rows, "widths": [22, 22, 30, 22, 30, 44],
        "notes": [
            P("Each line is τ = c + σ tan φ for one density, from %.3f to %.2f kPa. That range is the "
              "abstract's normal loads of 0.1–6.7 N over its 9 × 9 cm box: %.4f to %.3f kPa."
              % (lo, hi, 0.1 / area / 1000.0, 6.7 / area / 1000.0)), load],
        "evidence": [keep(P("Extract from the report: cohesion", "h2"),
                          shot(fig1, "Screenshot: Fig. 1 of Dotson et al. (2024), p. 1. Pink rings, bars and "
                                     "labels (density, c ± bar) are the intercepts of the plotted lines.",
                               PAGE_W * 0.9)),
                     keep(P("Extract from the report: friction angle", "h2"),
                          shot(fig2, "Screenshot: Fig. 2 of Dotson et al. (2024), p. 2. Pink rings, bars and "
                                     "labels (density, φ ± bar) give the slopes of the plotted lines.",
                               PAGE_W * 0.9)), text],
        "overlays": [
            ("Dotson et al. (2024), Fig. 1", "dotson_fig1", draw_cohesion(s, es),
             "The cohesion of each plotted line (plus signs, with their bars): where it meets the vertical "
             "axis.",
             "Each pink plus sign should cover a red triangle and each pink bar should end where the "
             "report's error bar ends."),
            over2],
    }


def long_fox_2021(C, s):
    key = s["key"]
    e = C.pts[key][0]
    fr = C.kind == "friction"
    text = pv.page_extract(C, "lf21_text", "lf21", 0, (66, 361, 529, 468.5),
                           [["0.301 ± 0.013 kPa", "0.301"], ["45.34 ± 2.39", "45.34"],
                            ["1391.27 ± 7.81", "1391.27"], "n = 25", "1-sigma"])
    rows = [["Quantity", "Plotted", "In the report", "Match"],
            ["Friction angle", "%.2f°" % e["phi"], "45.34°", "yes"],
            ["Bar on friction angle" if fr else "Uncertainty of φ (not drawn)", "± %.2f°" % se_phi(e),
             "± 2.39° (1-sigma)", "yes"],
            ["Cohesion", "%.0f Pa" % c_pa(e), "0.301 ± 0.013 kPa", "yes"],
            ["Density", "%.3f g/cm³" % e["dens"], "1391.27 ± 7.81 kg/m³", "yes (rounded)"],
            ["Tests behind the fit", "not plotted", "n = 25", "–"]]
    lo, hi = C.span[key]
    if fr:
        result = ("ok", "The plotted point, %.2f ± %.2f° at %.3f g/cm³, is the report's 45.34 ± 2.39° at "
                        "1391.27 ± 7.81 kg/m³, with the density unit-converted and rounded."
                        % (e["phi"], se_phi(e), e["dens"]))
        notes = [P("Single point: no line is drawn, and the source gives no friction angle–density "
                   "equation."),
                 P("The bar is the report's own 1-sigma uncertainty. Bars on the sources fitted in this "
                   "project are computed differently and come out smaller (see the summary).")]
    else:
        rows.insert(5, ["Stress range of the line", "%.3f–%.3f kPa" % (lo, hi),
                        "five normal loads, read from Fig. 1", "yes"])
        result = ("ok", "The plotted line is τ = c + σ tan φ with the report's c = 0.301 kPa and φ = 45.34°, "
                        "drawn from %.3f to %.3f kPa. It lies along the report's own LHS-1 line (overlay "
                        "below)." % (lo, hi))
        notes = [P("One line, τ = %.3f + σ tan %.2f° kPa, at %.3f g/cm³. The 25 tests behind it overlap too "
                   "much in the report's figure to digitise, so no markers are drawn."
                   % (e["c"], e["phi"], e["dens"]))]
    return {
        "result": result, "rows": rows, "widths": [44, 34, 50, 30], "notes": notes,
        "evidence": [keep(P("Extract from the report", "h2"),
                          shot(text, "Screenshot: abstract text with the plotted values highlighted."))],
        "overlays": [("Long-Fox et al. (2021), Fig. 1", "lf21_fig1", draw_tests(e, 0.0, 0.485),
                      "Only c and φ are taken from this report, so what is drawn is the line they define, "
                      "τ = c + σ tan φ, and its intercept (diamond).",
                      "The pink band should lie along the report's red dashed LHS-1 line: the same slope "
                      "means the same friction angle. The diamond should sit on the red square at zero "
                      "normal stress.")],
    }


def long_fox_2022(C, s):
    key = s["key"]
    e = C.pts[key][0]
    fr = C.kind == "friction"

    def draw(ax):
        px, py = pv.to_pixels("lf22_fig4", e["x"], e["y"])
        pv.ring(ax, px, py, size=10)
        xs = np.array([0.0, 0.7])
        lx, ly = pv.to_pixels("lf22_fig4", xs, e["c"] + e["b"] * xs)
        ax.plot(lx, ly, color=pv.MARK, linewidth=1.0, zorder=4)

    fig4 = pv.overlay(C, key + "_fig4", "lf22_fig4", draw, width=5.2)
    tab = pv.page_extract(C, key + "_table1", "lf22", 4, (95, 68, 522, 316),
                          ["0.299±0.018", ["31.67±2.36", "31.67"], "1.58", "Dried"])
    rows = [["Quantity", "Plotted", "In the report", "Match"],
            ["Friction angle", "%.2f°" % e["phi"], "31.67° (Table 1; Fig. 4 legend)", "yes"],
            ["Bar on friction angle" if fr else "Uncertainty of φ (not drawn)",
             "± %.2f° (SE of the angle)" % se_phi(e), "± 2.36° (1-sigma)",
             "different basis: the slope's SE in degrees is %.2f°" % direct_bar(e)],
            ["Cohesion", "%.1f ± %.1f Pa" % (c_pa(e), e["se_c"] * 1000.0), "0.299 ± 0.018 kPa", "yes"],
            ["Tests", "%d, at %d loads" % (e["n"], len(po.group_means(e)[0])), "35, at 7 loads (Fig. 4)",
             "yes"],
            ["Density", "%.2f g/cm³" % e["dens"], "1.58 g/cm³, bulk density of dried LHS-1 (Table 1)",
             "value yes; not a shear-box density"]]
    caveat = ("<b>Density caveat:</b> 1.58 g/cm³ is a graduated-cylinder bulk density. The shear-box density "
              "is not reported, so " + ("the point's position is an upper estimate." if fr else
                                        "the line's colour on the figure is an upper estimate."))
    if fr:
        result = ("note", "Friction angle confirmed: %.2f° fitted here against 31.67° reported. The plotted "
                          "bar (± %.2f°) is smaller than the report's ± 2.36° because the two are computed "
                          "differently, not because the data differ. %s" % (e["phi"], se_phi(e), caveat))
        notes = [P("Single point: no line is drawn, and the source gives no friction angle–density "
                   "equation."),
                 P("<b>The bar.</b> The plot uses the standard error of the angle itself (the slope's "
                   "standard error divided by 1 + tan²φ): ± %.2f°. The report's ± 2.36° is the slope's "
                   "standard error converted straight to degrees, which for these tests is ± %.2f°."
                   % (se_phi(e), direct_bar(e)))]
    else:
        result = ("note", "The fitted line reproduces the report: c = %.1f Pa and φ = %.2f° against 0.299 kPa "
                          "and 31.67°. %s" % (c_pa(e), e["phi"], caveat))
        notes = [P("One line, τ = %.3f + σ tan %.2f° kPa, fitted here to the 35 digitised tests. The seven "
                   "markers are the mean and standard deviation of the five tests at each load."
                   % (e["c"], e["phi"]))]
    return {
        "result": result, "rows": rows, "widths": [42, 40, 50, 42], "notes": notes,
        "evidence": [keep(P("Extract from the report", "h2"),
                          shot(tab, "Screenshot: Table 1, p. 5, with the dried cohesion, friction angle and "
                                    "bulk density highlighted.", PAGE_W * 0.8)),
                     shot(fig4, "Screenshot: Fig. 4, p. 7. Pink rings: the 35 digitised tests (coincident "
                                "tests share a ring). Pink line: the fit to them.", PAGE_W * 0.74)],
        "overlays": [("Long-Fox et al. (2022), Fig. 4", "lf22_fig4", draw_tests(e, 0.0, 0.7),
                      "The 35 digitised tests (circles), the line fitted to them here, and its intercept "
                      "(diamond).",
                      "Every black marker should be covered by a pink circle and the pink band should lie "
                      "along the report's dotted best-fit line: the same slope means the same friction "
                      "angle.")],
    }


def workbook_fit():
    """Slope and its standard error from the workbook's own analysis sheet."""
    wb = openpyxl.load_workbook(os.path.join(pv.LITERATURE, pv.WORKBOOK), data_only=True)
    slope = se = float("nan")
    for r in wb["Data Analysis"].iter_rows(values_only=True):
        if r and r[0] == "Slope (m)":
            slope = r[1]
        if r and r[0] == "Standard error for slope":
            se = r[1]
    return slope, se


def millwater_2022(C, s):
    key = s["key"]
    e = C.pts[key][0]
    fr = C.kind == "friction"
    rho, sig, tau, c_wb, se_wb = pv.workbook_tests()
    slope, se_slope = workbook_fit()
    phi_wb = float(np.degrees(np.arctan(slope)))
    same = (len(rho) == len(s["rho"]) and np.abs(rho - s["rho"]).max() < 1e-4
            and np.abs(sig - s["sig"]).max() < 1e-5 and np.abs(tau - s["tau"]).max() < 1e-5)

    def draw(ax):
        pv.ring(ax, *pv.to_pixels("mw22_fig1", e["x"], e["y"]), size=10)
        xs = np.array([0.0, 0.7])
        lx, ly = pv.to_pixels("mw22_fig1", xs, e["c"] + e["b"] * xs)
        ax.plot(lx, ly, color=pv.MARK, linewidth=1.0, zorder=4)

    fig1 = pv.overlay(C, key + "_fig1", "mw22_fig1", draw, width=5.2)
    tab = pv.page_extract(C, key + "_table3", "mw22", 1, (70, 294, 300, 442),
                          ["0.311±0.013", "31.49±1.82", "1320.77±3.73"], dpi=240)
    txt = pv.page_extract(C, key + "_asr", "lf23", 5, (303, 403, 560, 487),
                          ["31.49", "3.67", ["95% conﬁdence", "95%"]])
    rows = [["Quantity", "Plotted", "In the reports", "Match"],
            ["Friction angle", "%.2f°" % e["phi"],
             "31.49° (LPSC Table 3; ASR 2023 text); workbook slope %.4f = %.2f°" % (slope, phi_wb), "yes"],
            ["Bar on friction angle" if fr else "Uncertainty of φ (not drawn)",
             "± %.2f° (SE of the angle)" % se_phi(e),
             "± 1.82° (LPSC Table 3, 1-sigma). ASR 2023 quotes ± 3.67°, a 95% interval",
             "different basis: the slope's SE in degrees is %.2f°" % direct_bar(e)],
            ["Cohesion", "%.1f ± %.1f Pa" % (c_pa(e), e["se_c"] * 1000.0),
             "0.311 ± 0.013 kPa (LPSC Table 3; workbook %.2f Pa)" % c_wb, "yes"],
            ["Tests", "%d, at %d loads" % (e["n"], len(po.group_means(e)[0])),
             "%d rows in the workbook" % len(rho), "yes" if same else "no"],
            ["Density", "%.3f g/cm³ (mean of 35)" % e["dens"],
             "1320.77 ± 3.73 kg/m³ (LPSC Table 3); 1.32 g/cm³ (ASR 2023, Fig. 7)", "yes"]]
    rows_note = "The 35 plotted rows %s the workbook." % ("are identical to" if same else
                                                          "<b>do not all match</b>")
    if fr:
        rows.append(["Density range (horizontal bar)", "%.3f–%.3f g/cm³" % e["rho_spread"],
                     "per-test values in the workbook: %.3f–%.3f g/cm³" % (rho.min(), rho.max()), "yes"])
        result = ("ok" if same else "note",
                  "The plotted %.2f° at %.3f g/cm³ matches the workbook's own fit (%.2f°) and the published "
                  "31.49°. %s The plotted bar (± %.2f°) is smaller than the published ± 1.82° because the "
                  "two are computed differently." % (e["phi"], e["dens"], phi_wb, rows_note, se_phi(e)))
        notes = [P("Single point: no line is drawn, and the source gives no friction angle–density "
                   "equation."),
                 P("<b>The bar.</b> The plot uses the standard error of the angle itself (the slope's "
                   "standard error divided by 1 + tan²φ): ± %.2f°. The workbook's slope standard error, "
                   "%.4f, converted straight to degrees is ± %.2f°; the published ± 1.82° is that figure "
                   "with the workbook's t-value applied."
                   % (se_phi(e), se_slope, float(np.degrees(se_slope))))]
    else:
        result = ("ok" if same else "note",
                  "The fitted line reproduces the reports: c = %.1f Pa and φ = %.2f° against 0.311 kPa and "
                  "31.49°. %s" % (c_pa(e), e["phi"], rows_note))
        notes = [P("One line, τ = %.3f + σ tan %.2f° kPa, fitted here to the 35 workbook tests. The seven "
                   "markers are the mean and standard deviation of the five tests at each load. Density "
                   "was measured per test, so the line is coloured by the mean density."
                   % (e["c"], e["phi"]))]
    what = "The 35 workbook tests (circles), the line fitted to them here, and its intercept (diamond)."
    return {
        "result": result, "rows": rows, "widths": [40, 36, 58, 40], "notes": notes,
        "evidence": [keep(P("Extract from the reports", "h2"),
                          shot(tab, "Screenshot: Table 3 of Millwater et al. (2022), p. 2, LHS-1 row "
                                    "highlighted.", PAGE_W * 0.62)),
                     shot(fig1, "Screenshot: LHS-1 figure of Millwater et al. (2022), p. 1. Pink rings: the "
                                "35 workbook tests; pink line: the fit to them (the red series is LHS-1D, "
                                "not used).", PAGE_W * 0.72),
                     shot(txt, "Screenshot: Section 3.3 of Long-Fox et al. (2023). Its ± 3.67° is a 95% "
                               "interval, about twice the 1-sigma ± 1.82°.", PAGE_W * 0.62)],
        "overlays": [
            ("Millwater et al. (2022), LHS-1 figure", "mw22_fig1", draw_tests(e, 0.0, 0.7), what,
             "Every black marker should be covered by a pink circle and the pink band should lie along the "
             "report's dashed LHS-1 line. The red series is LHS-1D, which is not used."),
            ("Long-Fox et al. (2023), Fig. 7 (left panel)", "lf23_fig7", draw_tests(e, 0.0, 0.7), what,
             "The same tests as published in the journal paper: every black triangle in the left panel "
             "should be covered by a pink circle and the pink band should lie along the blue Mohr-Coulomb "
             "line. The right panel is LMS-1, which is not used.")],
    }


def agarwal_2023(C, s):
    key = s["key"]
    e = C.pts[key][0]

    def draw(ax):
        pv.ring(ax, *pv.to_pixels("agarwal_fig3", e["x"], e["y"]), size=9)

    fig3 = pv.overlay(C, key + "_fig3", "agarwal_fig3", draw, width=5.2)
    lo, hi, dr = 1.47, 2.02, 0.15
    derived = lo * hi / (hi - dr * (hi - lo))
    return {
        "result": ("note", "Friction angle confirmed: %.2f° fitted here to the six tests read from Fig. 3, "
                           "against 38.6° in Table 7. <b>Two caveats:</b> the paper does not state the "
                           "density, which is derived here from the relative density, and the tests were "
                           "run at 50 and 100 kPa, about 100 times the normal stress of this study."
                           % e["phi"]),
        "rows": [["Quantity", "Plotted", "In the report", "Match"],
                 ["Friction angle", "%.2f°" % e["phi"], "38.6° (Table 7)", "yes"],
                 ["Bar on friction angle", "± %.2f° (SE of the angle)" % se_phi(e), "none given", "–"],
                 ["Cohesion of the same fit", "%.2f kPa" % e["c"], "5.8 kPa (Table 7)",
                  "within %.1f kPa" % abs(e["c"] - 5.8)],
                 ["Tests", "%d, at %.0f and %.0f kPa" % (e["n"], e["x"].min(), e["x"].max()),
                  "three repeats at 50 and 100 kPa", "yes"],
                 ["Density", "%.2f g/cm³" % e["dens"],
                  "not stated. Relative density 15%%, min 1.47 and max 2.02 g/cm³ (Table 5) give "
                  "%.3f g/cm³" % derived, "derived, not reported"]],
        "widths": [38, 40, 62, 34],
        "notes": [P("Single point: no line is drawn, and the source gives no friction angle–density "
                    "equation for direct shear."),
                  P("Density from relative density: ρ = ρ<sub>min</sub> ρ<sub>max</sub> / (ρ<sub>max</sub> − "
                    "D<sub>r</sub> (ρ<sub>max</sub> − ρ<sub>min</sub>)) = %.3f g/cm³." % derived)],
        "evidence": [
            keep(P("Extract from the report", "h2"),
                 shot(pv.page_extract(C, key + "_t7", "agarwal", 4, (50, 58, 300, 138), ["38.6", "5.8"],
                                      dpi=240),
                      "Screenshot: Table 7, p. 5, LHS-1 row highlighted.", PAGE_W * 0.6)),
            shot(fig3, "Screenshot: Fig. 3, p. 4. Pink rings: the six LHS-1 tests as plotted (green markers; "
                       "coincident tests share a ring).", PAGE_W * 0.7),
            shot(pv.page_extract(C, key + "_text", "agarwal", 3, (305, 395, 548, 470),
                                 ["50 and 100 kPa", "15%"]),
                 "Screenshot: Section 2.6, p. 4: the normal loads and the initial relative density.",
                 PAGE_W * 0.62),
            shot(pv.page_extract(C, key + "_t5", "agarwal", 2, (300, 160, 550, 228), ["1.47", "2.02"],
                                 dpi=240),
                 "Screenshot: Table 5, p. 3: the minimum and maximum densities used to derive 1.53 g/cm³.",
                 PAGE_W * 0.62)],
        "overlays": [("Agarwal et al. (2023), Fig. 3", "agarwal_fig3",
                      draw_tests(e, 45.0, 105.0, intercept=False),
                      "The six LHS-1 tests (circles) and the line fitted to them here.",
                      "Every green LHS-1 marker should be covered by a pink circle and the pink band should "
                      "lie along the report's solid green LHS-1 line: the same slope means the same "
                      "friction angle. The blue and orange series are other simulants.")],
    }


def yin_2023(C, s):
    key = s["key"]
    e = C.pts[key][0]

    def draw(ax):
        pv.ring(ax, *pv.to_pixels("yin_fig2b", e["x"], e["y"]), size=12)

    fig2 = pv.overlay(C, key + "_fig2", "yin_fig2b", draw, width=6.4)
    free = stats.linregress(e["x"], e["y"])
    return {
        "result": ("note", "Friction angle confirmed: %.2f° fitted here through the origin, against 45.1° "
                           "reported. <b>Two caveats:</b> the authors fixed c = 0, and the three tests were "
                           "run at 25 to 75 kPa, about 100 times the normal stress of this study."
                           % e["phi"]),
        "rows": [["Quantity", "Plotted", "In the report", "Match"],
                 ["Friction angle", "%.2f°" % e["phi"], "45.1° (text and Fig. 2b legend)", "yes"],
                 ["Bar on friction angle", "± %.2f° (SE of the angle)" % se_phi(e), "none given", "–"],
                 ["Cohesion", "0 (fixed)", "c<sub>p</sub> = 0 kPa", "yes"],
                 ["Tests", "%d, at %s kPa" % (e["n"], ", ".join("%.0f" % v for v in e["x"])),
                  "one test at each of 25, 50 and 75 kPa", "yes"],
                 ["Density", "%.2f g/cm³" % e["dens"], "1.85 g/cm³ (relative density 86.0%)", "yes"]],
        "widths": [38, 40, 62, 34],
        "notes": [P("Single point: no line is drawn, and the source gives no friction angle–density "
                    "equation."),
                  P("A free fit to the three digitised strengths gives c = %.1f kPa and φ = %.1f°; fitted "
                    "through the origin they give %.2f°, the reported value. The peak strengths are read "
                    "from the figure to about ± 0.3 kPa."
                    % (free.intercept, float(np.degrees(np.arctan(free.slope))), e["phi"]))],
        "evidence": [
            keep(P("Extract from the report", "h2"),
                 shot(pv.page_extract(C, key + "_text", "yin", 2, (32, 78, 296, 196),
                                      [["45.1/", "45.1"], ["are 0/", "0/"]], dpi=240),
                      "Screenshot: Section 3, p. 3: the peak friction angle and cohesion of LHS-1.",
                      PAGE_W * 0.66)),
            shot(fig2, "Screenshot: Fig. 2, p. 3. Pink rings in panel (b): the three plotted peak "
                       "strengths (blue triangles).", PAGE_W * 0.95),
            shot(pv.page_extract(C, key + "_dens", "yin", 1, (303, 152, 562, 212), ["1.85", "86.0%"],
                                 dpi=240),
                 "Screenshot: Section 2, p. 2: the sample density.", PAGE_W * 0.66)],
        "overlays": [("Yin et al. (2023), Fig. 2 (panel b)", "yin_fig2b", draw_tests(e, 20.0, 82.0, False),
                      "The three peak strengths (circles) and the line fitted to them here through the "
                      "origin. The pink axes are laid over panel (b) only.",
                      "Each blue triangle in panel (b) should be covered by a pink circle and the pink band "
                      "should lie along the report's solid blue LHS-1 line: the same slope means the same "
                      "friction angle.")],
    }


SECTIONS = {
    "ambient": own_work,
    "vacuum": own_work,
    "agarwal_2023_LHS-1": agarwal_2023,
    "dotson_2023_LHS-1_published": dotson_2023,
    "dotson_2024_LHS-1_vacuum": dotson_2024,
    "long_fox_2021_LHS-1": long_fox_2021,
    "long_fox_2022_LHS-1_dried": long_fox_2022,
    "long_fox_2023_LHS-1": millwater_2022,
    "yin_2023_LHS-1": yin_2023,
}


# ── the document ───────────────────────────────────────────────────────────
def method(C, key):
    m = METHOD[C.kind]
    return m.get(key) or m["own"]


def build_section(C, number, s, spec):
    key = s["key"]
    kind, document, via = ORIGIN[key]
    fig_combined(C, s, C.path(key + "_combined.png"))
    fig_standalone(C, s, C.path(key + "_alone.png"))
    fr = C.kind == "friction"
    story = [P("%d. %s" % (number, s["label"]), "h1"),
             pv.facts([("Type of source", kind), ("Document", document),
                       ("How it reached the project", via), ("How the values were taken", method(C, key))]),
             Spacer(1, 6), pv.result_box(*spec["result"]), Spacer(1, 7),
             pv.side_by_side(C.path(key + "_combined.png"), C.path(key + "_alone.png"),
                             "On the combined plot (other sources in grey).",
                             "On its own, with each value in degrees." if fr else
                             "On its own, each line labelled with its density (g/cm³)."),
             P("Plotted values against the source", "h2"),
             table(spec["rows"], [w * mm for w in spec["widths"]]),
             P("Line through the points" if fr else "The line drawn", "h2")] + spec["notes"] + spec["evidence"]
    if not spec["overlays"]:
        story.append(keep(P("Overlay check", "h2"),
                          P("This project's own tests have no report figure to lay them over.")))
    for i, (heading, fig_key, draw, what, look) in enumerate(spec["overlays"], start=1):
        name = "%s_ov%d" % (key, i)
        report, ours, both = (pvo.render(C, name, fig_key, draw, m) for m in ("report", "ours", "both"))
        story += [PageBreak(),
                  P("%d. %s: overlay check on %s" % (number, s["label"], heading), "h1"),
                  P("<b>Drawn in pink:</b> " + what),
                  P("<b>What to look for:</b> " + look),
                  Spacer(1, 4),
                  pv.side_by_side(report, ours, "The report's figure, as published.",
                                  "This project's values alone, on axes stretched to the report's scale."),
                  shot(both, "Overlaid: this project's values over the report's figure (faded).",
                       PAGE_W, 122 * mm)]
    return story + [PageBreak()]


def email_extract(C):
    """The supervisor's paper list: message body only, without the address header."""
    marks = ["Catherine Millwater", "Excel data", "jared Lonfox", "more work", "Conference work from Dotson"]
    if C.kind == "friction":
        marks.append(["Adelaide Univeristy work", "Adelaide"])
    top = pv.page_extract(C, "email_a", "email", 4, (38, 636, 566, 790), marks)
    rest = pv.page_extract(C, "email_b", "email", 5, (38, 24, 566, 58))
    return keep(picture(top, PAGE_W - 6, frame=True), picture(rest, PAGE_W - 6, frame=True), Spacer(1, 3),
                P("Screenshot: body of the email from Dr Daniel Ricardo to the project team, 8 September 2026, "
                  "17:37 (“Quick Update” thread, pp. 5–6; Data/literature/correspondence). Highlighted: the "
                  "items behind sources on this figure.", "cap"))


def findings(C, specs):
    has = lambda key: bool(C.pts.get(key))
    clean = all(v["result"][0] in ("ok", "note") for v in specs.values())
    if C.kind == "friction":
        total = sum(len(C.pts[s["key"]]) for s in C.shown)
        out = ["<b>No plotted friction angle was mis-transcribed or mis-converted.</b> All %d were checked "
               "against a report page or a raw data file." % total if clean else
               "Not every value could be checked: see the sections marked below.",
               "<b>Lines:</b> every line on the figure is a straight line fitted in plot_overlay.py. Dotson "
               "et al. print two quadratic φ(ρ) equations, one for all simulants in atmosphere and one for "
               "LHS-1 in vacuum; neither is drawn. On the cohesion figure, by contrast, the Dotson curves "
               "are the authors' own."]
        fitted = [s for s in C.shown if s["kind"] == "tests" and s["key"] not in ("ambient", "vacuum")]
        if has("long_fox_2021_LHS-1") and fitted:
            out.append("<b>The bars are not all on the same basis.</b> For sources fitted in this project "
                       "(this study, %s) the bar is the standard error of the angle. The reports quote the "
                       "slope's standard error converted straight to degrees, which is larger by 1 + tan²φ "
                       "(about 1.4 at 32°). The Long-Fox et al. (2021) and Dotson bars are the reports' own, "
                       "so they are not directly comparable with the others."
                       % ", ".join(s["label"] for s in fitted))
        if has("dotson_2023_LHS-1_published"):
            out.append("<b>Dotson et al. (2023) and (2024):</b> the points are read from figures. Neither "
                       "paper states an LHS-1 friction angle as a number, apart from the 63–82° range in "
                       "vacuum.")
            if any(e["dens"] < 1.38 for e in C.pts["dotson_2023_LHS-1_published"]):
                out.append("<b>Dotson et al. (2023), the two points below 1.4 g/cm³:</b> they are blue in "
                           "the 2024 replot, but the 2023 paper's own figure has no LHS-1 marker at either "
                           "place; the one at 1.32 g/cm³ coincides with the Millwater et al. value, which is "
                           "already on the figure (%s)." % C.section("dotson_2023_LHS-1_published"))
        high = [s["label"] for s in C.shown if C.span[s["key"]] and C.xmax and C.span[s["key"]][0] > C.xmax]
        if high:
            out.append("<b>%s</b> tested at 25–100 kPa, about 100 times the normal stress of this study. "
                       "Their friction angles are confirmed but belong to a different stress range. Neither "
                       "is on the cohesion figure." % " and ".join(high))
        if has("agarwal_2023_LHS-1"):
            out.append("<b>Agarwal et al. (2023):</b> the density is not reported; 1.53 g/cm³ is derived "
                       "from the relative density (%s)." % C.section("agarwal_2023_LHS-1"))
        if has("long_fox_2022_LHS-1_dried"):
            out.append("<b>Long-Fox et al. (2022):</b> friction angle confirmed, but its density is a "
                       "cylinder bulk density, not a shear-box density (%s)."
                       % C.section("long_fox_2022_LHS-1_dried"))
        return out
    total = sum(len(C.pts[s["key"]]) for s in C.shown)
    out = ["<b>Every line on the figure reproduces its source.</b> All %d were checked: refitted from the "
           "raw tests, or their c and φ found in the report." % total if clean else
           "Not every line could be checked: see the sections marked below.",
           "<b>Markers</b> are the mean and standard deviation of the repeat tests at each normal load, not "
           "individual tests. Sources that give only c and φ have a line and no markers."]
    if has("dotson_2024_LHS-1_vacuum"):
        out.append("<b>Dotson et al. (2024):</b> the five steep lines are reconstructed from c and φ read "
                   "off two figures. The abstract publishes no test points, so the lines themselves cannot "
                   "be checked against data (%s)." % C.section("dotson_2024_LHS-1_vacuum"))
    if has("long_fox_2022_LHS-1_dried"):
        out.append("<b>Long-Fox et al. (2022):</b> the line is confirmed, but its density, and so its colour "
                   "on the figure, is a cylinder bulk density (%s)." % C.section("long_fox_2022_LHS-1_dried"))
    left = [s["label"] for s in C.sources if s not in C.shown]
    if left:
        no_range = [s["label"] for s in C.sources if s not in C.shown and not C.span[s["key"]]]
        out.append("<b>Not on this figure:</b> %s. %sThe others were tested far above this figure's stress "
                   "range and appear only on the log-scale figure, which this report does not cover."
                   % (", ".join(left), "%s has no stress range on file to draw its lines over. "
                      % " and ".join(no_range) if no_range else ""))
    return out


def front_matter(C, specs):
    doc = DOCS[C.kind]
    fr = C.kind == "friction"
    label = {"ok": "Confirmed", "note": "Confirmed with a caveat", "none": "Not checked"}
    count = "Points" if fr else "Lines"
    rows = [["#", "Source", count, "Type of source", "Line on the plot" if fr else "Drawn from",
             "Overlay check on", "Result"]]
    origin = [["#", "Source", "Type of source", "Document", "How it reached the project"]]
    for i, s in enumerate(C.shown, start=1):
        key = s["key"]
        kind, document, via = ORIGIN[key]
        if fr:
            drawn = "%.1f + %.1fρ deg (fitted here)" % C.fits[key] if C.fits[key] else "none"
        else:
            drawn = "tests, fitted here" if s["kind"] == "tests" else "reported c and φ"
        rows.append([i, s["label"], len(C.pts[key]), SHORT_TYPE.get(kind, "Data file (email) + papers"), drawn,
                     "; ".join(o[0] for o in specs[key]["overlays"]) or "none (own tests)",
                     label[specs[key]["result"][0]]])
        origin.append([i, s["label"], kind, document, via])
    total = sum(len(C.pts[s["key"]]) for s in C.shown)
    figure = os.path.join(pv.HERE, po.PREFIX, "%s_%s.png" % (po.PREFIX, doc["figure"]))
    return [
        P(doc["title"], "title"),
        P("Where everything on the figure came from, a check of each source against its report, and this "
          "project's values laid over the reports' own figures. Generated %s by "
          "plotting/plot_verification_figures.py."
          % datetime.date.today().strftime("%d %B %Y").lstrip("0"), "sub"),
        P("The figure shows %d %s from %d sources. Each source has a section giving its origin, the plotted "
          "values against the source, and screenshots of the source with the plotted values marked in pink, "
          "followed by its overlay check." % (total, "friction angles" if fr else "failure envelopes",
                                               len(C.shown))),
        picture(figure, PAGE_W * (0.74 if fr else 0.9), 168 * mm),
        P("The figure being verified: plotting/extended_overlay/%s_%s.png." % (po.PREFIX, doc["figure"]), "cap"),
        PageBreak(),
        P("Summary", "h1"),
        table(rows, [w * mm for w in (6, 34, 11, 22, 36, 37, 28)]),
        Spacer(1, 8),
        P("What the check found", "h2"),
    ] + pv.bullets(findings(C, specs)) + [
        P("<b>Confirmed</b>: the plotted values were found in the source or reproduced from it, within "
          "rounding or the precision a figure can be read to. <b>With a caveat</b>: the same, but the source "
          "limits how far the value can be relied on."),
        P("How to read the overlay checks", "h2"),
        P("Each overlay check takes one figure from a source report and shows it three ways: the figure as "
          "published; this project's values drawn alone on axes stretched to the report's scale; and the two "
          "laid one over the other, with the report's figure faded underneath."),
        P("Everything drawn by this project is pink and see-through. The pink grid is this project's axis, at "
          "the report's tick values. <b>Where the pink gridlines fall on the report's gridlines or tick "
          "marks, the two scales match</b>; the markers and lines can then be compared directly. A pink "
          "marker that sits off the report's marker would be a value that was transcribed wrongly."),
        PageBreak(),
        P("Where the data came from", "h1"),
        P("Three kinds of source are on the plot: the project's <b>own tests</b>; <b>published papers</b>, "
          "from which values were read off a figure, table or the text; and one <b>raw data file</b> that "
          "an internal email points to. Most of the papers were supplied as links in one email from the "
          "project's supervisor at Swinburne, shown below the table."),
        table(origin, [w * mm for w in (7, 30, 27, 55, 55)]),
        Spacer(1, 8),
        email_extract(C),
        PageBreak(),
    ]


def build(kind):
    doc = DOCS[kind]
    out = os.path.join(pv.HERE, po.PREFIX, doc["out"])

    def footer(canvas, d):
        canvas.saveState()
        canvas.setFont(pv.FONT, 8)
        canvas.setFillColor(colors.HexColor("#555555"))
        canvas.drawString(18 * mm, 10 * mm, doc["short"])
        canvas.drawRightString(A4[0] - 18 * mm, 10 * mm, "Page %d" % d.page)
        canvas.restoreState()

    with tempfile.TemporaryDirectory() as tmp:
        C = Context(tmp, kind)
        missing = [s["label"] for s in C.shown if s["key"] not in SECTIONS or s["key"] not in ORIGIN]
        if missing:
            raise SystemExit("No verification section written for: %s" % ", ".join(missing))
        print("%s: %d sources" % (doc["short"], len(C.shown)))
        specs = {s["key"]: SECTIONS[s["key"]](C, s) for s in C.shown}
        story = front_matter(C, specs)
        for i, s in enumerate(C.shown, start=1):
            print("   %-38s %-5s %d overlay(s)" % (s["label"], specs[s["key"]]["result"][0],
                                                   len(specs[s["key"]]["overlays"])))
            story += build_section(C, i, s, specs[s["key"]])
        SimpleDocTemplate(out, pagesize=A4, leftMargin=18 * mm, rightMargin=18 * mm, topMargin=16 * mm,
                          bottomMargin=18 * mm, title=doc["title"],
                          author="FYP direct shear").build(story[:-1], onFirstPage=footer, onLaterPages=footer)
    print("   wrote %s" % os.path.relpath(out, pv.HERE).replace(os.sep, "/"))


def main():
    pe.apply_style()
    kinds = [k for k in sys.argv[1:] if k in DOCS] or list(DOCS)
    for kind in kinds:
        build(kind)


if __name__ == "__main__":
    main()
